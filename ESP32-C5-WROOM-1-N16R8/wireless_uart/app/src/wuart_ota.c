#include "wuart_ota.h"
#include "app_mem.h"
#include "ota_flash.h"
#include "wuart_arq.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(wuart_ota, LOG_LEVEL_INF);

#define OTA_VERSION 1U
#define OTA_RX_BUF 8192U
#define OTA_WINDOW 6144U /* sent but not yet written by the peer; fits in OTA_RX_BUF */
#define OTA_REPORT_EVERY 2048U
#define OTA_QUERY_MS 1000
#define OTA_STALL_MS 60000 /* give up after this long without progress */
#define OTA_START_MS 15000
#define OTA_SEND_MS 3000
#define OTA_CONFIRM_LINK_S 5U

enum {
	OP_REQ = 1, /* sender: offer an image */
	OP_DATA,
	OP_QUERY, /* sender: where are you? */
	OP_END,   /* sender: everything sent, verify and install */
	OP_CANCEL,
	OP_STATUS, /* receiver: progress or outcome */
	OP_INFO_REQ,
	OP_INFO,
};

enum ota_state {
	ST_IDLE, /* no update running (e.g. rebooted in between) */
	ST_RECEIVING,
	ST_DONE,
	ST_ERR_DENIED,
	ST_ERR_BOARD,
	ST_ERR_SIZE,
	ST_ERR_FLASH,
	ST_ERR_CRC,
	ST_COUNT,
};

static const char *const state_txt[ST_COUNT] = {
	[ST_IDLE] = "peer lost the update (restarted?)",
	[ST_RECEIVING] = "in progress",
	[ST_DONE] = "installed, peer is rebooting into it",
	[ST_ERR_DENIED] = "refused: pair with a PIN or run 'wuart ota allow on' on the peer",
	[ST_ERR_BOARD] = "refused: the peer is a different board",
	[ST_ERR_SIZE] = "refused: image does not fit",
	[ST_ERR_FLASH] = "peer flash error",
	[ST_ERR_CRC] = "image arrived damaged",
};

struct msg_req {
	uint8_t op;
	uint8_t sid;
	uint8_t version;
	uint32_t size;
	uint32_t crc;
	char board[48];
	char fw_version[20];
} __packed;

struct msg_data {
	uint8_t op;
	uint8_t sid;
	uint32_t off;
	uint8_t bytes[];
} __packed;

struct msg_simple {
	uint8_t op;
	uint8_t sid;
} __packed;

struct msg_status {
	uint8_t op;
	uint8_t sid;
	uint8_t state;
	uint8_t answer;   /* reply to a request; go back to `expected` */
	uint32_t written;  /* bytes safely in flash */
	uint32_t expected; /* next offset the peer can accept */
} __packed;

struct msg_info {
	uint8_t op;
	uint8_t on_trial;
	uint32_t crc;
	char fw_version[20];
} __packed;

/* Work for the OTA thread, set from the radio receive path and the shell */
enum {
	EV_REQ,
	EV_QUERY,
	EV_END,
	EV_CANCEL,
	EV_INFO_REQ,
	EV_ASK_INFO,
	EV_PUSH,
};

static atomic_t events;
static atomic_t abort_push;
static atomic_t push_busy;
static K_SEM_DEFINE(wake, 0, 1);
static K_SEM_DEFINE(status_sem, 0, 1);
static K_MUTEX_DEFINE(lock);

static bool (*peer_allowed)(void);
static uint32_t own_crc;
static const char *volatile last_result = "none";
static bool on_trial;

/* Receiver. rx_open gates the ring between the radio path and the OTA thread */
static struct {
	struct msg_req req; /* latest offer, guarded by lock */
	struct msg_req cur;
	enum ota_state state;
	atomic_t open;
	uint8_t sid;
	uint32_t expected;
	uint32_t written;
	uint32_t reported;
	int64_t last_ms; /* last sign of the sender */
	uint8_t ask_sid;
} rx;
static APP_PSRAM_BSS uint8_t rx_rb_buf[OTA_RX_BUF];
static struct ring_buf rx_rb = RING_BUF_INIT(rx_rb_buf, OTA_RX_BUF);

/* Sender */
static struct {
	uint8_t sid;
	uint32_t size;
	uint32_t written;
	struct msg_status st; /* latest report, guarded by lock */
} tx;

static struct msg_info peer_info;
static bool peer_info_valid;

static K_THREAD_STACK_DEFINE(ota_stack, 4096);
static struct k_thread ota_thread;

static void post(int ev)
{
	atomic_set_bit(&events, ev);
	k_sem_give(&wake);
}

/* Queue one message, waiting for window space or a short link outage */
static int send_msg(const void *msg, size_t len, int32_t timeout_ms)
{
	int64_t end = k_uptime_get() + timeout_ms;
	int err;

	while (true) {
		err = wuart_arq_send_oob(msg, len);
		if (err == 0 || err == -EMSGSIZE || k_uptime_get() >= end) {
			return err;
		}
		k_msleep(err == -ENOTCONN || err == -EACCES ? 50 : 2);
	}
}

static int image_crc(int (*read)(uint32_t, void *, size_t), uint32_t size, uint32_t *out)
{
	static uint8_t buf[1024];
	uint32_t crc = 0U;

	for (uint32_t off = 0U; off < size; off += sizeof(buf)) {
		size_t n = MIN(size - off, sizeof(buf));
		int err = read(off, buf, n);

		if (err) {
			return err;
		}
		crc = crc32_ieee_update(crc, buf, n);
	}
	*out = crc;
	return 0;
}

static int own_image(uint32_t *size)
{
	int err = ota_flash_running_size(size);

	if (err == 0 && own_crc == 0U) {
		err = image_crc(ota_flash_running_read, *size, &own_crc);
	}
	return err;
}

/* ---- Radio receive path: must not block ---- */

static void on_oob(const uint8_t *data, size_t len)
{
	if (len < sizeof(struct msg_simple)) {
		return;
	}

	uint8_t sid = data[1];

	switch (data[0]) {
	case OP_REQ:
		if (len == sizeof(struct msg_req)) {
			k_mutex_lock(&lock, K_FOREVER);
			memcpy(&rx.req, data, sizeof(rx.req));
			k_mutex_unlock(&lock);
			post(EV_REQ);
		}
		break;
	case OP_DATA: {
		const struct msg_data *m = (const struct msg_data *)data;

		if (len <= sizeof(*m) || !atomic_get(&rx.open) || sid != rx.sid ||
		    m->off > rx.expected) {
			break; /* a gap: the sender's next query brings it back */
		}
		uint32_t skip = rx.expected - m->off;
		uint32_t n = len - sizeof(*m);

		if (skip < n && rx.expected + (n - skip) <= rx.cur.size) {
			rx.expected += ring_buf_put(&rx_rb, m->bytes + skip, n - skip);
			rx.last_ms = k_uptime_get();
			k_sem_give(&wake);
		}
		break;
	}
	case OP_QUERY:
		rx.ask_sid = sid;
		post(EV_QUERY);
		break;
	case OP_END:
		rx.ask_sid = sid;
		post(EV_END);
		break;
	case OP_CANCEL:
		if (sid == rx.sid) {
			post(EV_CANCEL);
		}
		break;
	case OP_STATUS:
		if (len == sizeof(struct msg_status) && sid == tx.sid) {
			k_mutex_lock(&lock, K_FOREVER);
			uint8_t answer = tx.st.answer;

			memcpy(&tx.st, data, sizeof(tx.st));
			tx.st.answer |= answer; /* keep until the sender has seen it */
			k_mutex_unlock(&lock);
			k_sem_give(&status_sem);
		}
		break;
	case OP_INFO_REQ:
		post(EV_INFO_REQ);
		break;
	case OP_INFO:
		if (len == sizeof(struct msg_info)) {
			k_mutex_lock(&lock, K_FOREVER);
			memcpy(&peer_info, data, sizeof(peer_info));
			peer_info.fw_version[sizeof(peer_info.fw_version) - 1] = '\0';
			peer_info_valid = true;
			k_mutex_unlock(&lock);
		}
		break;
	default:
		break;
	}
}

/* ---- Receiver, OTA thread ---- */

static void rx_report(bool answer)
{
	struct msg_status st = {
		.op = OP_STATUS,
		.sid = rx.sid,
		.state = (uint8_t)rx.state,
		.answer = answer ? 1U : 0U,
		.written = rx.written,
		.expected = rx.expected,
	};

	rx.reported = rx.written;
	(void)send_msg(&st, sizeof(st), OTA_SEND_MS);
}

/* Answer a query; a sender we do not know (anymore) must start over */
static void rx_answer(void)
{
	if (rx.ask_sid == rx.sid) {
		rx_report(true);
	} else {
		struct msg_status st = {.op = OP_STATUS, .sid = rx.ask_sid, .answer = 1U};

		(void)send_msg(&st, sizeof(st), OTA_SEND_MS);
	}
}

static void rx_stop(enum ota_state state)
{
	atomic_clear(&rx.open);
	rx.state = state;
	if (state > ST_DONE) {
		last_result = state_txt[state];
		LOG_WRN("OTA reception stopped: %s", state_txt[state]);
	}
}

static void rx_handle_req(void)
{
	struct msg_req req;
	enum ota_state refuse = ST_IDLE;

	k_mutex_lock(&lock, K_FOREVER);
	req = rx.req;
	k_mutex_unlock(&lock);
	req.board[sizeof(req.board) - 1] = '\0';
	req.fw_version[sizeof(req.fw_version) - 1] = '\0';

	if (rx.state == ST_DONE || (rx.state == ST_RECEIVING && req.sid == rx.sid)) {
		rx.sid = req.sid;
		rx_report(true); /* our answer was lost */
		return;
	}

	atomic_clear(&rx.open);
	if (!peer_allowed || !peer_allowed()) {
		refuse = ST_ERR_DENIED;
	} else if (req.version != OTA_VERSION ||
		   strcmp(req.board, ota_flash_board()) != 0) {
		refuse = ST_ERR_BOARD;
	} else if (req.size == 0U || req.size > ota_flash_max_size()) {
		refuse = ST_ERR_SIZE;
	}

	bool resume = refuse == ST_IDLE && rx.state == ST_RECEIVING &&
		      rx.cur.size == req.size && rx.cur.crc == req.crc;

	rx.sid = req.sid;
	if (refuse != ST_IDLE) {
		rx_stop(refuse);
		rx_report(true);
		return;
	}
	if (!resume) {
		rx.cur = req;
		rx.expected = 0U;
		rx.written = 0U;
		ring_buf_reset(&rx_rb);
		if (ota_flash_begin() != 0) {
			rx_stop(ST_ERR_FLASH);
			rx_report(true);
			return;
		}
		rx.state = ST_RECEIVING;
	}
	rx.last_ms = k_uptime_get();
	LOG_INF("OTA: receiving firmware %s (%u bytes)%s", req.fw_version, req.size,
		resume ? ", resuming" : "");
	atomic_set(&rx.open, 1);
	rx_report(true);
}

static void rx_drain(void)
{
	static uint8_t buf[512];
	uint32_t n;

	if (rx.state != ST_RECEIVING) {
		return;
	}
	while ((n = ring_buf_get(&rx_rb, buf, sizeof(buf))) > 0U) {
		uint32_t before = rx.written * 10U / rx.cur.size;

		if (ota_flash_write(buf, n, rx.written + n == rx.cur.size) != 0) {
			rx_stop(ST_ERR_FLASH);
			rx_report(false);
			return;
		}
		rx.written += n;
		if (rx.written * 10U / rx.cur.size != before) {
			LOG_INF("OTA: received %u%%", rx.written * 10U / rx.cur.size * 10U);
		}
		if (rx.written - rx.reported >= OTA_REPORT_EVERY ||
		    rx.written == rx.cur.size) {
			rx_report(false);
		}
	}
}

static void rx_finish(void)
{
	uint32_t crc = 0U;

	if (rx.ask_sid != rx.sid || rx.state != ST_RECEIVING || rx.written != rx.cur.size) {
		rx_answer();
		return;
	}
	atomic_clear(&rx.open);

	int err = image_crc(ota_flash_spare_read, rx.cur.size, &crc);

	if (err != 0 || crc != rx.cur.crc) {
		rx_stop(err ? ST_ERR_FLASH : ST_ERR_CRC);
		rx_report(true);
		return;
	}
	if (ota_flash_activate() != 0) {
		rx_stop(ST_ERR_FLASH);
		rx_report(true);
		return;
	}
	rx_stop(ST_DONE);
	last_result = "received";
	LOG_INF("OTA: firmware verified, rebooting to install it (about a minute)");
	rx_report(true);
	k_msleep(1500); /* let the report and its resends get out */
	ota_flash_reboot();
}

/* ---- Sender, OTA thread ---- */

static int tx_simple(uint8_t op, uint8_t sid)
{
	struct msg_simple m = {.op = op, .sid = sid};

	return send_msg(&m, sizeof(m), OTA_SEND_MS);
}

/* Wait for a report. Returns false on timeout */
static bool tx_wait(struct msg_status *st, int32_t ms)
{
	if (k_sem_take(&status_sem, K_MSEC(ms)) != 0) {
		return false;
	}
	k_mutex_lock(&lock, K_FOREVER);
	*st = tx.st;
	tx.st.answer = 0U;
	k_mutex_unlock(&lock);
	return true;
}

static const char *do_push(void)
{
	struct msg_req req = {.op = OP_REQ, .version = OTA_VERSION};
	struct msg_status st = {0};
	uint8_t pkt[WUART_ARQ_PKT_MAX];
	struct msg_data *dm = (struct msg_data *)pkt;
	uint32_t off = 0U;
	bool started = false;

	uint32_t size;

	if (own_image(&size) != 0) {
		return "failed: cannot read own firmware (flash it with --sysbuild)";
	}
	req.size = size;
	req.crc = own_crc;
	strncpy(req.board, ota_flash_board(), sizeof(req.board) - 1);
	strncpy(req.fw_version, ota_flash_version(), sizeof(req.fw_version) - 1);

	k_mutex_lock(&lock, K_FOREVER);
	tx.sid = (uint8_t)(k_cycle_get_32() >> 4) + tx.sid + 1U;
	tx.size = req.size;
	tx.written = 0U;
	memset(&tx.st, 0, sizeof(tx.st));
	k_mutex_unlock(&lock);
	k_sem_reset(&status_sem);
	req.sid = tx.sid;

	int64_t start = k_uptime_get();
	int64_t progress_ms = start;

	while (!started) {
		if (atomic_get(&abort_push)) {
			return "aborted";
		}
		if (k_uptime_get() - start > OTA_START_MS) {
			return "failed: no answer (link down, or peer firmware has no OTA)";
		}
		(void)send_msg(&req, sizeof(req), OTA_SEND_MS);
		started = tx_wait(&st, 2000) && st.answer;
	}
	if (st.state != ST_RECEIVING) {
		return state_txt[MIN(st.state, ST_COUNT - 1)];
	}
	off = st.expected;
	tx.written = st.written;
	LOG_INF("OTA: sending %u bytes", req.size);

	while (true) {
		if (atomic_get(&abort_push)) {
			(void)tx_simple(OP_CANCEL, tx.sid);
			return "aborted";
		}

		size_t room = wuart_arq_max_payload();

		if (off < req.size && off - tx.written < OTA_WINDOW && room > sizeof(*dm)) {
			size_t n = MIN(MIN(room, sizeof(pkt) - WUART_HDR_SIZE) - sizeof(*dm),
				       req.size - off);

			dm->op = OP_DATA;
			dm->sid = tx.sid;
			dm->off = off;
			if (ota_flash_running_read(off, dm->bytes, n) != 0) {
				(void)tx_simple(OP_CANCEL, tx.sid);
				return "failed: flash read error";
			}
			if (send_msg(pkt, sizeof(*dm) + n, OTA_QUERY_MS) == 0) {
				off += n;
			}
		} else if (off >= req.size && tx.written >= req.size) {
			(void)tx_simple(OP_END, tx.sid);
			/* The peer reads the whole image back before answering */
			while (tx_wait(&st, 5000)) {
				if (st.state != ST_RECEIVING) {
					return state_txt[MIN(st.state, ST_COUNT - 1)];
				}
			}
			if (k_uptime_get() - progress_ms > OTA_STALL_MS) {
				return "unknown: no final answer, check 'wuart ota status'";
			}
			continue;
		}

		bool idle = off >= req.size || off - tx.written >= OTA_WINDOW;
		bool got = tx_wait(&st, idle ? OTA_QUERY_MS : 0);

		if (got) {
			if (st.state != ST_RECEIVING) {
				return state_txt[MIN(st.state, ST_COUNT - 1)];
			}
			if (st.written > tx.written) {
				uint32_t before = tx.written * 10U / req.size;

				tx.written = st.written;
				progress_ms = k_uptime_get();
				if (tx.written * 10U / req.size != before) {
					LOG_INF("OTA: sent %u%%",
						tx.written * 10U / req.size * 10U);
				}
			}
			if (st.answer) {
				off = st.expected;
			}
		} else if (idle) {
			(void)tx_simple(OP_QUERY, tx.sid);
		}
		if (k_uptime_get() - progress_ms > OTA_STALL_MS) {
			return "failed: link stalled (run the push again to resume)";
		}
	}
}

static void send_info(void)
{
	uint32_t size;
	struct msg_info info = {.op = OP_INFO, .on_trial = on_trial ? 1U : 0U};

	if (own_image(&size) == 0) {
		info.crc = own_crc;
	}
	strncpy(info.fw_version, ota_flash_version(), sizeof(info.fw_version) - 1);
	(void)send_msg(&info, sizeof(info), OTA_SEND_MS);
}

static void ota_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (true) {
		k_sem_take(&wake, K_FOREVER);
		if (atomic_test_and_clear_bit(&events, EV_REQ)) {
			rx_handle_req();
		}
		if (atomic_test_and_clear_bit(&events, EV_CANCEL)) {
			rx_stop(ST_IDLE);
			last_result = "cancelled by the peer";
		}
		rx_drain();
		if (atomic_test_and_clear_bit(&events, EV_QUERY)) {
			rx_answer();
		}
		if (atomic_test_and_clear_bit(&events, EV_END)) {
			rx_drain();
			rx_finish();
		}
		if (atomic_test_and_clear_bit(&events, EV_INFO_REQ)) {
			send_info();
		}
		if (atomic_test_and_clear_bit(&events, EV_ASK_INFO)) {
			uint32_t size;

			(void)own_image(&size);
			(void)tx_simple(OP_INFO_REQ, 0U);
		}
		if (atomic_test_and_clear_bit(&events, EV_PUSH)) {
			last_result = "in progress";
			last_result = do_push();
			LOG_INF("OTA push: %s", last_result);
			atomic_clear(&push_busy);
		}
	}
}

/* ---- API ---- */

void wuart_ota_init(bool (*allowed)(void))
{
	peer_allowed = allowed;
	on_trial = ota_flash_on_trial();
	if (on_trial) {
		ota_flash_watchdog(true);
		LOG_WRN("New firmware %s on trial: kept once the radio link works",
			ota_flash_version());
	}
	k_thread_create(&ota_thread, ota_stack, K_THREAD_STACK_SIZEOF(ota_stack), ota_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(6), 0, K_NO_WAIT);
	k_thread_name_set(&ota_thread, "ota");
	wuart_arq_set_oob_cb(on_oob);
}

/* An interrupted reception stays resumable but no longer counts as running */
static bool rx_running(void)
{
	return rx.state == ST_RECEIVING && k_uptime_get() - rx.last_ms < OTA_STALL_MS;
}

int wuart_ota_push(void)
{
	if (on_trial) {
		return -EPERM; /* do not spread firmware that may be reverted */
	}
	if (rx_running() || !atomic_cas(&push_busy, 0, 1)) {
		return -EBUSY;
	}
	atomic_clear(&abort_push);
	post(EV_PUSH);
	return 0;
}

void wuart_ota_abort(void)
{
	atomic_set(&abort_push, 1);
}

void wuart_ota_query_peer(void)
{
	k_mutex_lock(&lock, K_FOREVER);
	peer_info_valid = false;
	k_mutex_unlock(&lock);
	post(EV_ASK_INFO);
}

void wuart_ota_get_status(struct wuart_ota_status *out)
{
	uint32_t done = 0U;
	uint32_t size = 0U;

	memset(out, 0, sizeof(*out));
	out->sending = atomic_get(&push_busy) != 0;
	out->receiving = rx_running();
	out->on_trial = on_trial;
	out->result = last_result;
	out->version = ota_flash_version();
	out->crc = own_crc;
	if (out->sending) {
		done = tx.written;
		size = tx.size;
	} else if (out->receiving) {
		done = rx.written;
		size = rx.cur.size;
	}
	out->pct = (size > 0U) ? (uint8_t)((uint64_t)done * 100U / size) : 0U;

	k_mutex_lock(&lock, K_FOREVER);
	out->peer_known = peer_info_valid;
	out->peer_on_trial = peer_info.on_trial != 0U;
	out->peer_crc = peer_info.crc;
	memcpy(out->peer_version, peer_info.fw_version, sizeof(out->peer_version));
	k_mutex_unlock(&lock);
}

void wuart_ota_poll(bool link_ready)
{
	static uint32_t link_s;

	if (!on_trial) {
		return;
	}
	ota_flash_watchdog_feed();
	link_s = link_ready ? link_s + 1U : 0U;
	if (link_s >= OTA_CONFIRM_LINK_S) {
		int err = ota_flash_confirm();

		if (err) {
			LOG_ERR("Confirming the new firmware failed: %d", err);
			return;
		}
		on_trial = false;
		ota_flash_watchdog(false);
		LOG_INF("New firmware confirmed");
	} else if (k_uptime_get() > CONFIG_APP_OTA_TRIAL_SEC * 1000LL) {
		LOG_ERR("No radio link with the new firmware; going back to the previous one");
		ota_flash_reboot();
	}
}
