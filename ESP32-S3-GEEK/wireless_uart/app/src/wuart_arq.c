#include "wuart_arq.h"
#include "app_config.h"
#include "uart_bridge.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(wuart_arq, LOG_LEVEL_INF);

#define WUART_FEC_META_SIZE 3U
#define WUART_FEC_MAX_N 10U
#define WUART_FEC_RX_SLOTS (WUART_TX_WIN_MAX + WUART_FEC_MAX_N + 2U)
#define WUART_ACK_DELAY_MS 2U
#define WUART_FEC_FLUSH_MS 20U
#define WUART_MAX_RETRIES 30U
#define WUART_DUP_ACK_THRESH 3U
#define WUART_STALL_RETRIES 5U
#define WUART_RESET_WAIT_MS 50
#define WUART_ADAPT_DOWN_COOLDOWN_MS 10000
#define WUART_ADAPT_UP_COOLDOWN_MS 30000
/* Marks an OOB packet in stored lengths. FEC XORs it too, so recovery restores it */
#define WUART_LEN_OOB 0x8000U
#define WUART_LEN_MASK 0x7FFFU

struct wuart_tx_slot {
	bool active;
	uint16_t seq;
	uint16_t len;
	uint8_t retries;
	bool fast_retx; /* fast retransmit already used for this packet */
	uint8_t buf[WUART_ARQ_PKT_MAX];
};

struct wuart_fec_rx_slot {
	bool valid;
	bool delivered;
	uint16_t seq;
	uint16_t len;
	uint8_t data[WUART_ARQ_PKT_MAX - WUART_HDR_SIZE];
};

static const uint8_t fec_tiers[] = {
	0U,  /* FEC OFF */
	10U, /* 1 parity per 10 data packets */
	6U,  /* 1 parity per 6 data packets */
	4U,  /* 1 parity per 4 data packets */
};

static struct wuart_arq_ops arq_ops;
static K_MUTEX_DEFINE(arq_lock);
static K_MUTEX_DEFINE(requeue_lock);
/* One sender at a time: a sequence number is only claimed after its packet is sent */
static K_MUTEX_DEFINE(send_lock);
static wuart_arq_oob_cb_t oob_cb;

static struct wuart_tx_slot tx_win[WUART_TX_WIN_MAX] WUART_PSRAM_BSS;
static struct wuart_fec_rx_slot fec_rx_ring[WUART_FEC_RX_SLOTS] WUART_PSRAM_BSS;
static uint8_t tx_head;
static uint8_t tx_tail;
static uint8_t tx_inflight;
static uint8_t dup_ack_cnt;
static uint32_t arq_gen; /* bumped by every reset */
static uint8_t tx_win_limit = WUART_TX_WIN_DEFAULT;
static uint16_t tx_seq;
static uint16_t rx_expected_seq;
static bool rx_has_ack;
static bool ack_pending;
static uint16_t ack_pending_seq;
static uint8_t ack_unacked_cnt;
static uint32_t tx_pkt_total;
static uint32_t tx_retx_total;
static uint8_t pkt_tier;
static uint8_t fec_tier;
static uint8_t fec_tx_n;
static uint8_t fec_tx_cnt;
static uint16_t fec_tx_base_seq;
static uint16_t fec_tx_max_len;
static uint16_t fec_tx_xor_len;
static uint8_t fec_tx_buf[WUART_ARQ_PKT_MAX - WUART_HDR_SIZE];
static uint8_t adapt_retry_hi = 15U;
static uint8_t adapt_retry_lo = 2U;
static int64_t last_adapt_ms;
static uint32_t last_adapt_retx;

static struct k_work_delayable retx_work;
static struct k_work_delayable ack_work;
static struct k_work_delayable fec_flush_work;
static struct k_work_delayable requeue_work;
/* One spare packet: a reset racing requeue_work can save the same packet twice */
#define WUART_REQUEUE_SIZE (WUART_ARQ_INFLIGHT_MAX + WUART_ARQ_PKT_MAX)
static struct ring_buf unacked_requeue_rb;
static uint8_t requeue_buf[WUART_REQUEUE_SIZE] WUART_PSRAM_BSS;
static uint8_t requeue_tmp[WUART_REQUEUE_SIZE] WUART_PSRAM_BSS;

/* Packets of the last session at the front of the requeue buffer; needs requeue_lock */
static struct {
	uint16_t seq;
	uint16_t len;
} unresolved[WUART_TX_WIN_MAX];
static uint8_t unresolved_cnt;

static void arq_schedule(struct k_work_delayable *dwork, k_timeout_t delay)
{
	k_work_schedule_for_queue(arq_ops.wq, dwork, delay);
}

static void arq_reschedule(struct k_work_delayable *dwork, k_timeout_t delay)
{
	k_work_reschedule_for_queue(arq_ops.wq, dwork, delay);
}

static bool link_is_ready(void)
{
	return arq_ops.is_ready ? arq_ops.is_ready() : false;
}

static uint32_t get_retx_ms(void)
{
	return arq_ops.retx_timeout_ms ? arq_ops.retx_timeout_ms() : 120U;
}

static int raw_send(const uint8_t *data, size_t len)
{
	return arq_ops.raw_send ? arq_ops.raw_send(data, len) : -ENOTCONN;
}

uint16_t wuart_arq_crc16(uint8_t type, uint16_t seq, uint16_t ack_seq,
			 const uint8_t *payload, size_t len)
{
	uint8_t hdr_tail[5];

	hdr_tail[0] = type;
	sys_put_le16(seq, &hdr_tail[1]);
	sys_put_le16(ack_seq, &hdr_tail[3]);

	uint16_t crc = crc16_ccitt(0xFFFFU, hdr_tail, sizeof(hdr_tail));

	if (payload && len > 0U) {
		crc = crc16_ccitt(crc, payload, len);
	}
	return crc;
}

size_t wuart_arq_build_pkt(uint8_t *out, uint8_t type, uint16_t seq,
			   uint16_t ack_seq, const uint8_t *payload, size_t len)
{
	uint16_t crc = wuart_arq_crc16(type, seq, ack_seq, payload, len);

	out[0] = WUART_PKT_MAGIC;
	out[1] = type;
	sys_put_le16(seq, &out[2]);
	sys_put_le16(ack_seq, &out[4]);
	sys_put_le16(crc, &out[6]);
	if (payload && len > 0U) {
		memcpy(&out[WUART_HDR_SIZE], payload, len);
	}
	return WUART_HDR_SIZE + len;
}

static int send_ack_pkt(uint16_t seq)
{
	uint8_t ack[WUART_HDR_SIZE];

	wuart_arq_build_pkt(ack, WUART_PKT_ACK, seq, seq, NULL, 0);
	int err = raw_send(ack, sizeof(ack));

	if (err && err != -ENOMEM && err != -EAGAIN && err != -ENOTCONN && err != -EACCES) {
		LOG_WRN("ACK(seq=%u) send failed: %d", seq, err);
	}
	return err;
}

static void ack_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	bool send_now = false;
	uint16_t seq = 0;

	if (!link_is_ready()) {
		return;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (ack_pending) {
		send_now = true;
		seq = ack_pending_seq;
		ack_pending = false;
		ack_unacked_cnt = 0;
	}
	k_mutex_unlock(&arq_lock);

	if (send_now) {
		int err = send_ack_pkt(seq);

		if (err == -ENOMEM || err == -EAGAIN) {
			k_mutex_lock(&arq_lock, K_FOREVER);
			if (!ack_pending) {
				ack_pending = true;
				ack_pending_seq = seq;
			}
			k_mutex_unlock(&arq_lock);
			arq_schedule(&ack_work, K_MSEC(2));
		}
	}
}

static bool fec_prepare_pkt_locked(uint8_t *fec_pkt, size_t *fec_pkt_len,
				   bool *fec_piggy, uint16_t *fec_piggy_ack)
{
	if (fec_tx_cnt < 2U ||
	    (WUART_HDR_SIZE + WUART_FEC_META_SIZE + fec_tx_max_len) > WUART_ARQ_PKT_MAX) {
		return false;
	}

	/* Packet buffers are static: too big for the stacks. arq_lock guards this one */
	static uint8_t fec_payload[WUART_FEC_META_SIZE + (WUART_ARQ_PKT_MAX - WUART_HDR_SIZE)];
	uint8_t ftype = WUART_PKT_FEC;

	fec_payload[0] = fec_tx_cnt;
	sys_put_le16(fec_tx_xor_len, &fec_payload[1]);
	memcpy(&fec_payload[WUART_FEC_META_SIZE], fec_tx_buf, fec_tx_max_len);

	*fec_piggy = false;
	*fec_piggy_ack = 0;
	if (ack_pending) {
		ftype |= WUART_FLAG_ACK;
		*fec_piggy_ack = ack_pending_seq;
		ack_pending = false;
		ack_unacked_cnt = 0;
		*fec_piggy = true;
	}

	*fec_pkt_len = wuart_arq_build_pkt(fec_pkt, ftype, fec_tx_base_seq,
					   *fec_piggy_ack, fec_payload,
					   WUART_FEC_META_SIZE + fec_tx_max_len);
	fec_tx_cnt = 0;
	fec_tx_n = 0;
	return true;
}

static void fec_send_pkt(const uint8_t *fec_pkt, size_t fec_pkt_len,
			 bool fec_piggy, uint16_t fec_piggy_ack)
{
	if (fec_piggy) {
		k_work_cancel_delayable(&ack_work);
	}

	int ferr = raw_send(fec_pkt, fec_pkt_len);

	if ((ferr == -ENOMEM || ferr == -EAGAIN) && fec_piggy) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		if (!ack_pending) {
			ack_pending = true;
			ack_pending_seq = fec_piggy_ack;
		}
		k_mutex_unlock(&arq_lock);
		arq_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
	}
}

static void fec_flush_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	static uint8_t fec_pkt[WUART_ARQ_PKT_MAX]; /* work queue only */
	size_t fec_pkt_len = 0;
	bool fec_piggy = false;
	uint16_t fec_piggy_ack = 0;
	bool send_fec = false;

	if (!link_is_ready()) {
		return;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	send_fec = fec_prepare_pkt_locked(fec_pkt, &fec_pkt_len,
					  &fec_piggy, &fec_piggy_ack);
	k_mutex_unlock(&arq_lock);

	if (send_fec) {
		fec_send_pkt(fec_pkt, fec_pkt_len, fec_piggy, fec_piggy_ack);
	}
}

static void retx_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	static uint8_t copy_buf[WUART_ARQ_PKT_MAX]; /* work queue only */
	uint16_t copy_len = 0;
	uint16_t copy_seq = 0;
	bool has_pending = false;
	bool give_up = false;
	bool stalled = false;

	if (!link_is_ready()) {
		return;
	}

	for (uint8_t idx = 0; idx < WUART_TX_WIN_MAX; idx++) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		uint8_t slot_idx = (tx_head + idx) % WUART_TX_WIN_MAX;
		struct wuart_tx_slot *s = &tx_win[slot_idx];

		if (!s->active) {
			k_mutex_unlock(&arq_lock);
			continue;
		}

		if (s->retries >= WUART_MAX_RETRIES) {
			LOG_ERR("ARQ max retries reached (seq=%u), dropping window", s->seq);
			give_up = true;
			k_mutex_unlock(&arq_lock);
			break;
		}

		s->retries++;
		stalled = (s->retries % WUART_STALL_RETRIES) == 0U;
		tx_retx_total++;
		copy_seq = s->seq;
		copy_len = s->len;
		memcpy(copy_buf, s->buf, copy_len);
		bool piggybacked = false;
		uint16_t piggy_ack = 0;

		if (ack_pending && copy_len >= WUART_HDR_SIZE) {
			uint8_t pkt_type = copy_buf[1] | WUART_FLAG_ACK;

			piggy_ack = ack_pending_seq;
			ack_pending = false;
			ack_unacked_cnt = 0;
			piggybacked = true;
			copy_buf[1] = pkt_type;
			sys_put_le16(piggy_ack, &copy_buf[4]);
			uint16_t crc = wuart_arq_crc16(pkt_type, copy_seq, piggy_ack,
						       copy_buf + WUART_HDR_SIZE,
						       copy_len - WUART_HDR_SIZE);
			sys_put_le16(crc, &copy_buf[6]);
		}
		has_pending = true;
		k_mutex_unlock(&arq_lock);

		if (piggybacked) {
			k_work_cancel_delayable(&ack_work);
		}

		int err = raw_send(copy_buf, copy_len);

		if (err == -ENOMEM || err == -EAGAIN) {
			if (piggybacked) {
				k_mutex_lock(&arq_lock, K_FOREVER);
				if (!ack_pending) {
					ack_pending = true;
					ack_pending_seq = piggy_ack;
				}
				k_mutex_unlock(&arq_lock);
				arq_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
			}
			break;
		}
		LOG_WRN("ARQ resend seq=%u (%u B, err=%d)", copy_seq, copy_len, err);
		break;
	}

	if (give_up) {
		if (arq_ops.on_give_up) {
			arq_ops.on_give_up();
		} else {
			wuart_arq_reset();
		}
		return;
	}
	if (stalled && arq_ops.on_stall) {
		arq_ops.on_stall();
	}

	if (has_pending && link_is_ready()) {
		arq_reschedule(&retx_work, K_MSEC(get_retx_ms()));
	}
}

/* Is there room for len more un-ACKed bytes? One packet always fits. Needs arq_lock */
static bool inflight_has_room(size_t len)
{
	size_t sum = len;

	if (arq_ops.max_inflight == 0U || tx_inflight == 0U) {
		return true;
	}
	for (uint8_t i = 0; i < WUART_TX_WIN_MAX; i++) {
		if (tx_win[i].active) {
			sum += tx_win[i].len - WUART_HDR_SIZE;
		}
	}
	return sum <= arq_ops.max_inflight;
}

static int arq_send_one_locked(const uint8_t *data, size_t len, bool oob)
{
	static uint8_t pkt[WUART_ARQ_PKT_MAX]; /* guarded by send_lock */
	size_t pkt_len;
	uint16_t seq;
	int err;

	if (!link_is_ready() || !data || len == 0U) {
		return -ENOTCONN;
	}
	if (len > WUART_ARQ_PKT_MAX - WUART_HDR_SIZE) {
		return -EMSGSIZE;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (tx_inflight >= tx_win_limit || tx_win[tx_tail].active ||
	    !inflight_has_room(len)) {
		k_mutex_unlock(&arq_lock);
		return -EAGAIN;
	}
	seq = tx_seq;
	uint32_t gen = arq_gen;
	uint8_t pkt_type = oob ? WUART_PKT_OOB : WUART_PKT_DATA;
	uint16_t piggy_ack = 0;
	bool piggybacked = false;

	if (ack_pending) {
		pkt_type |= WUART_FLAG_ACK;
		piggy_ack = ack_pending_seq;
		ack_pending = false;
		ack_unacked_cnt = 0;
		piggybacked = true;
	}
	pkt_len = wuart_arq_build_pkt(pkt, pkt_type, seq, piggy_ack, data, len);
	k_mutex_unlock(&arq_lock);

	if (piggybacked) {
		k_work_cancel_delayable(&ack_work);
	}

	err = raw_send(pkt, pkt_len);
	if (err) {
		if (piggybacked) {
			k_mutex_lock(&arq_lock, K_FOREVER);
			if (!ack_pending) {
				ack_pending = true;
				ack_pending_seq = piggy_ack;
			}
			k_mutex_unlock(&arq_lock);
			arq_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
		}
		return err;
	}

	bool send_fec = false;
	bool schedule_fec_flush = false;
	static uint8_t fec_pkt[WUART_ARQ_PKT_MAX]; /* guarded by send_lock */
	size_t fec_pkt_len = 0;
	bool fec_piggy = false;
	uint16_t fec_piggy_ack = 0;

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (gen != arq_gen || tx_win[tx_tail].active || seq != tx_seq) {
		/* Link was reset while sending: the packet is not tracked, caller must retry */
		k_mutex_unlock(&arq_lock);
		return -EAGAIN;
	}
	{
		tx_win[tx_tail].active = true;
		tx_win[tx_tail].seq = seq;
		tx_win[tx_tail].len = (uint16_t)pkt_len;
		tx_win[tx_tail].retries = 0;
		tx_win[tx_tail].fast_retx = false;
		memcpy(tx_win[tx_tail].buf, pkt, pkt_len);
		tx_tail = (tx_tail + 1U) % WUART_TX_WIN_MAX;
		tx_inflight++;
		tx_seq++;
		tx_pkt_total++;

		if (fec_tx_cnt == 0U) {
			fec_tx_n = fec_tiers[(fec_tier < ARRAY_SIZE(fec_tiers)) ? fec_tier : 0U];
			if (fec_tx_n >= 2U) {
				fec_tx_base_seq = seq;
				fec_tx_max_len = 0U;
				fec_tx_xor_len = 0U;
				memset(fec_tx_buf, 0, sizeof(fec_tx_buf));
			}
		}
		if (fec_tx_n >= 2U && len <= sizeof(fec_tx_buf)) {
			for (size_t i = 0; i < len; i++) {
				fec_tx_buf[i] ^= data[i];
			}
			fec_tx_xor_len ^= (uint16_t)len | (oob ? WUART_LEN_OOB : 0U);
			if (len > fec_tx_max_len) {
				fec_tx_max_len = (uint16_t)len;
			}
			fec_tx_cnt++;
			if (fec_tx_cnt >= fec_tx_n) {
				send_fec = fec_prepare_pkt_locked(fec_pkt, &fec_pkt_len,
								  &fec_piggy, &fec_piggy_ack);
			} else if (fec_tx_cnt >= 2U) {
				schedule_fec_flush = true;
			}
		}
	}
	/* Timer covers the oldest packet; do not push it back for newer ones */
	arq_schedule(&retx_work, K_MSEC(get_retx_ms()));
	k_mutex_unlock(&arq_lock);

	if (send_fec) {
		k_work_cancel_delayable(&fec_flush_work);
		fec_send_pkt(fec_pkt, fec_pkt_len, fec_piggy, fec_piggy_ack);
	} else if (schedule_fec_flush) {
		arq_reschedule(&fec_flush_work, K_MSEC(WUART_FEC_FLUSH_MS));
	}

	if (app_config_traffic_log_enabled()) {
		LOG_INF("%s TX: seq=%u %zu B", arq_ops.tag ? arq_ops.tag : "WUART", seq, len);
	}
	return 0;
}

static int arq_send_one(const uint8_t *data, size_t len, bool oob)
{
	/*
	 * Never wait here: the holder may be blocked on a BLE buffer that only the
	 * system workqueue, one of the callers, can release.
	 */
	if (k_mutex_lock(&send_lock, K_NO_WAIT) != 0) {
		return -EAGAIN;
	}
	int err = arq_send_one_locked(data, len, oob);

	k_mutex_unlock(&send_lock);
	return err;
}

static void requeue_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	static uint8_t tmp[WUART_ARQ_PKT_MAX - WUART_HDR_SIZE]; /* work queue only */

	while (link_is_ready()) {
		size_t max_chunk = wuart_arq_max_payload();

		if (max_chunk == 0U || max_chunk > sizeof(tmp)) {
			max_chunk = sizeof(tmp);
		}

		k_mutex_lock(&requeue_lock, K_FOREVER);
		uint32_t n = ring_buf_peek(&unacked_requeue_rb, tmp, max_chunk);
		uint32_t gen = arq_gen;
		k_mutex_unlock(&requeue_lock);

		if (n == 0U) {
			break;
		}

		int err = arq_send_one(tmp, n, false);

		if (err == 0) {
			k_mutex_lock(&requeue_lock, K_FOREVER);
			if (gen == arq_gen) { /* else a reset rebuilt the queue */
				ring_buf_get(&unacked_requeue_rb, tmp, n);
			}
			k_mutex_unlock(&requeue_lock);
			continue;
		}

		if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS ||
		    err == -ENOTCONN || err == -EACCES) {
			arq_reschedule(&requeue_work, K_MSEC(5));
		}
		break;
	}
}

void wuart_arq_init(const struct wuart_arq_ops *ops)
{
	if (ops) {
		arq_ops = *ops;
	}
	memset(tx_win, 0, sizeof(tx_win));
	memset(fec_rx_ring, 0, sizeof(fec_rx_ring));
	ring_buf_init(&unacked_requeue_rb, sizeof(requeue_buf), requeue_buf);
	k_work_init_delayable(&retx_work, retx_work_handler);
	k_work_init_delayable(&ack_work, ack_work_handler);
	k_work_init_delayable(&fec_flush_work, fec_flush_work_handler);
	k_work_init_delayable(&requeue_work, requeue_work_handler);
}

void wuart_arq_reset(void)
{
	/* A packet being sent right now would reach the peer without being tracked here */
	bool have_send_lock = arq_ops.reset_waits &&
			      k_mutex_lock(&send_lock, K_MSEC(WUART_RESET_WAIT_MS)) == 0;

	k_mutex_lock(&arq_lock, K_FOREVER);
	k_mutex_lock(&requeue_lock, K_FOREVER);
	arq_gen++;

	/* In-flight packets are older than what is still queued: put them back in front */
	uint32_t queued = ring_buf_get(&unacked_requeue_rb, requeue_tmp, sizeof(requeue_tmp));
	uint32_t lost = 0;

	/* Without new packets, what an earlier reset saved is still unresolved */
	if (tx_inflight > 0U) {
		unresolved_cnt = 0;
	}

	for (uint8_t idx = 0; idx < WUART_TX_WIN_MAX; idx++) {
		struct wuart_tx_slot *s = &tx_win[(tx_head + idx) % WUART_TX_WIN_MAX];

		if (s->active && s->len > WUART_HDR_SIZE &&
		    (s->buf[1] & ~WUART_FLAG_ACK) != WUART_PKT_OOB) {
			uint32_t len = s->len - WUART_HDR_SIZE;

			uint32_t put = ring_buf_put(&unacked_requeue_rb, s->buf + WUART_HDR_SIZE,
						    len);

			unresolved[unresolved_cnt].seq = s->seq;
			unresolved[unresolved_cnt].len = (uint16_t)put;
			unresolved_cnt++;
			lost += len - put;
		}
	}
	lost += queued - ring_buf_put(&unacked_requeue_rb, requeue_tmp, queued);
	k_mutex_unlock(&requeue_lock);
	if (lost > 0U) {
		LOG_WRN("Requeue buffer full, dropped %u B", lost);
	}
	memset(tx_win, 0, sizeof(tx_win));
	memset(fec_rx_ring, 0, sizeof(fec_rx_ring));
	tx_head = 0;
	tx_tail = 0;
	tx_inflight = 0;
	dup_ack_cnt = 0;
	tx_seq = 0;
	rx_expected_seq = 0;
	rx_has_ack = false;
	ack_pending = false;
	ack_pending_seq = 0;
	ack_unacked_cnt = 0;
	fec_tx_n = 0;
	fec_tx_cnt = 0;
	fec_tx_base_seq = 0;
	fec_tx_max_len = 0;
	fec_tx_xor_len = 0;
	tx_pkt_total = 0;
	tx_retx_total = 0;
	last_adapt_retx = 0;
	k_mutex_unlock(&arq_lock);
	k_work_cancel_delayable(&retx_work);
	k_work_cancel_delayable(&ack_work);
	k_work_cancel_delayable(&fec_flush_work);
	k_work_cancel_delayable(&requeue_work);
	if (have_send_lock) {
		k_mutex_unlock(&send_lock);
	}
}

bool wuart_arq_get_delivered(uint16_t *next_seq)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	bool any = rx_has_ack;

	*next_seq = rx_expected_seq;
	k_mutex_unlock(&arq_lock);
	return any;
}

void wuart_arq_resume(bool known, uint16_t peer_next_seq)
{
	uint32_t delivered = 0;

	k_mutex_lock(&requeue_lock, K_FOREVER);
	for (uint8_t i = 0; known && i < unresolved_cnt; i++) {
		if ((int16_t)(unresolved[i].seq - peer_next_seq) < 0) {
			delivered += unresolved[i].len;
		}
	}
	unresolved_cnt = 0;
	ring_buf_consume(&unacked_requeue_rb, delivered);

	uint32_t left = ring_buf_size_get(&unacked_requeue_rb);

	k_mutex_unlock(&requeue_lock);
	if (delivered > 0U || left > 0U) {
		LOG_INF("Resuming: %u B had arrived, sending %u B again", delivered, left);
	}
}

void wuart_arq_on_ready(void)
{
	k_mutex_lock(&requeue_lock, K_FOREVER);
	bool has_requeue = !ring_buf_is_empty(&unacked_requeue_rb);
	k_mutex_unlock(&requeue_lock);

	if (has_requeue) {
		arq_reschedule(&requeue_work, K_NO_WAIT);
	}
}

void wuart_arq_on_rx_frame(const uint8_t *raw, size_t raw_len)
{
	if (!raw || raw_len < WUART_HDR_SIZE || raw[0] != WUART_PKT_MAGIC) {
		LOG_WRN("Dropped invalid frame (len=%zu)", raw_len);
		return;
	}

	uint8_t type = raw[1];
	uint16_t seq = sys_get_le16(&raw[2]);
	uint16_t pkt_ack_seq = sys_get_le16(&raw[4]);
	uint16_t rx_crc = sys_get_le16(&raw[6]);
	const uint8_t *payload = raw + WUART_HDR_SIZE;
	size_t payload_len = raw_len - WUART_HDR_SIZE;
	uint16_t calc_crc = wuart_arq_crc16(type, seq, pkt_ack_seq, payload, payload_len);

	if (rx_crc != calc_crc) {
		LOG_WRN("CRC mismatch (seq=%u, rx=0x%04x, calc=0x%04x)",
			seq, rx_crc, calc_crc);
		return;
	}

	uint8_t base_type = type & ~WUART_FLAG_ACK;

	if (base_type == WUART_PKT_ACK || (type & WUART_FLAG_ACK)) {
		uint16_t acked = (base_type == WUART_PKT_ACK) ? seq : pkt_ack_seq;
		bool advanced = false;

		k_mutex_lock(&arq_lock, K_FOREVER);
		/* Ignore ACKs for sequence numbers we have not sent in this session */
		while ((int16_t)(acked - tx_seq) < 0 && tx_win[tx_head].active &&
		       (int16_t)(acked - tx_win[tx_head].seq) >= 0) {
			tx_win[tx_head].active = false;
			tx_head = (tx_head + 1U) % WUART_TX_WIN_MAX;
			if (tx_inflight > 0U) {
				tx_inflight--;
			}
			advanced = true;
		}

		struct wuart_tx_slot *head = &tx_win[tx_head];

		if (!head->active) {
			dup_ack_cnt = 0;
			k_work_cancel_delayable(&retx_work);
		} else if (advanced) {
			dup_ack_cnt = 0;
			arq_reschedule(&retx_work, K_MSEC(get_retx_ms()));
		} else if (base_type == WUART_PKT_ACK && acked == (uint16_t)(head->seq - 1U)) {
			/*
			 * Peer keeps asking for the head packet. Resend it once without
			 * waiting; after that the timer paces retries, since a peer with
			 * a full UART buffer also answers with duplicate ACKs.
			 */
			if (++dup_ack_cnt >= WUART_DUP_ACK_THRESH && !head->fast_retx) {
				head->fast_retx = true;
				dup_ack_cnt = 0;
				arq_reschedule(&retx_work, K_NO_WAIT);
			}
		}
		k_mutex_unlock(&arq_lock);

		if (base_type == WUART_PKT_ACK) {
			return;
		}
	}

	if (base_type == WUART_PKT_FEC) {
		if (payload_len < WUART_FEC_META_SIZE) {
			return;
		}
		uint8_t group_n = payload[0];
		uint16_t xor_len = sys_get_le16(&payload[1]);
		const uint8_t *fec_data = payload + WUART_FEC_META_SIZE;
		size_t fec_len = payload_len - WUART_FEC_META_SIZE;

		if (group_n >= 2U && group_n <= WUART_FEC_MAX_N) {
			k_mutex_lock(&arq_lock, K_FOREVER);
			uint8_t missing_cnt = 0;
			uint16_t missing_seq = 0;
			uint16_t rec_len = xor_len;

			for (uint8_t i = 0; i < group_n; i++) {
				uint16_t s_seq = (uint16_t)(seq + i);
				struct wuart_fec_rx_slot *slot =
					&fec_rx_ring[s_seq % WUART_FEC_RX_SLOTS];

				if (slot->valid && slot->seq == s_seq) {
					rec_len ^= slot->len;
				} else {
					missing_cnt++;
					missing_seq = s_seq;
				}
			}

			uint16_t rec_oob = rec_len & WUART_LEN_OOB;

			rec_len &= WUART_LEN_MASK;
			if (missing_cnt == 1U && missing_seq == rx_expected_seq &&
			    rec_len <= sizeof(fec_rx_ring[0].data) &&
			    fec_len >= rec_len &&
			    (rec_oob != 0U || rec_len == 0U ||
			     uart_bridge_tx_space() >= rec_len)) {
				struct wuart_fec_rx_slot *dst =
					&fec_rx_ring[missing_seq % WUART_FEC_RX_SLOTS];

				memset(dst->data, 0, rec_len);
				memcpy(dst->data, fec_data, rec_len);
				for (uint8_t i = 0; i < group_n; i++) {
					uint16_t s_seq = (uint16_t)(seq + i);

					if (s_seq == missing_seq) {
						continue;
					}
					struct wuart_fec_rx_slot *src =
						&fec_rx_ring[s_seq % WUART_FEC_RX_SLOTS];
					uint16_t n = MIN(src->len & WUART_LEN_MASK, rec_len);

					for (uint16_t j = 0; j < n; j++) {
						dst->data[j] ^= src->data[j];
					}
				}
				dst->valid = true;
				dst->delivered = false;
				dst->seq = missing_seq;
				dst->len = rec_len | rec_oob;
				LOG_DBG("FEC recovered seq=%u (%u B)", missing_seq, rec_len);
			}
			k_mutex_unlock(&arq_lock);
		}
	} else if (base_type == WUART_PKT_DATA || base_type == WUART_PKT_OOB) {
		uint16_t oob_flag = (base_type == WUART_PKT_OOB) ? WUART_LEN_OOB : 0U;

		if (payload_len > sizeof(fec_rx_ring[0].data)) {
			return;
		}
		k_mutex_lock(&arq_lock, K_FOREVER);
		int16_t diff = (int16_t)(seq - rx_expected_seq);

		if (diff == 0) {
			if (oob_flag != 0U || payload_len == 0U ||
			    uart_bridge_tx_space() >= payload_len) {
				struct wuart_fec_rx_slot *slot =
					&fec_rx_ring[seq % WUART_FEC_RX_SLOTS];

				slot->valid = true;
				slot->delivered = false;
				slot->seq = seq;
				slot->len = (uint16_t)payload_len | oob_flag;
				if (payload_len > 0U) {
					memcpy(slot->data, payload, payload_len);
				}
			}
		} else if (diff > 0 && diff < (int16_t)WUART_TX_WIN_MAX) {
			struct wuart_fec_rx_slot *slot =
				&fec_rx_ring[seq % WUART_FEC_RX_SLOTS];

			if (!slot->valid || slot->seq != seq) {
				slot->valid = true;
				slot->delivered = false;
				slot->seq = seq;
				slot->len = (uint16_t)payload_len | oob_flag;
				if (payload_len > 0U) {
					memcpy(slot->data, payload, payload_len);
				}
			}
		}
		k_mutex_unlock(&arq_lock);
	} else {
		return;
	}

	static uint8_t deliv_buf[WUART_ARQ_PKT_MAX - WUART_HDR_SIZE]; /* one receive thread */
	bool send_ack_now = false;
	bool schedule_ack = false;
	uint16_t ack_seq = 0;
	bool delivered_any = false;

	while (true) {
		uint16_t deliv_len = 0;
		bool deliv_oob = false;
		bool has_deliv = false;

		k_mutex_lock(&arq_lock, K_FOREVER);
		struct wuart_fec_rx_slot *slot =
			&fec_rx_ring[rx_expected_seq % WUART_FEC_RX_SLOTS];

		if (slot->valid && !slot->delivered && slot->seq == rx_expected_seq) {
			deliv_oob = (slot->len & WUART_LEN_OOB) != 0U;
			deliv_len = slot->len & WUART_LEN_MASK;
			if (!deliv_oob && deliv_len > 0U && uart_bridge_tx_space() < deliv_len) {
				k_mutex_unlock(&arq_lock);
				break;
			}
			if (deliv_len > 0U) {
				memcpy(deliv_buf, slot->data, deliv_len);
			}
			slot->delivered = true;
			rx_has_ack = true;
			ack_pending = true;
			ack_pending_seq = rx_expected_seq;
			ack_unacked_cnt++;
			rx_expected_seq++;
			has_deliv = true;
			delivered_any = true;
		} else {
			if (!delivered_any && rx_has_ack &&
			    base_type != WUART_PKT_FEC) {
				ack_seq = (uint16_t)(rx_expected_seq - 1U);
				ack_pending = false;
				ack_unacked_cnt = 0;
				send_ack_now = true;
			}
			k_mutex_unlock(&arq_lock);
			break;
		}
		k_mutex_unlock(&arq_lock);

		if (has_deliv && deliv_oob) {
			if (oob_cb && deliv_len > 0U) {
				oob_cb(deliv_buf, deliv_len);
			}
		} else if (has_deliv && arq_ops.on_rx_data && deliv_len > 0U) {
			arq_ops.on_rx_data(deliv_buf, deliv_len);
		}
	}

	if (delivered_any) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		if (ack_pending) {
			if (ack_unacked_cnt >= (tx_win_limit / 2U)) {
				ack_seq = ack_pending_seq;
				ack_pending = false;
				ack_unacked_cnt = 0;
				send_ack_now = true;
			} else {
				schedule_ack = true;
			}
		}
		k_mutex_unlock(&arq_lock);
	}

	if (send_ack_now) {
		k_work_cancel_delayable(&ack_work);
		int err = send_ack_pkt(ack_seq);

		if (err == -ENOMEM || err == -EAGAIN) {
			k_mutex_lock(&arq_lock, K_FOREVER);
			if (!ack_pending) {
				ack_pending = true;
				ack_pending_seq = ack_seq;
			}
			k_mutex_unlock(&arq_lock);
			arq_schedule(&ack_work, K_MSEC(2));
		}
	} else if (schedule_ack) {
		arq_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
	}
}

int wuart_arq_send(const uint8_t *data, size_t len)
{
	if (!link_is_ready() || !data || len == 0U) {
		return -ENOTCONN;
	}

	k_mutex_lock(&requeue_lock, K_FOREVER);
	bool has_requeue = !ring_buf_is_empty(&unacked_requeue_rb);
	k_mutex_unlock(&requeue_lock);

	if (has_requeue) {
		arq_reschedule(&requeue_work, K_NO_WAIT);
		return -EAGAIN;
	}

	return arq_send_one(data, len, false);
}

void wuart_arq_set_oob_cb(wuart_arq_oob_cb_t cb)
{
	oob_cb = cb;
}

int wuart_arq_send_oob(const uint8_t *data, size_t len)
{
	return arq_send_one(data, len, true);
}

size_t wuart_arq_max_payload(void)
{
	size_t max_frame = arq_ops.max_raw_frame ? arq_ops.max_raw_frame() : WUART_ARQ_PKT_MAX;

	if (max_frame > WUART_ARQ_PKT_MAX) {
		max_frame = WUART_ARQ_PKT_MAX;
	}

	size_t hdr_reserve = WUART_HDR_SIZE + WUART_FEC_META_SIZE;
	size_t frame_max = (max_frame > hdr_reserve) ? (max_frame - hdr_reserve) : 1U;
	size_t tier_cap = arq_ops.pkt_sizes ? arq_ops.pkt_sizes[pkt_tier] : frame_max;

	return (frame_max < tier_cap) ? frame_max : tier_cap;
}

int wuart_arq_set_tx_win(uint8_t win)
{
	if (win < 1U || win > WUART_TX_WIN_MAX) {
		return -EINVAL;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	tx_win_limit = win;
	k_mutex_unlock(&arq_lock);

	LOG_INF("ARQ TX in-flight window set to %u packets", win);
	return 0;
}

uint8_t wuart_arq_get_tx_win(void)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	uint8_t win = tx_win_limit;

	k_mutex_unlock(&arq_lock);
	return win;
}

int wuart_arq_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct)
{
	if (hi_pct < 1U || hi_pct > 100U || lo_pct >= hi_pct) {
		return -EINVAL;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	adapt_retry_hi = hi_pct;
	adapt_retry_lo = lo_pct;
	k_mutex_unlock(&arq_lock);

	LOG_INF("Adapt thresholds set: tighten>=%u%%, relax<=%u%%", hi_pct, lo_pct);
	return 0;
}

void wuart_arq_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	if (hi_pct) {
		*hi_pct = adapt_retry_hi;
	}
	if (lo_pct) {
		*lo_pct = adapt_retry_lo;
	}
	k_mutex_unlock(&arq_lock);
}

void wuart_arq_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	if (tx_pkts) {
		*tx_pkts = tx_pkt_total;
	}
	if (retx_pkts) {
		*retx_pkts = tx_retx_total;
	}
	k_mutex_unlock(&arq_lock);
}

void wuart_arq_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct)
{
	if (!link_is_ready()) {
		return;
	}

	int64_t now = k_uptime_get();

	k_mutex_lock(&arq_lock, K_FOREVER);
	uint32_t pkts = tx_pkt_total;
	uint32_t retx = tx_retx_total;
	uint8_t hi = adapt_retry_hi;
	uint8_t lo = adapt_retry_lo;
	uint8_t cur_pkt = pkt_tier;
	uint8_t cur_fec = fec_tier;
	k_mutex_unlock(&arq_lock);

	if (pkts < 10U) {
		return;
	}

	uint8_t next_pkt = cur_pkt;
	uint8_t next_fec = cur_fec;
	uint8_t trigger_loss = fast_loss_pct;
	bool rate_changed = false;

	if (fast_loss_pct >= hi) {
		if (retx <= last_adapt_retx ||
		    now - last_adapt_ms < WUART_ADAPT_DOWN_COOLDOWN_MS) {
			return;
		}
		if (cur_fec < arq_ops.max_fec_tier) {
			next_fec = cur_fec + 1U;
		} else if (arq_ops.rate_step && arq_ops.rate_step(true)) {
			rate_changed = true;
			next_fec = 1U;
		} else if (cur_pkt < arq_ops.max_pkt_tier) {
			size_t cur_size = wuart_arq_max_payload();

			/* Skip tiers that the link's own limit makes no smaller */
			do {
				next_pkt++;
			} while (next_pkt < arq_ops.max_pkt_tier &&
				 arq_ops.pkt_sizes[next_pkt] >= cur_size);
			next_fec = 1U;
		}
	} else if (slow_loss_pct <= lo) {
		if (now - last_adapt_ms < WUART_ADAPT_UP_COOLDOWN_MS) {
			return;
		}
		trigger_loss = slow_loss_pct;
		if (cur_fec > 0U) {
			next_fec = cur_fec - 1U;
		} else if (cur_pkt > 0U) {
			next_pkt = cur_pkt - 1U;
			next_fec = 2U;
		} else if (arq_ops.rate_step && arq_ops.rate_step(false)) {
			rate_changed = true;
			next_fec = 2U;
		}
	}

	if (rate_changed) {
		last_adapt_ms = now;
		last_adapt_retx = retx;
	}

	if (next_fec != cur_fec) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		fec_tier = next_fec;
		k_mutex_unlock(&arq_lock);

		last_adapt_ms = now;
		last_adapt_retx = retx;
		LOG_INF("%s FEC %s -> N=%u (loss=%u%%)", arq_ops.tag ? arq_ops.tag : "WUART",
			next_fec > cur_fec ? "enabled/tightened" : "relaxed",
			fec_tiers[next_fec], trigger_loss);
	}

	if (next_pkt != cur_pkt) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		pkt_tier = next_pkt;
		k_mutex_unlock(&arq_lock);

		last_adapt_ms = now;
		last_adapt_retx = retx;
		LOG_INF("%s pkt size %s -> tier %u (%u B, loss=%u%%)",
			arq_ops.tag ? arq_ops.tag : "WUART",
			next_pkt > cur_pkt ? "decreased" : "increased",
			next_pkt, arq_ops.pkt_sizes[next_pkt], trigger_loss);
	}
}

void wuart_arq_fill_status(uint8_t *out_pkt_tier, uint16_t *out_pkt_size,
			   uint8_t *out_fec_tier, uint8_t *out_fec_n, uint8_t *out_retry_pct)
{
	if (out_pkt_tier) {
		*out_pkt_tier = pkt_tier;
	}
	if (out_pkt_size) {
		*out_pkt_size = (uint16_t)wuart_arq_max_payload();
	}
	if (out_fec_tier) {
		*out_fec_tier = fec_tier;
	}
	if (out_fec_n) {
		*out_fec_n = fec_tiers[(fec_tier < ARRAY_SIZE(fec_tiers)) ? fec_tier : 0U];
	}
	if (out_retry_pct) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		if (tx_pkt_total > 0U) {
			uint32_t pct = (tx_retx_total * 100U) / tx_pkt_total;

			*out_retry_pct = (pct > 100U) ? 100U : (uint8_t)pct;
		} else {
			*out_retry_pct = 0U;
		}
		k_mutex_unlock(&arq_lock);
	}
}
