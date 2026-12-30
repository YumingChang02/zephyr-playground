#include "espnow_uart.h"
#include "wuart_arq.h"
#include "wuart_pake.h"

#include <esp_now.h>
#include <esp_wifi.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(espnow_uart, LOG_LEVEL_INF);

/* 0x04/0x05 were the pre-session handshake; new IDs keep old firmware from half-pairing */
#define ENOW_PKT_HELLO 0x14U
#define ENOW_PKT_HELLO_ACK 0x15U
#define ENOW_PKT_SYNC 0x16U
#define ENOW_PKT_PAKE 0x17U
#define ENOW_PKT_POWER 0x18U /* older firmware ignores it */
#define ENOW_PKT_RESUME 0x19U /* older firmware ignores it */
#define ENOW_PKT_SMALL ESP_NOW_MAX_DATA_LEN  /* 250 B: ESP-NOW v1 */
#define ENOW_PKT_MAX ESP_NOW_MAX_DATA_LEN_V2 /* 1470 B */
BUILD_ASSERT(ENOW_PKT_MAX <= WUART_ARQ_PKT_MAX);
#define ENOW_RX_QUEUE_LEN 32

#define ENOW_HELLO_FLAG_PIN_REQ 0x01U
#define ENOW_SYNC_FLAG_REPLY 0x01U
#define ENOW_SYNC_FLAG_BIG 0x04U /* sender can receive ENOW_PKT_MAX */
#define ENOW_SYNC_FLAG_LR 0x02U /* sender can receive the Long Range rate */
#define ENOW_SYNC_FLAG_RESUME 0x08U /* sender also sends ENOW_PKT_RESUME */

/* Un-ACKed bytes: enough to keep the radio busy, and fits in the peer's UART TX buffer */
#define ENOW_INFLIGHT_MAX WUART_ARQ_INFLIGHT_MAX
#define ENOW_RETX_BIG_MS 120U /* both boards may have a full window of big packets queued */

/* Move to a slower rate below these signal levels; back up once this much better */
#define ENOW_RSSI_1M_DBM (-82)
#define ENOW_RSSI_LR_DBM (-88)
#define ENOW_RSSI_HYST_DB 6
#define ENOW_NOISE_HINT_MS 60000

/*
 * Automatic transmit power: connect at full power, then use only what the peer needs.
 * Strong bursts corrupt UART0 RX on this board (seen from 18 dBm), so stay at or below
 * ENOW_POWER_CLEAN_DBM unless the peer would hear less than ENOW_POWER_WEAK_DBM.
 */
#define ENOW_POWER_MIN_DBM 2
#define ENOW_POWER_MAX_DBM 20
#define ENOW_POWER_CLEAN_DBM 14
#define ENOW_POWER_TARGET_DBM (-65) /* wanted signal at the peer */
#define ENOW_POWER_WEAK_DBM (-75)
#define ENOW_POWER_HYST_DB 3
#define ENOW_POWER_BOOST_DB 6 /* added to the target each time losses persist */
#define ENOW_POWER_CONFIRM 3U /* peer reports needed before lowering */
#define ENOW_POWER_FAST_TRIES 10U
#define ENOW_POWER_FAST_MS 200U
#define ENOW_POWER_SLOW_MS 1000U
#define ENOW_POWER_LOST_MS 5000
#define ENOW_POWER_RECOVER_MS 10000 /* after a dropout, before going to full power */

#define ENOW_BEACON_MS 500U
#define ENOW_SYNC_FAST_MS 200U
#define ENOW_SYNC_SLOW_MS 1000U
#define ENOW_SYNC_FAST_TRIES 25U
#define ENOW_PENDING_STALE_MS 3000
#define ENOW_PAKE_RETRY_MS 1000U
#define ENOW_PAKE_MAX_TRIES 12U
#define ENOW_PAKE_TIMEOUT_MS 15000U

#define ENOW_PAKE_STEP_R1A 1U
#define ENOW_PAKE_STEP_R1B 2U
#define ENOW_PAKE_STEP_R2 3U
#define ENOW_PAKE_STEP_CONFIRM 4U
#define ENOW_PAKE_STEP_FAIL 0xFFU

struct enow_hello_payload {
	uint8_t role;
	uint8_t flags;
	char name[32];
} __packed;

/*
 * Session handshake. Each side picks a random session ID whenever its ARQ state
 * restarts and the link only opens once both sides have echoed the other's ID,
 * so sequence numbers always restart together.
 */
struct enow_sync_payload {
	uint32_t sid;
	uint32_t echo;
	uint8_t flags;
} __packed;

/*
 * Sent before every SYNC: the last session in which the sender received data, and the
 * sequence number it expected next. The other side then resends only what is missing.
 */
struct enow_resume_payload {
	uint32_t sid; /* sender's new session ID, as in the SYNC that follows */
	uint32_t old_sid;
	uint32_t old_peer_sid;
	uint16_t next_seq;
} __packed;

/* Lets the receiver work out the path loss, and tells it the loss in the other direction */
struct enow_power_payload {
	int8_t tx_dbm;   /* power this packet is sent with */
	uint8_t loss_db; /* path loss from the receiver to the sender; 0 = unknown */
} __packed;

/* Lock-step PIN key exchange: Central sends a step, Peripheral answers the same step */
struct enow_pake_payload {
	uint8_t dst[ESP_NOW_ETH_ALEN];
	uint32_t session;
	uint8_t from_central;
	uint8_t step;
	uint8_t data[WUART_PAKE_SHARE_SIZE];
} __packed;

struct enow_rx_msg {
	uint8_t src_addr[ESP_NOW_ETH_ALEN];
	uint16_t len;
	int8_t rssi;
	uint8_t data[ENOW_PKT_MAX];
};

enum {
	CMD_PAIR = 0,
	CMD_CLEAR,
	CMD_PASSKEY,
	CMD_CANCEL,
	CMD_RATE,
	CMD_POWER,
};

static const uint8_t bcast_mac[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static struct k_msgq enow_rx_msgq;
static char enow_rx_buf[ENOW_RX_QUEUE_LEN * sizeof(struct enow_rx_msg)] __aligned(4) WUART_PSRAM_BSS;
static atomic_t rxq_drops;
static atomic_t radio_sent;
static atomic_t radio_noack;

/*
 * All link and pairing state below is owned by enow_wq. Other threads only read
 * snapshots or post commands. The queue is preemptible so that the UART drain
 * thread keeps running during the (slow) pairing crypto.
 */
#define ENOW_WQ_PRIO K_PRIO_PREEMPT(0)
static struct k_work_q enow_wq;
static K_THREAD_STACK_DEFINE(enow_wq_stack, 8192);

static enum app_ble_role active_role;
static char local_name[32];
static ble_uart_rx_cb_t app_rx_cb;
static uint8_t own_mac[ESP_NOW_ETH_ALEN];
static uint8_t active_channel = 1U;

static bool peer_known; /* bonded: peer_mac is valid */
static bool peer_ready; /* session agreed: data may flow */
static uint8_t peer_mac[ESP_NOW_ETH_ALEN];
static uint32_t local_sid;
static uint32_t peer_sid;
static uint32_t sync_tries;
static uint32_t open_sid; /* session IDs of the last link that opened */
static uint32_t open_peer_sid;
static struct enow_resume_payload own_resume;
static struct enow_resume_payload peer_resume;

/* Send rates, fastest first. Resend timeouts cover a full window in the air */
enum enow_rate {
	RATE_2M,
	RATE_1M,
	RATE_LR,
};

static const struct {
	const char *name;
	uint16_t retx_ms;
	uint8_t phymode;
	uint8_t rate;
} rates[] = {
	[RATE_2M] = {"2m", 60U, WIFI_PHY_MODE_11B, WIFI_PHY_RATE_2M_S},
	[RATE_1M] = {"1m", 100U, WIFI_PHY_MODE_11B, WIFI_PHY_RATE_1M_L},
	[RATE_LR] = {"lr", 300U, WIFI_PHY_MODE_LR, WIFI_PHY_RATE_LORA_250K},
};

static enum app_enow_rate rate_mode; /* user setting */
static enum enow_rate rate_cur;      /* applied to peer_mac */
static enum enow_rate rate_auto;     /* choice of the automatic mode */
static atomic_t rate_req;            /* next rate_auto, for CMD_RATE */
static bool local_lr;
static bool peer_lr;
static bool local_big; /* ESP-NOW v2 */
static bool peer_big;
static bool sync_probe_lr;
static bool peer_encrypted;
static int16_t rssi_q4; /* smoothed peer signal, dBm * 16; 0 = unknown */

static uint8_t power_mode;       /* user setting: fixed dBm, 0 = auto */
static int power_dbm;            /* applied; 0 = not set yet */
static int16_t loss_in_q4;       /* smoothed path loss from the peer, dB * 16; 0 = unknown */
static uint8_t loss_out;         /* path loss to the peer, as it reports it; 0 = unknown */
static uint32_t power_reports;   /* received since the link opened or went quiet */
static uint32_t power_tries;     /* sent since the link opened */
static int64_t power_report_ms;  /* last one received */
static atomic_t power_boost;     /* dB */
static int power_recover_dbm;    /* used instead of full power ... */
static int64_t power_recover_until; /* ... until this uptime */

static bool pairing_open;
static enum wuart_pin_ui_mode pin_mode;
static uint32_t display_pin;

/* Central: Peripheral waiting for a PIN to be typed */
static bool has_pending_peer;
static bool prompt_suppressed;
static uint8_t pending_mac[ESP_NOW_ETH_ALEN];
static int64_t pending_seen_ms;

/* PIN key exchange in progress (one at a time) */
static struct {
	bool active;
	bool guess_spent; /* peer has seen enough to test one PIN guess */
	uint8_t mac[ESP_NOW_ETH_ALEN];
	uint32_t session;
	uint8_t step;
	uint8_t tries;
	uint8_t own_r1b[WUART_PAKE_SHARE_SIZE];
	uint8_t peer_r1a[WUART_PAKE_SHARE_SIZE];
	struct wuart_pake_result res;
	struct enow_pake_payload last_tx;
} pk;

static atomic_t cmd_flags;
static atomic_t cmd_passkey;

static struct k_work_delayable beacon_work;
static struct k_work_delayable sync_work;
static struct k_work_delayable pairing_timeout_work;
static struct k_work_delayable pake_work;
static struct k_work_delayable power_work;
static struct k_work rx_work;
static struct k_work cmd_work;

static void link_start(void);
static void post_cmd(int cmd);
static bool power_step(bool up);

static void enow_schedule(struct k_work_delayable *dwork, k_timeout_t delay)
{
	k_work_reschedule_for_queue(&enow_wq, dwork, delay);
}

static int enow_raw_send_mac(const uint8_t *dst_mac, const uint8_t *data, size_t len)
{
	esp_err_t err = esp_now_send(dst_mac, data, len);

	if (err == ESP_OK) {
		return 0;
	}
	if (err == ESP_ERR_ESPNOW_NO_MEM) {
		return -ENOMEM;
	}
	if (err == ESP_ERR_ESPNOW_NOT_FOUND || err == ESP_ERR_ESPNOW_NOT_INIT) {
		return -ENOTCONN;
	}
	return -EIO;
}

static int enow_arq_raw_send(const uint8_t *data, size_t len)
{
	if (!peer_ready) {
		return -ENOTCONN;
	}
	return enow_raw_send_mac(peer_mac, data, len);
}

static bool enow_arq_is_ready(void)
{
	return peer_ready;
}

/* Big packets only at 2 Mbps: on a weak link they are in the air too long */
static bool big_packets(void)
{
	return local_big && peer_big && rate_cur == RATE_2M;
}

static size_t enow_arq_max_raw_frame(void)
{
	return big_packets() ? ENOW_PKT_MAX : ENOW_PKT_SMALL;
}

static uint32_t enow_arq_retx_timeout_ms(void)
{
	return big_packets() ? ENOW_RETX_BIG_MS : rates[rate_cur].retx_ms;
}

static void enow_arq_on_give_up(void)
{
	link_start();
}

/* A stronger signal may get through before the link has to restart */
static void enow_arq_on_stall(void)
{
	(void)power_step(true);
}

static void enow_arq_on_rx_data(const uint8_t *data, size_t len)
{
	if (app_rx_cb) {
		app_rx_cb(data, len);
	}
}

static void add_or_update_peer(const uint8_t *mac, const uint8_t *lmk, bool encrypt)
{
	esp_now_peer_info_t peer = {0};

	memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
	peer.channel = 0;
	peer.ifidx = WIFI_IF_STA;
	peer.encrypt = encrypt;
	if (encrypt && lmk) {
		memcpy(peer.lmk, lmk, ESP_NOW_KEY_LEN);
	}

	if (esp_now_is_peer_exist(mac)) {
		esp_now_mod_peer(&peer);
	} else {
		esp_err_t err = esp_now_add_peer(&peer);

		if (err != ESP_OK) {
			LOG_WRN("esp_now_add_peer failed: %d", err);
			return;
		}
	}
}

static int peer_rssi(void)
{
	return rssi_q4 / 16;
}

static void set_rate(enum enow_rate rate)
{
	esp_now_rate_config_t rate_cfg = {
		.phymode = rates[rate].phymode,
		.rate = rates[rate].rate,
		.ersu = false,
		.dcm = false,
	};
	esp_err_t err = esp_now_set_peer_rate_config(peer_mac, &rate_cfg);

	if (err != ESP_OK) {
		LOG_WRN("Setting ESP-NOW rate %s failed: %d", rates[rate].name, err);
		return;
	}
	rate_cur = rate;
}

/* Rate for the open link, from the user setting or the automatic choice */
static void apply_link_rate(void)
{
	enum enow_rate rate = rate_auto;

	if (rate_mode == APP_ENOW_RATE_2M) {
		rate = RATE_2M;
	} else if (rate_mode == APP_ENOW_RATE_1M) {
		rate = RATE_1M;
	} else if (rate_mode == APP_ENOW_RATE_LR) {
		rate = RATE_LR;
	}
	if (rate == RATE_LR && !(local_lr && peer_lr)) {
		rate = RATE_1M;
	}
	set_rate(rate);
	LOG_INF("ESP-NOW send rate: %s (%s, signal %d dBm)", rates[rate].name,
		rate_mode == APP_ENOW_RATE_AUTO ? "auto" : "fixed", peer_rssi());
}

/*
 * Before the link is open the peer's reach and abilities are unknown, so alternate
 * between 1 Mbps and Long Range unless the user pinned a normal rate.
 */
static void apply_probe_rate(void)
{
	if (rate_mode == APP_ENOW_RATE_2M) {
		set_rate(RATE_2M);
	} else if (rate_mode == APP_ENOW_RATE_1M || !local_lr) {
		set_rate(RATE_1M);
	} else {
		set_rate(sync_probe_lr ? RATE_LR : RATE_1M);
		sync_probe_lr = !sync_probe_lr;
	}
}

static void pick_auto_rate(void)
{
	int rssi = peer_rssi();

	if (rssi == 0 || rssi > ENOW_RSSI_1M_DBM) {
		rate_auto = RATE_2M;
	} else if (rssi > ENOW_RSSI_LR_DBM || !(local_lr && peer_lr)) {
		rate_auto = RATE_1M;
	} else {
		rate_auto = RATE_LR;
	}
}

/* ---- Transmit power ---- */

static int wanted_power(void)
{
	if (power_mode != 0U) {
		return power_mode;
	}
	if (!peer_ready || pairing_open || loss_out == 0U || power_reports < ENOW_POWER_CONFIRM) {
		return (!pairing_open && k_uptime_get() < power_recover_until)
			       ? power_recover_dbm
			       : ENOW_POWER_MAX_DBM;
	}

	int need = ENOW_POWER_TARGET_DBM + (int)atomic_get(&power_boost) + loss_out;

	if (need > ENOW_POWER_CLEAN_DBM) {
		need = MAX(ENOW_POWER_CLEAN_DBM, ENOW_POWER_WEAK_DBM + loss_out);
	}
	need = CLAMP(need, ENOW_POWER_MIN_DBM, ENOW_POWER_MAX_DBM);

	/* Raise at once, but lower only for a clear gain */
	if (need < power_dbm && need > power_dbm - ENOW_POWER_HYST_DB &&
	    (power_dbm <= ENOW_POWER_CLEAN_DBM || need > ENOW_POWER_CLEAN_DBM)) {
		return power_dbm;
	}
	return need;
}

static void apply_power(void)
{
	int dbm = wanted_power();

	if (dbm == power_dbm) {
		return;
	}

	esp_err_t err = esp_wifi_set_max_tx_power((int8_t)(dbm * 4));

	if (err != ESP_OK) {
		LOG_ERR("esp_wifi_set_max_tx_power(%d dBm) failed: %d", dbm, err);
		return;
	}
	LOG_INF("ESP-NOW power: %d dBm (%s, path loss %u dB)", dbm,
		power_mode == 0U ? "auto" : "fixed", loss_out);
	power_dbm = dbm;
}

/* The link dropped: retry a bit above the power that worked, full power only after that */
static void recover_power(void)
{
	if (loss_out == 0U || power_reports < ENOW_POWER_CONFIRM) {
		return; /* nothing known, or already recovering */
	}
	power_recover_dbm = MAX(power_dbm, MIN(power_dbm + ENOW_POWER_BOOST_DB,
					       ENOW_POWER_CLEAN_DBM));
	power_recover_until = k_uptime_get() + ENOW_POWER_RECOVER_MS;
}

static void forget_power_reports(void)
{
	loss_in_q4 = 0;
	loss_out = 0U;
	power_reports = 0U;
}

/*
 * Losses that FEC could not cover: a stronger signal beats interference better than
 * a slower rate. Called from the adaptation thread.
 */
static bool power_step(bool up)
{
	int boost = (int)atomic_get(&power_boost);

	if (power_mode != 0U || (up && power_dbm >= ENOW_POWER_CLEAN_DBM) || (!up && boost == 0)) {
		return false;
	}
	boost += up ? ENOW_POWER_BOOST_DB : -ENOW_POWER_BOOST_DB;
	atomic_set(&power_boost, boost);
	post_cmd(CMD_POWER);
	return true;
}

/*
 * Adaptation hook. A slower rate only helps a weak signal; against interference it
 * just makes every packet a bigger target, so then packets shrink instead.
 */
static bool enow_arq_rate_step(bool slower)
{
	static int64_t last_hint_ms = -ENOW_NOISE_HINT_MS;
	int rssi = peer_rssi();
	enum enow_rate cur = rate_auto;
	enum enow_rate next = cur;

	if (slower && power_step(true)) {
		return true;
	}
	if (rate_mode != APP_ENOW_RATE_AUTO || rssi == 0) {
		return !slower && power_step(false);
	}
	if (slower) {
		if (cur == RATE_2M && rssi <= ENOW_RSSI_1M_DBM) {
			next = RATE_1M;
		} else if (cur == RATE_1M && rssi <= ENOW_RSSI_LR_DBM && local_lr && peer_lr) {
			next = RATE_LR;
		} else if (rssi > ENOW_RSSI_1M_DBM &&
			   k_uptime_get() - last_hint_ms >= ENOW_NOISE_HINT_MS) {
			last_hint_ms = k_uptime_get();
			LOG_WRN("Losses despite a good signal (%d dBm): likely interference, "
				"try another channel (wuart ch) on both boards", rssi);
		}
	} else {
		if (cur == RATE_LR && rssi >= ENOW_RSSI_LR_DBM + ENOW_RSSI_HYST_DB) {
			next = RATE_1M;
		} else if (cur == RATE_1M && rssi >= ENOW_RSSI_1M_DBM + ENOW_RSSI_HYST_DB) {
			next = RATE_2M;
		}
	}
	if (next == cur) {
		return !slower && power_step(false);
	}
	atomic_set(&rate_req, next);
	post_cmd(CMD_RATE);
	return true;
}

static uint32_t rand32(void)
{
	uint32_t val = 0U;

	if (wuart_pake_rand32(&val) != 0) {
		LOG_ERR("RNG failure");
	}
	return val;
}

static void send_ctrl(const uint8_t *dst_mac, uint8_t type, const void *payload, size_t len)
{
	uint8_t pkt[ENOW_PKT_SMALL];
	size_t plen = wuart_arq_build_pkt(pkt, type, 0, 0, payload, len);

	(void)enow_raw_send_mac(dst_mac, pkt, plen);
}

static void send_hello(const uint8_t *dst_mac, uint8_t type)
{
	struct enow_hello_payload hp = {
		.role = (uint8_t)active_role,
		.flags = (pin_mode == WUART_PIN_DISPLAY) ? ENOW_HELLO_FLAG_PIN_REQ : 0U,
	};

	strncpy(hp.name, local_name, sizeof(hp.name) - 1);
	send_ctrl(dst_mac, type, &hp, sizeof(hp));
}

static void beacon_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!peer_known || pairing_open) {
		send_hello(bcast_mac, ENOW_PKT_HELLO);
		enow_schedule(&beacon_work, K_MSEC(ENOW_BEACON_MS));
	}
}

/* ---- Session handshake ---- */

static void new_local_sid(void)
{
	uint32_t sid;

	do {
		sid = rand32();
		if (sid == 0U) {
			sid = k_cycle_get_32() | 1U;
		}
	} while (sid == local_sid);
	local_sid = sid;
}

static void send_sync(bool want_reply)
{
	struct enow_sync_payload sp = {
		.sid = local_sid,
		.echo = peer_sid,
		.flags = ENOW_SYNC_FLAG_RESUME | (want_reply ? ENOW_SYNC_FLAG_REPLY : 0U) |
			 (local_lr ? ENOW_SYNC_FLAG_LR : 0U) |
			 (local_big ? ENOW_SYNC_FLAG_BIG : 0U),
	};

	own_resume.sid = local_sid;
	send_ctrl(peer_mac, ENOW_PKT_RESUME, &own_resume, sizeof(own_resume));
	send_ctrl(peer_mac, ENOW_PKT_SYNC, &sp, sizeof(sp));
}

static void power_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!peer_ready) {
		return;
	}
	if (power_reports > 0U && k_uptime_get() - power_report_ms > ENOW_POWER_LOST_MS) {
		LOG_WRN("ESP-NOW peer went quiet; raising power");
		recover_power();
		forget_power_reports();
	}
	/* Before the report, so that it states the power it is sent with */
	apply_power();

	struct enow_power_payload pp = {
		.tx_dbm = (int8_t)power_dbm,
		.loss_db = (uint8_t)(loss_in_q4 / 16),
	};

	send_ctrl(peer_mac, ENOW_PKT_POWER, &pp, sizeof(pp));
	if (power_tries < ENOW_POWER_FAST_TRIES) {
		power_tries++;
		enow_schedule(&power_work, K_MSEC(ENOW_POWER_FAST_MS));
	} else {
		enow_schedule(&power_work, K_MSEC(ENOW_POWER_SLOW_MS));
	}
}

static void handle_power(const struct enow_power_payload *pp, int rssi)
{
	if (!peer_ready || rssi >= 0 || pp->tx_dbm < ENOW_POWER_MIN_DBM ||
	    pp->tx_dbm > ENOW_POWER_MAX_DBM) {
		return;
	}

	int sample = CLAMP(pp->tx_dbm - rssi, 1, 127) * 16;

	/* Follow a fading signal quickly and an improving one slowly */
	if (loss_in_q4 == 0) {
		loss_in_q4 = (int16_t)sample;
	} else {
		loss_in_q4 += (int16_t)((sample - loss_in_q4) / (sample > loss_in_q4 ? 2 : 8));
	}
	loss_out = MIN(pp->loss_db, 127U);
	power_report_ms = k_uptime_get();
	if (loss_out != 0U) {
		power_reports++;
	}
}

/* Close the link, restart ARQ numbering and negotiate a new session with peer_mac */
static void link_start(void)
{
	uint16_t next_seq;

	peer_ready = false;
	/* Keep the older note if no data came: the peer may never have opened that session */
	if (wuart_arq_get_delivered(&next_seq)) {
		own_resume.old_sid = open_sid;
		own_resume.old_peer_sid = open_peer_sid;
		own_resume.next_seq = next_seq;
	}
	wuart_arq_reset();
	new_local_sid();
	peer_sid = 0U;
	sync_tries = 0U;
	recover_power();
	forget_power_reports();
	atomic_set(&power_boost, 0);
	apply_power();
	enow_schedule(&sync_work, K_NO_WAIT);
}

static void sync_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!peer_known || peer_ready) {
		return;
	}
	apply_power();
	apply_probe_rate();
	send_sync(true);
	if (sync_tries < ENOW_SYNC_FAST_TRIES) {
		sync_tries++;
		enow_schedule(&sync_work, K_MSEC(ENOW_SYNC_FAST_MS));
	} else {
		enow_schedule(&sync_work, K_MSEC(ENOW_SYNC_SLOW_MS));
	}
}

static void handle_sync(const uint8_t *src, const struct enow_sync_payload *sp)
{
	if (!peer_known || memcmp(src, peer_mac, ESP_NOW_ETH_ALEN) != 0 || sp->sid == 0U) {
		return;
	}

	peer_lr = (sp->flags & ENOW_SYNC_FLAG_LR) != 0U;
	peer_big = (sp->flags & ENOW_SYNC_FLAG_BIG) != 0U;
	if (sp->sid != peer_sid) {
		if (peer_ready) {
			LOG_INF("ESP-NOW peer restarted its session; resyncing");
			link_start();
		}
		peer_sid = sp->sid;
	}

	/* If the peer's RESUME got lost, wait for the next one: every SYNC comes with one */
	bool can_resume = (sp->flags & ENOW_SYNC_FLAG_RESUME) != 0U;
	bool opened = !peer_ready && sp->echo == local_sid &&
		      (!can_resume || peer_resume.sid == sp->sid);

	/* Answer before opening the link so the peer opens ahead of our first DATA */
	if (opened || (sp->flags & ENOW_SYNC_FLAG_REPLY)) {
		send_sync(!opened && !peer_ready);
	}
	if (opened) {
		k_work_cancel_delayable(&sync_work);
		pick_auto_rate();
		apply_link_rate();
		wuart_arq_resume(can_resume && open_sid != 0U &&
					 peer_resume.old_sid == open_peer_sid &&
					 peer_resume.old_peer_sid == open_sid,
				 peer_resume.next_seq);
		open_sid = local_sid;
		open_peer_sid = peer_sid;
		peer_ready = true;
		LOG_INF("ESP-NOW link ready");
		power_tries = 0U;
		enow_schedule(&power_work, K_NO_WAIT);
		wuart_arq_on_ready();
	}
}

/* ---- Bonding ---- */

static void close_pairing(void)
{
	pairing_open = false;
	has_pending_peer = false;
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
	k_work_cancel_delayable(&pairing_timeout_work);
}

static void adopt_peer(const uint8_t *mac, const uint8_t *lmk)
{
	bool encrypted = (lmk != NULL);

	peer_ready = false;
	if (peer_known && memcmp(peer_mac, mac, ESP_NOW_ETH_ALEN) != 0) {
		esp_now_del_peer(peer_mac);
	}
	memcpy(peer_mac, mac, ESP_NOW_ETH_ALEN);
	add_or_update_peer(peer_mac, lmk, encrypted);
	peer_known = true;
	peer_encrypted = encrypted;
	rssi_q4 = 0;
	close_pairing();

	int err = app_config_save_enow_bond(peer_mac, lmk, encrypted);

	if (err) {
		LOG_ERR("Saving ESP-NOW bond failed: %d", err);
	}
	LOG_INF("ESP-NOW paired with %02X:%02X:%02X:%02X:%02X:%02X (enc=%s)",
		peer_mac[0], peer_mac[1], peer_mac[2],
		peer_mac[3], peer_mac[4], peer_mac[5], encrypted ? "CCMP" : "none");
	link_start();
}

static void show_new_pin(void)
{
	display_pin = rand32() % 1000000U;
	pin_mode = WUART_PIN_DISPLAY;
	LOG_INF("ESP-NOW Pairing PIN: %06u", display_pin);
}

static void pairing_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (pairing_open) {
		close_pairing();
		LOG_INF("ESP-NOW pairing window closed");
	}
}

/* ---- PIN key exchange (EC J-PAKE) ---- */

/* Sent as broadcast: neither side has the other's key installed yet */
static void pake_send(uint8_t step, const void *data, size_t len)
{
	memset(&pk.last_tx, 0, sizeof(pk.last_tx));
	memcpy(pk.last_tx.dst, pk.mac, ESP_NOW_ETH_ALEN);
	pk.last_tx.session = pk.session;
	pk.last_tx.from_central = (active_role == APP_BLE_ROLE_CENTRAL) ? 1U : 0U;
	pk.last_tx.step = step;
	if (len > 0U) {
		memcpy(pk.last_tx.data, data, len);
	}
	send_ctrl(bcast_mac, ENOW_PKT_PAKE, &pk.last_tx, sizeof(pk.last_tx));
}

/* End the exchange; last_tx is kept so a lost final answer can be repeated */
static void pake_end(void)
{
	pk.active = false;
	k_work_cancel_delayable(&pake_work);
	wuart_pake_abort();
	memset(&pk.res, 0, sizeof(pk.res));
}

static void pake_fail(const char *why)
{
	bool spent = pk.guess_spent;

	LOG_WRN("ESP-NOW pairing failed: %s", why);
	pake_end();
	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		/* A PIN is good for one guess only */
		if (spent && pin_mode == WUART_PIN_DISPLAY) {
			show_new_pin();
		}
	} else {
		has_pending_peer = false; /* prompt again on the next HELLO */
	}
}

static void pake_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!pk.active) {
		return;
	}
	if (active_role == APP_BLE_ROLE_PERIPHERAL || pk.tries >= ENOW_PAKE_MAX_TRIES) {
		pake_fail("peer stopped responding");
		return;
	}
	pk.tries++;
	send_ctrl(bcast_mac, ENOW_PKT_PAKE, &pk.last_tx, sizeof(pk.last_tx));
	enow_schedule(&pake_work, K_MSEC(ENOW_PAKE_RETRY_MS));
}

static void pake_central_step(uint8_t step, const void *data, size_t len)
{
	pk.step = step;
	pk.tries = 0U;
	pake_send(step, data, len);
	enow_schedule(&pake_work, K_MSEC(ENOW_PAKE_RETRY_MS));
}

static void pake_central_start(uint32_t pin)
{
	uint8_t r1a[WUART_PAKE_SHARE_SIZE];

	if (active_role != APP_BLE_ROLE_CENTRAL || !has_pending_peer || pk.active) {
		return;
	}
	pin_mode = WUART_PIN_NONE;
	memcpy(pk.mac, pending_mac, ESP_NOW_ETH_ALEN);
	pk.session = rand32();
	pk.guess_spent = false;
	pk.active = true;
	if (wuart_pake_start(true, pin, r1a, pk.own_r1b) != 0) {
		pake_fail("crypto error");
		return;
	}
	LOG_INF("ESP-NOW PIN submitted, verifying...");
	pake_central_step(ENOW_PAKE_STEP_R1A, r1a, sizeof(r1a));
}

static void pake_central_rx(const struct enow_pake_payload *pp)
{
	uint8_t r2[WUART_PAKE_SHARE_SIZE];

	if (!pk.active) {
		return;
	}
	if (pp->step == ENOW_PAKE_STEP_FAIL) {
		pake_fail("wrong PIN");
		return;
	}
	if (pp->step != pk.step) {
		return; /* answer to a repeated earlier step */
	}

	switch (pp->step) {
	case ENOW_PAKE_STEP_R1A:
		memcpy(pk.peer_r1a, pp->data, sizeof(pk.peer_r1a));
		pake_central_step(ENOW_PAKE_STEP_R1B, pk.own_r1b, sizeof(pk.own_r1b));
		break;
	case ENOW_PAKE_STEP_R1B:
		if (wuart_pake_round2(pk.peer_r1a, pp->data, r2) != 0) {
			pake_fail("invalid key share");
			return;
		}
		pake_central_step(ENOW_PAKE_STEP_R2, r2, sizeof(r2));
		break;
	case ENOW_PAKE_STEP_R2:
		if (wuart_pake_finish(pp->data, own_mac, pk.mac, pk.session, &pk.res) != 0) {
			pake_fail("invalid key share");
			return;
		}
		pake_central_step(ENOW_PAKE_STEP_CONFIRM, pk.res.tag_client,
				  sizeof(pk.res.tag_client));
		break;
	case ENOW_PAKE_STEP_CONFIRM:
		if (!wuart_pake_tag_equal(pp->data, pk.res.tag_server)) {
			pake_fail("peer could not prove the PIN");
			return;
		}
		adopt_peer(pk.mac, pk.res.lmk);
		pake_end();
		break;
	default:
		break;
	}
}

static void pake_peripheral_rx(const uint8_t *src, const struct enow_pake_payload *pp)
{
	uint8_t out[WUART_PAKE_SHARE_SIZE];
	bool same = pk.session == pp->session && memcmp(pk.mac, src, ESP_NOW_ETH_ALEN) == 0;

	if (same && pk.step != 0U && pp->step == pk.step) {
		/* Our answer was lost; also covers the final one after completion */
		send_ctrl(bcast_mac, ENOW_PKT_PAKE, &pk.last_tx, sizeof(pk.last_tx));
		return;
	}

	if (pp->step == ENOW_PAKE_STEP_R1A) {
		if (pk.active || same || pin_mode != WUART_PIN_DISPLAY) {
			return;
		}
		memcpy(pk.mac, src, ESP_NOW_ETH_ALEN);
		pk.session = pp->session;
		pk.step = 0U;
		pk.guess_spent = false;
		pk.active = true;
		memcpy(pk.peer_r1a, pp->data, sizeof(pk.peer_r1a));
		if (wuart_pake_start(false, display_pin, out, pk.own_r1b) != 0) {
			pake_fail("crypto error");
			return;
		}
		pake_send(pp->step, out, sizeof(out));
	} else if (!pk.active || !same || pp->step != pk.step + 1U) {
		return;
	} else if (pp->step == ENOW_PAKE_STEP_R1B) {
		uint8_t r2[WUART_PAKE_SHARE_SIZE];

		if (wuart_pake_round2(pk.peer_r1a, pp->data, r2) != 0) {
			pake_fail("invalid key share");
			return;
		}
		pake_send(pp->step, pk.own_r1b, sizeof(pk.own_r1b));
		memcpy(pk.own_r1b, r2, sizeof(r2)); /* r1b is done with; hold r2 for the next step */
	} else if (pp->step == ENOW_PAKE_STEP_R2) {
		if (wuart_pake_finish(pp->data, src, own_mac, pk.session, &pk.res) != 0) {
			pake_fail("invalid key share");
			return;
		}
		pk.guess_spent = true;
		pake_send(pp->step, pk.own_r1b, sizeof(pk.own_r1b));
	} else if (pp->step == ENOW_PAKE_STEP_CONFIRM) {
		pk.step = pp->step;
		if (!wuart_pake_tag_equal(pp->data, pk.res.tag_client)) {
			pake_send(ENOW_PAKE_STEP_FAIL, NULL, 0);
			pake_fail("wrong PIN");
			return;
		}
		pake_send(pp->step, pk.res.tag_server, sizeof(pk.res.tag_server));
		adopt_peer(pk.mac, pk.res.lmk);
		pake_end();
		return;
	} else {
		return;
	}

	pk.step = pp->step;
	enow_schedule(&pake_work, K_MSEC(ENOW_PAKE_TIMEOUT_MS));
}

/* ---- Receive path ---- */

static void handle_hello(const uint8_t *src, uint8_t type, const struct enow_hello_payload *hp)
{
	struct app_config_data cfg;
	bool can_pair = !peer_known || pairing_open;
	bool pin_req = (hp->flags & ENOW_HELLO_FLAG_PIN_REQ) != 0U;

	if (hp->role == (uint8_t)active_role ||
	    strncmp(hp->name, local_name, sizeof(hp->name)) != 0) {
		return;
	}

	app_config_get(&cfg);
	if (cfg.pin_required) {
		int64_t now = k_uptime_get();

		if (active_role != APP_BLE_ROLE_CENTRAL || type != ENOW_PKT_HELLO || !pin_req ||
		    !can_pair || pk.active || prompt_suppressed) {
			return;
		}
		if (has_pending_peer && memcmp(pending_mac, src, ESP_NOW_ETH_ALEN) != 0 &&
		    now - pending_seen_ms < ENOW_PENDING_STALE_MS) {
			return;
		}
		if (!has_pending_peer || memcmp(pending_mac, src, ESP_NOW_ETH_ALEN) != 0) {
			LOG_INF("ESP-NOW peer found; enter 6-digit PIN from Peripheral LCD");
		}
		memcpy(pending_mac, src, ESP_NOW_ETH_ALEN);
		pending_seen_ms = now;
		has_pending_peer = true;
		pin_mode = WUART_PIN_ENTRY;
		display_pin = 0;
		return;
	}

	if (pin_req) {
		return; /* peer insists on a PIN, we are not configured for one */
	}
	if (can_pair) {
		if (peer_known && memcmp(peer_mac, src, ESP_NOW_ETH_ALEN) == 0) {
			close_pairing(); /* already bonded to this one */
		} else {
			adopt_peer(src, NULL);
		}
	}
	if (type == ENOW_PKT_HELLO && memcmp(peer_mac, src, ESP_NOW_ETH_ALEN) == 0) {
		send_hello(peer_mac, ENOW_PKT_HELLO_ACK);
	}
}

static void handle_rx_msg(const struct enow_rx_msg *msg)
{
	if (msg->len < WUART_HDR_SIZE || msg->data[0] != WUART_PKT_MAGIC) {
		return;
	}

	if (msg->rssi < 0 && peer_known &&
	    memcmp(msg->src_addr, peer_mac, ESP_NOW_ETH_ALEN) == 0) {
		int16_t sample = (int16_t)(msg->rssi * 16);

		rssi_q4 = (rssi_q4 == 0) ? sample : (int16_t)(rssi_q4 + (sample - rssi_q4) / 8);
	}

	uint8_t type = msg->data[1];

	if (type < ENOW_PKT_HELLO || type > ENOW_PKT_RESUME) {
		if (peer_ready && memcmp(msg->src_addr, peer_mac, ESP_NOW_ETH_ALEN) == 0) {
			wuart_arq_on_rx_frame(msg->data, msg->len);
		}
		return;
	}

	const uint8_t *payload = msg->data + WUART_HDR_SIZE;
	size_t len = msg->len - WUART_HDR_SIZE;

	if (sys_get_le16(&msg->data[6]) !=
	    wuart_arq_crc16(type, sys_get_le16(&msg->data[2]), sys_get_le16(&msg->data[4]),
			    payload, len)) {
		return;
	}

	if (type == ENOW_PKT_SYNC) {
		if (len == sizeof(struct enow_sync_payload)) {
			handle_sync(msg->src_addr, (const struct enow_sync_payload *)payload);
		}
	} else if (type == ENOW_PKT_RESUME) {
		if (len == sizeof(peer_resume) && peer_known &&
		    memcmp(msg->src_addr, peer_mac, ESP_NOW_ETH_ALEN) == 0) {
			memcpy(&peer_resume, payload, sizeof(peer_resume));
		}
	} else if (type == ENOW_PKT_POWER) {
		if (len == sizeof(struct enow_power_payload) && peer_known &&
		    memcmp(msg->src_addr, peer_mac, ESP_NOW_ETH_ALEN) == 0) {
			handle_power((const struct enow_power_payload *)payload, msg->rssi);
		}
	} else if (type == ENOW_PKT_PAKE) {
		const struct enow_pake_payload *pp = (const struct enow_pake_payload *)payload;

		if (len != sizeof(*pp) || memcmp(pp->dst, own_mac, ESP_NOW_ETH_ALEN) != 0) {
			return;
		}
		if (active_role == APP_BLE_ROLE_PERIPHERAL && pp->from_central) {
			pake_peripheral_rx(msg->src_addr, pp);
		} else if (active_role == APP_BLE_ROLE_CENTRAL && !pp->from_central &&
			   pp->session == pk.session &&
			   memcmp(pk.mac, msg->src_addr, ESP_NOW_ETH_ALEN) == 0) {
			pake_central_rx(pp);
		}
	} else if (len == sizeof(struct enow_hello_payload)) {
		handle_hello(msg->src_addr, type, (const struct enow_hello_payload *)payload);
	}
}

static void rx_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	static struct enow_rx_msg msg; /* too big for the stack */

	while (k_msgq_get(&enow_rx_msgq, &msg, K_NO_WAIT) == 0) {
		handle_rx_msg(&msg);
	}
}

static void espnow_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
	if (!info || !info->src_addr || !data || len <= 0 || len > ENOW_PKT_MAX) {
		return;
	}

	static struct enow_rx_msg msg; /* too big for the stack; one Wi-Fi task */

	memcpy(msg.src_addr, info->src_addr, ESP_NOW_ETH_ALEN);
	msg.len = (uint16_t)len;
	msg.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
	memcpy(msg.data, data, (size_t)len);

	if (k_msgq_put(&enow_rx_msgq, &msg, K_NO_WAIT) != 0) {
		atomic_inc(&rxq_drops);
	}
	k_work_submit_to_queue(&enow_wq, &rx_work);
}

static void espnow_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
	ARG_UNUSED(tx_info);
	atomic_inc(&radio_sent);
	if (status != ESP_NOW_SEND_SUCCESS) {
		atomic_inc(&radio_noack);
	}
}

/* ---- Commands from the shell, menu and buttons ---- */

static void do_start_pairing(void)
{
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (pk.active) {
		pake_end();
	}
	pairing_open = true;
	has_pending_peer = false;
	prompt_suppressed = false;
	if (cfg.pin_required && active_role == APP_BLE_ROLE_PERIPHERAL) {
		show_new_pin();
	} else {
		pin_mode = WUART_PIN_NONE;
		display_pin = 0;
	}
	apply_power();
	enow_schedule(&pairing_timeout_work, K_SECONDS(CONFIG_APP_BLE_PAIRING_TIMEOUT_SEC));
	enow_schedule(&beacon_work, K_NO_WAIT);
	LOG_INF("ESP-NOW pairing window OPEN for %d seconds", CONFIG_APP_BLE_PAIRING_TIMEOUT_SEC);
}

static void do_clear_bonds(void)
{
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (pk.active) {
		pake_end();
	}
	if (peer_known) {
		esp_now_del_peer(peer_mac);
	}
	peer_ready = false;
	peer_known = false;
	prompt_suppressed = false;
	memset(peer_mac, 0, sizeof(peer_mac));
	k_work_cancel_delayable(&sync_work);
	close_pairing();
	app_config_clear_enow_bond();
	wuart_arq_reset();
	forget_power_reports();
	apply_power();
	if (cfg.pin_required && active_role == APP_BLE_ROLE_PERIPHERAL) {
		show_new_pin();
	}
	enow_schedule(&beacon_work, K_NO_WAIT);
	LOG_INF("ESP-NOW peer cleared; restarting discovery");
}

static void cmd_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (atomic_test_and_clear_bit(&cmd_flags, CMD_CLEAR)) {
		do_clear_bonds();
	}
	if (atomic_test_and_clear_bit(&cmd_flags, CMD_PAIR)) {
		do_start_pairing();
	}
	if (atomic_test_and_clear_bit(&cmd_flags, CMD_CANCEL)) {
		has_pending_peer = false;
		prompt_suppressed = true; /* until pairing is requested again */
		if (pin_mode == WUART_PIN_ENTRY) {
			pin_mode = WUART_PIN_NONE;
		}
	}
	if (atomic_test_and_clear_bit(&cmd_flags, CMD_RATE)) {
		rate_auto = (enum enow_rate)atomic_get(&rate_req);
		if (peer_ready) {
			apply_link_rate();
		}
	}
	if (atomic_test_and_clear_bit(&cmd_flags, CMD_POWER)) {
		apply_power();
	}
	if (atomic_test_and_clear_bit(&cmd_flags, CMD_PASSKEY)) {
		pake_central_start((uint32_t)atomic_get(&cmd_passkey));
	}
}

static void post_cmd(int cmd)
{
	atomic_set_bit(&cmd_flags, cmd);
	k_work_submit_to_queue(&enow_wq, &cmd_work);
}

int espnow_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb)
{
	(void)net_if_get_default();

	active_role = role;
	app_rx_cb = rx_cb;
	strncpy(local_name, device_name ? device_name : "ESP32S3-WUART", sizeof(local_name) - 1);
	local_name[sizeof(local_name) - 1] = '\0';

	static const uint16_t pkt_sizes[WUART_PKT_TIERS] = {1459U, 700U, 238U, 128U};
	static const struct wuart_arq_ops ops = {
		.raw_send = enow_arq_raw_send,
		.is_ready = enow_arq_is_ready,
		.max_raw_frame = enow_arq_max_raw_frame,
		.retx_timeout_ms = enow_arq_retx_timeout_ms,
		.on_give_up = enow_arq_on_give_up,
		.on_stall = enow_arq_on_stall,
		.reset_waits = true,
		.on_rx_data = enow_arq_on_rx_data,
		.rate_step = enow_arq_rate_step,
		.max_fec_tier = 2U, /* N=6: ESP-NOW already retries in hardware */
		.pkt_sizes = pkt_sizes,
		.max_inflight = ENOW_INFLIGHT_MAX,
		.max_pkt_tier = 3U, /* 128 B: smaller costs more airtime than it saves */
		.tag = "ESP-NOW",
		.wq = &enow_wq,
	};

	k_msgq_init(&enow_rx_msgq, enow_rx_buf, sizeof(struct enow_rx_msg), ENOW_RX_QUEUE_LEN);
	k_work_queue_init(&enow_wq);
	k_work_queue_start(&enow_wq, enow_wq_stack, K_THREAD_STACK_SIZEOF(enow_wq_stack),
			   ENOW_WQ_PRIO, NULL);
	k_thread_name_set(k_work_queue_thread_get(&enow_wq), "espnow");

	wuart_arq_init(&ops);

	k_work_init(&rx_work, rx_work_handler);
	k_work_init(&cmd_work, cmd_work_handler);
	k_work_init_delayable(&sync_work, sync_work_handler);
	k_work_init_delayable(&pake_work, pake_work_handler);
	k_work_init_delayable(&power_work, power_work_handler);
	k_work_init_delayable(&beacon_work, beacon_work_handler);
	k_work_init_delayable(&pairing_timeout_work, pairing_timeout_handler);

	esp_err_t err = esp_wifi_set_mode(ESP32_WIFI_MODE_STA);

	if (err != ESP_OK) {
		LOG_ERR("esp_wifi_set_mode(STA) failed: %d", err);
		return -EIO;
	}

	err = esp_wifi_start();
	if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_INIT) {
		LOG_WRN("esp_wifi_start returned %d", err);
	}
	struct app_config_data cfg;

	app_config_get(&cfg);
	active_channel = (cfg.wifi_channel >= 1U && cfg.wifi_channel <= 13U)
				 ? cfg.wifi_channel
				 : 1U;

	rate_mode = cfg.enow_rate;
	power_mode = cfg.enow_power;
	apply_power();

	err = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
						 WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
	local_lr = (err == ESP_OK);
	if (!local_lr) {
		LOG_WRN("Long Range rate unavailable: %d", err);
	}

	esp_wifi_set_ps(WIFI_PS_NONE);
	esp_wifi_set_channel(active_channel, WIFI_SECOND_CHAN_NONE);

	err = esp_now_init();
	if (err != ESP_OK) {
		LOG_ERR("esp_now_init failed: %d", err);
		return -EIO;
	}

	uint32_t version = 0U;

	local_big = esp_now_get_version(&version) == ESP_OK && version >= 2U;
	LOG_INF("ESP-NOW v%u: packets up to %u B", version,
		local_big ? ENOW_PKT_MAX : ENOW_PKT_SMALL);
	esp_now_set_pmk((const uint8_t *)"WUART_ESPNOW_PMK");
	add_or_update_peer(bcast_mac, NULL, false);
	esp_wifi_get_mac(WIFI_IF_STA, own_mac);

	uint8_t saved_mac[6];
	uint8_t saved_lmk[16];
	bool saved_enc = false;

	if (app_config_get_enow_bond(saved_mac, saved_lmk, &saved_enc) &&
	    (!cfg.pin_required || saved_enc)) {
		memcpy(peer_mac, saved_mac, ESP_NOW_ETH_ALEN);
		add_or_update_peer(peer_mac, saved_enc ? saved_lmk : NULL, saved_enc);
		peer_known = true;
		peer_encrypted = saved_enc;
		LOG_INF("ESP-NOW restored bonded peer %02X:%02X:%02X:%02X:%02X:%02X (enc=%s)",
			peer_mac[0], peer_mac[1], peer_mac[2],
			peer_mac[3], peer_mac[4], peer_mac[5],
			saved_enc ? "CCMP" : "none");
	} else if (cfg.pin_required && active_role == APP_BLE_ROLE_PERIPHERAL) {
		show_new_pin();
	}

	LOG_INF("ESP-NOW initialized (%s, ch=%u, MAC=%02X:%02X:%02X:%02X:%02X:%02X, name=%s)",
		role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral", active_channel,
		own_mac[0], own_mac[1], own_mac[2], own_mac[3], own_mac[4], own_mac[5],
		local_name);

	if (peer_known) {
		link_start();
	}
	esp_now_register_recv_cb(espnow_recv_cb);
	esp_now_register_send_cb(espnow_send_cb);
	enow_schedule(&beacon_work, K_MSEC(100));
	return 0;
}

int espnow_uart_send(const uint8_t *data, size_t len)
{
	return wuart_arq_send(data, len);
}

size_t espnow_uart_max_payload(void)
{
	return wuart_arq_max_payload();
}

void espnow_uart_start_pairing(void)
{
	post_cmd(CMD_PAIR);
}

int espnow_uart_clear_bonds(void)
{
	post_cmd(CMD_CLEAR);
	return 0;
}

void espnow_uart_get_status(struct ble_uart_status *out)
{
	if (!out) {
		return;
	}

	memset(out, 0, sizeof(*out));
	out->role = active_role;
	out->connected = peer_ready;
	out->ready = peer_ready;
	out->pairing_open = pairing_open;
	out->pin_mode = pin_mode;
	out->display_pin = display_pin;
	out->has_bond = peer_known;
	out->rxq_drops = (uint32_t)atomic_get(&rxq_drops);
	out->radio_sent = (uint32_t)atomic_get(&radio_sent);
	out->radio_noack = (uint32_t)atomic_get(&radio_noack);
	out->mtu = (uint16_t)enow_arq_max_raw_frame();
	out->encrypted = peer_known && peer_encrypted;
	out->rssi = (int8_t)peer_rssi();
	out->rate = rates[rate_cur].name;
	wuart_arq_fill_status(&out->pkt_tier, &out->pkt_size,
			      &out->fec_tier, &out->fec_n, &out->retry_pct);

	if (peer_known) {
		snprintf(out->peer_addr, sizeof(out->peer_addr),
			 "%02X:%02X:%02X:%02X:%02X:%02X",
			 peer_mac[0], peer_mac[1], peer_mac[2],
			 peer_mac[3], peer_mac[4], peer_mac[5]);
		strncpy(out->bonded_addr, out->peer_addr, sizeof(out->bonded_addr));
	} else {
		strncpy(out->peer_addr, "None", sizeof(out->peer_addr));
		strncpy(out->bonded_addr, "None", sizeof(out->bonded_addr));
	}
}

int espnow_uart_set_tx_win(uint8_t win)
{
	return wuart_arq_set_tx_win(win);
}

uint8_t espnow_uart_get_tx_win(void)
{
	return wuart_arq_get_tx_win();
}

int espnow_uart_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct)
{
	return wuart_arq_set_adapt_thresholds(hi_pct, lo_pct);
}

void espnow_uart_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct)
{
	wuart_arq_get_adapt_thresholds(hi_pct, lo_pct);
}

void espnow_uart_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts)
{
	wuart_arq_get_pkt_counts(tx_pkts, retx_pkts);
}

void espnow_uart_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct)
{
	wuart_arq_adapt_step(fast_loss_pct, slow_loss_pct);
}

int espnow_uart_set_channel(uint8_t channel)
{
	if (channel < 1U || channel > 13U) {
		return -EINVAL;
	}

	esp_err_t err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);

	if (err != ESP_OK) {
		LOG_ERR("esp_wifi_set_channel(%u) failed: %d", channel, err);
		return -EIO;
	}

	active_channel = channel;
	LOG_INF("ESP-NOW channel set to %u", active_channel);
	return 0;
}

void espnow_uart_set_power(uint8_t dbm)
{
	power_mode = dbm;
	atomic_set(&power_boost, 0);
	post_cmd(CMD_POWER);
}

int espnow_uart_get_peer_rssi(void)
{
	return loss_out != 0U ? power_dbm - (int)loss_out : 0;
}

uint8_t espnow_uart_get_power_qdbm(void)
{
	int8_t qdbm = 0;

	if (esp_wifi_get_max_tx_power(&qdbm) != ESP_OK || qdbm < 0) {
		return 0;
	}
	return (uint8_t)qdbm;
}

void espnow_uart_set_rate(enum app_enow_rate mode)
{
	rate_mode = mode;
	atomic_set(&rate_req, rate_auto);
	post_cmd(CMD_RATE);
}

uint8_t espnow_uart_get_channel(void)
{
	return active_channel;
}

int espnow_uart_submit_passkey(uint32_t passkey)
{
	if (pin_mode != WUART_PIN_ENTRY) {
		return -EINVAL;
	}
	atomic_set(&cmd_passkey, (atomic_val_t)(passkey % 1000000U));
	post_cmd(CMD_PASSKEY);
	return 0;
}

void espnow_uart_cancel_passkey(void)
{
	post_cmd(CMD_CANCEL);
}
