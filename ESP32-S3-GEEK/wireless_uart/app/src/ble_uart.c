#include "ble_uart.h"
#include "uart_bridge.h"

#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(ble_uart, LOG_LEVEL_INF);

/* Application-level ARQ framing (checksum + sequence + ACK/resend) */
#define WUART_PKT_MAGIC 0xA5U
#define WUART_PKT_DATA 0x01U
#define WUART_PKT_ACK 0x02U
#define WUART_PKT_FEC 0x03U
#define WUART_FLAG_ACK 0x80U
#define WUART_HDR_SIZE 8U
#define WUART_FEC_META_SIZE 3U
#define WUART_FEC_MAX_N 10U
#define WUART_TX_WIN_MAX 12U
#define WUART_TX_WIN_DEFAULT 12U
#define WUART_FEC_RX_SLOTS (WUART_TX_WIN_MAX + WUART_FEC_MAX_N + 2U)
#define WUART_ACK_DELAY_MS 2U
#define WUART_FEC_FLUSH_MS 20U
#define WUART_PKT_MAX 244U
#define WUART_RETX_CI_MULT 4U
#define WUART_RETX_MIN_MS 120U
#define WUART_RETX_MAX_MS 400U
#define WUART_MAX_RETRIES 30U
#define WUART_ADAPT_DOWN_COOLDOWN_MS 10000
#define WUART_ADAPT_UP_COOLDOWN_MS 30000

static const struct bt_le_conn_param fast_conn_param =
	BT_LE_CONN_PARAM_INIT(6, 12, 0, 400); /* 7.5 - 15 ms */

static const uint16_t pkt_size_tiers[] = {
	232U, /* Tier 0: Full MTU payload (green) */
	180U, /* Tier 1: Lightly reduced payload */
	128U, /* Tier 2: Medium payload (yellow) */
	64U,  /* Tier 3: Small payload for noisy 2.4 GHz (red) */
};

static const uint8_t fec_tiers[] = {
	0U,  /* FEC OFF */
	10U, /* 1 parity per 10 data packets */
	6U,  /* 1 parity per 6 data packets */
	4U,  /* 1 parity per 4 data packets */
};

struct wuart_tx_slot {
	bool active;
	uint16_t seq;
	uint16_t len;
	uint8_t retries;
	uint8_t buf[WUART_PKT_MAX];
};

struct wuart_fec_rx_slot {
	bool valid;
	bool delivered;
	uint16_t seq;
	uint16_t len;
	uint8_t data[WUART_PKT_MAX - WUART_HDR_SIZE];
};

static K_MUTEX_DEFINE(arq_lock);
static K_MUTEX_DEFINE(requeue_lock);
static struct wuart_tx_slot tx_win[WUART_TX_WIN_MAX];
static struct wuart_fec_rx_slot fec_rx_ring[WUART_FEC_RX_SLOTS];
static uint8_t tx_head;
static uint8_t tx_tail;
static uint8_t tx_inflight;
static uint8_t tx_win_limit = WUART_TX_WIN_DEFAULT;
static uint16_t tx_seq;
static uint16_t rx_expected_seq;
static bool rx_has_ack;
static bool ack_pending;
static uint16_t ack_pending_seq;
static uint8_t ack_unacked_cnt;
static uint32_t tx_pkt_total;
static uint32_t tx_retx_total;
static uint16_t conn_interval_ms = 15U;
static uint8_t pkt_tier;
static uint8_t fec_tier;
static uint8_t fec_tx_n;
static uint8_t fec_tx_cnt;
static uint16_t fec_tx_base_seq;
static uint16_t fec_tx_max_len;
static uint16_t fec_tx_xor_len;
static uint8_t fec_tx_buf[WUART_PKT_MAX - WUART_HDR_SIZE];
static uint8_t adapt_retry_hi = 15U;
static uint8_t adapt_retry_lo = 2U;
static int64_t last_adapt_ms;
static uint32_t last_adapt_retx;
static struct k_work_delayable retx_work;
static struct k_work_delayable ack_work;
static struct k_work_delayable fec_flush_work;
static struct k_work_delayable requeue_work;
RING_BUF_DECLARE(unacked_requeue_rb, WUART_TX_WIN_MAX * (WUART_PKT_MAX - WUART_HDR_SIZE));
static enum app_ble_role active_role;
static struct bt_conn *active_conn;

static uint32_t get_retx_timeout_ms(void)
{
	uint32_t ms = (uint32_t)conn_interval_ms * WUART_RETX_CI_MULT;

	if (ms < WUART_RETX_MIN_MS) {
		return WUART_RETX_MIN_MS;
	}
	if (ms > WUART_RETX_MAX_MS) {
		return WUART_RETX_MAX_MS;
	}
	return ms;
}

void ble_uart_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct)
{
	if (!active_conn) {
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

	if (fast_loss_pct >= hi) {
		if (retx <= last_adapt_retx ||
		    now - last_adapt_ms < WUART_ADAPT_DOWN_COOLDOWN_MS) {
			return;
		}
		if (cur_fec < ARRAY_SIZE(fec_tiers) - 1U) {
			next_fec = cur_fec + 1U;
		} else if (cur_pkt < ARRAY_SIZE(pkt_size_tiers) - 1U) {
			next_pkt = cur_pkt + 1U;
			next_fec = 1U; /* Keep light FEC (N=10) when stepping down packet size */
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
			next_fec = 2U; /* Start larger packet size with FEC N=6 */
		}
	}

	if (next_fec != cur_fec) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		fec_tier = next_fec;
		k_mutex_unlock(&arq_lock);

		last_adapt_ms = now;
		last_adapt_retx = retx;
		LOG_INF("BLE FEC %s -> N=%u (loss=%u%%)",
			next_fec > cur_fec ? "enabled/tightened" : "relaxed",
			fec_tiers[next_fec], trigger_loss);
	}

	if (next_pkt != cur_pkt) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		pkt_tier = next_pkt;
		k_mutex_unlock(&arq_lock);

		last_adapt_ms = now;
		last_adapt_retx = retx;
		LOG_INF("BLE pkt size %s -> tier %u (%u B, loss=%u%%)",
			next_pkt > cur_pkt ? "decreased" : "increased",
			next_pkt, pkt_size_tiers[next_pkt], trigger_loss);
	}
}

static ble_uart_rx_cb_t app_rx_cb;
static bool nus_notif_enabled;
static bool pairing_open;
static struct k_work_delayable pairing_timeout_work;
static struct k_work restart_role_work;

/* Central GATT discovery state */
static struct bt_uuid_128 nus_srv_uuid = BT_UUID_INIT_128(BT_UUID_NUS_SRV_VAL);
static struct bt_uuid_128 nus_rx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_RX_CHAR_VAL);
static struct bt_uuid_128 nus_tx_uuid = BT_UUID_INIT_128(BT_UUID_NUS_TX_CHAR_VAL);
static struct bt_uuid_16 ccc_uuid = BT_UUID_INIT_16(BT_UUID_GATT_CCC_VAL);

static struct bt_gatt_discover_params discover_params;
static struct bt_gatt_subscribe_params subscribe_params;
static struct bt_gatt_exchange_params mtu_params;
static uint16_t nus_rx_handle;
static uint16_t nus_tx_handle;
static uint16_t nus_srv_end_handle;
static bool central_ready;

static const struct bt_data ad_data[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SRV_VAL),
};

struct bond_lookup_ctx {
	bool found;
	bt_addr_le_t addr;
};

static void bond_lookup_cb(const struct bt_bond_info *info, void *user_data)
{
	struct bond_lookup_ctx *ctx = user_data;

	if (!ctx->found) {
		ctx->found = true;
		bt_addr_le_copy(&ctx->addr, &info->addr);
	}
}

static bool get_first_bond(bt_addr_le_t *out_addr)
{
	struct bond_lookup_ctx ctx = {.found = false};

	bt_foreach_bond(BT_ID_DEFAULT, bond_lookup_cb, &ctx);
	if (ctx.found && out_addr) {
		bt_addr_le_copy(out_addr, &ctx.addr);
	}
	return ctx.found;
}

static void start_peripheral_adv(void)
{
	int err;
	const char *name = bt_get_name();
	struct bt_data sd[] = {
		BT_DATA(BT_DATA_NAME_COMPLETE, name, strlen(name)),
	};

	err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad_data, ARRAY_SIZE(ad_data),
			      sd, ARRAY_SIZE(sd));
	if (err && err != -EALREADY) {
		LOG_ERR("Peripheral advertising start failed: %d", err);
	} else if (err == 0) {
		LOG_INF("Peripheral advertising started (%s)", name);
	}
}

/* Central scan & GATT discovery */
static void start_central_scan(void);

static void central_subscribe_cb(struct bt_conn *conn, uint8_t err,
				 struct bt_gatt_subscribe_params *params)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(params);

	if (err) {
		LOG_ERR("Central: CCCD subscribe failed (err %u)", err);
		central_ready = false;
	} else {
		central_ready = true;
		LOG_INF("Central: CCCD subscribe confirmed, ready for RX/TX");
		if (!ring_buf_is_empty(&unacked_requeue_rb)) {
			k_work_reschedule(&requeue_work, K_NO_WAIT);
		}
	}
}

static int ble_raw_send(const uint8_t *data, size_t len)
{
	if (!active_conn || !data || len == 0) {
		return -ENOTCONN;
	}

	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		if (!nus_notif_enabled) {
			return -EACCES;
		}
		return bt_nus_send(active_conn, data, (uint16_t)len);
	}

	if (!central_ready || nus_rx_handle == 0) {
		return -ENOTCONN;
	}

	return bt_gatt_write_without_response(active_conn, nus_rx_handle,
					      data, (uint16_t)len, false);
}

static uint16_t wuart_crc16(uint8_t type, uint16_t seq, uint16_t ack_seq,
			    const uint8_t *payload, size_t len)
{
	uint8_t hdr_tail[5];

	hdr_tail[0] = type;
	sys_put_le16(seq, &hdr_tail[1]);
	sys_put_le16(ack_seq, &hdr_tail[3]);

	uint16_t crc = crc16_ccitt(0xFFFFU, hdr_tail, sizeof(hdr_tail));

	if (payload && len > 0) {
		crc = crc16_ccitt(crc, payload, len);
	}
	return crc;
}

static size_t wuart_build_pkt(uint8_t *out, uint8_t type, uint16_t seq,
			      uint16_t ack_seq, const uint8_t *payload, size_t len)
{
	uint16_t crc = wuart_crc16(type, seq, ack_seq, payload, len);

	out[0] = WUART_PKT_MAGIC;
	out[1] = type;
	sys_put_le16(seq, &out[2]);
	sys_put_le16(ack_seq, &out[4]);
	sys_put_le16(crc, &out[6]);
	if (payload && len > 0) {
		memcpy(&out[WUART_HDR_SIZE], payload, len);
	}
	return WUART_HDR_SIZE + len;
}

static int send_ack_pkt(uint16_t seq)
{
	uint8_t ack[WUART_HDR_SIZE];

	wuart_build_pkt(ack, WUART_PKT_ACK, seq, seq, NULL, 0);
	int err = ble_raw_send(ack, sizeof(ack));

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

	if (!active_conn) {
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
			k_work_schedule(&ack_work, K_MSEC(2));
		}
	}
}

static void arq_reset(void)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	for (uint8_t idx = 0; idx < WUART_TX_WIN_MAX; idx++) {
		uint8_t slot_idx = (tx_head + idx) % WUART_TX_WIN_MAX;
		struct wuart_tx_slot *s = &tx_win[slot_idx];

		if (s->active && s->len > WUART_HDR_SIZE) {
			k_mutex_lock(&requeue_lock, K_FOREVER);
			uint32_t saved = ring_buf_put(&unacked_requeue_rb,
						      s->buf + WUART_HDR_SIZE,
						      s->len - WUART_HDR_SIZE);
			k_mutex_unlock(&requeue_lock);
			if (saved < (uint32_t)(s->len - WUART_HDR_SIZE)) {
				LOG_WRN("Requeue buffer full, dropped %u B",
					(unsigned)((s->len - WUART_HDR_SIZE) - saved));
			}
		}
	}
	memset(tx_win, 0, sizeof(tx_win));
	memset(fec_rx_ring, 0, sizeof(fec_rx_ring));
	tx_head = 0;
	tx_tail = 0;
	tx_inflight = 0;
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
}

static bool fec_prepare_pkt_locked(uint8_t *fec_pkt, size_t *fec_pkt_len,
				   bool *fec_piggy, uint16_t *fec_piggy_ack)
{
	if (fec_tx_cnt < 2U ||
	    (WUART_HDR_SIZE + WUART_FEC_META_SIZE + fec_tx_max_len) > WUART_PKT_MAX) {
		return false;
	}

	uint8_t fec_payload[WUART_FEC_META_SIZE + (WUART_PKT_MAX - WUART_HDR_SIZE)];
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

	*fec_pkt_len = wuart_build_pkt(fec_pkt, ftype, fec_tx_base_seq,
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

	int ferr = ble_raw_send(fec_pkt, fec_pkt_len);

	if ((ferr == -ENOMEM || ferr == -EAGAIN) && fec_piggy) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		if (!ack_pending) {
			ack_pending = true;
			ack_pending_seq = fec_piggy_ack;
		}
		k_mutex_unlock(&arq_lock);
		k_work_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
	}
}

static void fec_flush_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint8_t fec_pkt[WUART_PKT_MAX];
	size_t fec_pkt_len = 0;
	bool fec_piggy = false;
	uint16_t fec_piggy_ack = 0;
	bool send_fec = false;

	if (!active_conn) {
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

	uint8_t copy_buf[WUART_PKT_MAX];
	uint16_t copy_len = 0;
	uint16_t copy_seq = 0;
	bool has_pending = false;
	bool give_up = false;

	if (!active_conn) {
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
			uint16_t crc = wuart_crc16(pkt_type, copy_seq, piggy_ack,
						   copy_buf + WUART_HDR_SIZE,
						   copy_len - WUART_HDR_SIZE);
			sys_put_le16(crc, &copy_buf[6]);
		}
		has_pending = true;
		k_mutex_unlock(&arq_lock);

		if (piggybacked) {
			k_work_cancel_delayable(&ack_work);
		}

		int err = ble_raw_send(copy_buf, copy_len);

		if (err == -ENOMEM || err == -EAGAIN) {
			if (piggybacked) {
				k_mutex_lock(&arq_lock, K_FOREVER);
				if (!ack_pending) {
					ack_pending = true;
					ack_pending_seq = piggy_ack;
				}
				k_mutex_unlock(&arq_lock);
				k_work_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
			}
			break;
		}
		LOG_WRN("ARQ resend seq=%u (%u B, err=%d)", copy_seq, copy_len, err);
		break;
	}

	if (give_up) {
		struct bt_conn *conn = active_conn;

		arq_reset();
		if (conn) {
			bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		}
		return;
	}

	if (has_pending && active_conn) {
		k_work_reschedule(&retx_work, K_MSEC(get_retx_timeout_ms()));
	}
}

static void handle_ble_rx_frame(const uint8_t *raw, size_t raw_len)
{
	if (!raw || raw_len < WUART_HDR_SIZE || raw[0] != WUART_PKT_MAGIC) {
		LOG_WRN("Dropped invalid BLE frame (len=%zu)", raw_len);
		return;
	}

	uint8_t type = raw[1];
	uint16_t seq = sys_get_le16(&raw[2]);
	uint16_t pkt_ack_seq = sys_get_le16(&raw[4]);
	uint16_t rx_crc = sys_get_le16(&raw[6]);
	const uint8_t *payload = raw + WUART_HDR_SIZE;
	size_t payload_len = raw_len - WUART_HDR_SIZE;
	uint16_t calc_crc = wuart_crc16(type, seq, pkt_ack_seq, payload, payload_len);

	if (rx_crc != calc_crc) {
		LOG_WRN("BLE CRC mismatch (seq=%u, rx=0x%04x, calc=0x%04x)",
			seq, rx_crc, calc_crc);
		return;
	}

	uint8_t base_type = type & ~WUART_FLAG_ACK;

	if (base_type == WUART_PKT_ACK || (type & WUART_FLAG_ACK)) {
		uint16_t acked = (base_type == WUART_PKT_ACK) ? seq : pkt_ack_seq;
		bool more_pending = false;

		k_mutex_lock(&arq_lock, K_FOREVER);
		while (tx_win[tx_head].active &&
		       (int16_t)(acked - tx_win[tx_head].seq) >= 0) {
			tx_win[tx_head].active = false;
			tx_head = (tx_head + 1U) % WUART_TX_WIN_MAX;
			if (tx_inflight > 0U) {
				tx_inflight--;
			}
		}
		more_pending = tx_win[tx_head].active;
		k_mutex_unlock(&arq_lock);

		if (more_pending) {
			k_work_reschedule(&retx_work, K_MSEC(get_retx_timeout_ms()));
		} else {
			k_work_cancel_delayable(&retx_work);
		}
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

			if (missing_cnt == 1U && missing_seq == rx_expected_seq &&
			    rec_len <= sizeof(fec_rx_ring[0].data) &&
			    fec_len >= rec_len &&
			    (rec_len == 0U || uart_bridge_tx_space() >= rec_len)) {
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
					uint16_t n = (src->len < rec_len) ? src->len : rec_len;

					for (uint16_t j = 0; j < n; j++) {
						dst->data[j] ^= src->data[j];
					}
				}
				dst->valid = true;
				dst->delivered = false;
				dst->seq = missing_seq;
				dst->len = rec_len;
				LOG_DBG("FEC recovered seq=%u (%u B)", missing_seq, rec_len);
			}
			k_mutex_unlock(&arq_lock);
		}
	} else if (base_type == WUART_PKT_DATA) {
		k_mutex_lock(&arq_lock, K_FOREVER);
		int16_t diff = (int16_t)(seq - rx_expected_seq);

		if (diff == 0) {
			if (payload_len == 0U || uart_bridge_tx_space() >= payload_len) {
				struct wuart_fec_rx_slot *slot =
					&fec_rx_ring[seq % WUART_FEC_RX_SLOTS];

				slot->valid = true;
				slot->delivered = false;
				slot->seq = seq;
				slot->len = (uint16_t)payload_len;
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
				slot->len = (uint16_t)payload_len;
				if (payload_len > 0U) {
					memcpy(slot->data, payload, payload_len);
				}
			}
		}
		k_mutex_unlock(&arq_lock);
	} else {
		return;
	}

	uint8_t deliv_buf[WUART_PKT_MAX - WUART_HDR_SIZE];
	bool send_ack_now = false;
	bool schedule_ack = false;
	uint16_t ack_seq = 0;
	bool delivered_any = false;

	while (true) {
		uint16_t deliv_len = 0;
		bool has_deliv = false;

		k_mutex_lock(&arq_lock, K_FOREVER);
		struct wuart_fec_rx_slot *slot =
			&fec_rx_ring[rx_expected_seq % WUART_FEC_RX_SLOTS];

		if (slot->valid && !slot->delivered && slot->seq == rx_expected_seq) {
			if (slot->len > 0U && uart_bridge_tx_space() < slot->len) {
				k_mutex_unlock(&arq_lock);
				break;
			}
			deliv_len = slot->len;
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
			if (!delivered_any && rx_has_ack && base_type == WUART_PKT_DATA) {
				ack_seq = (uint16_t)(rx_expected_seq - 1U);
				ack_pending = false;
				ack_unacked_cnt = 0;
				send_ack_now = true;
			}
			k_mutex_unlock(&arq_lock);
			break;
		}
		k_mutex_unlock(&arq_lock);

		if (has_deliv && app_rx_cb && deliv_len > 0U) {
			app_rx_cb(deliv_buf, deliv_len);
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
			k_work_schedule(&ack_work, K_MSEC(2));
		}
	} else if (schedule_ack) {
		k_work_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
	}
}

static uint8_t central_notify_cb(struct bt_conn *conn,
				 struct bt_gatt_subscribe_params *params,
				 const void *data, uint16_t length)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(params);

	if (!data) {
		LOG_INF("Central: NUS TX notifications unsubscribed");
		params->value_handle = 0;
		central_ready = false;
		return BT_GATT_ITER_STOP;
	}

	if (app_config_traffic_log_enabled()) {
		LOG_INF("BLE RX (Central): %u B", length);
	}
	if (length > 0) {
		handle_ble_rx_frame(data, length);
	}

	return BT_GATT_ITER_CONTINUE;
}

static uint8_t discover_func(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *params)
{
	int err;

	if (!attr) {
		if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC && nus_tx_handle != 0) {
			LOG_INF("Discovered NUS handles (rx=0x%04x, tx=0x%04x), finding CCCD...",
				nus_rx_handle, nus_tx_handle);
			discover_params.uuid = &ccc_uuid.uuid;
			discover_params.start_handle = nus_tx_handle + 1;
			discover_params.end_handle = nus_srv_end_handle;
			discover_params.type = BT_GATT_DISCOVER_DESCRIPTOR;

			err = bt_gatt_discover(conn, &discover_params);
			if (err) {
				LOG_ERR("Discover NUS TX CCCD failed: %d", err);
			}
			return BT_GATT_ITER_STOP;
		}

		LOG_INF("GATT discovery complete (rx=0x%04x, tx=0x%04x)",
			nus_rx_handle, nus_tx_handle);
		memset(params, 0, sizeof(*params));
		return BT_GATT_ITER_STOP;
	}

	if (params->type == BT_GATT_DISCOVER_PRIMARY) {
		const struct bt_gatt_service_val *srv = attr->user_data;

		nus_srv_end_handle = srv->end_handle;
		LOG_INF("Found NUS service (handles 0x%04x..0x%04x)",
			attr->handle, nus_srv_end_handle);

		discover_params.uuid = NULL;
		discover_params.start_handle = attr->handle + 1;
		discover_params.end_handle = nus_srv_end_handle;
		discover_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
			LOG_ERR("Discover NUS characteristics failed: %d", err);
		}
		return BT_GATT_ITER_STOP;
	}

	if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
		const struct bt_gatt_chrc *chrc = attr->user_data;

		if (bt_uuid_cmp(chrc->uuid, &nus_rx_uuid.uuid) == 0) {
			nus_rx_handle = chrc->value_handle;
			LOG_INF("Found NUS RX handle: 0x%04x", nus_rx_handle);
		} else if (bt_uuid_cmp(chrc->uuid, &nus_tx_uuid.uuid) == 0) {
			nus_tx_handle = chrc->value_handle;
			LOG_INF("Found NUS TX handle: 0x%04x", nus_tx_handle);
		}
		return BT_GATT_ITER_CONTINUE;
	}

	if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) {
		memset(&subscribe_params, 0, sizeof(subscribe_params));
		subscribe_params.notify = central_notify_cb;
		subscribe_params.subscribe = central_subscribe_cb;
		subscribe_params.value = BT_GATT_CCC_NOTIFY;
		subscribe_params.value_handle = nus_tx_handle;
		subscribe_params.ccc_handle = attr->handle;

		err = bt_gatt_subscribe(conn, &subscribe_params);
		if (err && err != -EALREADY) {
			LOG_ERR("Subscribe to NUS TX failed: %d", err);
		} else {
			central_ready = true;
			LOG_INF("Central subscribed to NUS TX (cccd=0x%04x)", attr->handle);
			if (!ring_buf_is_empty(&unacked_requeue_rb)) {
				k_work_reschedule(&requeue_work, K_NO_WAIT);
			}
		}
		return BT_GATT_ITER_STOP;
	}

	return BT_GATT_ITER_STOP;
}

static void start_gatt_discovery(struct bt_conn *conn)
{
	int err;

	nus_rx_handle = 0;
	nus_tx_handle = 0;
	central_ready = false;

	memset(&discover_params, 0, sizeof(discover_params));
	discover_params.uuid = &nus_srv_uuid.uuid;
	discover_params.func = discover_func;
	discover_params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	discover_params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	discover_params.type = BT_GATT_DISCOVER_PRIMARY;

	err = bt_gatt_discover(conn, &discover_params);
	if (err) {
		LOG_ERR("bt_gatt_discover failed: %d", err);
	}
}

static void mtu_exchange_cb(struct bt_conn *conn, uint8_t err,
			    struct bt_gatt_exchange_params *params)
{
	ARG_UNUSED(params);

	if (err) {
		LOG_WRN("MTU exchange failed (err %u)", err);
	} else {
		LOG_INF("MTU updated: %u bytes", bt_gatt_get_mtu(conn));
	}
	start_gatt_discovery(conn);
}

static bool ad_has_nus_uuid(struct bt_data *data, void *user_data)
{
	bool *matched = user_data;

	if (data->type == BT_DATA_UUID128_ALL || data->type == BT_DATA_UUID128_SOME) {
		for (size_t i = 0; i + 16 <= data->data_len; i += 16) {
			struct bt_uuid_128 adv_uuid;

			if (bt_uuid_create(&adv_uuid.uuid, &data->data[i], 16) &&
			    bt_uuid_cmp(&adv_uuid.uuid, &nus_srv_uuid.uuid) == 0) {
				*matched = true;
				return false;
			}
		}
	}

	return true;
}

static void scan_cb(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
		    struct net_buf_simple *ad)
{
	bt_addr_le_t bonded_addr;
	bool has_bond = get_first_bond(&bonded_addr);
	bool uuid_match = false;
	char addr_str[BT_ADDR_LE_STR_LEN];

	if (active_conn) {
		return;
	}

	if (type != BT_GAP_ADV_TYPE_ADV_IND &&
	    type != BT_GAP_ADV_TYPE_ADV_DIRECT_IND &&
	    type != BT_GAP_ADV_TYPE_SCAN_RSP) {
		return;
	}

	bt_data_parse(ad, ad_has_nus_uuid, &uuid_match);
	if (!uuid_match) {
		return;
	}

	if (has_bond && !pairing_open && bt_addr_le_cmp(addr, &bonded_addr) != 0) {
		return;
	}

	bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
	LOG_INF("Found NUS peer %s (RSSI %d), connecting...", addr_str, rssi);

	int err = bt_le_scan_stop();

	if (err) {
		LOG_WRN("bt_le_scan_stop failed: %d", err);
	}

	err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN,
				&fast_conn_param, &active_conn);
	if (err) {
		LOG_ERR("bt_conn_le_create failed: %d", err);
		k_work_submit(&restart_role_work);
	}
}

static void start_central_scan(void)
{
	int err = bt_le_scan_start(BT_LE_SCAN_ACTIVE, scan_cb);

	if (err && err != -EALREADY) {
		LOG_ERR("Central scan start failed: %d", err);
	} else if (err == 0) {
		LOG_INF("Central scanning for NUS peer...");
	}
}

static void restart_role_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (active_conn) {
		return;
	}

	if (active_role == APP_BLE_ROLE_CENTRAL) {
		start_central_scan();
	} else {
		start_peripheral_adv();
	}
}

/* Peripheral NUS callbacks */
static void nus_notif_enabled_cb(bool enabled, void *ctx)
{
	ARG_UNUSED(ctx);
	nus_notif_enabled = enabled;
	LOG_INF("Peripheral: NUS notifications %s", enabled ? "enabled" : "disabled");
	if (enabled && !ring_buf_is_empty(&unacked_requeue_rb)) {
		k_work_reschedule(&requeue_work, K_NO_WAIT);
	}
}

static void nus_received_cb(struct bt_conn *conn, const void *data, uint16_t len, void *ctx)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(ctx);

	if (app_config_traffic_log_enabled()) {
		LOG_INF("BLE RX (Periph): %u B", len);
	}
	if (len > 0) {
		handle_ble_rx_frame(data, len);
	}
}

static struct bt_nus_cb nus_callbacks = {
	.notif_enabled = nus_notif_enabled_cb,
	.received = nus_received_cb,
};

/* Connection & Just Works SMP callbacks */
static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	char addr_str[BT_ADDR_LE_STR_LEN];
	const bt_addr_le_t *peer = bt_conn_get_dst(conn);

	bt_addr_le_to_str(peer, addr_str, sizeof(addr_str));

	if (err) {
		LOG_ERR("Connection failed (%s, err %u)", addr_str, err);
		if (active_conn) {
			bt_conn_unref(active_conn);
			active_conn = NULL;
		}
		k_work_submit(&restart_role_work);
		return;
	}

	if (!active_conn) {
		active_conn = bt_conn_ref(conn);
	}

	/* Enforce bonded-only connections when pairing window is closed */
	bt_addr_le_t bonded_addr;
	if (get_first_bond(&bonded_addr) && !pairing_open &&
	    bt_addr_le_cmp(peer, &bonded_addr) != 0) {
		LOG_WRN("Rejecting unbonded peer %s (pairing window closed)", addr_str);
		bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
		return;
	}

	LOG_INF("BLE connected: %s", addr_str);
	arq_reset();
	pkt_tier = 0;
	last_adapt_ms = k_uptime_get();

	struct bt_conn_info info;

	if (bt_conn_get_info(conn, &info) == 0 && info.type == BT_CONN_TYPE_LE) {
		conn_interval_ms = (uint16_t)(info.le.interval_us / 1000U);
		LOG_INF("BLE conn interval: %u ms (retx=%u ms)",
			conn_interval_ms, get_retx_timeout_ms());
	}

	if (active_role == APP_BLE_ROLE_CENTRAL) {
		int sec_err = bt_conn_set_security(conn, BT_SECURITY_L2);

		if (sec_err) {
			LOG_WRN("bt_conn_set_security failed: %d", sec_err);
		}

		mtu_params.func = mtu_exchange_cb;
		if (bt_gatt_exchange_mtu(conn, &mtu_params) != 0) {
			start_gatt_discovery(conn);
		}
	}
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	LOG_INF("BLE disconnected: %s (reason 0x%02x)", addr_str, reason);

	if (active_conn) {
		bt_conn_unref(active_conn);
		active_conn = NULL;
	}

	nus_notif_enabled = false;
	central_ready = false;
	nus_rx_handle = 0;
	nus_tx_handle = 0;
	arq_reset();

	k_work_submit(&restart_role_work);
}

static void security_changed_cb(struct bt_conn *conn, bt_security_t level,
				enum bt_security_err err)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	if (err) {
		LOG_WRN("Security failed for %s: level %u, err %d", addr_str, level, err);
	} else {
		LOG_INF("Security changed for %s: level %u", addr_str, level);
	}
}

static void le_param_updated_cb(struct bt_conn *conn, uint16_t interval,
				 uint16_t latency, uint16_t timeout)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(latency);
	ARG_UNUSED(timeout);

	conn_interval_ms = (uint16_t)((interval * 5U) / 4U);
	LOG_INF("BLE conn interval updated: %u ms (retx=%u ms)",
		conn_interval_ms, get_retx_timeout_ms());
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
	.security_changed = security_changed_cb,
	.le_param_updated = le_param_updated_cb,
};

static void auth_cancel_cb(struct bt_conn *conn)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	LOG_WRN("Pairing cancelled: %s", addr_str);
}

/* Leaving passkey callbacks NULL enforces Just Works pairing */
static struct bt_conn_auth_cb auth_callbacks = {
	.cancel = auth_cancel_cb,
};

static void pairing_complete_cb(struct bt_conn *conn, bool bonded)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	LOG_INF("Just Works pairing complete: %s (bonded=%s)",
		addr_str, bonded ? "yes" : "no");
	pairing_open = false;
	k_work_cancel_delayable(&pairing_timeout_work);
}

static void pairing_failed_cb(struct bt_conn *conn, enum bt_security_err reason)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	LOG_WRN("Pairing failed for %s (reason %d)", addr_str, reason);
}

static struct bt_conn_auth_info_cb auth_info_callbacks = {
	.pairing_complete = pairing_complete_cb,
	.pairing_failed = pairing_failed_cb,
};

static void pairing_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	pairing_open = false;
	LOG_INF("BLE pairing window closed");
}

static void requeue_work_handler(struct k_work *work);

int ble_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb)
{
	int err;

	active_role = role;
	app_rx_cb = rx_cb;

	k_work_init(&restart_role_work, restart_role_handler);
	k_work_init_delayable(&pairing_timeout_work, pairing_timeout_handler);
	k_work_init_delayable(&retx_work, retx_work_handler);
	k_work_init_delayable(&ack_work, ack_work_handler);
	k_work_init_delayable(&fec_flush_work, fec_flush_work_handler);
	k_work_init_delayable(&requeue_work, requeue_work_handler);

	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		err = bt_nus_cb_register(&nus_callbacks, NULL);
		if (err) {
			LOG_ERR("bt_nus_cb_register failed: %d", err);
			return err;
		}
	}

	err = bt_conn_auth_cb_register(&auth_callbacks);
	if (err) {
		LOG_ERR("bt_conn_auth_cb_register failed: %d", err);
		return err;
	}

	err = bt_conn_auth_info_cb_register(&auth_info_callbacks);
	if (err) {
		LOG_ERR("bt_conn_auth_info_cb_register failed: %d", err);
		return err;
	}

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("bt_enable failed: %d", err);
		return err;
	}

	if (IS_ENABLED(CONFIG_BT_SETTINGS)) {
		settings_load_subtree("bt");
	}

	if (device_name && device_name[0] != '\0') {
		bt_set_name(device_name);
	}

	if (active_role == APP_BLE_ROLE_CENTRAL) {
		start_central_scan();
	} else {
		start_peripheral_adv();
	}

	LOG_INF("BLE UART initialized in %s mode (Just Works)",
		active_role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral");
	return 0;
}

static int ble_uart_send_one(const uint8_t *data, size_t len)
{
	uint8_t pkt[WUART_PKT_MAX];
	size_t pkt_len;
	uint16_t seq;
	int err;

	if (!active_conn || !data || len == 0) {
		return -ENOTCONN;
	}
	if (active_role == APP_BLE_ROLE_PERIPHERAL && !nus_notif_enabled) {
		LOG_WRN("BLE TX (Periph) skipped: notifications disabled");
		return -EACCES;
	}
	if (active_role == APP_BLE_ROLE_CENTRAL && (!central_ready || nus_rx_handle == 0)) {
		LOG_WRN("BLE TX (Central) skipped: not ready");
		return -ENOTCONN;
	}
	if (len > WUART_PKT_MAX - WUART_HDR_SIZE) {
		return -EMSGSIZE;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (tx_inflight >= tx_win_limit || tx_win[tx_tail].active) {
		k_mutex_unlock(&arq_lock);
		return -EAGAIN;
	}
	seq = tx_seq;
	uint8_t pkt_type = WUART_PKT_DATA;
	uint16_t piggy_ack = 0;
	bool piggybacked = false;

	if (ack_pending) {
		pkt_type |= WUART_FLAG_ACK;
		piggy_ack = ack_pending_seq;
		ack_pending = false;
		ack_unacked_cnt = 0;
		piggybacked = true;
	}
	pkt_len = wuart_build_pkt(pkt, pkt_type, seq, piggy_ack, data, len);
	k_mutex_unlock(&arq_lock);

	if (piggybacked) {
		k_work_cancel_delayable(&ack_work);
	}

	err = ble_raw_send(pkt, pkt_len);
	if (err) {
		if (piggybacked) {
			k_mutex_lock(&arq_lock, K_FOREVER);
			if (!ack_pending) {
				ack_pending = true;
				ack_pending_seq = piggy_ack;
			}
			k_mutex_unlock(&arq_lock);
			k_work_schedule(&ack_work, K_MSEC(WUART_ACK_DELAY_MS));
		}
		if (app_config_traffic_log_enabled() || (err != -ENOMEM && err != -EAGAIN)) {
			LOG_INF("BLE TX (%s): %zu B (err=%d)",
				active_role == APP_BLE_ROLE_PERIPHERAL ? "Periph->Central" : "Central->Periph",
				len, err);
		}
		return err;
	}

	bool send_fec = false;
	bool schedule_fec_flush = false;
	uint8_t fec_pkt[WUART_PKT_MAX];
	size_t fec_pkt_len = 0;
	bool fec_piggy = false;
	uint16_t fec_piggy_ack = 0;

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (!tx_win[tx_tail].active && seq == tx_seq) {
		tx_win[tx_tail].active = true;
		tx_win[tx_tail].seq = seq;
		tx_win[tx_tail].len = (uint16_t)pkt_len;
		tx_win[tx_tail].retries = 0;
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
			fec_tx_xor_len ^= (uint16_t)len;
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
	k_mutex_unlock(&arq_lock);

	if (send_fec) {
		k_work_cancel_delayable(&fec_flush_work);
		fec_send_pkt(fec_pkt, fec_pkt_len, fec_piggy, fec_piggy_ack);
	} else if (schedule_fec_flush) {
		k_work_reschedule(&fec_flush_work, K_MSEC(WUART_FEC_FLUSH_MS));
	}

	k_work_reschedule(&retx_work, K_MSEC(get_retx_timeout_ms()));

	if (app_config_traffic_log_enabled()) {
		LOG_INF("BLE TX (%s): seq=%u %zu B",
			active_role == APP_BLE_ROLE_PERIPHERAL ? "Periph->Central" : "Central->Periph",
			seq, len);
	}
	return 0;
}

static void requeue_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint8_t tmp[WUART_PKT_MAX - WUART_HDR_SIZE];

	while (active_conn) {
		size_t max_chunk = ble_uart_max_payload();

		if (max_chunk == 0U || max_chunk > sizeof(tmp)) {
			max_chunk = sizeof(tmp);
		}

		k_mutex_lock(&requeue_lock, K_FOREVER);
		uint32_t n = ring_buf_peek(&unacked_requeue_rb, tmp, max_chunk);
		k_mutex_unlock(&requeue_lock);

		if (n == 0U) {
			break;
		}

		int err = ble_uart_send_one(tmp, n);

		if (err == 0) {
			k_mutex_lock(&requeue_lock, K_FOREVER);
			ring_buf_get(&unacked_requeue_rb, tmp, n);
			k_mutex_unlock(&requeue_lock);
			continue;
		}

		if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS ||
		    err == -ENOTCONN || err == -EACCES) {
			k_work_reschedule(&requeue_work, K_MSEC(5));
		}
		break;
	}
}

int ble_uart_send(const uint8_t *data, size_t len)
{
	if (!active_conn || !data || len == 0) {
		return -ENOTCONN;
	}
	if (active_role == APP_BLE_ROLE_PERIPHERAL && !nus_notif_enabled) {
		return -EACCES;
	}
	if (active_role == APP_BLE_ROLE_CENTRAL && (!central_ready || nus_rx_handle == 0)) {
		return -ENOTCONN;
	}

	k_mutex_lock(&requeue_lock, K_FOREVER);
	bool has_requeue = !ring_buf_is_empty(&unacked_requeue_rb);
	k_mutex_unlock(&requeue_lock);

	if (has_requeue) {
		k_work_reschedule(&requeue_work, K_NO_WAIT);
		return -EAGAIN;
	}

	return ble_uart_send_one(data, len);
}

void ble_uart_start_pairing(void)
{
	pairing_open = true;
	k_work_reschedule(&pairing_timeout_work,
			  K_SECONDS(CONFIG_APP_BLE_PAIRING_TIMEOUT_SEC));
	LOG_INF("BLE Just Works pairing window OPEN for %d seconds",
		CONFIG_APP_BLE_PAIRING_TIMEOUT_SEC);

	if (!active_conn) {
		k_work_submit(&restart_role_work);
	}
}

int ble_uart_clear_bonds(void)
{
	int err = bt_unpair(BT_ID_DEFAULT, BT_ADDR_LE_ANY);

	if (err) {
		LOG_ERR("bt_unpair failed: %d", err);
		return err;
	}

	LOG_INF("Cleared all BLE bonds");
	if (active_conn) {
		bt_conn_disconnect(active_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}
	return 0;
}

void ble_uart_get_status(struct ble_uart_status *out)
{
	bt_addr_le_t bonded_addr;

	if (!out) {
		return;
	}

	memset(out, 0, sizeof(*out));
	out->role = active_role;
	out->connected = (active_conn != NULL);
	out->ready = (active_role == APP_BLE_ROLE_PERIPHERAL) ? nus_notif_enabled : central_ready;
	out->pairing_open = pairing_open;
	out->has_bond = get_first_bond(&bonded_addr);

	if (out->has_bond) {
		bt_addr_le_to_str(&bonded_addr, out->bonded_addr, sizeof(out->bonded_addr));
	} else {
		strncpy(out->bonded_addr, "None", sizeof(out->bonded_addr));
	}

	if (active_conn) {
		bt_addr_le_to_str(bt_conn_get_dst(active_conn),
				  out->peer_addr, sizeof(out->peer_addr));
		out->mtu = bt_gatt_get_mtu(active_conn);
		out->pkt_tier = pkt_tier;
		out->fec_tier = fec_tier;
		out->fec_n = fec_tiers[(fec_tier < ARRAY_SIZE(fec_tiers)) ? fec_tier : 0U];
	} else {
		strncpy(out->peer_addr, "Disconnected", sizeof(out->peer_addr));
		out->mtu = 23;
		out->pkt_tier = 0;
	}
	out->pkt_size = (uint16_t)ble_uart_max_payload();

	k_mutex_lock(&arq_lock, K_FOREVER);
	if (tx_pkt_total > 0U) {
		uint32_t pct = (tx_retx_total * 100U) / tx_pkt_total;

		out->retry_pct = (pct > 100U) ? 100U : (uint8_t)pct;
	} else {
		out->retry_pct = 0U;
	}
	k_mutex_unlock(&arq_lock);
}

size_t ble_uart_max_payload(void)
{
	size_t att_payload = 20U;

	if (active_conn) {
		uint16_t mtu = bt_gatt_get_mtu(active_conn);

		if (mtu > 3U) {
			att_payload = (size_t)(mtu - 3U);
		}
	}

	if (att_payload > WUART_PKT_MAX) {
		att_payload = WUART_PKT_MAX;
	}

	size_t hdr_reserve = WUART_HDR_SIZE + WUART_FEC_META_SIZE;
	size_t mtu_max = (att_payload > hdr_reserve) ? (att_payload - hdr_reserve) : 1U;
	uint8_t tier = (pkt_tier < ARRAY_SIZE(pkt_size_tiers)) ? pkt_tier : 0U;
	size_t tier_cap = pkt_size_tiers[tier];

	return (mtu_max < tier_cap) ? mtu_max : tier_cap;
}

int ble_uart_set_tx_win(uint8_t win)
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

uint8_t ble_uart_get_tx_win(void)
{
	k_mutex_lock(&arq_lock, K_FOREVER);
	uint8_t win = tx_win_limit;

	k_mutex_unlock(&arq_lock);
	return win;
}

int ble_uart_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct)
{
	if (hi_pct < 1U || hi_pct > 100U || lo_pct >= hi_pct) {
		return -EINVAL;
	}

	k_mutex_lock(&arq_lock, K_FOREVER);
	adapt_retry_hi = hi_pct;
	adapt_retry_lo = lo_pct;
	k_mutex_unlock(&arq_lock);

	LOG_INF("BLE adapt thresholds set: relax>=%u%%, tighten<=%u%%", hi_pct, lo_pct);
	return 0;
}

void ble_uart_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct)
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

void ble_uart_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts)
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
