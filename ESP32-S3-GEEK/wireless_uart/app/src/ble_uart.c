#include "ble_uart.h"
#include "wuart_arq.h"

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

LOG_MODULE_REGISTER(ble_uart, LOG_LEVEL_INF);

#define WUART_PKT_MAX 244U
#define WUART_RETX_CI_MULT 4U
#define WUART_RETX_MIN_MS 120U
#define WUART_RETX_MAX_MS 400U

static const struct bt_le_conn_param fast_conn_param =
	BT_LE_CONN_PARAM_INIT(6, 12, 0, 400); /* 7.5 - 15 ms */

static uint16_t conn_interval_ms = 15U;
static enum app_ble_role active_role;
static struct bt_conn *active_conn;
static ble_uart_rx_cb_t app_rx_cb;
static bool nus_notif_enabled;
static bool pairing_open;
static struct k_work_delayable pairing_timeout_work;
static struct k_work restart_role_work;
static enum wuart_pin_ui_mode pin_mode;
static uint32_t display_pin;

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
		wuart_arq_on_ready();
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


static bool ble_arq_is_ready(void)
{
	if (!active_conn) {
		return false;
	}
	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		return nus_notif_enabled;
	}
	return central_ready && nus_rx_handle != 0;
}

static size_t ble_arq_max_raw_frame(void)
{
	size_t att_payload = 20U;

	if (active_conn) {
		uint16_t mtu = bt_gatt_get_mtu(active_conn);

		if (mtu > 3U) {
			att_payload = (size_t)(mtu - 3U);
		}
	}
	return (att_payload > WUART_PKT_MAX) ? WUART_PKT_MAX : att_payload;
}

static void ble_arq_on_give_up(void)
{
	wuart_arq_reset();
	if (active_conn) {
		bt_conn_disconnect(active_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
	}
}

static void ble_arq_on_rx_data(const uint8_t *data, size_t len)
{
	if (app_rx_cb) {
		app_rx_cb(data, len);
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
		wuart_arq_on_rx_frame(data, length);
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
			wuart_arq_on_ready();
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
	if (enabled) {
		wuart_arq_on_ready();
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
		wuart_arq_on_rx_frame(data, len);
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
	wuart_arq_reset();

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
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
	wuart_arq_reset();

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

static void auth_passkey_display_cb(struct bt_conn *conn, unsigned int passkey)
{
	ARG_UNUSED(conn);
	display_pin = (uint32_t)passkey;
	pin_mode = WUART_PIN_DISPLAY;
	LOG_INF("BLE Pairing PIN (enter on peer): %06u", passkey);
}

static void auth_passkey_entry_cb(struct bt_conn *conn)
{
	ARG_UNUSED(conn);
	display_pin = 0;
	pin_mode = WUART_PIN_ENTRY;
	LOG_INF("BLE Pairing requires 6-digit PIN entry (use switch or 'wuart passkey <pin>')");
}

static void auth_cancel_cb(struct bt_conn *conn)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
	LOG_WRN("Pairing cancelled: %s", addr_str);
}

static struct bt_conn_auth_cb auth_callbacks = {
	.cancel = auth_cancel_cb,
};

static void pairing_complete_cb(struct bt_conn *conn, bool bonded)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	LOG_INF("BLE pairing complete: %s (bonded=%s)",
		addr_str, bonded ? "yes" : "no");
	pairing_open = false;
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
	k_work_cancel_delayable(&pairing_timeout_work);
}

static void pairing_failed_cb(struct bt_conn *conn, enum bt_security_err reason)
{
	char addr_str[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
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


int ble_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb)
{
	int err;

	active_role = role;
	app_rx_cb = rx_cb;

	k_work_init(&restart_role_work, restart_role_handler);
	k_work_init_delayable(&pairing_timeout_work, pairing_timeout_handler);
	static const uint16_t ble_pkt_sizes[WUART_PKT_TIERS] = {238U, 180U, 128U, 64U};
	static const struct wuart_arq_ops ops = {
		.raw_send = ble_raw_send,
		.is_ready = ble_arq_is_ready,
		.max_raw_frame = ble_arq_max_raw_frame,
		.retx_timeout_ms = get_retx_timeout_ms,
		.on_give_up = ble_arq_on_give_up,
		.on_rx_data = ble_arq_on_rx_data,
		.pkt_sizes = ble_pkt_sizes,
		.max_fec_tier = 3U,
		.max_pkt_tier = 3U,
		.tag = "BLE",
		/* BT host never blocks for buffers on the system workqueue */
		.wq = &k_sys_work_q,
	};
	wuart_arq_init(&ops);

	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		err = bt_nus_cb_register(&nus_callbacks, NULL);
		if (err) {
			LOG_ERR("bt_nus_cb_register failed: %d", err);
			return err;
		}
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	if (cfg.pin_required) {
		if (active_role == APP_BLE_ROLE_PERIPHERAL) {
			auth_callbacks.passkey_display = auth_passkey_display_cb;
			auth_callbacks.passkey_entry = NULL;
		} else {
			auth_callbacks.passkey_display = NULL;
			auth_callbacks.passkey_entry = auth_passkey_entry_cb;
		}
	} else {
		auth_callbacks.passkey_display = NULL;
		auth_callbacks.passkey_entry = NULL;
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


int ble_uart_send(const uint8_t *data, size_t len)
{
	return wuart_arq_send(data, len);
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
	out->pin_mode = pin_mode;
	out->display_pin = display_pin;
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
		out->encrypted = bt_conn_get_security(active_conn) >= BT_SECURITY_L2;
		wuart_arq_fill_status(&out->pkt_tier, &out->pkt_size,
				      &out->fec_tier, &out->fec_n, &out->retry_pct);
	} else {
		strncpy(out->peer_addr, "Disconnected", sizeof(out->peer_addr));
		out->mtu = 23;
		out->pkt_size = (uint16_t)wuart_arq_max_payload();
	}
}

size_t ble_uart_max_payload(void)
{
	return wuart_arq_max_payload();
}

int ble_uart_set_tx_win(uint8_t win)
{
	return wuart_arq_set_tx_win(win);
}

uint8_t ble_uart_get_tx_win(void)
{
	return wuart_arq_get_tx_win();
}

int ble_uart_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct)
{
	return wuart_arq_set_adapt_thresholds(hi_pct, lo_pct);
}

void ble_uart_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct)
{
	wuart_arq_get_adapt_thresholds(hi_pct, lo_pct);
}

void ble_uart_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts)
{
	wuart_arq_get_pkt_counts(tx_pkts, retx_pkts);
}

void ble_uart_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct)
{
	wuart_arq_adapt_step(fast_loss_pct, slow_loss_pct);
}

int ble_uart_submit_passkey(uint32_t passkey)
{
	if (!active_conn || pin_mode != WUART_PIN_ENTRY) {
		return -EINVAL;
	}
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
	return bt_conn_auth_passkey_entry(active_conn, (unsigned int)(passkey % 1000000U));
}

void ble_uart_cancel_passkey(void)
{
	if (active_conn && pin_mode != WUART_PIN_NONE) {
		bt_conn_auth_cancel(active_conn);
	}
	pin_mode = WUART_PIN_NONE;
	display_pin = 0;
}
