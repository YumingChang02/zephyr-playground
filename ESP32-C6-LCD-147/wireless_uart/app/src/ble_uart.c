#include "ble_uart.h"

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

static enum app_ble_role active_role;
static ble_uart_rx_cb_t app_rx_cb;
static struct bt_conn *active_conn;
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
	if (app_rx_cb && length > 0) {
		app_rx_cb(data, length);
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
				BT_LE_CONN_PARAM_DEFAULT, &active_conn);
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
}

static void nus_received_cb(struct bt_conn *conn, const void *data, uint16_t len, void *ctx)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(ctx);

	if (app_config_traffic_log_enabled()) {
		LOG_INF("BLE RX (Periph): %u B", len);
	}
	if (app_rx_cb && len > 0) {
		app_rx_cb(data, len);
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

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
	.security_changed = security_changed_cb,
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

int ble_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb)
{
	int err;

	active_role = role;
	app_rx_cb = rx_cb;

	k_work_init(&restart_role_work, restart_role_handler);
	k_work_init_delayable(&pairing_timeout_work, pairing_timeout_handler);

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

int ble_uart_send(const uint8_t *data, size_t len)
{
	int err;

	if (!active_conn || !data || len == 0) {
		return -ENOTCONN;
	}

	if (active_role == APP_BLE_ROLE_PERIPHERAL) {
		if (!nus_notif_enabled) {
			LOG_WRN("BLE TX (Periph) skipped: notifications disabled");
			return -EACCES;
		}
		err = bt_nus_send(active_conn, data, (uint16_t)len);
		if (app_config_traffic_log_enabled() || (err && err != -ENOMEM && err != -EAGAIN)) {
			LOG_INF("BLE TX (Periph->Central): %zu B (err=%d)", len, err);
		}
		return err;
	}

	if (!central_ready || nus_rx_handle == 0) {
		LOG_WRN("BLE TX (Central) skipped: not ready");
		return -ENOTCONN;
	}

	err = bt_gatt_write_without_response(active_conn, nus_rx_handle,
					     data, (uint16_t)len, false);
	if (app_config_traffic_log_enabled() || (err && err != -ENOMEM && err != -EAGAIN)) {
		LOG_INF("BLE TX (Central->Periph): %zu B (err=%d)", len, err);
	}
	return err;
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
	} else {
		strncpy(out->peer_addr, "Disconnected", sizeof(out->peer_addr));
		out->mtu = 23;
	}
}
