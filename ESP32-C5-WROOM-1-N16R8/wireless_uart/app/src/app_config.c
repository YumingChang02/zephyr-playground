#include "app_config.h"
#include "wuart_arq.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

LOG_MODULE_REGISTER(app_config, LOG_LEVEL_INF);

static struct app_config_data current_cfg = {
	.role = IS_ENABLED(CONFIG_APP_DEFAULT_ROLE_CENTRAL)
			? APP_BLE_ROLE_CENTRAL
			: APP_BLE_ROLE_PERIPHERAL,
	.transport = APP_TRANSPORT_BLE,
	.uart_baudrate = CONFIG_APP_UART_BAUDRATE,
	.device_name = CONFIG_BT_DEVICE_NAME,
	.traffic_log = false,
	.tx_win = 12,
	.retry_hi = 15,
	.retry_lo = 2,
	.ema_sec = 60,
	.wifi_channel = 1,
	.pin_required = false,
	.usb_limit_ma = 500,
	.meter_gain = 10000,
};

static bool enow_bond_valid;
static uint8_t enow_bond_mac[6];
static uint8_t enow_bond_lmk[16];
static bool enow_bond_encrypted;

static K_MUTEX_DEFINE(cfg_lock);

static int app_settings_set(const char *name, size_t len,
			    settings_read_cb read_cb, void *cb_arg)
{
	int rc;

	k_mutex_lock(&cfg_lock, K_FOREVER);

	if (strcmp(name, "role") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.role = (val == APP_BLE_ROLE_CENTRAL)
						   ? APP_BLE_ROLE_CENTRAL
						   : APP_BLE_ROLE_PERIPHERAL;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "xport") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.transport = (val == APP_TRANSPORT_ESPNOW)
							? APP_TRANSPORT_ESPNOW
							: APP_TRANSPORT_BLE;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "baud") == 0 && len == sizeof(uint32_t)) {
		uint32_t val = CONFIG_APP_UART_BAUDRATE;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 1200 && val <= 2000000) {
			current_cfg.uart_baudrate = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "name") == 0 && len > 0 && len <= sizeof(current_cfg.device_name)) {
		char buf[32] = {0};

		rc = read_cb(cb_arg, buf, len);
		if (rc >= 0) {
			buf[sizeof(buf) - 1] = '\0';
			strncpy(current_cfg.device_name, buf, sizeof(current_cfg.device_name));
			current_cfg.device_name[sizeof(current_cfg.device_name) - 1] = '\0';
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "tlog") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.traffic_log = (val != 0);
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "txwin") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = WUART_TX_WIN_DEFAULT;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 1 && val <= WUART_TX_WIN_MAX) {
			current_cfg.tx_win = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "rhi") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 15;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 1 && val <= 100) {
			current_cfg.retry_hi = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "rlo") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 2;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val < 100) {
			current_cfg.retry_lo = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "ch") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 1;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 1 && val <= 13) {
			current_cfg.wifi_channel = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "pinreq") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.pin_required = (val != 0);
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "rate") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val <= APP_ENOW_RATE_LR) {
			current_cfg.enow_rate = (enum app_enow_rate)val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "power") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && (val == 0U || (val >= 2U && val <= 20U))) {
			current_cfg.enow_power = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "otaopen") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.ota_open = (val != 0);
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "h1vcc") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.h1_vcc = (val == APP_H1_3V3) ? APP_H1_3V3 : APP_H1_OFF;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "flow") == 0 && len == sizeof(uint8_t)) {
		uint8_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.flow_ctrl = (val != 0);
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "usblim") == 0 && len == sizeof(uint16_t)) {
		uint16_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= APP_USB_LIMIT_MIN_MA && val <= APP_USB_LIMIT_MAX_MA) {
			current_cfg.usb_limit_ma = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "mzero") == 0 && len == sizeof(int32_t)) {
		int32_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0) {
			current_cfg.meter_zero_ua = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "mgain") == 0 && len == sizeof(uint16_t)) {
		uint16_t val = 0;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 9000U && val <= 11000U) {
			current_cfg.meter_gain = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "enow_mac") == 0 && len == 6) {
		rc = read_cb(cb_arg, enow_bond_mac, 6);
		if (rc >= 0) {
			enow_bond_valid = true;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "enow_lmk") == 0) {
		/* Weak CRC-derived key from older firmware: ignore it, forcing a re-pair */
		k_mutex_unlock(&cfg_lock);
		return 0;
	}

	if (strcmp(name, "enow_key") == 0 && len == 16) {
		rc = read_cb(cb_arg, enow_bond_lmk, 16);
		if (rc >= 0) {
			enow_bond_encrypted = true;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	if (strcmp(name, "emasec") == 0 && len == sizeof(uint16_t)) {
		uint16_t val = 60;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 5 && val <= 3600) {
			current_cfg.ema_sec = val;
		}
		k_mutex_unlock(&cfg_lock);
		return rc < 0 ? rc : 0;
	}

	k_mutex_unlock(&cfg_lock);
	return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(wuart, "wuart", NULL, app_settings_set, NULL, NULL);

int app_config_init(void)
{
	int err = settings_subsys_init();

	if (err) {
		LOG_ERR("settings_subsys_init failed: %d", err);
		return err;
	}

	err = settings_load();
	if (err) {
		LOG_ERR("settings_load failed: %d", err);
		return err;
	}

	LOG_INF("Loaded config: role=%s, baud=%u, name=%s",
		current_cfg.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral",
		current_cfg.uart_baudrate,
		current_cfg.device_name);
	return 0;
}

void app_config_get(struct app_config_data *out)
{
	if (!out) {
		return;
	}

	k_mutex_lock(&cfg_lock, K_FOREVER);
	*out = current_cfg;
	k_mutex_unlock(&cfg_lock);
}

int app_config_save(const struct app_config_data *cfg)
{
	int err;
	uint8_t role_val;

	if (!cfg) {
		return -EINVAL;
	}

	k_mutex_lock(&cfg_lock, K_FOREVER);
	current_cfg = *cfg;
	current_cfg.device_name[sizeof(current_cfg.device_name) - 1] = '\0';
	role_val = (uint8_t)current_cfg.role;
	k_mutex_unlock(&cfg_lock);

	err = settings_save_one("wuart/role", &role_val, sizeof(role_val));
	if (err) {
		LOG_ERR("Failed to save role: %d", err);
		return err;
	}

	uint8_t xport_val = (uint8_t)cfg->transport;

	err = settings_save_one("wuart/xport", &xport_val, sizeof(xport_val));
	if (err) {
		LOG_ERR("Failed to save transport: %d", err);
		return err;
	}

	err = settings_save_one("wuart/baud", &cfg->uart_baudrate, sizeof(cfg->uart_baudrate));
	if (err) {
		LOG_ERR("Failed to save baud: %d", err);
		return err;
	}

	err = settings_save_one("wuart/name", cfg->device_name, strlen(cfg->device_name) + 1);
	if (err) {
		LOG_ERR("Failed to save name: %d", err);
		return err;
	}

	uint8_t win_val = (cfg->tx_win >= 1 && cfg->tx_win <= 12) ? cfg->tx_win : 12;

	err = settings_save_one("wuart/txwin", &win_val, sizeof(win_val));
	if (err) {
		LOG_ERR("Failed to save txwin: %d", err);
		return err;
	}

	uint8_t rhi = (cfg->retry_hi >= 1 && cfg->retry_hi <= 100) ? cfg->retry_hi : 15;
	uint8_t rlo = (cfg->retry_lo < rhi) ? cfg->retry_lo : 0;

	err = settings_save_one("wuart/rhi", &rhi, sizeof(rhi));
	if (err) {
		LOG_ERR("Failed to save retry_hi: %d", err);
		return err;
	}

	err = settings_save_one("wuart/rlo", &rlo, sizeof(rlo));
	if (err) {
		LOG_ERR("Failed to save retry_lo: %d", err);
		return err;
	}

	uint8_t ch_val = (cfg->wifi_channel >= 1 && cfg->wifi_channel <= 13)
				 ? cfg->wifi_channel
				 : 1;

	err = settings_save_one("wuart/ch", &ch_val, sizeof(ch_val));
	if (err) {
		LOG_ERR("Failed to save wifi_channel: %d", err);
		return err;
	}

	uint16_t ema_s = (cfg->ema_sec >= 5 && cfg->ema_sec <= 3600) ? cfg->ema_sec : 60;

	err = settings_save_one("wuart/emasec", &ema_s, sizeof(ema_s));
	if (err) {
		LOG_ERR("Failed to save ema_sec: %d", err);
		return err;
	}

	uint8_t pinreq_val = cfg->pin_required ? 1 : 0;

	err = settings_save_one("wuart/pinreq", &pinreq_val, sizeof(pinreq_val));
	if (err) {
		LOG_ERR("Failed to save pin_required: %d", err);
		return err;
	}

	uint8_t rate_val = (uint8_t)cfg->enow_rate;

	err = settings_save_one("wuart/rate", &rate_val, sizeof(rate_val));
	if (err) {
		LOG_ERR("Failed to save enow_rate: %d", err);
		return err;
	}

	err = settings_save_one("wuart/power", &cfg->enow_power, sizeof(cfg->enow_power));
	if (err) {
		LOG_ERR("Failed to save enow_power: %d", err);
		return err;
	}

	uint8_t open_val = cfg->ota_open ? 1 : 0;

	err = settings_save_one("wuart/otaopen", &open_val, sizeof(open_val));
	if (err) {
		LOG_ERR("Failed to save ota_open: %d", err);
		return err;
	}

	uint8_t vcc_val = (cfg->h1_vcc == APP_H1_3V3) ? APP_H1_3V3 : APP_H1_OFF;
	uint8_t flow_val = cfg->flow_ctrl ? 1 : 0;

	err = settings_save_one("wuart/h1vcc", &vcc_val, sizeof(vcc_val));
	if (err == 0) {
		err = settings_save_one("wuart/flow", &flow_val, sizeof(flow_val));
	}
	if (err == 0) {
		err = settings_save_one("wuart/usblim", &cfg->usb_limit_ma,
					sizeof(cfg->usb_limit_ma));
	}
	if (err == 0) {
		err = settings_save_one("wuart/mzero", &cfg->meter_zero_ua,
					sizeof(cfg->meter_zero_ua));
	}
	if (err == 0) {
		err = settings_save_one("wuart/mgain", &cfg->meter_gain, sizeof(cfg->meter_gain));
	}
	if (err) {
		LOG_ERR("Failed to save board settings: %d", err);
		return err;
	}

	LOG_INF("Saved config: role=%s, baud=%u, name=%s",
		cfg->role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral",
		cfg->uart_baudrate,
		cfg->device_name);
	return 0;
}

bool app_config_traffic_log_enabled(void)
{
	return current_cfg.traffic_log;
}

int app_config_set_traffic_log(bool enabled)
{
	uint8_t val = enabled ? 1 : 0;

	k_mutex_lock(&cfg_lock, K_FOREVER);
	current_cfg.traffic_log = enabled;
	k_mutex_unlock(&cfg_lock);

	int err = settings_save_one("wuart/tlog", &val, sizeof(val));

	if (err) {
		LOG_ERR("Failed to save traffic_log: %d", err);
		return err;
	}

	LOG_INF("Verbose TX/RX traffic logging: %s", enabled ? "ON" : "OFF");
	return 0;
}

int app_config_save_enow_bond(const uint8_t mac[6], const uint8_t lmk[16], bool encrypted)
{
	k_mutex_lock(&cfg_lock, K_FOREVER);
	memcpy(enow_bond_mac, mac, 6);
	enow_bond_valid = true;
	enow_bond_encrypted = encrypted;
	if (encrypted && lmk) {
		memcpy(enow_bond_lmk, lmk, 16);
	} else {
		memset(enow_bond_lmk, 0, sizeof(enow_bond_lmk));
	}
	k_mutex_unlock(&cfg_lock);

	(void)settings_delete("wuart/enow_lmk"); /* left by older firmware */

	int err = settings_save_one("wuart/enow_mac", mac, 6);

	if (err) {
		return err;
	}
	if (encrypted && lmk) {
		return settings_save_one("wuart/enow_key", lmk, 16);
	}
	return settings_delete("wuart/enow_key");
}

bool app_config_get_enow_bond(uint8_t mac_out[6], uint8_t lmk_out[16], bool *encrypted_out)
{
	k_mutex_lock(&cfg_lock, K_FOREVER);
	bool valid = enow_bond_valid;

	if (valid) {
		if (mac_out) {
			memcpy(mac_out, enow_bond_mac, 6);
		}
		if (lmk_out) {
			memcpy(lmk_out, enow_bond_lmk, 16);
		}
		if (encrypted_out) {
			*encrypted_out = enow_bond_encrypted;
		}
	}
	k_mutex_unlock(&cfg_lock);
	return valid;
}

int app_config_clear_enow_bond(void)
{
	k_mutex_lock(&cfg_lock, K_FOREVER);
	enow_bond_valid = false;
	enow_bond_encrypted = false;
	memset(enow_bond_mac, 0, sizeof(enow_bond_mac));
	memset(enow_bond_lmk, 0, sizeof(enow_bond_lmk));
	k_mutex_unlock(&cfg_lock);

	(void)settings_delete("wuart/enow_mac");
	(void)settings_delete("wuart/enow_key");
	(void)settings_delete("wuart/enow_lmk");
	return 0;
}
