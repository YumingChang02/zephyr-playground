#include "app_config.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

LOG_MODULE_REGISTER(app_config, LOG_LEVEL_INF);

static struct app_config_data current_cfg = {
	.role = IS_ENABLED(CONFIG_APP_DEFAULT_ROLE_CENTRAL)
			? APP_BLE_ROLE_CENTRAL
			: APP_BLE_ROLE_PERIPHERAL,
	.uart_baudrate = CONFIG_APP_UART_BAUDRATE,
	.device_name = CONFIG_BT_DEVICE_NAME,
	.traffic_log = false,
	.tx_win = 12,
	.retry_hi = 15,
	.retry_lo = 2,
	.ema_sec = 60,
};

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
		uint8_t val = 4;

		rc = read_cb(cb_arg, &val, sizeof(val));
		if (rc >= 0 && val >= 1 && val <= 8) {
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

	uint16_t ema_s = (cfg->ema_sec >= 5 && cfg->ema_sec <= 3600) ? cfg->ema_sec : 60;

	err = settings_save_one("wuart/emasec", &ema_s, sizeof(ema_s));
	if (err) {
		LOG_ERR("Failed to save ema_sec: %d", err);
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
