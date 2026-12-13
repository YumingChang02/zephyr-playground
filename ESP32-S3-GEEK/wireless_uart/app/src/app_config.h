#ifndef APP_CONFIG_H_
#define APP_CONFIG_H_

#include <stdbool.h>
#include <stdint.h>

enum app_ble_role {
	APP_BLE_ROLE_PERIPHERAL = 0,
	APP_BLE_ROLE_CENTRAL = 1,
};

struct app_config_data {
	enum app_ble_role role;
	uint32_t uart_baudrate;
	char device_name[32];
	bool traffic_log;
	uint8_t tx_win;
	uint8_t retry_hi;
	uint8_t retry_lo;
	uint16_t ema_sec;
};

/**
 * @brief Load persistent configuration from NVS/Settings (or defaults).
 * @return 0 on success, negative errno on failure.
 */
int app_config_init(void);

/**
 * @brief Get a copy of the current configuration.
 */
void app_config_get(struct app_config_data *out);

/**
 * @brief Save updated configuration to NVS/Settings.
 * @return 0 on success, negative errno on failure.
 */
int app_config_save(const struct app_config_data *cfg);

/**
 * @brief Fast check whether verbose per-packet TX/RX logging is enabled.
 */
bool app_config_traffic_log_enabled(void);

/**
 * @brief Enable or disable verbose per-packet TX/RX logging and persist to NVS.
 */
int app_config_set_traffic_log(bool enabled);

#endif /* APP_CONFIG_H_ */
