#ifndef APP_CONFIG_H_
#define APP_CONFIG_H_

#include <stdbool.h>
#include <stdint.h>

enum app_ble_role {
	APP_BLE_ROLE_PERIPHERAL = 0,
	APP_BLE_ROLE_CENTRAL = 1,
};

enum app_transport_mode {
	APP_TRANSPORT_BLE = 0,
	APP_TRANSPORT_ESPNOW = 1,
};

enum app_enow_rate {
	APP_ENOW_RATE_AUTO = 0,
	APP_ENOW_RATE_2M = 1,
	APP_ENOW_RATE_1M = 2,
	APP_ENOW_RATE_LR = 3,
};

#define APP_USB_LIMIT_MIN_MA 500U
#define APP_USB_LIMIT_MAX_MA 1500U

enum app_h1_vcc {
	APP_H1_OFF = 0,
	APP_H1_3V3 = 1,
	APP_H1_5V = 2, /* never saved: 5 V must be chosen again after every start */
};

struct app_config_data {
	enum app_ble_role role;
	enum app_transport_mode transport;
	uint32_t uart_baudrate;
	char device_name[32];
	bool traffic_log;
	uint8_t tx_win;
	uint8_t retry_hi;
	uint8_t retry_lo;
	uint16_t ema_sec;
	uint8_t wifi_channel;
	bool pin_required;
	enum app_enow_rate enow_rate;
	bool ota_open; /* accept updates over an unencrypted link */
	uint8_t enow_power; /* ESP-NOW transmit power, dBm; 0 = automatic */
	enum app_h1_vcc h1_vcc; /* at power-up: off or 3.3 V */
	bool flow_ctrl;
	uint16_t usb_limit_ma;
	int32_t meter_zero_ua;
	uint16_t meter_gain; /* 10000 = 1.0 */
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

/**
 * @brief Save bonded ESP-NOW peer MAC + 16-byte LMK to NVS.
 */
int app_config_save_enow_bond(const uint8_t mac[6], const uint8_t lmk[16], bool encrypted);

/**
 * @brief Load bonded ESP-NOW peer MAC + LMK from NVS.
 * @return true if a valid bond exists.
 */
bool app_config_get_enow_bond(uint8_t mac_out[6], uint8_t lmk_out[16], bool *encrypted_out);

/**
 * @brief Clear bonded ESP-NOW peer from NVS.
 */
int app_config_clear_enow_bond(void);

#endif /* APP_CONFIG_H_ */
