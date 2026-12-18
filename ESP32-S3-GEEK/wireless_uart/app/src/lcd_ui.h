#ifndef LCD_UI_H_
#define LCD_UI_H_

#include "app_config.h"

#include <stdbool.h>
#include <stdint.h>

struct lcd_ui_state {
	enum app_ble_role role;
	bool ble_connected;
	bool ble_ready;
	bool pairing_open;
	bool softap_active;
	uint32_t uart_baudrate;
	uint32_t tx_bps;
	uint32_t rx_bps;
	uint32_t tx_total;
	uint32_t rx_total;
	uint8_t buf_pct;
	uint8_t drop_pct;
	uint8_t retry_pct;
	uint8_t pkt_tier;
	uint16_t pkt_size;
	uint8_t fec_tier;
	uint8_t fec_n;
};

/**
 * @brief Initialize ST7789 LCD display and backlight (if present).
 */
void lcd_ui_init(void);

/**
 * @brief Render current mode, baud rate, and live TX/RX bps to the LCD.
 */
void lcd_ui_update(const struct lcd_ui_state *state);

#endif /* LCD_UI_H_ */
