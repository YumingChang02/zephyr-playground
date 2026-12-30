#ifndef LCD_UI_H_
#define LCD_UI_H_

#include "app_config.h"
#include "ble_uart.h"

#include <stdbool.h>
#include <stdint.h>

struct lcd_ui_state {
	enum app_ble_role role;
	enum app_transport_mode transport;
	bool ble_connected;
	bool ble_ready;
	bool pairing_open;
	enum wuart_pin_ui_mode pin_mode;
	uint32_t display_pin;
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
	int8_t rssi;           /* ESP-NOW: peer signal heard here, dBm; 0 = unknown */
	uint8_t tx_power_qdbm; /* ESP-NOW: transmit power, quarter dBm; 0 = unknown */
	bool ota_active;
	uint8_t ota_pct;
};

#define LCD_MENU_MAX_ROWS 5

struct lcd_menu_view {
	char title[28];
	char rows[LCD_MENU_MAX_ROWS][32];
	bool row_selected[LCD_MENU_MAX_ROWS];
	int row_count;
	char hint[40];
};

/**
 * @brief Initialize ST7789 LCD display and backlight (if present).
 */
void lcd_ui_init(void);

/**
 * @brief Render current mode, baud rate, and live TX/RX bps to the LCD.
 */
void lcd_ui_update(const struct lcd_ui_state *state);

/**
 * @brief Render interactive 3-way switch menu / PIN entry view to the LCD.
 */
void lcd_ui_draw_menu(const struct lcd_menu_view *view);

#endif /* LCD_UI_H_ */
