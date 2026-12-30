#ifndef LCD_UI_H_
#define LCD_UI_H_

#include "app_config.h"
#include "ble_uart.h"
#include "power.h"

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
	bool ota_active;
	uint8_t ota_pct;
	struct power_status power;
};

#define LCD_MENU_MAX_ROWS 14

struct lcd_menu_view {
	char title[28];
	char rows[LCD_MENU_MAX_ROWS][32];
	bool row_selected[LCD_MENU_MAX_ROWS];
	int row_count;
	char hint[40];
};

/**
 * @brief Turn the screen on or off, power included. Turning it on takes half a second.
 */
void lcd_ui_set_power(bool on);
bool lcd_ui_is_on(void);

/**
 * @brief Render current mode, baud rate, and live TX/RX bps to the LCD.
 */
void lcd_ui_update(const struct lcd_ui_state *state);

/**
 * @brief Render interactive 3-way switch menu / PIN entry view to the LCD.
 */
void lcd_ui_draw_menu(const struct lcd_menu_view *view);

#endif /* LCD_UI_H_ */
