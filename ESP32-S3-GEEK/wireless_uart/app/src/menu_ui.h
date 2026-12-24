#ifndef MENU_UI_H_
#define MENU_UI_H_

#include "ble_uart.h"
#include "switch_input.h"

#include <stdbool.h>

/**
 * @brief Initialize interactive menu state.
 */
void menu_ui_init(void);

/**
 * @brief Return true if the LCD is currently showing the menu or PIN entry screen.
 */
bool menu_ui_is_active(void);

/**
 * @brief Handle a 3-way switch event (Left, Right, Push short/long).
 */
void menu_ui_on_switch(enum switch_event evt);

/**
 * @brief Auto-open/close the 6-digit PIN entry prompt when pairing requests it.
 */
void menu_ui_sync_pin_mode(enum wuart_pin_ui_mode pin_mode);

/**
 * @brief Render the current menu or PIN entry view to the LCD.
 */
void menu_ui_render(void);

#endif /* MENU_UI_H_ */
