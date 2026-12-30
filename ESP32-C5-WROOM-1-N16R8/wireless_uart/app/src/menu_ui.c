#include "menu_ui.h"
#include "app_config.h"
#include "ble_uart.h"
#include "espnow_uart.h"
#include "lcd_ui.h"
#include "power.h"
#include "uart_bridge.h"

#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(menu_ui, LOG_LEVEL_INF);

enum menu_screen {
	SCREEN_IDLE = 0,
	SCREEN_LIST,
	SCREEN_EDIT_ITEM,
	SCREEN_EDIT_NAME,
	SCREEN_PIN_ENTRY,
};

enum menu_item_id {
	ITEM_VCC = 0,
	ITEM_MODE,
	ITEM_ROLE,
	ITEM_BAUD,
	ITEM_CH,
	ITEM_TXWIN,
	ITEM_ADAPT_HI,
	ITEM_ADAPT_LO,
	ITEM_EMA_SEC,
	ITEM_SEC_PIN,
	ITEM_TLOG,
	ITEM_FLOW,
	ITEM_USB_LIMIT,
	ITEM_NAME,
	ITEM_PAIR,
	ITEM_UNPAIR,
	ITEM_REBOOT,
	ITEM_EXIT,
	ITEM_COUNT
};

static const uint32_t baud_presets[] = {
	9600U, 19200U, 38400U, 57600U, 115200U,
	230400U, 460800U, 921600U, 1500000U, 2000000U,
};

static const uint16_t ema_presets[] = {
	5U, 10U, 15U, 30U, 60U, 120U, 300U, 600U,
};

static const char name_charset[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_";

static K_MUTEX_DEFINE(menu_lock);
static enum menu_screen cur_screen = SCREEN_IDLE;
static int cursor_idx;
static int scroll_top;

static struct app_config_data edit_cfg;
static int edit_val_idx;
static bool confirm_5v; /* 5 V chosen once; the next push applies it */
static int vcc_err;

/* Name editor state */
static char name_buf[32];
static int name_pos;

/* 6-digit PIN entry state */
static uint8_t pin_digits[6];
static int pin_pos;

static void schedule_reboot_now(void)
{
	k_sleep(K_MSEC(150));
	sys_reboot(SYS_REBOOT_COLD);
}

static int find_baud_idx(uint32_t baud)
{
	for (size_t i = 0; i < ARRAY_SIZE(baud_presets); i++) {
		if (baud_presets[i] == baud) {
			return (int)i;
		}
	}
	return 4; /* 115200 */
}

static int find_ema_idx(uint16_t sec)
{
	for (size_t i = 0; i < ARRAY_SIZE(ema_presets); i++) {
		if (ema_presets[i] == sec) {
			return (int)i;
		}
	}
	return 4; /* 60s */
}

static int find_char_idx(char c)
{
	for (size_t i = 0; i < sizeof(name_charset) - 1; i++) {
		if (name_charset[i] == c) {
			return (int)i;
		}
	}
	return 0;
}

static void format_item_label(enum menu_item_id id, const struct app_config_data *cfg,
			      char *out, size_t out_sz)
{
	static const char *const vcc_txt[] = {"OFF", "3.3 V", "5 V"};

	switch (id) {
	case ITEM_VCC:
		snprintf(out, out_sz, "H1 Power: %s", vcc_txt[cfg->h1_vcc]);
		break;
	case ITEM_FLOW:
		snprintf(out, out_sz, "RTS/CTS: %s", cfg->flow_ctrl ? "ON" : "OFF");
		break;
	case ITEM_USB_LIMIT:
		snprintf(out, out_sz, "USB Limit: %u mA", cfg->usb_limit_ma);
		break;
	case ITEM_MODE:
		snprintf(out, out_sz, "Mode: %s",
			 cfg->transport == APP_TRANSPORT_ESPNOW ? "ESP-NOW" : "BLE");
		break;
	case ITEM_ROLE:
		snprintf(out, out_sz, "Role: %s",
			 cfg->role == APP_BLE_ROLE_CENTRAL ? "Central" : "Periph");
		break;
	case ITEM_BAUD:
		snprintf(out, out_sz, "Baud: %u", cfg->uart_baudrate);
		break;
	case ITEM_CH:
		snprintf(out, out_sz, "Wi-Fi Ch: %u", cfg->wifi_channel);
		break;
	case ITEM_TXWIN:
		snprintf(out, out_sz, "TX Win: %u", cfg->tx_win);
		break;
	case ITEM_ADAPT_HI:
		snprintf(out, out_sz, "Adapt Hi: %u%%", cfg->retry_hi);
		break;
	case ITEM_ADAPT_LO:
		snprintf(out, out_sz, "Adapt Lo: %u%%", cfg->retry_lo);
		break;
	case ITEM_EMA_SEC:
		snprintf(out, out_sz, "EMA Win: %us", cfg->ema_sec);
		break;
	case ITEM_SEC_PIN:
		snprintf(out, out_sz, "Sec PIN: %s", cfg->pin_required ? "ON" : "OFF");
		break;
	case ITEM_TLOG:
		snprintf(out, out_sz, "Traffic Log: %s", cfg->traffic_log ? "ON" : "OFF");
		break;
	case ITEM_NAME:
		snprintf(out, out_sz, "Name: %.16s", cfg->device_name);
		break;
	case ITEM_PAIR:
		snprintf(out, out_sz, "[Pair / Discover Now]");
		break;
	case ITEM_UNPAIR:
		snprintf(out, out_sz, "[Unpair / Clear Bond]");
		break;
	case ITEM_REBOOT:
		snprintf(out, out_sz, "[Reboot Device]");
		break;
	case ITEM_EXIT:
		snprintf(out, out_sz, "[Exit Menu]");
		break;
	default:
		out[0] = '\0';
		break;
	}
}

void menu_ui_init(void)
{
	k_mutex_lock(&menu_lock, K_FOREVER);
	cur_screen = SCREEN_IDLE;
	cursor_idx = 0;
	scroll_top = 0;
	k_mutex_unlock(&menu_lock);
}

bool menu_ui_is_active(void)
{
	k_mutex_lock(&menu_lock, K_FOREVER);
	bool act = (cur_screen != SCREEN_IDLE);

	k_mutex_unlock(&menu_lock);
	return act;
}

void menu_ui_sync_pin_mode(enum wuart_pin_ui_mode pin_mode)
{
	k_mutex_lock(&menu_lock, K_FOREVER);
	if (pin_mode == WUART_PIN_ENTRY && cur_screen != SCREEN_PIN_ENTRY) {
		memset(pin_digits, 0, sizeof(pin_digits));
		pin_pos = 0;
		cur_screen = SCREEN_PIN_ENTRY;
		k_mutex_unlock(&menu_lock);
		menu_ui_render();
		return;
	}
	if (pin_mode != WUART_PIN_ENTRY && cur_screen == SCREEN_PIN_ENTRY) {
		cur_screen = SCREEN_IDLE;
	}
	k_mutex_unlock(&menu_lock);
}

static void apply_edited_item(void)
{
	struct app_config_data cur;

	app_config_get(&cur);
	bool need_reboot = false;

	switch ((enum menu_item_id)cursor_idx) {
	case ITEM_VCC:
		vcc_err = power_set_vcc(edit_cfg.h1_vcc);
		if (vcc_err == 0) {
			app_config_save(&edit_cfg); /* keeps 3.3 V, but not 5 V */
		}
		break;
	case ITEM_FLOW:
		uart_bridge_set_flow_ctrl(edit_cfg.flow_ctrl);
		app_config_save(&edit_cfg);
		break;
	case ITEM_USB_LIMIT:
		app_config_save(&edit_cfg);
		break;
	case ITEM_MODE:
		need_reboot = (edit_cfg.transport != cur.transport);
		app_config_save(&edit_cfg);
		if (need_reboot) {
			schedule_reboot_now();
		}
		break;
	case ITEM_ROLE:
		need_reboot = (edit_cfg.role != cur.role);
		app_config_save(&edit_cfg);
		if (need_reboot) {
			schedule_reboot_now();
		}
		break;
	case ITEM_BAUD:
		uart_bridge_set_baudrate(edit_cfg.uart_baudrate);
		app_config_save(&edit_cfg);
		break;
	case ITEM_CH:
		app_config_save(&edit_cfg);
		if (edit_cfg.transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_set_channel(edit_cfg.wifi_channel);
		}
		break;
	case ITEM_TXWIN:
		if (edit_cfg.transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_set_tx_win(edit_cfg.tx_win);
		} else {
			ble_uart_set_tx_win(edit_cfg.tx_win);
		}
		app_config_save(&edit_cfg);
		break;
	case ITEM_ADAPT_HI:
	case ITEM_ADAPT_LO:
		if (edit_cfg.retry_lo >= edit_cfg.retry_hi) {
			edit_cfg.retry_lo = (edit_cfg.retry_hi > 0U) ? (edit_cfg.retry_hi - 1U) : 0U;
		}
		if (edit_cfg.transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_set_adapt_thresholds(edit_cfg.retry_hi, edit_cfg.retry_lo);
		} else {
			ble_uart_set_adapt_thresholds(edit_cfg.retry_hi, edit_cfg.retry_lo);
		}
		app_config_save(&edit_cfg);
		break;
	case ITEM_EMA_SEC:
	case ITEM_SEC_PIN:
		app_config_save(&edit_cfg);
		break;
	case ITEM_TLOG:
		app_config_set_traffic_log(edit_cfg.traffic_log);
		break;
	default:
		break;
	}
}

/* The saved setting is what happens at power-up; the menu shows the real state */
static void load_config(struct app_config_data *cfg)
{
	struct power_status pwr;

	app_config_get(cfg);
	power_get_status(&pwr);
	cfg->h1_vcc = pwr.vcc;
}

void menu_ui_on_switch(enum switch_event evt)
{
	if (!lcd_ui_is_on()) {
		lcd_ui_set_power(true); /* do not act on something nobody could see */
		return;
	}

	k_mutex_lock(&menu_lock, K_FOREVER);

	if (cur_screen == SCREEN_PIN_ENTRY) {
		if (evt == SWITCH_EVT_LEFT) {
			pin_digits[pin_pos] = (pin_digits[pin_pos] + 9U) % 10U;
		} else if (evt == SWITCH_EVT_RIGHT) {
			pin_digits[pin_pos] = (pin_digits[pin_pos] + 1U) % 10U;
		} else if (evt == SWITCH_EVT_PUSH_SHORT) {
			if (pin_pos < 5) {
				pin_pos++;
			} else {
				uint32_t pin = 0;

				for (int i = 0; i < 6; i++) {
					pin = pin * 10U + pin_digits[i];
				}
				cur_screen = SCREEN_IDLE;
				k_mutex_unlock(&menu_lock);

				struct app_config_data cfg;

				app_config_get(&cfg);
				if (cfg.transport == APP_TRANSPORT_ESPNOW) {
					espnow_uart_submit_passkey(pin);
				} else {
					ble_uart_submit_passkey(pin);
				}
				return;
			}
		} else if (evt == SWITCH_EVT_PUSH_LONG) {
			cur_screen = SCREEN_IDLE;
			k_mutex_unlock(&menu_lock);

			struct app_config_data cfg;

			app_config_get(&cfg);
			if (cfg.transport == APP_TRANSPORT_ESPNOW) {
				espnow_uart_cancel_passkey();
			} else {
				ble_uart_cancel_passkey();
			}
			return;
		}
		k_mutex_unlock(&menu_lock);
		menu_ui_render();
		return;
	}

	if (cur_screen == SCREEN_IDLE) {
		if (evt == SWITCH_EVT_PUSH_SHORT || evt == SWITCH_EVT_PUSH_LONG) {
			app_config_get(&edit_cfg);
			cur_screen = SCREEN_LIST;
			cursor_idx = 0;
			scroll_top = 0;
		}
		k_mutex_unlock(&menu_lock);
		if (cur_screen != SCREEN_IDLE) {
			menu_ui_render();
		}
		return;
	}

	if (cur_screen == SCREEN_LIST) {
		vcc_err = 0;
		if (evt == SWITCH_EVT_LEFT) {
			cursor_idx = (cursor_idx - 1 + ITEM_COUNT) % ITEM_COUNT;
			if (cursor_idx < scroll_top) {
				scroll_top = cursor_idx;
			} else if (cursor_idx >= scroll_top + LCD_MENU_MAX_ROWS) {
				scroll_top = cursor_idx - LCD_MENU_MAX_ROWS + 1;
			}
		} else if (evt == SWITCH_EVT_RIGHT) {
			cursor_idx = (cursor_idx + 1) % ITEM_COUNT;
			if (cursor_idx < scroll_top) {
				scroll_top = cursor_idx;
			} else if (cursor_idx >= scroll_top + LCD_MENU_MAX_ROWS) {
				scroll_top = cursor_idx - LCD_MENU_MAX_ROWS + 1;
			}
		} else if (evt == SWITCH_EVT_PUSH_LONG) {
			cur_screen = SCREEN_IDLE;
			k_mutex_unlock(&menu_lock);
			return;
		} else if (evt == SWITCH_EVT_PUSH_SHORT) {
			enum menu_item_id id = (enum menu_item_id)cursor_idx;

			/* Other items must not save the live H1 state as the power-up one */
			if (id == ITEM_VCC) {
				load_config(&edit_cfg);
			} else {
				app_config_get(&edit_cfg);
			}
			confirm_5v = false;

			if (id == ITEM_PAIR) {
				cur_screen = SCREEN_IDLE;
				k_mutex_unlock(&menu_lock);
				if (edit_cfg.transport == APP_TRANSPORT_ESPNOW) {
					espnow_uart_start_pairing();
				} else {
					ble_uart_start_pairing();
				}
				return;
			}
			if (id == ITEM_UNPAIR) {
				cur_screen = SCREEN_IDLE;
				k_mutex_unlock(&menu_lock);
				if (edit_cfg.transport == APP_TRANSPORT_ESPNOW) {
					espnow_uart_clear_bonds();
				} else {
					ble_uart_clear_bonds();
				}
				return;
			}
			if (id == ITEM_REBOOT) {
				cur_screen = SCREEN_IDLE;
				k_mutex_unlock(&menu_lock);
				schedule_reboot_now();
				return;
			}
			if (id == ITEM_EXIT) {
				cur_screen = SCREEN_IDLE;
				k_mutex_unlock(&menu_lock);
				return;
			}
			if (id == ITEM_NAME) {
				strncpy(name_buf, edit_cfg.device_name, sizeof(name_buf) - 1);
				name_buf[sizeof(name_buf) - 1] = '\0';
				name_pos = 0;
				edit_val_idx = find_char_idx(name_buf[0] ? name_buf[0] : 'E');
				cur_screen = SCREEN_EDIT_NAME;
			} else {
				if (id == ITEM_BAUD) {
					edit_val_idx = find_baud_idx(edit_cfg.uart_baudrate);
				} else if (id == ITEM_EMA_SEC) {
					edit_val_idx = find_ema_idx(edit_cfg.ema_sec);
				}
				cur_screen = SCREEN_EDIT_ITEM;
			}
		}
		k_mutex_unlock(&menu_lock);
		menu_ui_render();
		return;
	}

	if (cur_screen == SCREEN_EDIT_NAME) {
		int ccount = (int)(sizeof(name_charset) - 1);

		if (evt == SWITCH_EVT_LEFT) {
			edit_val_idx = (edit_val_idx - 1 + ccount) % ccount;
			name_buf[name_pos] = name_charset[edit_val_idx];
		} else if (evt == SWITCH_EVT_RIGHT) {
			edit_val_idx = (edit_val_idx + 1) % ccount;
			name_buf[name_pos] = name_charset[edit_val_idx];
		} else if (evt == SWITCH_EVT_PUSH_SHORT) {
			name_buf[name_pos] = name_charset[edit_val_idx];
			if (name_pos < 15) {
				name_pos++;
				if (name_buf[name_pos] == '\0') {
					name_buf[name_pos] = 'A';
					name_buf[name_pos + 1] = '\0';
				}
				edit_val_idx = find_char_idx(name_buf[name_pos]);
			} else {
				strncpy(edit_cfg.device_name, name_buf, sizeof(edit_cfg.device_name) - 1);
				app_config_save(&edit_cfg);
				cur_screen = SCREEN_LIST;
			}
		} else if (evt == SWITCH_EVT_PUSH_LONG) {
			if (name_pos > 0) {
				name_buf[name_pos] = '\0';
			}
			strncpy(edit_cfg.device_name, name_buf, sizeof(edit_cfg.device_name) - 1);
			app_config_save(&edit_cfg);
			cur_screen = SCREEN_LIST;
		}
		k_mutex_unlock(&menu_lock);
		menu_ui_render();
		return;
	}

	if (cur_screen == SCREEN_EDIT_ITEM) {
		int dir = (evt == SWITCH_EVT_RIGHT) ? 1 : ((evt == SWITCH_EVT_LEFT) ? -1 : 0);

		if (dir != 0) {
			confirm_5v = false;
			switch ((enum menu_item_id)cursor_idx) {
			case ITEM_VCC:
				edit_cfg.h1_vcc = (enum app_h1_vcc)(((int)edit_cfg.h1_vcc + dir + 3) % 3);
				break;
			case ITEM_FLOW:
				edit_cfg.flow_ctrl = !edit_cfg.flow_ctrl;
				break;
			case ITEM_USB_LIMIT:
				edit_cfg.usb_limit_ma = (edit_cfg.usb_limit_ma == APP_USB_LIMIT_MIN_MA)
								? APP_USB_LIMIT_MAX_MA
								: APP_USB_LIMIT_MIN_MA;
				break;
			case ITEM_MODE:
				edit_cfg.transport = (edit_cfg.transport == APP_TRANSPORT_BLE)
							     ? APP_TRANSPORT_ESPNOW
							     : APP_TRANSPORT_BLE;
				break;
			case ITEM_ROLE:
				edit_cfg.role = (edit_cfg.role == APP_BLE_ROLE_CENTRAL)
							? APP_BLE_ROLE_PERIPHERAL
							: APP_BLE_ROLE_CENTRAL;
				break;
			case ITEM_BAUD:
				edit_val_idx = (edit_val_idx + dir + (int)ARRAY_SIZE(baud_presets)) %
					       (int)ARRAY_SIZE(baud_presets);
				edit_cfg.uart_baudrate = baud_presets[edit_val_idx];
				break;
			case ITEM_CH:
				edit_cfg.wifi_channel = (uint8_t)(((int)edit_cfg.wifi_channel - 1 + dir + 13) % 13 + 1);
				break;
			case ITEM_TXWIN:
				edit_cfg.tx_win = (uint8_t)(((int)edit_cfg.tx_win - 1 + dir + 12) % 12 + 1);
				break;
			case ITEM_ADAPT_HI:
				edit_cfg.retry_hi = (uint8_t)(((int)edit_cfg.retry_hi - 1 + dir + 100) % 100 + 1);
				break;
			case ITEM_ADAPT_LO: {
				int max_lo = (edit_cfg.retry_hi > 1U) ? (int)edit_cfg.retry_hi : 1;

				edit_cfg.retry_lo = (uint8_t)(((int)edit_cfg.retry_lo + dir + max_lo) % max_lo);
				break;
			}
			case ITEM_EMA_SEC:
				edit_val_idx = (edit_val_idx + dir + (int)ARRAY_SIZE(ema_presets)) %
					       (int)ARRAY_SIZE(ema_presets);
				edit_cfg.ema_sec = ema_presets[edit_val_idx];
				break;
			case ITEM_SEC_PIN:
				edit_cfg.pin_required = !edit_cfg.pin_required;
				break;
			case ITEM_TLOG:
				edit_cfg.traffic_log = !edit_cfg.traffic_log;
				break;
			default:
				break;
			}
		} else if (evt == SWITCH_EVT_PUSH_SHORT && cursor_idx == ITEM_VCC &&
			   edit_cfg.h1_vcc == APP_H1_5V && !confirm_5v) {
			confirm_5v = true;
		} else if (evt == SWITCH_EVT_PUSH_SHORT) {
			cur_screen = SCREEN_LIST;
			k_mutex_unlock(&menu_lock);
			apply_edited_item();
			menu_ui_render();
			return;
		} else if (evt == SWITCH_EVT_PUSH_LONG) {
			cur_screen = SCREEN_LIST;
		}
		k_mutex_unlock(&menu_lock);
		menu_ui_render();
	}
}

void menu_ui_render(void)
{
	struct lcd_menu_view view;

	memset(&view, 0, sizeof(view));

	k_mutex_lock(&menu_lock, K_FOREVER);
	if (cur_screen == SCREEN_IDLE) {
		k_mutex_unlock(&menu_lock);
		return;
	}

	if (cur_screen == SCREEN_PIN_ENTRY) {
		snprintf(view.title, sizeof(view.title), "ENTER PEER PIN");
		view.row_count = 3;
		snprintf(view.rows[0], sizeof(view.rows[0]), "Match 6-digit PIN on peer:");
		char pin_line[32];
		int pos = 0;

		for (int i = 0; i < 6; i++) {
			if (i == pin_pos) {
				pos += snprintf(pin_line + pos, sizeof(pin_line) - pos,
						"[%u] ", pin_digits[i]);
			} else {
				pos += snprintf(pin_line + pos, sizeof(pin_line) - pos,
						" %u  ", pin_digits[i]);
			}
		}
		snprintf(view.rows[1], sizeof(view.rows[1]), "%s", pin_line);
		view.row_selected[1] = true;
		snprintf(view.rows[2], sizeof(view.rows[2]), "Digit %d/6", pin_pos + 1);
		snprintf(view.hint, sizeof(view.hint), "L/R:Digit  Push:Next  Hold:Cancel");
	} else if (cur_screen == SCREEN_LIST) {
		struct app_config_data cfg;

		load_config(&cfg);
		snprintf(view.title, sizeof(view.title), vcc_err ? "H1 POWER FAILED" : "W-UART MENU");
		view.row_count = LCD_MENU_MAX_ROWS;
		for (int r = 0; r < LCD_MENU_MAX_ROWS; r++) {
			int idx = scroll_top + r;

			if (idx >= ITEM_COUNT) {
				view.row_count = r;
				break;
			}
			format_item_label((enum menu_item_id)idx, &cfg,
					  view.rows[r], sizeof(view.rows[r]));
			view.row_selected[r] = (idx == cursor_idx);
		}
		snprintf(view.hint, sizeof(view.hint), "L/R:Move  Push:Edit  Hold:Exit");
	} else if (cur_screen == SCREEN_EDIT_ITEM) {
		snprintf(view.title, sizeof(view.title), "EDIT SETTING");
		view.row_count = 2;
		format_item_label((enum menu_item_id)cursor_idx, &edit_cfg,
				  view.rows[0], sizeof(view.rows[0]));
		view.row_selected[0] = true;
		if (confirm_5v) {
			snprintf(view.rows[1], sizeof(view.rows[1]), "Is the target made for 5 V?");
			snprintf(view.rows[2], sizeof(view.rows[2]), "PUSH AGAIN TO CONFIRM");
			view.row_selected[2] = true;
			view.row_count = 3;
		} else if (cursor_idx == ITEM_MODE || cursor_idx == ITEM_ROLE) {
			snprintf(view.rows[1], sizeof(view.rows[1]), "(Push saves & reboots)");
		} else {
			snprintf(view.rows[1], sizeof(view.rows[1]), "(Push applies & saves)");
		}
		snprintf(view.hint, sizeof(view.hint), "L/R:Change  Push:Save  Hold:Back");
	} else if (cur_screen == SCREEN_EDIT_NAME) {
		snprintf(view.title, sizeof(view.title), "EDIT NAME (POS %d)", name_pos + 1);
		view.row_count = 2;
		snprintf(view.rows[0], sizeof(view.rows[0]), "%s", name_buf);
		view.row_selected[0] = true;
		snprintf(view.rows[1], sizeof(view.rows[1]), "Char: [%c]", name_charset[edit_val_idx]);
		snprintf(view.hint, sizeof(view.hint), "L/R:Char  Push:Next  Hold:Save");
	}
	k_mutex_unlock(&menu_lock);

	lcd_ui_draw_menu(&view);
}
