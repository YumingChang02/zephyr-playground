#include "lcd_ui.h"

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(lcd_ui, LOG_LEVEL_INF);

#define LCD_MAX_W 320
#define LCD_STRIP_H 16

/* Signal colors: green above GOOD, red at or below WEAK (where ESP-NOW leaves 2 Mbps) */
#define LCD_RSSI_GOOD_DBM (-75)
#define LCD_RSSI_WEAK_DBM (-82)

static const struct device *const display_dev = DEVICE_DT_GET_OR_NULL(DT_CHOSEN(zephyr_display));
static const struct gpio_dt_spec bl_spec = GPIO_DT_SPEC_GET_OR(DT_ALIAS(lcd_bl), gpios, {0});

static K_MUTEX_DEFINE(lcd_mutex);
static uint16_t lcd_strip_buf[LCD_MAX_W * LCD_STRIP_H];
static uint16_t lcd_w = 240;
static uint16_t lcd_h = 136;
static bool lcd_ready;

/* CRC of what each strip currently shows; unchanged strips are not sent again */
#define LCD_MAX_STRIPS (LCD_MAX_W / LCD_STRIP_H)
static uint32_t strip_crc[LCD_MAX_STRIPS];
static bool strip_valid[LCD_MAX_STRIPS];

static inline uint16_t rgb565(uint8_t r5, uint8_t g6, uint8_t b5)
{
	uint16_t c = ((r5 & 0x1F) << 11) | ((g6 & 0x3F) << 5) | (b5 & 0x1F);

	return sys_cpu_to_be16(c);
}

/* Standard 5x7 ASCII font (0x20..0x7E), 5 columns per character, LSB = top */
static const uint8_t font5x7[95][5] = {
	{0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00},
	{0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
	{0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62},
	{0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
	{0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00},
	{0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
	{0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08},
	{0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
	{0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
	{0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
	{0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
	{0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
	{0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E},
	{0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
	{0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14},
	{0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
	{0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E},
	{0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
	{0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41},
	{0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
	{0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
	{0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
	{0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F},
	{0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
	{0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E},
	{0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
	{0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
	{0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
	{0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07},
	{0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
	{0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00},
	{0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40},
	{0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78},
	{0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20},
	{0x38,0x44,0x44,0x48,0x7F}, {0x38,0x54,0x54,0x54,0x18},
	{0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E},
	{0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00},
	{0x20,0x40,0x44,0x3D,0x00}, {0x7F,0x10,0x28,0x44,0x00},
	{0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78},
	{0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38},
	{0x7C,0x14,0x14,0x14,0x08}, {0x08,0x14,0x14,0x18,0x7C},
	{0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20},
	{0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C},
	{0x1C,0x20,0x40,0x20,0x1C}, {0x3C,0x40,0x30,0x40,0x3C},
	{0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C},
	{0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00},
	{0x00,0x00,0x7F,0x00,0x00}, {0x00,0x41,0x36,0x08,0x00},
	{0x08,0x04,0x08,0x10,0x08},
};

static void strip_draw_text(int strip_y0, int x, int y, const char *str,
			    uint16_t color, int scale)
{
	int pitch = 5 * scale + scale;

	while (*str && x < lcd_w) {
		unsigned char ch = (unsigned char)*str++;

		if (ch < 0x20 || ch > 0x7E) {
			ch = '?';
		}

		const uint8_t *glyph = font5x7[ch - 0x20];

		for (int col = 0; col < 5; col++) {
			uint8_t bits = glyph[col];

			for (int row = 0; row < 7; row++) {
				if ((bits >> row) & 1) {
					for (int sy = 0; sy < scale; sy++) {
						int py = y + row * scale + sy;

						if (py < strip_y0 || py >= strip_y0 + LCD_STRIP_H) {
							continue;
						}
						for (int sx = 0; sx < scale; sx++) {
							int px = x + col * scale + sx;

							if (px >= 0 && px < lcd_w) {
								lcd_strip_buf[(py - strip_y0) * lcd_w + px] = color;
							}
						}
					}
				}
			}
		}
		x += pitch;
	}
}

static void strip_fill_rect(int strip_y0, int x, int y, int w, int h, uint16_t color)
{
	for (int py = y; py < y + h; py++) {
		if (py < strip_y0 || py >= strip_y0 + LCD_STRIP_H) {
			continue;
		}
		for (int px = x; px < x + w; px++) {
			if (px >= 0 && px < lcd_w) {
				lcd_strip_buf[(py - strip_y0) * lcd_w + px] = color;
			}
		}
	}
}

static void strip_flush(int y0, int strip_h)
{
	size_t len = (size_t)lcd_w * strip_h * sizeof(uint16_t);
	uint32_t crc = crc32_ieee((const uint8_t *)lcd_strip_buf, len);
	size_t idx = (size_t)(y0 / LCD_STRIP_H);

	if (idx < LCD_MAX_STRIPS && strip_valid[idx] && strip_crc[idx] == crc) {
		return;
	}

	struct display_buffer_descriptor desc = {
		.buf_size = (uint32_t)len,
		.width = lcd_w,
		.height = (uint16_t)strip_h,
		.pitch = lcd_w,
	};
	int err = display_write(display_dev, 0, y0, &desc, lcd_strip_buf);

	if (idx < LCD_MAX_STRIPS) {
		strip_crc[idx] = crc;
		strip_valid[idx] = (err == 0);
	}
}

static void format_bps(char *out, size_t out_sz, const char *prefix, uint32_t bps)
{
	if (bps >= 10000) {
		snprintf(out, out_sz, "%s: %u.%u kbps", prefix, bps / 1000, (bps % 1000) / 100);
	} else {
		snprintf(out, out_sz, "%s: %u bps", prefix, bps);
	}
}

void lcd_ui_init(void)
{
	struct display_capabilities caps;

	if (!display_dev || !device_is_ready(display_dev)) {
		LOG_WRN("Display device not ready; LCD UI disabled");
		return;
	}

	display_get_capabilities(display_dev, &caps);
	lcd_w = (caps.x_resolution > 0 && caps.x_resolution <= LCD_MAX_W)
			? caps.x_resolution
			: 240;
	lcd_h = (caps.y_resolution > 0) ? caps.y_resolution : 136;
	lcd_ready = true;

	display_blanking_off(display_dev);

	if (bl_spec.port && device_is_ready(bl_spec.port)) {
		gpio_pin_configure_dt(&bl_spec, GPIO_OUTPUT_ACTIVE);
		gpio_pin_set_dt(&bl_spec, 1);
	}

	LOG_INF("ST7789 LCD initialized (%ux%u)", lcd_w, lcd_h);
}

void lcd_ui_update(const struct lcd_ui_state *state)
{
	if (!lcd_ready || !state) {
		return;
	}

	uint16_t bg = rgb565(2, 4, 3);
	uint16_t hdr_bg = rgb565(4, 10, 8);
	uint16_t line_c = rgb565(8, 16, 12);
	uint16_t cyan = rgb565(8, 56, 31);
	uint16_t green = rgb565(8, 56, 12);
	uint16_t amber = rgb565(31, 44, 4);
	uint16_t red = rgb565(31, 8, 4);
	uint16_t white = rgb565(31, 63, 31);
	uint16_t muted = rgb565(18, 36, 20);
	uint16_t bar_bg = rgb565(5, 10, 8);

	const char *role_str = (state->role == APP_BLE_ROLE_CENTRAL) ? "CENTRAL" : "PERIPH";
	const char *mode_str;
	uint16_t mode_col;

	char pin_mode_buf[32];

	if (state->pin_mode == WUART_PIN_DISPLAY) {
		snprintf(pin_mode_buf, sizeof(pin_mode_buf), "PAIR PIN: %06u", state->display_pin);
		mode_str = pin_mode_buf;
		mode_col = amber;
	} else if (state->ota_active) {
		snprintf(pin_mode_buf, sizeof(pin_mode_buf), "FIRMWARE UPDATE: %u%%",
			 state->ota_pct);
		mode_str = pin_mode_buf;
		mode_col = cyan;
	} else if (state->transport == APP_TRANSPORT_ESPNOW) {
		if (state->pairing_open) {
			mode_str = "MODE: ESP-NOW PAIRING";
			mode_col = amber;
		} else if (state->ble_ready) {
			mode_str = "MODE: ESP-NOW READY";
			mode_col = green;
		} else {
			mode_str = "MODE: ESP-NOW DISCOVER";
			mode_col = amber;
		}
	} else if (state->pairing_open) {
		mode_str = "MODE: PAIRING OPEN (JW)";
		mode_col = amber;
	} else if (state->ble_ready) {
		mode_str = "MODE: BLE BRIDGE READY";
		mode_col = green;
	} else if (state->ble_connected) {
		mode_str = "MODE: BLE CONNECTED";
		mode_col = cyan;
	} else {
		mode_str = (state->role == APP_BLE_ROLE_CENTRAL)
				   ? "MODE: BLE SCANNING"
				   : "MODE: BLE ADVERTISING";
		mode_col = amber;
	}

	char baud_line[32];
	char tx_line[32];
	char rx_line[32];
	char pkt_str[12];
	char fec_str[12];
	char buf_line[20];
	char err_line[24];
	char sig_str[16] = "";
	char pwr_str[16] = "";
	uint16_t sig_col = muted;

	uint8_t pct = (state->buf_pct > 100U) ? 100U : state->buf_pct;
	uint8_t dpct = (state->drop_pct > 100U) ? 100U : state->drop_pct;
	uint8_t rpct = (state->retry_pct > 100U) ? 100U : state->retry_pct;
	bool buf_alert = (pct > 85U);
	uint16_t bar_col = buf_alert ? red : ((pct >= 60U) ? amber : green);

	snprintf(baud_line, sizeof(baud_line), "UART0: %u 8N1", state->uart_baudrate);
	format_bps(tx_line, sizeof(tx_line), "TX", state->tx_bps);
	format_bps(rx_line, sizeof(rx_line), "RX", state->rx_bps);
	snprintf(pkt_str, sizeof(pkt_str), "%uB", state->pkt_size);
	if (state->fec_n > 0U) {
		snprintf(fec_str, sizeof(fec_str), "F:%u", state->fec_n);
	} else {
		snprintf(fec_str, sizeof(fec_str), "F:OFF");
	}
	snprintf(buf_line, sizeof(buf_line), buf_alert ? "BUF!%u%%" : "BUF:%u%%", pct);
	snprintf(err_line, sizeof(err_line), "D:%u%% R:%u%%", dpct, rpct);

	if (state->transport == APP_TRANSPORT_ESPNOW) {
		if (state->ble_connected && state->rssi < 0) {
			snprintf(sig_str, sizeof(sig_str), "SIG:%ddBm", state->rssi);
			sig_col = (state->rssi > LCD_RSSI_GOOD_DBM)
					  ? green
					  : ((state->rssi > LCD_RSSI_WEAK_DBM) ? amber : red);
		} else {
			snprintf(sig_str, sizeof(sig_str), "SIG:--");
		}
		if (state->tx_power_qdbm > 0U) {
			snprintf(pwr_str, sizeof(pwr_str), "PWR:%udBm", state->tx_power_qdbm / 4U);
		} else {
			snprintf(pwr_str, sizeof(pwr_str), "PWR:--");
		}
	}

	int role_x = (int)lcd_w - (int)strlen(role_str) * 12 - 8;
	int y_mode = (lcd_h >= 160) ? 28 : 24;
	int y_baud = (lcd_h >= 160) ? 48 : 36;
	/* Small text at the right edge; beside the baud rate only if the mode text is large */
	int y_sig = (lcd_w >= 300) ? y_baud : y_mode;
	int y_pwr = (lcd_w >= 300) ? y_baud + 9 : y_baud;
	int sig_x = (int)lcd_w - (int)strlen(sig_str) * 6 - 8;
	int pwr_x = (int)lcd_w - (int)strlen(pwr_str) * 6 - 8;
	int y_div = (lcd_h >= 160) ? 66 : 48;
	int y_tx = (lcd_h >= 160) ? 72 : 53;
	int y_rx = (lcd_h >= 160) ? 94 : 73;
	int y_div2 = (lcd_h >= 160) ? 114 : 92;
	int y_buf_txt = (lcd_h >= 160) ? 118 : 95;
	int y_bar = (lcd_h >= 160) ? 135 : 105;
	int y_bar2 = (lcd_h >= 160) ? 152 : 120;
	int bar_h = (lcd_h >= 160) ? 14 : 11;
	int bar_x = 8;
	int bar_w = (int)lcd_w - 16;
	int fill_w = (bar_w - 2) * (int)pct / 100;
	int bar_mid = bar_x + bar_w / 2;
	int half_w = (bar_w / 2) - 1;
	int drop_w = half_w * (int)dpct / 100;
	int retx_w = half_w * (int)rpct / 100;

	k_mutex_lock(&lcd_mutex, K_FOREVER);

	for (int y0 = 0; y0 < lcd_h; y0 += LCD_STRIP_H) {
		int strip_h = (y0 + LCD_STRIP_H <= lcd_h) ? LCD_STRIP_H : (lcd_h - y0);

		for (int i = 0; i < lcd_w * strip_h; i++) {
			lcd_strip_buf[i] = bg;
		}

		strip_fill_rect(y0, 0, 0, lcd_w, 22, hdr_bg);
		strip_fill_rect(y0, 0, 22, lcd_w, 1, line_c);
		strip_draw_text(y0, 8, 5, "W-UART", cyan, 2);
		strip_draw_text(y0, role_x, 5, role_str,
				state->role == APP_BLE_ROLE_CENTRAL ? amber : green, 2);

		strip_draw_text(y0, 8, y_mode, mode_str, mode_col, (lcd_w >= 300) ? 2 : 1);
		strip_draw_text(y0, 8, y_baud, baud_line, muted, (lcd_w >= 300) ? 2 : 1);
		strip_draw_text(y0, sig_x, y_sig, sig_str, sig_col, 1);
		strip_draw_text(y0, pwr_x, y_pwr, pwr_str, muted, 1);

		int meta_scale = (lcd_w >= 300) ? 2 : 1;
		int meta_char_w = 6 * meta_scale;
		int meta_y_off = (meta_scale == 1) ? 3 : 0;
		int box_w = (meta_scale == 2) ? 6 : 4;
		int box_h = (meta_scale == 2) ? 12 : 7;
		int box_gap = (meta_scale == 2) ? 3 : 2;
		int boxes_w = 4 * box_w + 3 * box_gap;
		int boxes_x = (int)lcd_w - boxes_w - 8;
		int pkt_x = boxes_x - (int)strlen(pkt_str) * meta_char_w - ((meta_scale == 2) ? 6 : 4);
		int fec_x = boxes_x - (int)strlen(fec_str) * meta_char_w - ((meta_scale == 2) ? 6 : 4);

		uint16_t tier_col = muted;
		uint16_t fec_col = muted;

		if (state->ble_connected) {
			if (state->pkt_tier == 0U) {
				tier_col = green;
			} else if (state->pkt_tier <= 2U) {
				tier_col = amber;
			} else {
				tier_col = red;
			}
			if (state->fec_tier == 0U) {
				fec_col = green;
			} else if (state->fec_tier <= 2U) {
				fec_col = amber;
			} else {
				fec_col = red;
			}
		}

		strip_fill_rect(y0, 0, y_div, lcd_w, 1, line_c);
		strip_draw_text(y0, 8, y_tx, tx_line, white, 2);
		strip_draw_text(y0, fec_x, y_tx + meta_y_off, fec_str, fec_col, meta_scale);
		for (int t = 0; t < 4; t++) {
			int bx = boxes_x + t * (box_w + box_gap);
			int by = y_tx + meta_y_off;
			bool active = state->ble_connected && ((int)state->fec_tier == t);

			strip_fill_rect(y0, bx, by, box_w, box_h,
					active ? fec_col : line_c);
			if (!active && box_w > 2 && box_h > 2) {
				strip_fill_rect(y0, bx + 1, by + 1,
						box_w - 2, box_h - 2, bg);
			}
		}
		strip_draw_text(y0, 8, y_rx, rx_line, cyan, 2);
		strip_draw_text(y0, pkt_x, y_rx + meta_y_off, pkt_str, tier_col, meta_scale);
		for (int t = 0; t < 4; t++) {
			int bx = boxes_x + t * (box_w + box_gap);
			int by = y_rx + meta_y_off;
			bool active = state->ble_connected && ((int)state->pkt_tier == t);

			strip_fill_rect(y0, bx, by, box_w, box_h,
					active ? tier_col : line_c);
			if (!active && box_w > 2 && box_h > 2) {
				strip_fill_rect(y0, bx + 1, by + 1,
						box_w - 2, box_h - 2, bg);
			}
		}

		int err_x = (int)lcd_w - (int)strlen(err_line) * meta_char_w - 8;

		strip_fill_rect(y0, 0, y_div2, lcd_w, 1, line_c);
		strip_draw_text(y0, 8, y_buf_txt, buf_line,
				buf_alert ? red : muted, meta_scale);
		strip_draw_text(y0, err_x, y_buf_txt, err_line,
				(dpct > 0U) ? red : ((rpct > 0U) ? amber : muted), meta_scale);

		strip_fill_rect(y0, bar_x, y_bar, bar_w, bar_h, line_c);
		strip_fill_rect(y0, bar_x + 1, y_bar + 1, bar_w - 2, bar_h - 2, bar_bg);
		if (fill_w > 0) {
			strip_fill_rect(y0, bar_x + 1, y_bar + 1, fill_w, bar_h - 2, bar_col);
		}

		strip_fill_rect(y0, bar_x, y_bar2, bar_w, bar_h, line_c);
		strip_fill_rect(y0, bar_x + 1, y_bar2 + 1, bar_w - 2, bar_h - 2, bar_bg);
		if (drop_w > 0) {
			strip_fill_rect(y0, bar_mid - drop_w, y_bar2 + 1, drop_w, bar_h - 2, red);
		}
		if (retx_w > 0) {
			strip_fill_rect(y0, bar_mid + 1, y_bar2 + 1, retx_w, bar_h - 2, amber);
		}
		strip_fill_rect(y0, bar_mid, y_bar2 + 1, 1, bar_h - 2, white);

		strip_flush(y0, strip_h);
	}

	k_mutex_unlock(&lcd_mutex);
}

void lcd_ui_draw_menu(const struct lcd_menu_view *view)
{
	if (!lcd_ready || !view) {
		return;
	}

	uint16_t bg = rgb565(0, 0, 0);
	uint16_t hdr_bg = rgb565(3, 8, 12);
	uint16_t line_c = rgb565(6, 12, 16);
	uint16_t sel_bg = rgb565(4, 16, 22);
	uint16_t cyan = rgb565(0, 56, 31);
	uint16_t white = rgb565(31, 63, 31);
	uint16_t amber = rgb565(31, 48, 0);
	uint16_t muted = rgb565(18, 36, 20);

	k_mutex_lock(&lcd_mutex, K_FOREVER);

	for (int y0 = 0; y0 < lcd_h; y0 += LCD_STRIP_H) {
		int strip_h = (y0 + LCD_STRIP_H <= lcd_h) ? LCD_STRIP_H : (lcd_h - y0);

		for (int i = 0; i < lcd_w * strip_h; i++) {
			lcd_strip_buf[i] = bg;
		}

		strip_fill_rect(y0, 0, 0, lcd_w, 22, hdr_bg);
		strip_fill_rect(y0, 0, 22, lcd_w, 1, line_c);
		strip_draw_text(y0, 8, 5, view->title, cyan, 2);

		int row_h = 18;
		int y_start = 26;

		for (int r = 0; r < view->row_count && r < LCD_MENU_MAX_ROWS; r++) {
			int ry = y_start + r * row_h;

			if (view->row_selected[r]) {
				strip_fill_rect(y0, 4, ry, lcd_w - 8, row_h - 2, sel_bg);
			}
			strip_draw_text(y0, 8, ry + 4, view->rows[r],
					view->row_selected[r] ? amber : white, 1);
		}

		strip_fill_rect(y0, 0, lcd_h - 14, lcd_w, 1, line_c);
		strip_draw_text(y0, 8, lcd_h - 11, view->hint, muted, 1);

		strip_flush(y0, strip_h);
	}

	k_mutex_unlock(&lcd_mutex);
}
