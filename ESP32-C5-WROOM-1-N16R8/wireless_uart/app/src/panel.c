#include "panel.h"

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#define USER_NODE DT_PATH(zephyr_user)
#define SPI_NODE DT_NODELABEL(spi2)

#define CMD_SWRESET 0x01
#define CMD_SLPOUT 0x11
#define CMD_INVOFF 0x20
#define CMD_INVON 0x21
#define CMD_DISPON 0x29
#define CMD_CASET 0x2A
#define CMD_RASET 0x2B
#define CMD_RAMWR 0x2C
#define CMD_MADCTL 0x36
#define CMD_COLMOD 0x3A

PINCTRL_DT_DEFINE(SPI_NODE);

static const struct device *const spi = DEVICE_DT_GET(SPI_NODE);
static const struct spi_config spi_cfg = {
	.frequency = CONFIG_APP_LCD_SPI_HZ,
	.operation = SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
};

static const struct gpio_dt_spec en = GPIO_DT_SPEC_GET(USER_NODE, lcd_en_gpios);
static const struct gpio_dt_spec mosi = GPIO_DT_SPEC_GET(USER_NODE, lcd_mosi_gpios);
static const struct gpio_dt_spec sclk = GPIO_DT_SPEC_GET(USER_NODE, lcd_sclk_gpios);
static const struct gpio_dt_spec dc = GPIO_DT_SPEC_GET(USER_NODE, lcd_dc_gpios);
static const struct gpio_dt_spec cs = GPIO_DT_SPEC_GET(USER_NODE, lcd_cs_gpios);
static const struct gpio_dt_spec bl = GPIO_DT_SPEC_GET(USER_NODE, lcd_bl_gpios);

void panel_off(void)
{
	(void)gpio_pin_configure_dt(&bl, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&cs, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&dc, GPIO_OUTPUT_INACTIVE);
	/* These two also take the pins back from the SPI controller */
	(void)gpio_pin_configure_dt(&sclk, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&mosi, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&en, GPIO_OUTPUT_INACTIVE);
}

static int panel_safe_pins(void)
{
	panel_off();
	return 0;
}
SYS_INIT(panel_safe_pins, PRE_KERNEL_2, 0);

static int spi_send(const void *data, size_t len)
{
	const struct spi_buf buf = {.buf = (void *)data, .len = len};
	const struct spi_buf_set set = {.buffers = &buf, .count = 1};

	return spi_write(spi, &spi_cfg, &set);
}

static int command(uint8_t cmd, const void *data, size_t len)
{
	(void)gpio_pin_set_dt(&dc, 0);
	(void)gpio_pin_set_dt(&cs, 0);

	int err = spi_send(&cmd, 1);

	(void)gpio_pin_set_dt(&dc, 1);
	if (err == 0 && len > 0U) {
		err = spi_send(data, len);
	}
	(void)gpio_pin_set_dt(&cs, 1);
	return err;
}

int panel_write_rows(uint16_t y, uint16_t rows, const uint16_t *pixels)
{
	const uint16_t cols[2] = {0, sys_cpu_to_be16(PANEL_W - 1)};
	const uint16_t lines[2] = {sys_cpu_to_be16(y), sys_cpu_to_be16(y + rows - 1)};
	int err = command(CMD_CASET, cols, sizeof(cols));

	if (err == 0) {
		err = command(CMD_RASET, lines, sizeof(lines));
	}
	if (err == 0) {
		err = command(CMD_RAMWR, pixels, (size_t)rows * PANEL_W * sizeof(*pixels));
	}
	return err;
}

static int panel_start(void)
{
	static const uint16_t black[PANEL_W * 4];
	const uint8_t madctl = CONFIG_APP_LCD_MADCTL;
	const uint8_t colmod = 0x55; /* RGB565 */
	int err = command(CMD_SWRESET, NULL, 0);

	k_msleep(150);
	if (err == 0) {
		err = command(CMD_SLPOUT, NULL, 0);
	}
	k_msleep(120);
	if (err == 0) {
		err = command(CMD_COLMOD, &colmod, 1);
	}
	if (err == 0) {
		err = command(CMD_MADCTL, &madctl, 1);
	}
	if (err == 0) {
		err = command(IS_ENABLED(CONFIG_APP_LCD_INVERT) ? CMD_INVON : CMD_INVOFF, NULL, 0);
	}
	for (uint16_t y = 0; err == 0 && y < PANEL_H; y += 4U) {
		err = panel_write_rows(y, 4, black);
	}
	return err ? err : command(CMD_DISPON, NULL, 0);
}

int panel_on(void)
{
	int err;

	panel_off();
	(void)gpio_pin_set_dt(&en, 1);
	k_msleep(150); /* the board releases the screen's reset meanwhile */
	(void)gpio_pin_set_dt(&cs, 1);

	/* The first call starts the driver, which also takes the pins */
	err = device_is_ready(spi) ? pinctrl_apply_state(PINCTRL_DT_DEV_CONFIG_GET(SPI_NODE),
							 PINCTRL_STATE_DEFAULT)
				   : device_init(spi);
	if (err == 0) {
		err = panel_start();
	}
	if (err) {
		panel_off();
		return err;
	}
	(void)gpio_pin_set_dt(&bl, 1);
	return 0;
}
