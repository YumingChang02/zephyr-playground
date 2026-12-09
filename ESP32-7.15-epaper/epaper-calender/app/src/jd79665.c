#include "jd79665.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(jd79665, LOG_LEVEL_INF);

/* Pin definitions from ESP32-C5-WROOM-1U schematic:
 * IO0  = LCD_SCL (SPI2 SCLK)
 * IO3  = LCD_SDA (SPI2 MOSI)
 * IO7  = LCD_CS
 * IO8  = LCD_DC
 * IO9  = LCD_RST
 * IO10 = BUSY_N
 */
#define EPD_CS_PIN    7
#define EPD_DC_PIN    8
#define EPD_RST_PIN   9
#define EPD_BUSY_PIN  10

static const struct device *gpio0_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static const struct device *spi2_dev = DEVICE_DT_GET(DT_NODELABEL(spi2));

static struct spi_config spi_cfg = {
	.frequency = 4000000, /* 4 MHz */
	.operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_CONTROLLER,
	.slave = 0,
};

static void epd_wait_busy_step(uint32_t timeout_ms, uint32_t step_ms)
{
	/* JD79665 BUSY_N: LOW = busy, HIGH = idle */
	uint32_t elapsed = 0;
	while (gpio_pin_get_raw(gpio0_dev, EPD_BUSY_PIN) == 0 && elapsed < timeout_ms) {
		k_msleep(step_ms);
		elapsed += step_ms;
	}
	if (elapsed >= timeout_ms) {
		LOG_WRN("EPD BUSY timeout after %u ms", timeout_ms);
	} else {
		LOG_INF("EPD BUSY ready after %u ms", elapsed);
	}
}

static void epd_wait_busy(uint32_t timeout_ms)
{
	epd_wait_busy_step(timeout_ms, 10);
}

static void epd_send_cmd(uint8_t cmd)
{
	gpio_pin_set_raw(gpio0_dev, EPD_DC_PIN, 0);
	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 0);

	struct spi_buf buf = { .buf = &cmd, .len = 1 };
	struct spi_buf_set tx = { .buffers = &buf, .count = 1 };
	spi_write(spi2_dev, &spi_cfg, &tx);

	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 1);
}

static void epd_send_data(const uint8_t *data, size_t len)
{
	gpio_pin_set_raw(gpio0_dev, EPD_DC_PIN, 1);
	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 0);

	struct spi_buf buf = { .buf = (void *)data, .len = len };
	struct spi_buf_set tx = { .buffers = &buf, .count = 1 };
	spi_write(spi2_dev, &spi_cfg, &tx);

	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 1);
}

static void epd_send_data_byte(uint8_t val)
{
	epd_send_data(&val, 1);
}

static void epd_reset(void)
{
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 1);
	k_msleep(20);
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 0);
	k_msleep(10);
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 1);
	k_msleep(20);
	epd_wait_busy(2000);
}

int jd79665_init(void)
{
	if (!device_is_ready(gpio0_dev) || !device_is_ready(spi2_dev)) {
		LOG_ERR("GPIO0 or SPI2 device not ready");
		return -ENODEV;
	}

	gpio_pin_configure(gpio0_dev, EPD_CS_PIN, GPIO_OUTPUT_HIGH);
	gpio_pin_configure(gpio0_dev, EPD_DC_PIN, GPIO_OUTPUT_LOW);
	gpio_pin_configure(gpio0_dev, EPD_RST_PIN, GPIO_OUTPUT_HIGH);
	gpio_pin_configure(gpio0_dev, EPD_BUSY_PIN, GPIO_INPUT | GPIO_PULL_UP);

	epd_reset();

	/* JD79665 initialization sequence for 800x480 (HINK-E075A121) */
	epd_send_cmd(0x4D);
	epd_send_data_byte(0x78);

	epd_send_cmd(0x00); /* PSR: Panel Setting */
	epd_send_data_byte(0x0F);
	epd_send_data_byte(0x29);

	epd_send_cmd(0x01); /* PWR: Power Setting */
	epd_send_data_byte(0x07);
	epd_send_data_byte(0x00);

	epd_send_cmd(0x03); /* POFS: Power Off Sequence */
	epd_send_data_byte(0x10);
	epd_send_data_byte(0x54);
	epd_send_data_byte(0x44);

	epd_send_cmd(0x06); /* BTST: Booster Soft Start */
	epd_send_data_byte(0x0F);
	epd_send_data_byte(0x0A);
	epd_send_data_byte(0x2F);
	epd_send_data_byte(0x25);
	epd_send_data_byte(0x22);
	epd_send_data_byte(0x2E);
	epd_send_data_byte(0x21);

	epd_send_cmd(0x50); /* CDI: VCOM and Data Interval */
	epd_send_data_byte(0x37);

	epd_send_cmd(0x60); /* TCON */
	epd_send_data_byte(0x02);
	epd_send_data_byte(0x02);

	epd_send_cmd(0x61); /* TRES: 800x480 */
	epd_send_data_byte((EPD_WIDTH >> 8) & 0xFF);
	epd_send_data_byte(EPD_WIDTH & 0xFF);
	epd_send_data_byte((EPD_HEIGHT >> 8) & 0xFF);
	epd_send_data_byte(EPD_HEIGHT & 0xFF);

	epd_send_cmd(0xE7);
	epd_send_data_byte(0x1C);

	epd_send_cmd(0xE3);
	epd_send_data_byte(0x22);

	epd_send_cmd(0xB6);
	epd_send_data_byte(0x6F);

	epd_send_cmd(0xB4);
	epd_send_data_byte(0xD0);

	epd_send_cmd(0xE9);
	epd_send_data_byte(0x01);

	epd_send_cmd(0x30); /* PLL Control */
	epd_send_data_byte(0x08);

	epd_send_cmd(0x04); /* Power On */
	epd_wait_busy(5000);

	LOG_INF("JD79665 initialized (800x480 B/W mode)");
	return 0;
}

void jd79665_display_bw(const uint8_t *bw_fb)
{
	/* Expand 1-bpp (100 bytes/row) -> 2-bpp (200 bytes/row) on the fly */
	uint8_t row_buf[EPD_WIDTH / 4];

	epd_send_cmd(0x10); /* Data Start Transmission */
	for (int y = 0; y < EPD_HEIGHT; y++) {
		const uint8_t *src = &bw_fb[y * (EPD_WIDTH / 8)];
		for (int bx = 0; bx < (EPD_WIDTH / 8); bx++) {
			uint8_t b = src[bx];
			uint8_t hi = 0;
			uint8_t lo = 0;
			/* 1-bit: 1=White(0b01), 0=Black(0b00) */
			for (int k = 0; k < 4; k++) {
				hi = (hi << 2) | ((b & (0x80 >> k)) ? 0x01 : 0x00);
				lo = (lo << 2) | ((b & (0x08 >> k)) ? 0x01 : 0x00);
			}
			row_buf[bx * 2] = hi;
			row_buf[bx * 2 + 1] = lo;
		}
		epd_send_data(row_buf, sizeof(row_buf));
	}

	LOG_INF("Refreshing EPD...");
	epd_send_cmd(0x12); /* Display Refresh */
	epd_send_data_byte(0x00);
	k_msleep(20);
	epd_wait_busy_step(30000, 50);
	LOG_INF("EPD refresh complete");
}

void jd79665_sleep(void)
{
	epd_send_cmd(0x02); /* Power Off */
	epd_send_data_byte(0x00);
	epd_wait_busy(5000);

	epd_send_cmd(0x07); /* Deep Sleep */
	epd_send_data_byte(0xA5);
	gpio_pin_configure(gpio0_dev, EPD_BUSY_PIN, GPIO_INPUT);
	LOG_INF("JD79665 entered deep sleep");
}
