#include "epd1in54.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(epd, LOG_LEVEL_INF);

/* Pin definitions for Waveshare ESP32-C6-ePaper-1.54 */
#define EPD_CS_PIN    7
#define EPD_DC_PIN    15
#define EPD_RST_PIN   11
#define EPD_BUSY_PIN  10

static const struct device *gpio0_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static const struct device *spi2_dev = DEVICE_DT_GET(DT_NODELABEL(spi2));

#if DT_NODE_HAS_STATUS(DT_NODELABEL(tca9554), okay)
static const struct device *tca_dev = DEVICE_DT_GET(DT_NODELABEL(tca9554));
#else
static const struct device *tca_dev = NULL;
#endif

/* TCA9554 outputs */
#define EXIO_EPD_PWR   0
#define EXIO_AUDIO_PWR 1
#define EXIO_BAT_CTRL  5

static struct spi_config spi_cfg;
static bool epd_ready;

/* Framebuffer: 200 x 200 bits = 5000 bytes. 1 = White, 0 = Black */
static uint8_t epd_buffer[EPD_BUFFER_SIZE];

static void epd_wait_busy(void)
{
	/* BUSY pin: 1 is busy, 0 is idle */
	int timeout = 500; /* max 5 seconds */
	while (gpio_pin_get_raw(gpio0_dev, EPD_BUSY_PIN) == 1 && timeout-- > 0) {
		k_msleep(10);
	}
}

static void epd_send_cmd(uint8_t cmd)
{
	gpio_pin_set_raw(gpio0_dev, EPD_DC_PIN, 0); // DC = Low (Command)
	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 0); // CS = Low

	struct spi_buf buf = {
		.buf = &cmd,
		.len = 1,
	};
	struct spi_buf_set tx = {
		.buffers = &buf,
		.count = 1,
	};
	spi_write(spi2_dev, &spi_cfg, &tx);

	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 1); // CS = High
}

static void epd_send_data(const uint8_t *data, size_t len)
{
	gpio_pin_set_raw(gpio0_dev, EPD_DC_PIN, 1); // DC = High (Data)
	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 0); // CS = Low

	struct spi_buf buf = {
		.buf = (void *)data,
		.len = len,
	};
	struct spi_buf_set tx = {
		.buffers = &buf,
		.count = 1,
	};
	spi_write(spi2_dev, &spi_cfg, &tx);

	gpio_pin_set_raw(gpio0_dev, EPD_CS_PIN, 1); // CS = High
}

static void epd_send_data_byte(uint8_t data)
{
	epd_send_data(&data, 1);
}

static void epd_reset(void)
{
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 1);
	k_msleep(20);
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 0);
	k_msleep(20);
	gpio_pin_set_raw(gpio0_dev, EPD_RST_PIN, 1);
	k_msleep(20);
	epd_wait_busy();
}

int board_power_init(void)
{
	if (!tca_dev || !device_is_ready(tca_dev)) {
		return -ENODEV;
	}

	/* Latch battery power first: until then the board only runs while PWR is held */
	int ret = gpio_pin_configure(tca_dev, EXIO_BAT_CTRL, GPIO_OUTPUT_HIGH);

	/* Pull-ups on the board enable both of these rails unless they are driven low */
	int err = gpio_pin_configure(tca_dev, EXIO_AUDIO_PWR, GPIO_OUTPUT_LOW);
	if (ret == 0) {
		ret = err;
	}
	err = gpio_pin_configure(tca_dev, EXIO_EPD_PWR, GPIO_OUTPUT_LOW);
	if (ret == 0) {
		ret = err;
	}
	return ret;
}

int epd_init(void)
{
	if (!device_is_ready(gpio0_dev) || !device_is_ready(spi2_dev)) {
		LOG_ERR("GPIO or SPI not ready");
		return -ENODEV;
	}

	/* Turn on EPD power rail */
	if (tca_dev && device_is_ready(tca_dev)) {
		int ret = gpio_pin_configure(tca_dev, EXIO_EPD_PWR, GPIO_OUTPUT_HIGH);
		if (ret < 0) {
			LOG_ERR("Failed to power EPD: %d", ret);
			return ret;
		}
		k_msleep(50);
	}

	/* Configure native GPIOs */
	gpio_pin_configure(gpio0_dev, EPD_CS_PIN, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure(gpio0_dev, EPD_DC_PIN, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure(gpio0_dev, EPD_RST_PIN, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure(gpio0_dev, EPD_BUSY_PIN, GPIO_INPUT | GPIO_PULL_UP);

	spi_cfg.operation = SPI_WORD_SET(8) | SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB;
	spi_cfg.frequency = 4000000;
	spi_cfg.slave = 0;

	/* Reset hardware */
	epd_reset();

	/* Software initialization sequence for SSD1681 */
	epd_send_cmd(0x12); // SWRESET
	epd_wait_busy();

	epd_send_cmd(0x01); // Driver output control
	epd_send_data_byte(0xC7); // (200 - 1) & 0xFF
	epd_send_data_byte(0x00);
	epd_send_data_byte(0x00);

	epd_send_cmd(0x11); // Data entry mode
	epd_send_data_byte(0x03); // X increment, Y increment

	epd_send_cmd(0x44); // Set Ram-X address start/end
	epd_send_data_byte(0x00);
	epd_send_data_byte(0x18); // 0x18 = 24 -> (24+1)*8 = 200 pixels

	epd_send_cmd(0x45); // Set Ram-Y address start/end
	epd_send_data_byte(0x00);
	epd_send_data_byte(0x00);
	epd_send_data_byte(0xC7); // 199
	epd_send_data_byte(0x00);

	epd_send_cmd(0x3C); // Border waveform
	epd_send_data_byte(0x05);

	epd_send_cmd(0x18); // Temperature sensor control
	epd_send_data_byte(0x80); // Internal temperature sensor

	epd_send_cmd(0x4E); // Set RAM x address counter
	epd_send_data_byte(0x00);

	epd_send_cmd(0x4F); // Set RAM y address counter
	epd_send_data_byte(0x00);
	epd_send_data_byte(0x00);

	epd_wait_busy();

	epd_clear_white();
	epd_ready = true;
	return 0;
}

void epd_clear_black(void)
{
	memset(epd_buffer, 0x00, sizeof(epd_buffer));
}

void epd_clear_white(void)
{
	memset(epd_buffer, 0xFF, sizeof(epd_buffer));
}

void epd_draw_pixel(int x, int y, bool colored)
{
	if (x < 0 || x >= EPD_WIDTH || y < 0 || y >= EPD_HEIGHT) {
		return;
	}

	int index = (x / 8) + (y * (EPD_WIDTH / 8));
	int bit = 7 - (x % 8);

	if (colored) {
		/* Black pixel (0 in SSD1681 RAM) */
		epd_buffer[index] &= ~(1 << bit);
	} else {
		/* White pixel (1 in SSD1681 RAM) */
		epd_buffer[index] |= (1 << bit);
	}
}

void epd_display_frame(void)
{
	/* Set RAM X and Y counter */
	epd_send_cmd(0x4E);
	epd_send_data_byte(0x00);
	epd_send_cmd(0x4F);
	epd_send_data_byte(0x00);
	epd_send_data_byte(0x00);

	/* Write black/white RAM */
	epd_send_cmd(0x24);
	epd_send_data(epd_buffer, sizeof(epd_buffer));

	/* Display update control 2 */
	epd_send_cmd(0x22);
	epd_send_data_byte(0xF7); // Load LUT with DISPLAY Mode 1

	/* Master Activation */
	epd_send_cmd(0x20);
	epd_wait_busy();
}

void epd_deep_sleep(void)
{
	if (!epd_ready) {
		return; /* Never powered up this session */
	}
	epd_ready = false;

	epd_send_cmd(0x10); // Deep Sleep mode
	epd_send_data_byte(0x01); // Enter deep sleep
	k_msleep(100);
}

void epd_power_off(void)
{
	if (tca_dev && device_is_ready(tca_dev)) {
		gpio_pin_set_raw(tca_dev, EXIO_EPD_PWR, 0);
	}

	/* Disconnect EPD and SPI2 GPIOs to prevent back-powering leakage */
	if (device_is_ready(gpio0_dev)) {
		static const gpio_pin_t epd_pins[] = {
			EPD_CS_PIN,
			EPD_DC_PIN,
			EPD_RST_PIN,
			EPD_BUSY_PIN,
			4, /* SPIM2 MISO */
			5, /* SPIM2 MOSI */
			6, /* SPIM2 SCLK */
		};

		for (size_t i = 0; i < sizeof(epd_pins) / sizeof(epd_pins[0]); i++) {
			gpio_pin_configure(gpio0_dev, epd_pins[i], GPIO_DISCONNECTED);
		}
	}
}

void epd_battery_power_off(void)
{
	if (tca_dev && device_is_ready(tca_dev)) {
		gpio_pin_set_raw(tca_dev, EXIO_BAT_CTRL, 0); /* Release battery latch */
	}
}
