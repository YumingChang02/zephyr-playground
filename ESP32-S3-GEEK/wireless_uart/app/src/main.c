#include "app_config.h"
#include "ble_uart.h"
#include "lcd_ui.h"
#include "softap_portal.h"
#include "uart_bridge.h"

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define TRIGGER_BTN_NODE DT_ALIAS(sw0)
#define LONG_PRESS_MS 1500

static const struct gpio_dt_spec trigger_btn = GPIO_DT_SPEC_GET(TRIGGER_BTN_NODE, gpios);
static struct gpio_callback btn_cb_data;
static int64_t btn_press_ms;
static struct k_work_delayable long_press_work;
static struct k_work short_press_work;

static int on_uart0_rx(const uint8_t *data, size_t len)
{
	int err = ble_uart_send(data, len);

	if (err && err != -ENOTCONN && err != -EACCES && err != -ENOMEM && err != -EAGAIN) {
		LOG_WRN("ble_uart_send(%zu B) failed: %d", len, err);
	}
	return err;
}

static void on_ble_rx(const uint8_t *data, size_t len)
{
	uart_bridge_write(data, len);
}

static void long_press_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_INF("Trigger button long press: toggling SoftAP config portal");
	softap_portal_toggle();
}

static void short_press_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_INF("Trigger button short press: opening BLE Just Works pairing window");
	ble_uart_start_pairing();
}

static void button_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	int val = gpio_pin_get_dt(&trigger_btn);

	if (val > 0) {
		btn_press_ms = k_uptime_get();
		k_work_reschedule(&long_press_work, K_MSEC(LONG_PRESS_MS));
	} else {
		k_work_cancel_delayable(&long_press_work);
		if (btn_press_ms > 0) {
			int64_t held = k_uptime_get() - btn_press_ms;

			btn_press_ms = 0;
			if (held >= 50 && held < LONG_PRESS_MS) {
				k_work_submit(&short_press_work);
			}
		}
	}
}

static int init_trigger_button(void)
{
	int err;

	if (!gpio_is_ready_dt(&trigger_btn)) {
		LOG_ERR("Trigger button GPIO not ready");
		return -ENODEV;
	}

	err = gpio_pin_configure_dt(&trigger_btn, GPIO_INPUT);
	if (err) {
		LOG_ERR("gpio_pin_configure_dt failed: %d", err);
		return err;
	}

	err = gpio_pin_interrupt_configure_dt(&trigger_btn, GPIO_INT_EDGE_BOTH);
	if (err) {
		LOG_ERR("gpio_pin_interrupt_configure_dt failed: %d", err);
		return err;
	}

	gpio_init_callback(&btn_cb_data, button_isr, BIT(trigger_btn.pin));
	gpio_add_callback(trigger_btn.port, &btn_cb_data);
	return 0;
}

static int32_t step_ema_q8(int32_t ema_q8, int32_t inst_q8, int32_t win_s)
{
	int32_t diff = inst_q8 - ema_q8;
	int32_t step = diff / win_s;

	if (step == 0 && diff != 0) {
		step = (diff > 0) ? 1 : -1;
	}
	return ema_q8 + step;
}

int main(void)
{
	struct app_config_data cfg;
	uint32_t prev_tx = 0;
	uint32_t prev_rx = 0;
	uint32_t prev_drops = 0;
	uint32_t prev_tx_pkts = 0;
	uint32_t prev_retx_pkts = 0;
	int32_t ema_drop_q8 = 0;
	int32_t ema_retry_q8 = 0;
	int32_t fast_drop_q8 = 0;
	int32_t fast_retry_q8 = 0;
	uint32_t tick = 0;
	int err;

	LOG_INF("=== Wireless UART Starting ===");
	LOG_INF("USB Serial/JTAG reserved for logging; UART0 bridged over BLE");

	k_work_init_delayable(&long_press_work, long_press_handler);
	k_work_init(&short_press_work, short_press_handler);

	err = app_config_init();
	if (err) {
		LOG_WRN("Using default config (app_config_init=%d)", err);
	}
	app_config_get(&cfg);

	lcd_ui_init();

	err = uart_bridge_init(cfg.uart_baudrate, on_uart0_rx);
	if (err) {
		LOG_ERR("uart_bridge_init failed: %d", err);
		return err;
	}

	err = ble_uart_init(cfg.role, cfg.device_name, on_ble_rx);
	if (err) {
		LOG_ERR("ble_uart_init failed: %d", err);
		return err;
	}
	ble_uart_set_tx_win(cfg.tx_win);
	ble_uart_set_adapt_thresholds(cfg.retry_hi, cfg.retry_lo);

	softap_portal_init();
	init_trigger_button();

	LOG_INF("Ready! Short-press BOOT = BLE Pair | Long-press BOOT (>=1.5s) = SoftAP Web UI");

	while (true) {
		k_sleep(K_SECONDS(1));
		tick++;

		struct ble_uart_status ble;
		struct uart_bridge_stats ustats;

		app_config_get(&cfg);
		ble_uart_get_status(&ble);
		uart_bridge_get_stats(&ustats);

		uint32_t tx_bps = (ustats.tx_bytes - prev_tx) * 8U;
		uint32_t rx_bps = (ustats.rx_bytes - prev_rx) * 8U;
		uint32_t d_bytes = (ustats.tx_bytes - prev_tx) + (ustats.rx_bytes - prev_rx);

		prev_tx = ustats.tx_bytes;
		prev_rx = ustats.rx_bytes;

		uint32_t total_drops = ustats.rx_drops + ustats.tx_drops;
		uint32_t d_drops = total_drops - prev_drops;

		prev_drops = total_drops;

		uint32_t tx_pkts = 0;
		uint32_t retx_pkts = 0;

		ble_uart_get_pkt_counts(&tx_pkts, &retx_pkts);
		if (tx_pkts < prev_tx_pkts) {
			prev_tx_pkts = 0;
			prev_retx_pkts = 0;
		}
		uint32_t d_pkts = tx_pkts - prev_tx_pkts;
		uint32_t d_retx = retx_pkts - prev_retx_pkts;

		prev_tx_pkts = tx_pkts;
		prev_retx_pkts = retx_pkts;

		int32_t win_s = (cfg.ema_sec >= 5U) ? (int32_t)cfg.ema_sec : 60;
		int32_t inst_drop_q8 = 0;
		int32_t inst_retry_q8 = 0;

		if (d_bytes + d_drops > 0U) {
			uint32_t pct = (d_drops * 100U) / (d_bytes + d_drops);

			inst_drop_q8 = (int32_t)((pct > 100U ? 100U : pct) << 8);
		}
		if (d_pkts > 0U) {
			uint32_t pct = (d_retx * 100U) / d_pkts;

			inst_retry_q8 = (int32_t)((pct > 100U ? 100U : pct) << 8);
		}

		int32_t fast_win_s = (win_s < 8) ? win_s : 8;

		ema_drop_q8 = step_ema_q8(ema_drop_q8, inst_drop_q8, win_s);
		ema_retry_q8 = step_ema_q8(ema_retry_q8, inst_retry_q8, win_s);
		fast_drop_q8 = step_ema_q8(fast_drop_q8, inst_drop_q8, fast_win_s);
		fast_retry_q8 = step_ema_q8(fast_retry_q8, inst_retry_q8, fast_win_s);

		uint8_t drop_pct = (uint8_t)((ema_drop_q8 + 128) >> 8);
		uint8_t retry_pct = (uint8_t)((ema_retry_q8 + 128) >> 8);
		uint8_t slow_loss_pct = (drop_pct > retry_pct) ? drop_pct : retry_pct;
		uint8_t fast_drop_pct = (uint8_t)((fast_drop_q8 + 128) >> 8);
		uint8_t fast_retry_pct = (uint8_t)((fast_retry_q8 + 128) >> 8);
		uint8_t fast_loss_pct = (fast_drop_pct > fast_retry_pct)
						? fast_drop_pct
						: fast_retry_pct;

		ble_uart_adapt_step(fast_loss_pct, slow_loss_pct);

		uint8_t buf_pct = ustats.rx_buf_pct;

		struct lcd_ui_state ui_state = {
			.role = ble.role,
			.ble_connected = ble.connected,
			.ble_ready = ble.ready,
			.pairing_open = ble.pairing_open,
			.softap_active = softap_portal_is_active(),
			.uart_baudrate = cfg.uart_baudrate,
			.tx_bps = tx_bps,
			.rx_bps = rx_bps,
			.tx_total = ustats.tx_bytes,
			.rx_total = ustats.rx_bytes,
			.buf_pct = buf_pct,
			.drop_pct = drop_pct,
			.retry_pct = retry_pct,
			.pkt_tier = ble.pkt_tier,
			.pkt_size = ble.pkt_size,
			.fec_tier = ble.fec_tier,
			.fec_n = ble.fec_n,
		};

		lcd_ui_update(&ui_state);

		if ((tick % 15U) == 0U) {
			LOG_INF("[Status] Role=%s BLE=%s SoftAP=%s Baud=%u TX=%u bps RX=%u bps",
				ble.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral",
				ble.ready ? "Ready" : (ble.connected ? "Connected" : "Idle"),
				softap_portal_is_active() ? "ON" : "OFF",
				cfg.uart_baudrate, tx_bps, rx_bps);
		}
	}

	return 0;
}
