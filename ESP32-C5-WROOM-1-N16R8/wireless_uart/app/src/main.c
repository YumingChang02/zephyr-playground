#include "app_config.h"
#include "ble_uart.h"
#include "espnow_uart.h"
#include "lcd_ui.h"
#include "menu_ui.h"
#include "power.h"
#include "switch_input.h"
#include "uart_bridge.h"
#ifdef CONFIG_APP_OTA
#include "wuart_ota.h"
#endif

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define TRIGGER_BTN_NODE DT_ALIAS(sw0)

static const struct gpio_dt_spec trigger_btn = GPIO_DT_SPEC_GET(TRIGGER_BTN_NODE, gpios);
static struct gpio_callback btn_cb_data;
static int64_t btn_press_ms;
static struct k_work short_press_work;
static struct k_work screen_work;
static enum app_transport_mode active_transport;

static int on_uart1_rx(const uint8_t *data, size_t len)
{
	int err = (active_transport == APP_TRANSPORT_ESPNOW)
			  ? espnow_uart_send(data, len)
			  : ble_uart_send(data, len);

	if (err && err != -ENOTCONN && err != -EACCES && err != -ENOMEM && err != -EAGAIN) {
		LOG_WRN("wireless send(%zu B) failed: %d", len, err);
	}
	return err;
}

static void on_ble_rx(const uint8_t *data, size_t len)
{
	uart_bridge_write(data, len);
}

static void short_press_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (active_transport == APP_TRANSPORT_ESPNOW) {
		LOG_INF("Trigger button short press: opening ESP-NOW pairing window");
		espnow_uart_start_pairing();
	} else {
		LOG_INF("Trigger button short press: opening BLE Just Works pairing window");
		ble_uart_start_pairing();
	}
}

static void screen_toggle_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	lcd_ui_set_power(!lcd_ui_is_on());
}

static void on_power_button(void)
{
	switch_input_submit(&screen_work);
}

static void button_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	int val = gpio_pin_get_dt(&trigger_btn);

	if (val > 0) {
		btn_press_ms = k_uptime_get();
	} else {
		if (btn_press_ms > 0) {
			int64_t held = k_uptime_get() - btn_press_ms;

			btn_press_ms = 0;
			if (held >= 50) {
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

#ifdef CONFIG_APP_OTA
/* Unencrypted links are not proof of who is sending, so they need an explicit opt-in */
static bool ota_allowed(void)
{
	struct app_config_data cfg;
	struct ble_uart_status st;

	app_config_get(&cfg);
	if (active_transport == APP_TRANSPORT_ESPNOW) {
		espnow_uart_get_status(&st);
	} else {
		ble_uart_get_status(&st);
	}
	return st.encrypted || cfg.ota_open;
}
#endif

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
	LOG_INF("USB Serial/JTAG reserved for logging; UART1 bridged over BLE or ESP-NOW");

	k_work_init(&short_press_work, short_press_handler);
	k_work_init(&screen_work, screen_toggle_handler);

	err = app_config_init();
	if (err) {
		LOG_WRN("Using default config (app_config_init=%d)", err);
	}
	app_config_get(&cfg);
	active_transport = cfg.transport;

	/* Charger, gauge and wheel queue first: see the guide, section 4 */
	menu_ui_init();
	switch_input_init(menu_ui_on_switch);
	power_init(on_power_button);

#ifdef CONFIG_APP_OTA
	wuart_ota_init(ota_allowed);
#endif
	lcd_ui_set_power(true);

	err = uart_bridge_init(cfg.uart_baudrate, cfg.flow_ctrl, on_uart1_rx);
	if (err) {
		LOG_ERR("uart_bridge_init failed: %d", err);
		return err;
	}
	/* After the UART, so that the target sees an idle line and not a break */
	if (cfg.h1_vcc != APP_H1_OFF) {
		(void)power_set_vcc(cfg.h1_vcc);
	} else {
		LOG_WRN("H1 power is off, so no UART data passes: see 'wuart vcc'");
	}

	if (active_transport == APP_TRANSPORT_ESPNOW) {
		err = espnow_uart_init(cfg.role, cfg.device_name, on_ble_rx);
		if (err) {
			LOG_ERR("espnow_uart_init failed: %d", err);
			return err;
		}
		espnow_uart_set_tx_win(cfg.tx_win);
		espnow_uart_set_adapt_thresholds(cfg.retry_hi, cfg.retry_lo);
	} else {
		err = ble_uart_init(cfg.role, cfg.device_name, on_ble_rx);
		if (err) {
			LOG_ERR("ble_uart_init failed: %d", err);
			return err;
		}
		ble_uart_set_tx_win(cfg.tx_win);
		ble_uart_set_adapt_thresholds(cfg.retry_hi, cfg.retry_lo);
	}

	init_trigger_button();

	/* Status/LCD loop must not hold up the radio and UART threads */
	k_thread_priority_set(k_current_get(), K_PRIO_PREEMPT(5));

	LOG_INF("Ready! BOOT = Pair | Wheel = Menu | Power = Screen, hold 2 s = Off | shell = wuart");

	while (true) {
		k_sleep(K_SECONDS(1));
		tick++;

		struct ble_uart_status ble;
		struct uart_bridge_stats ustats;

		app_config_get(&cfg);
		if (active_transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_get_status(&ble);
		} else {
			ble_uart_get_status(&ble);
		}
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

		if (active_transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_get_pkt_counts(&tx_pkts, &retx_pkts);
		} else {
			ble_uart_get_pkt_counts(&tx_pkts, &retx_pkts);
		}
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

		if (active_transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_adapt_step(fast_loss_pct, slow_loss_pct);
		} else {
			ble_uart_adapt_step(fast_loss_pct, slow_loss_pct);
		}

#ifdef CONFIG_APP_OTA
		struct wuart_ota_status ota;

		wuart_ota_poll(ble.ready);
		wuart_ota_get_status(&ota);
#endif

		uint8_t buf_pct = ustats.rx_buf_pct;

		struct lcd_ui_state ui_state = {
			.role = ble.role,
			.transport = active_transport,
			.ble_connected = ble.connected,
			.ble_ready = ble.ready,
			.pairing_open = ble.pairing_open,
			.pin_mode = ble.pin_mode,
			.display_pin = ble.display_pin,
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
#ifdef CONFIG_APP_OTA
			.ota_active = ota.sending || ota.receiving,
			.ota_pct = ota.pct,
#endif
		};

		power_get_status(&ui_state.power);
		menu_ui_sync_pin_mode(ble.pin_mode);
		if (menu_ui_is_active()) {
			menu_ui_render();
		} else {
			lcd_ui_update(&ui_state);
		}

		if ((tick % 15U) == 0U) {
			LOG_INF("[Status] Mode=%s Role=%s Link=%s Baud=%u TX=%u bps RX=%u bps",
				active_transport == APP_TRANSPORT_ESPNOW ? "ESP-NOW" : "BLE",
				ble.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral",
				ble.ready ? "Ready" : (ble.connected ? "Connected" : "Idle"),
				cfg.uart_baudrate, tx_bps, rx_bps);
		}
	}

	return 0;
}
