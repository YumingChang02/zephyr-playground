#include "app_config.h"
#include "ble_uart.h"
#include "espnow_uart.h"
#include "lcd_ui.h"
#include "power.h"
#include "uart_bridge.h"
#ifdef CONFIG_APP_OTA
#include "wuart_ota.h"
#endif

#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/reboot.h>

static const char *const rate_names[] = {
	[APP_ENOW_RATE_AUTO] = "auto",
	[APP_ENOW_RATE_2M] = "2m",
	[APP_ENOW_RATE_1M] = "1m",
	[APP_ENOW_RATE_LR] = "lr",
};

static const char *const vcc_names[] = {"off", "3v3", "5v"};

static void print_power(const struct shell *sh, const struct app_config_data *cfg)
{
	static const char *const charge[] = {"no", "pre-charge", "yes", "done"};
	static const char *const temp[] = {"normal", "?", "warm", "cool", "?", "cold", "hot", "?"};
	struct power_status p;

	power_get_status(&p);
	shell_print(sh, "vcc=%s at_boot=%s h1_mv=%u h1_ma=%d%s%s", vcc_names[p.vcc],
		    vcc_names[cfg->h1_vcc == APP_H1_3V3 ? APP_H1_3V3 : APP_H1_OFF], p.h1_mv,
		    p.h1_ma, p.vcc_off_reason ? " switched off: " : "",
		    p.vcc_off_reason ? p.vcc_off_reason : "");
	shell_print(sh, "batt_pct=%u batt_mv=%u%s", p.batt_pct, p.batt_mv,
		    p.batt_mv == 0U ? " (none)" : (p.batt_low ? " LOW" : ""));
	shell_print(sh, "usb=%s usb_limit=%u charging=%s batt_temp=%s charger_fault=0x%02x%s",
		    p.usb ? "yes" : "no", cfg->usb_limit_ma, charge[p.charge & 3U],
		    temp[p.charger_fault & 7U], p.charger_fault, p.charger_hot ? " HOT" : "");
	if (!p.charger_ok || !p.gauge_ok || !p.meter_ok) {
		shell_print(sh, "not answering:%s%s%s", p.charger_ok ? "" : " charger",
			    p.gauge_ok ? "" : " gauge", p.meter_ok ? "" : " meter");
	}
}

static int cmd_wuart_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	struct app_config_data cfg;
	struct ble_uart_status ble;
	struct uart_bridge_stats ustats;
	uint8_t rhi = 15U;
	uint8_t rlo = 2U;

	app_config_get(&cfg);
	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		espnow_uart_get_status(&ble);
		espnow_uart_get_adapt_thresholds(&rhi, &rlo);
	} else {
		ble_uart_get_status(&ble);
		ble_uart_get_adapt_thresholds(&rhi, &rlo);
	}
	uart_bridge_get_stats(&ustats);

	shell_print(sh, "mode=%s", cfg.transport == APP_TRANSPORT_ESPNOW ? "espnow" : "ble");
	shell_print(sh, "channel=%u",
		    cfg.transport == APP_TRANSPORT_ESPNOW ? espnow_uart_get_channel()
							  : cfg.wifi_channel);
	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		shell_print(sh, "rate=%s (now %s)", rate_names[cfg.enow_rate], ble.rate);
		shell_print(sh, "rssi=%d", ble.rssi);
		uint8_t qdbm = espnow_uart_get_power_qdbm();

		shell_print(sh, "power=%s (now %u.%02u)", cfg.enow_power == 0U ? "auto" : "fixed",
			    qdbm / 4U, (qdbm % 4U) * 25U);
		shell_print(sh, "peer_rssi=%d", espnow_uart_get_peer_rssi());
	}
	shell_print(sh, "role=%s", cfg.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral");
	shell_print(sh, "baud=%u", cfg.uart_baudrate);
	shell_print(sh, "name=%s", cfg.device_name);
	shell_print(sh, "link=%s",
		    ble.ready ? "Ready" : (ble.connected ? "Connected" : "Idle"));
	shell_print(sh, "mtu=%u", ble.mtu);
	shell_print(sh, "pkt_size=%u", ble.pkt_size);
	shell_print(sh, "pkt_tier=%u (0:%uB 1:180B 2:128B 3:64B)",
		    ble.pkt_tier, cfg.transport == APP_TRANSPORT_ESPNOW ? 238U : 232U);
	shell_print(sh, "fec_tier=%u (N=%u, 0=OFF)", ble.fec_tier, ble.fec_n);
	shell_print(sh, "tx_win=%u",
		    cfg.transport == APP_TRANSPORT_ESPNOW ? espnow_uart_get_tx_win()
							  : ble_uart_get_tx_win());
	shell_print(sh, "retry_pct=%u", ble.retry_pct);
	shell_print(sh, "retry_hi=%u", rhi);
	shell_print(sh, "retry_lo=%u", rlo);
	shell_print(sh, "ema_sec=%u", cfg.ema_sec);
	shell_print(sh, "peer=%s", ble.peer_addr);
	shell_print(sh, "bonded=%s", ble.bonded_addr);
	shell_print(sh, "pairing=%s", ble.pairing_open ? "OPEN" : "Closed");
	shell_print(sh, "encrypted=%s", ble.encrypted ? "YES" : "NO");
	shell_print(sh, "sec_pin=%s", cfg.pin_required ? "ON" : "OFF");
	if (ble.pin_mode == WUART_PIN_DISPLAY) {
		shell_print(sh, "pin=%06u (enter on peer)", ble.display_pin);
	} else if (ble.pin_mode == WUART_PIN_ENTRY) {
		shell_print(sh, "pin=needed (wuart passkey <pin>)");
	}
	shell_print(sh, "tlog=%s", cfg.traffic_log ? "ON" : "OFF");
	shell_print(sh, "loop=%s", uart_bridge_get_loopback() ? "ON" : "OFF");
	shell_print(sh, "filter=%u", uart_bridge_get_filter());
	shell_print(sh, "flow=%s", cfg.flow_ctrl ? "ON" : "OFF");
	print_power(sh, &cfg);
	shell_print(sh, "radio_rxq_drops=%u", ble.rxq_drops);
	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		shell_print(sh, "radio_sent=%u radio_noack=%u", ble.radio_sent,
			    ble.radio_noack);
	}
	shell_print(sh, "rx_bytes=%u tx_bytes=%u rx_drops=%u tx_drops=%u",
		    ustats.rx_bytes, ustats.tx_bytes, ustats.rx_drops, ustats.tx_drops);
	shell_print(sh, "rx_overruns=%u rx_line_errs=%u", ustats.rx_overruns,
		    ustats.rx_line_errs);
	return 0;
}

static int cmd_wuart_baud(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t baud = (uint32_t)strtoul(argv[1], NULL, 10);

	if (baud < 1200U || baud > 2000000U) {
		shell_error(sh, "Invalid baudrate %s (range: 1200..2000000)", argv[1]);
		return -EINVAL;
	}

	int err = uart_bridge_set_baudrate(baud);

	if (err) {
		shell_error(sh, "uart_bridge_set_baudrate failed: %d", err);
		return err;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	cfg.uart_baudrate = baud;
	err = app_config_save(&cfg);
	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK baud=%u", baud);
	return 0;
}

static int cmd_wuart_role(const struct shell *sh, size_t argc, char **argv)
{
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (strcmp(argv[1], "central") == 0 || strcmp(argv[1], "1") == 0) {
		cfg.role = APP_BLE_ROLE_CENTRAL;
	} else if (strcmp(argv[1], "peripheral") == 0 || strcmp(argv[1], "0") == 0) {
		cfg.role = APP_BLE_ROLE_PERIPHERAL;
	} else {
		shell_error(sh, "Usage: wuart role <central|peripheral>");
		return -EINVAL;
	}

	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK role=%s (reboot to apply)",
		    cfg.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral");
	return 0;
}

static int cmd_wuart_name(const struct shell *sh, size_t argc, char **argv)
{
	struct app_config_data cfg;

	if (argv[1][0] == '\0') {
		shell_error(sh, "Name cannot be empty");
		return -EINVAL;
	}

	app_config_get(&cfg);
	strncpy(cfg.device_name, argv[1], sizeof(cfg.device_name));
	cfg.device_name[sizeof(cfg.device_name) - 1] = '\0';

	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK name=%s (reboot to apply)", cfg.device_name);
	return 0;
}

static int cmd_wuart_mode(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (strcmp(argv[1], "ble") == 0 || strcmp(argv[1], "0") == 0) {
		cfg.transport = APP_TRANSPORT_BLE;
	} else if (strcmp(argv[1], "espnow") == 0 || strcmp(argv[1], "esp-now") == 0 ||
		   strcmp(argv[1], "1") == 0) {
		cfg.transport = APP_TRANSPORT_ESPNOW;
	} else {
		shell_error(sh, "Usage: wuart mode <ble|espnow>");
		return -EINVAL;
	}

	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK mode=%s (rebooting...)",
		    cfg.transport == APP_TRANSPORT_ESPNOW ? "espnow" : "ble");
	k_sleep(K_MSEC(150));
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

static int cmd_wuart_pair(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		espnow_uart_start_pairing();
	} else {
		ble_uart_start_pairing();
	}
	shell_print(sh, "OK pairing=OPEN");
	return 0;
}

static int cmd_wuart_unpair(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct app_config_data cfg;

	app_config_get(&cfg);
	int err = (cfg.transport == APP_TRANSPORT_ESPNOW)
			  ? espnow_uart_clear_bonds()
			  : ble_uart_clear_bonds();

	if (err) {
		shell_error(sh, "clear_bonds failed: %d", err);
		return err;
	}
	shell_print(sh, "OK bonds cleared");
	return 0;
}

static int cmd_wuart_loop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
		uart_bridge_set_loopback(true);
	} else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
		uart_bridge_set_loopback(false);
	} else {
		shell_error(sh, "Usage: wuart loop <on|off>");
		return -EINVAL;
	}

	shell_print(sh, "OK loop=%s (off after a reboot)",
		    uart_bridge_get_loopback() ? "ON" : "OFF");
	return 0;
}

static int cmd_wuart_filter(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *end;
	unsigned long ns = strtoul(argv[1], &end, 10);

	if (end == argv[1] || *end != '\0' || ns > UART_BRIDGE_FILTER_MAX_NS) {
		shell_error(sh, "Usage: wuart filter <0..%u> (ns, 0=off)",
			    UART_BRIDGE_FILTER_MAX_NS);
		return -EINVAL;
	}

	int err = uart_bridge_set_filter((uint32_t)ns);

	if (err) {
		shell_error(sh, "uart_bridge_set_filter failed: %d", err);
		return err;
	}
	shell_print(sh, "OK filter=%u ns (off after a reboot)", uart_bridge_get_filter());
	return 0;
}

static int cmd_wuart_power(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;
	unsigned long dbm = 0UL; /* auto */

	if (strcmp(argv[1], "auto") != 0) {
		char *end;

		dbm = strtoul(argv[1], &end, 10);
		if (end == argv[1] || *end != '\0' || dbm < 2UL || dbm > 20UL) {
			shell_error(sh, "Usage: wuart power <auto|2..20> (dBm)");
			return -EINVAL;
		}
	}

	app_config_get(&cfg);
	cfg.enow_power = (uint8_t)dbm;
	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}
	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		espnow_uart_set_power(cfg.enow_power);
	}
	shell_print(sh, "OK power=%s", argv[1]);
	return 0;
}

static int save_config(const struct shell *sh, const struct app_config_data *cfg)
{
	int err = app_config_save(cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
	}
	return err;
}

static int cmd_wuart_vcc(const struct shell *sh, size_t argc, char **argv)
{
	struct app_config_data cfg;
	enum app_h1_vcc want;

	if (strcmp(argv[1], "off") == 0) {
		want = APP_H1_OFF;
	} else if (strcmp(argv[1], "3v3") == 0) {
		want = APP_H1_3V3;
	} else if (strcmp(argv[1], "5v") == 0) {
		want = APP_H1_5V;
	} else {
		shell_error(sh, "Usage: wuart vcc <off|3v3|5v yes>");
		return -EINVAL;
	}
	if (want == APP_H1_5V && (argc < 3 || strcmp(argv[2], "yes") != 0)) {
		shell_error(sh, "5 V destroys a 3.3 V target. If yours takes 5 V: wuart vcc 5v yes");
		return -EINVAL;
	}

	int err = power_set_vcc(want);

	if (err) {
		shell_error(sh, "H1 power stays off: %s", power_strerror(err));
		return err;
	}
	app_config_get(&cfg);
	cfg.h1_vcc = want;
	err = save_config(sh, &cfg);
	if (err == 0) {
		shell_print(sh, "OK vcc=%s%s", vcc_names[want],
			    want == APP_H1_5V ? " (off again after a restart)" : "");
	}
	return err;
}

static int cmd_wuart_flow(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;

	app_config_get(&cfg);
	if (strcmp(argv[1], "on") == 0) {
		cfg.flow_ctrl = true;
	} else if (strcmp(argv[1], "off") == 0) {
		cfg.flow_ctrl = false;
	} else {
		shell_error(sh, "Usage: wuart flow <on|off>");
		return -EINVAL;
	}

	int err = uart_bridge_set_flow_ctrl(cfg.flow_ctrl);

	if (err) {
		shell_error(sh, "uart_bridge_set_flow_ctrl failed: %d", err);
		return err;
	}
	err = save_config(sh, &cfg);
	if (err == 0) {
		shell_print(sh, "OK flow=%s", cfg.flow_ctrl ? "ON" : "OFF");
	}
	return err;
}

static int cmd_wuart_usb(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;
	unsigned long ma = strtoul(argv[1], NULL, 10);

	if (ma < APP_USB_LIMIT_MIN_MA || ma > APP_USB_LIMIT_MAX_MA) {
		shell_error(sh, "Usage: wuart usb <500..1500> (mA, steps of 100)");
		return -EINVAL;
	}
	app_config_get(&cfg);
	cfg.usb_limit_ma = (uint16_t)(ma / 100U * 100U);

	int err = save_config(sh, &cfg);

	if (err == 0) {
		shell_print(sh, "OK usb_limit=%u (within a second)", cfg.usb_limit_ma);
	}
	return err;
}

static int cmd_wuart_cal(const struct shell *sh, size_t argc, char **argv)
{
	struct app_config_data cfg;
	struct power_status p;
	int32_t ua;

	app_config_get(&cfg);
	power_get_status(&p);
	if (strcmp(argv[1], "reset") == 0) {
		cfg.meter_zero_ua = 0;
		cfg.meter_gain = 10000U;
	} else if (p.vcc == APP_H1_OFF) {
		shell_error(sh, "Turn H1 power on first (wuart vcc)");
		return -EINVAL;
	} else if (power_meter_average(&ua) != 0) {
		shell_error(sh, "The current meter does not answer");
		return -EIO;
	} else if (strcmp(argv[1], "zero") == 0) {
		if (ua < -20000 || ua > 20000) {
			shell_error(sh, "%d uA is too much: disconnect everything from H1", ua);
			return -EINVAL;
		}
		cfg.meter_zero_ua = ua;
	} else {
		unsigned long ma = strtoul(argv[1], NULL, 10);
		int32_t net = ua - cfg.meter_zero_ua;

		if (ma < 100UL || ma > 1500UL || net < 50000) {
			shell_error(sh, "Usage: wuart cal <zero|reset|100..1500 (mA on the multimeter)>");
			return -EINVAL;
		}

		int64_t gain = (int64_t)ma * 1000 * 10000 / net;

		if (gain < 9500 || gain > 10500) {
			shell_error(sh, "More than 5 %% off (meter reads %d mA): check the wiring",
				    net / 1000);
			return -EINVAL;
		}
		cfg.meter_gain = (uint16_t)gain;
	}

	int err = save_config(sh, &cfg);

	if (err == 0) {
		shell_print(sh, "OK zero=%d uA gain=%u/10000", cfg.meter_zero_ua, cfg.meter_gain);
	}
	return err;
}

static int cmd_wuart_screen(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	bool on = strcmp(argv[1], "on") == 0;

	if (!on && strcmp(argv[1], "off") != 0) {
		shell_error(sh, "Usage: wuart screen <on|off>");
		return -EINVAL;
	}
	lcd_ui_set_power(on);
	shell_print(sh, "OK screen=%s", lcd_ui_is_on() ? "ON" : "OFF");
	return 0;
}

static int cmd_wuart_off(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "OK turning off; the power button turns it on again");
	power_request_off(false);
	return 0;
}

static int cmd_wuart_sleep(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "OK deep sleep; the power button wakes the board");
	power_request_off(true);
	return 0;
}

static int cmd_wuart_tlog(const struct shell *sh, size_t argc, char **argv)
{
	bool enable;

	if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
		enable = true;
	} else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
		enable = false;
	} else {
		shell_error(sh, "Usage: wuart tlog <on|off>");
		return -EINVAL;
	}

	int err = app_config_set_traffic_log(enable);

	if (err) {
		shell_error(sh, "app_config_set_traffic_log failed: %d", err);
		return err;
	}
	shell_print(sh, "OK tlog=%s", enable ? "ON" : "OFF");
	return 0;
}

static int cmd_wuart_txwin(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	unsigned long win = strtoul(argv[1], NULL, 10);

	if (win < 1UL || win > 12UL) {
		shell_error(sh, "Invalid tx_win %s (range: 1..12)", argv[1]);
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	int err = (cfg.transport == APP_TRANSPORT_ESPNOW)
			  ? espnow_uart_set_tx_win((uint8_t)win)
			  : ble_uart_set_tx_win((uint8_t)win);

	if (err) {
		shell_error(sh, "set_tx_win failed: %d", err);
		return err;
	}

	cfg.tx_win = (uint8_t)win;
	err = app_config_save(&cfg);
	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK tx_win=%lu", win);
	return 0;
}

static int cmd_wuart_adapt(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	unsigned long hi = strtoul(argv[1], NULL, 10);
	unsigned long lo = strtoul(argv[2], NULL, 10);

	if (hi < 1UL || hi > 100UL || lo >= hi) {
		shell_error(sh, "Invalid thresholds (require 0 <= lo < hi <= 100)");
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	int err = (cfg.transport == APP_TRANSPORT_ESPNOW)
			  ? espnow_uart_set_adapt_thresholds((uint8_t)hi, (uint8_t)lo)
			  : ble_uart_set_adapt_thresholds((uint8_t)hi, (uint8_t)lo);

	if (err) {
		shell_error(sh, "set_adapt_thresholds failed: %d", err);
		return err;
	}

	cfg.retry_hi = (uint8_t)hi;
	cfg.retry_lo = (uint8_t)lo;
	err = app_config_save(&cfg);
	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK retry_hi=%lu retry_lo=%lu", hi, lo);
	return 0;
}

static int cmd_wuart_window(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	unsigned long sec = strtoul(argv[1], NULL, 10);

	if (sec < 5UL || sec > 3600UL) {
		shell_error(sh, "Invalid EMA window %s (range: 5..3600 sec)", argv[1]);
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	cfg.ema_sec = (uint16_t)sec;
	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK ema_sec=%lu", sec);
	return 0;
}

static int cmd_wuart_channel(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	unsigned long ch = strtoul(argv[1], NULL, 10);

	if (ch < 1UL || ch > 13UL) {
		shell_error(sh, "Invalid channel %s (range: 1..13)", argv[1]);
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	cfg.wifi_channel = (uint8_t)ch;
	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	if (cfg.transport == APP_TRANSPORT_ESPNOW) {
		err = espnow_uart_set_channel((uint8_t)ch);
		if (err) {
			shell_error(sh, "espnow_uart_set_channel failed: %d", err);
			return err;
		}
	}

	shell_print(sh, "OK channel=%lu", ch);
	return 0;
}

static int cmd_wuart_rate(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;

	for (size_t i = 0; i < ARRAY_SIZE(rate_names); i++) {
		if (strcmp(argv[1], rate_names[i]) != 0) {
			continue;
		}
		app_config_get(&cfg);
		cfg.enow_rate = (enum app_enow_rate)i;
		int err = app_config_save(&cfg);

		if (err) {
			shell_error(sh, "app_config_save failed: %d", err);
			return err;
		}
		if (cfg.transport == APP_TRANSPORT_ESPNOW) {
			espnow_uart_set_rate(cfg.enow_rate);
		}
		shell_print(sh, "OK rate=%s", rate_names[i]);
		return 0;
	}
	shell_error(sh, "Usage: wuart rate <auto|2m|1m|lr>");
	return -EINVAL;
}

#ifdef CONFIG_APP_OTA
static int cmd_ota_push(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = wuart_ota_push();

	if (err == -EPERM) {
		shell_error(sh, "This firmware is still on trial; wait for its own link first");
	} else if (err) {
		shell_error(sh, "An update is already running");
	} else {
		shell_print(sh, "OK sending own firmware to the peer (see log or wuart ota status)");
	}
	return err;
}

static int cmd_ota_abort(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	wuart_ota_abort();
	shell_print(sh, "OK aborting");
	return 0;
}

static int cmd_ota_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct wuart_ota_status st;

	wuart_ota_get_status(&st);
	if (!st.sending) {
		wuart_ota_query_peer();
		for (int i = 0; i < 20; i++) {
			k_msleep(100);
			wuart_ota_get_status(&st);
			if (st.peer_known) {
				break;
			}
		}
	}
	shell_print(sh, "local=%s id=%08x%s", st.version, st.crc, st.on_trial ? " (trial)" : "");
	if (st.peer_known) {
		shell_print(sh, "peer=%s id=%08x%s%s", st.peer_version, st.peer_crc,
			    st.peer_on_trial ? " (trial)" : "",
			    st.peer_crc != 0U && st.peer_crc == st.crc ? " (same firmware)" : "");
	} else {
		shell_print(sh, "peer=unknown");
	}
	if (st.sending || st.receiving) {
		shell_print(sh, "%s %u%%", st.sending ? "sending" : "receiving", st.pct);
	}
	shell_print(sh, "last=%s", st.result);
	return 0;
}

static int cmd_ota_allow(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct app_config_data cfg;
	bool on = strcmp(argv[1], "on") == 0;

	if (!on && strcmp(argv[1], "off") != 0) {
		shell_error(sh, "Usage: wuart ota allow <on|off>");
		return -EINVAL;
	}
	app_config_get(&cfg);
	cfg.ota_open = on;
	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}
	shell_print(sh, "OK updates over an unencrypted link: %s", on ? "allowed" : "refused");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_ota,
	SHELL_CMD_ARG(push, NULL, "Install this board's firmware on the peer", cmd_ota_push, 1, 0),
	SHELL_CMD_ARG(status, NULL, "Show progress and both firmware versions", cmd_ota_status, 1, 0),
	SHELL_CMD_ARG(abort, NULL, "Stop a running push", cmd_ota_abort, 1, 0),
	SHELL_CMD_ARG(allow, NULL, "Accept updates without encryption <on|off>", cmd_ota_allow, 2, 0),
	SHELL_SUBCMD_SET_END
);
#endif

static int cmd_wuart_sec(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	bool enable;

	if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
		enable = true;
	} else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
		enable = false;
	} else {
		shell_error(sh, "Usage: wuart sec <on|off>");
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	cfg.pin_required = enable;
	int err = app_config_save(&cfg);

	if (err) {
		shell_error(sh, "app_config_save failed: %d", err);
		return err;
	}

	shell_print(sh, "OK sec_pin=%s (reboot/unpair to apply)", enable ? "ON" : "OFF");
	return 0;
}

static int cmd_wuart_passkey(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	unsigned long pin = strtoul(argv[1], NULL, 10);

	if (pin > 999999UL) {
		shell_error(sh, "Invalid passkey %s (range: 000000..999999)", argv[1]);
		return -EINVAL;
	}

	struct app_config_data cfg;

	app_config_get(&cfg);
	int err = (cfg.transport == APP_TRANSPORT_ESPNOW)
			  ? espnow_uart_submit_passkey((uint32_t)pin)
			  : ble_uart_submit_passkey((uint32_t)pin);

	if (err) {
		shell_error(sh, "submit_passkey failed: %d", err);
		return err;
	}

	shell_print(sh, "OK passkey=%06lu submitted", pin);
	return 0;
}

static int cmd_wuart_reboot(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "Rebooting...");
	k_sleep(K_MSEC(100));
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_wuart,
	SHELL_CMD_ARG(status, NULL, "Show current wireless UART status", cmd_wuart_status, 1, 0),
	SHELL_CMD_ARG(baud, NULL, "Set & save UART1 baud rate (1200..2000000)", cmd_wuart_baud, 2, 0),
	SHELL_CMD_ARG(mode, NULL, "Set transport <ble|espnow> and reboot", cmd_wuart_mode, 2, 0),
	SHELL_CMD_ARG(ch, NULL, "Set & save ESP-NOW Wi-Fi channel (1..13)", cmd_wuart_channel, 2, 0),
	SHELL_CMD_ARG(rate, NULL, "Set & save ESP-NOW send rate <auto|2m|1m|lr>", cmd_wuart_rate, 2, 0),
	COND_CODE_1(CONFIG_APP_OTA,
		    (SHELL_CMD(ota, &sub_ota, "Update the peer over the radio", NULL),), ())
	SHELL_CMD_ARG(sec, NULL, "Require random PIN pairing <on|off>", cmd_wuart_sec, 2, 0),
	SHELL_CMD_ARG(passkey, NULL, "Enter 6-digit pairing PIN <000000..999999>", cmd_wuart_passkey, 2, 0),
	SHELL_CMD_ARG(role, NULL, "Set role <central|peripheral> (reboot)", cmd_wuart_role, 2, 0),
	SHELL_CMD_ARG(name, NULL, "Set BLE device name (reboot)", cmd_wuart_name, 2, 0),
	SHELL_CMD_ARG(pair, NULL, "Open 60s Just Works pairing window", cmd_wuart_pair, 1, 0),
	SHELL_CMD_ARG(unpair, NULL, "Clear stored BLE bonds", cmd_wuart_unpair, 1, 0),
	SHELL_CMD_ARG(loop, NULL, "Echo UART1 TX to RX inside the chip, for tests <on|off>",
		      cmd_wuart_loop, 2, 0),
	SHELL_CMD_ARG(filter, NULL, "Ignore pulses on UART1 RX shorter than <0..300> ns",
		      cmd_wuart_filter, 2, 0),
	SHELL_CMD_ARG(power, NULL, "Set & save ESP-NOW transmit power <auto|2..20> dBm",
		      cmd_wuart_power, 2, 0),
	SHELL_CMD_ARG(vcc, NULL, "H1 power <off|3v3|5v yes>; off and 3v3 are saved",
		      cmd_wuart_vcc, 2, 1),
	SHELL_CMD_ARG(flow, NULL, "Set & save RTS/CTS flow control <on|off>", cmd_wuart_flow, 2, 0),
	SHELL_CMD_ARG(usb, NULL, "Set & save USB input limit <500..1500> mA", cmd_wuart_usb, 2, 0),
	SHELL_CMD_ARG(cal, NULL, "Calibrate the H1 current meter <zero|reset|mA>",
		      cmd_wuart_cal, 2, 0),
	SHELL_CMD_ARG(screen, NULL, "LCD <on|off>", cmd_wuart_screen, 2, 0),
	SHELL_CMD_ARG(sleep, NULL, "Deep sleep until the power button", cmd_wuart_sleep, 1, 0),
	SHELL_CMD_ARG(off, NULL, "Full power-off (deep sleep while on USB)", cmd_wuart_off, 1, 0),
	SHELL_CMD_ARG(tlog, NULL, "Set verbose packet logging <on|off>", cmd_wuart_tlog, 2, 0),
	SHELL_CMD_ARG(txwin, NULL, "Set & save ARQ in-flight window (1..12)", cmd_wuart_txwin, 2, 0),
	SHELL_CMD_ARG(adapt, NULL, "Set & save tier retry thresholds <hi%> <lo%>", cmd_wuart_adapt, 3, 0),
	SHELL_CMD_ARG(window, NULL, "Set & save EMA time window (5..3600 sec)", cmd_wuart_window, 2, 0),
	SHELL_CMD_ARG(reboot, NULL, "Reboot device", cmd_wuart_reboot, 1, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(wuart, &sub_wuart, "Wireless UART configuration", NULL);
