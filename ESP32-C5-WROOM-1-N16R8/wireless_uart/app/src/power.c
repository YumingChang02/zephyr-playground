/*
 * H1 supply, battery and power button. The rules that protect the hardware are in
 * wireless-uart-firmware-guide.md; the ones that matter most here:
 *  - VCC_SEL only changes while VCC_EN is low and H1 has drained.
 *  - The converter does not enforce current limits, so H1 needs a working meter.
 *  - OTG_CONFIG in the charger is never touched: it would drive the USB connector.
 */
#include "power.h"
#include "lcd_ui.h"
#include "power_chips.h"
#include "uart_bridge.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(power, LOG_LEVEL_INF);

#define USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec pwr_int = GPIO_DT_SPEC_GET(USER_NODE, pwr_int_gpios);
static const struct gpio_dt_spec vcc_en = GPIO_DT_SPEC_GET(USER_NODE, vcc_en_gpios);
static const struct gpio_dt_spec vcc_sel = GPIO_DT_SPEC_GET(USER_NODE, vcc_sel_gpios);

#define TICK_MS 20
#define METER_EVERY 2U  /* ticks */
#define CHIPS_EVERY 50U /* ticks */

#define BTN_DEBOUNCE_MS 40 /* the charger's own pulses are far shorter */
#define BTN_LONG_MS 2000

#define VCC_DRAIN_MS 200
#define VCC_DRAIN_MAX_MS 5000
#define VCC_DRAINED_MV 500U
#define VCC_SETTLE_MS 10

#define PEAK_MA 2000
#define PEAK_MS 100
#define CONT_MA_5V 1000
#define CONT_MA_3V3 1500
#define CONT_MS 5000
#define METER_MAX_FAILS 5U

#define BATT_PRESENT_MV 2500U /* below this there is no battery, or no reading yet */
#define BATT_OFF_MV 3000U
#define BATT_VCC_MIN_MV 3200U
#define BATT_WARN_PCT 15U

#define SHIP_WAIT_MS 15000

static void (*short_press_cb)(void);

static K_MUTEX_DEFINE(vcc_lock); /* held while switching H1 */
static atomic_t vcc_gen;

static K_MUTEX_DEFINE(st_lock);
static struct power_status st;
static uint32_t batt_avg_q4; /* mV * 16 */

enum { OFF_NONE = 0, OFF_FULL, OFF_DEEP_SLEEP };
static atomic_t off_request;

static K_THREAD_STACK_DEFINE(power_stack, 3072);
static struct k_thread power_thread;

/* Before any driver that could touch these pins, and before the slow parts of boot */
static int power_safe_pins(void)
{
	(void)gpio_pin_configure_dt(&vcc_en, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&vcc_sel, GPIO_OUTPUT_INACTIVE);
	(void)gpio_pin_configure_dt(&pwr_int, GPIO_INPUT);
	return 0;
}
SYS_INIT(power_safe_pins, PRE_KERNEL_2, 0);

static int32_t calibrated_ma(int32_t ua)
{
	struct app_config_data cfg;

	app_config_get(&cfg);
	return (int32_t)((int64_t)(ua - cfg.meter_zero_ua) * cfg.meter_gain / 10000 / 1000);
}

/* ---- H1 supply ---- */

/* Call with vcc_lock held */
static void vcc_off_locked(const char *reason)
{
	uart_bridge_mute_rx(true);
	(void)gpio_pin_set_dt(&vcc_en, 0);
	atomic_inc(&vcc_gen);
	k_mutex_lock(&st_lock, K_FOREVER);
	st.vcc = APP_H1_OFF;
	st.vcc_off_reason = reason;
	st.h1_ma = 0;
	k_mutex_unlock(&st_lock);
}

/* 0 once H1 is near 0 V, so that the next voltage cannot meet the old one */
static int wait_drained(void)
{
	int64_t end = k_uptime_get() + VCC_DRAIN_MAX_MS;
	uint16_t mv;
	int32_t ua;

	k_msleep(VCC_DRAIN_MS);
	while (true) {
		if (meter_read(&mv, &ua) != 0) {
			return -ENODEV;
		}
		if (mv < VCC_DRAINED_MV) {
			return 0;
		}
		if (k_uptime_get() >= end) {
			LOG_ERR("H1 still at %u mV: is the target feeding it?", mv);
			return -EBUSY;
		}
		k_msleep(50);
	}
}

int power_set_vcc(enum app_h1_vcc want)
{
	struct power_status now;
	int err = 0;

	k_mutex_lock(&vcc_lock, K_FOREVER);
	power_get_status(&now);
	if (want == now.vcc) {
		k_mutex_unlock(&vcc_lock);
		return 0;
	}

	vcc_off_locked(NULL);
	if (want == APP_H1_OFF) {
		k_msleep(VCC_DRAIN_MS); /* the RX pin is noise while H1 drains */
	} else if (atomic_get(&off_request) != OFF_NONE) {
		err = -ESHUTDOWN;
	} else if (!now.meter_ok) {
		err = -ENODEV;
	} else if (now.batt_mv != 0U && now.batt_mv < BATT_VCC_MIN_MV) {
		err = -EPERM;
	} else {
		err = wait_drained();
	}

	if (err == 0 && want != APP_H1_OFF) {
		(void)gpio_pin_set_dt(&vcc_sel, want == APP_H1_5V ? 1 : 0);
		k_msleep(5);
		(void)gpio_pin_set_dt(&vcc_en, 1);
		/* The watch starts now: a short circuit must not wait for the settle time */
		k_mutex_lock(&st_lock, K_FOREVER);
		st.vcc = want;
		k_mutex_unlock(&st_lock);
		k_msleep(VCC_SETTLE_MS);
		LOG_INF("H1 power on: %s", want == APP_H1_5V ? "5 V" : "3.3 V");
	} else if (err) {
		LOG_ERR("H1 power stays off: %s", power_strerror(err));
	} else {
		LOG_INF("H1 power off");
	}
	uart_bridge_mute_rx(false);
	k_mutex_unlock(&vcc_lock);
	return err;
}

/* Switch off, unless someone else switched H1 since gen was read */
static void vcc_trip(atomic_val_t gen, const char *reason)
{
	k_mutex_lock(&vcc_lock, K_FOREVER);
	if (atomic_get(&vcc_gen) == gen) {
		vcc_off_locked(reason);
		LOG_ERR("H1 power switched off: %s", reason);
		k_msleep(VCC_DRAIN_MS);
		uart_bridge_mute_rx(false);
	}
	k_mutex_unlock(&vcc_lock);
}

const char *power_strerror(int err)
{
	switch (err) {
	case 0:
		return "ok";
	case -ENODEV:
		return "current meter does not answer";
	case -EBUSY:
		return "H1 does not drop to 0 V (powered by the target?)";
	case -EPERM:
		return "battery too low";
	case -ESHUTDOWN:
		return "turning off";
	default:
		return "error";
	}
}

static void watch_h1(void)
{
	static atomic_val_t seen_gen;
	static int64_t peak_since;
	static int64_t cont_since;
	static uint32_t fails;
	atomic_val_t gen = atomic_get(&vcc_gen);
	enum app_h1_vcc vcc;
	uint16_t mv;
	int32_t ua;

	k_mutex_lock(&st_lock, K_FOREVER);
	vcc = st.vcc;
	k_mutex_unlock(&st_lock);
	if (gen != seen_gen) {
		seen_gen = gen;
		peak_since = 0;
		cont_since = 0;
		fails = 0U;
	}

	int err = meter_read(&mv, &ua);
	int64_t now = k_uptime_get();

	if (err) {
		if (++fails >= METER_MAX_FAILS) {
			k_mutex_lock(&st_lock, K_FOREVER);
			st.meter_ok = false; /* check_chips() brings it back */
			k_mutex_unlock(&st_lock);
			if (vcc != APP_H1_OFF) {
				vcc_trip(gen, "current meter stopped answering");
			}
		}
		return;
	}
	fails = 0U;

	int32_t ma = calibrated_ma(ua);

	k_mutex_lock(&st_lock, K_FOREVER);
	st.h1_mv = mv;
	st.h1_ma = ma;
	k_mutex_unlock(&st_lock);
	if (vcc == APP_H1_OFF) {
		return;
	}

	if (ma <= PEAK_MA) {
		peak_since = 0;
	} else if (peak_since == 0) {
		peak_since = now;
	}
	if (ma <= (vcc == APP_H1_5V ? CONT_MA_5V : CONT_MA_3V3)) {
		cont_since = 0;
	} else if (cont_since == 0) {
		cont_since = now;
	}
	if (peak_since != 0 && now - peak_since >= PEAK_MS) {
		vcc_trip(gen, "more than 2 A");
	} else if (cont_since != 0 && now - cont_since >= CONT_MS) {
		vcc_trip(gen, vcc == APP_H1_5V ? "more than 1 A for 5 s"
					       : "more than 1.5 A for 5 s");
	}
}

/* ---- Charger and battery ---- */

/* The charger picks its own input limit when USB is plugged in, so check every time */
static void check_charger(void)
{
	struct app_config_data cfg;
	struct charger_status chg = {0};
	int fixed = 0;
	static bool configured;

	app_config_get(&cfg);

	int err = charger_configure(cfg.usb_limit_ma, &fixed);

	if (err == 0) {
		err = charger_read(&chg);
	}
	if (err == 0 && fixed > 0) {
		LOG_INF("Charger: %d setting(s) written", fixed);
	}

	k_mutex_lock(&st_lock, K_FOREVER);
	bool was_ok = st.charger_ok;
	uint8_t old_fault = st.charger_fault;

	st.charger_ok = (err == 0);
	if (err == 0) {
		st.usb = chg.usb_ok;
		st.charge = chg.charge;
		st.charger_hot = chg.hot_chip;
		st.charger_fault = chg.fault;
	}
	k_mutex_unlock(&st_lock);

	if (err && (was_ok || !configured)) {
		LOG_ERR("Charger does not answer (%d): it may charge at 2 A. Retrying", err);
	} else if (err == 0 && !was_ok) {
		LOG_INF("Charger ready: 1020 mA, USB limit %u mA", cfg.usb_limit_ma);
	}
	if (err == 0 && chg.fault != old_fault && chg.fault != 0U) {
		LOG_WRN("Charger fault 0x%02x (battery temperature code %u)", chg.fault,
			chg.fault & 0x07U);
	}
	configured = true;
}

static void check_battery(void)
{
	uint16_t mv;
	uint8_t pct;
	int err = gauge_read(&mv, &pct);
	atomic_val_t gen = atomic_get(&vcc_gen);

	if (err == 0) {
		if (mv < BATT_PRESENT_MV) {
			batt_avg_q4 = 0U;
		} else if (batt_avg_q4 == 0U) {
			batt_avg_q4 = (uint32_t)mv << 4;
		} else {
			batt_avg_q4 += (((int32_t)mv << 4) - (int32_t)batt_avg_q4) / 4;
		}
	}

	k_mutex_lock(&st_lock, K_FOREVER);
	bool was_ok = st.gauge_ok;
	bool was_low = st.batt_low;

	st.gauge_ok = (err == 0);
	if (err == 0) {
		st.batt_mv = (uint16_t)(batt_avg_q4 >> 4);
		st.batt_pct = pct;
	} else {
		st.batt_mv = 0U; /* never act on an old value */
	}
	st.batt_low = st.batt_mv != 0U && st.batt_pct <= BATT_WARN_PCT;

	struct power_status now = st;

	k_mutex_unlock(&st_lock);

	if (err) {
		if (was_ok) {
			LOG_ERR("Fuel gauge stopped answering (%d)", err);
		}
		(void)gauge_wake();
		return;
	}
	if (now.batt_low && !was_low) {
		LOG_WRN("Battery low: %u%% (%u mV)", now.batt_pct, now.batt_mv);
	}
	if (now.batt_mv == 0U) {
		return;
	}
	if (now.batt_mv < BATT_VCC_MIN_MV && now.vcc != APP_H1_OFF) {
		vcc_trip(gen, "battery below 3.2 V");
	}
	if (now.batt_mv < BATT_OFF_MV && now.charger_ok && !now.usb) {
		LOG_ERR("Battery empty (%u mV): turning off", now.batt_mv);
		atomic_cas(&off_request, OFF_NONE, OFF_FULL);
	}
}

static void check_chips(void)
{
	bool meter_ok;

	check_charger();
	check_battery();

	k_mutex_lock(&st_lock, K_FOREVER);
	meter_ok = st.meter_ok;
	k_mutex_unlock(&st_lock);
	if (!meter_ok && meter_run(true) == 0) {
		k_msleep(50); /* first value */
		k_mutex_lock(&st_lock, K_FOREVER);
		st.meter_ok = true;
		k_mutex_unlock(&st_lock);
	}
}

/* ---- Turning off ---- */

static void deep_sleep(void)
{
	LOG_INF("Deep sleep; the power button wakes the board");
	log_flush();
	k_msleep(50);
	(void)gpio_pin_configure_dt(&pwr_int, GPIO_INPUT | GPIO_INT_WAKEUP);
	sys_poweroff();
}

static void turn_off(int how)
{
	struct charger_status chg = {0};
	bool alert;

	(void)power_set_vcc(APP_H1_OFF);
	lcd_ui_set_power(false); /* a dark screen also says "you can let go now" */
	(void)meter_run(false);

	/* A low line would wake the chip again at once */
	while (gpio_pin_get_dt(&pwr_int) > 0) {
		(void)gauge_clear_alert(&alert);
		k_msleep(TICK_MS);
	}
	k_msleep(100);

	if (how == OFF_DEEP_SLEEP || charger_read(&chg) != 0 || chg.usb_ok) {
		deep_sleep();
	}

	LOG_INF("Power off in about 10 s; press the power button to cancel");
	log_flush();
	(void)gauge_sleep();
	if (charger_ship_mode(true) == 0) {
		int64_t end = k_uptime_get() + SHIP_WAIT_MS;
		int64_t down_since = 0;

		while (k_uptime_get() < end) {
			k_msleep(TICK_MS);
			if (gpio_pin_get_dt(&pwr_int) <= 0) {
				down_since = 0;
			} else if (down_since == 0) {
				down_since = k_uptime_get();
			} else if (k_uptime_get() - down_since > BTN_DEBOUNCE_MS) {
				(void)charger_ship_mode(false);
				(void)gauge_wake();
				sys_reboot(SYS_REBOOT_COLD);
			}
		}
	}

	/* Still alive: USB was plugged in meanwhile, or the charger did not listen */
	(void)charger_ship_mode(false);
	(void)gauge_wake();
	deep_sleep();
}

/* ---- Power button ---- */

static void watch_button(void)
{
	/* The press that woke the board does not count */
	static bool wait_release = true;
	static int64_t down_since;
	static bool counted;
	int64_t now = k_uptime_get();

	if (gpio_pin_get_dt(&pwr_int) <= 0) {
		if (!wait_release && counted && short_press_cb) {
			short_press_cb();
		}
		wait_release = false;
		counted = false;
		down_since = 0;
		return;
	}
	if (down_since == 0) {
		down_since = now;
		return;
	}
	if (!counted && now - down_since >= BTN_DEBOUNCE_MS) {
		bool alert = false;

		(void)gauge_clear_alert(&alert);
		if (alert) {
			LOG_WRN("Fuel gauge alert: battery nearly empty");
			down_since = 0;
			return;
		}
		counted = true;
	}
	if (!wait_release && counted && now - down_since >= BTN_LONG_MS) {
		atomic_cas(&off_request, OFF_NONE, OFF_FULL);
	}
}

static void power_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (uint32_t tick = 1U;; tick++) {
		k_msleep(TICK_MS);
		watch_button();
		if (st.meter_ok && tick % METER_EVERY == 0U) {
			watch_h1();
		}
		if (tick % CHIPS_EVERY == 0U) {
			check_chips();
		}

		int how = (int)atomic_get(&off_request);

		if (how != OFF_NONE) {
			turn_off(how);
		}
	}
}

/* ---- API ---- */

void power_init(void (*on_short_press)(void))
{
	short_press_cb = on_short_press;
	if (gauge_wake() != 0) {
		LOG_ERR("Fuel gauge does not answer");
	}
	for (int i = 0; i < 5; i++) {
		check_chips();
		if (atomic_get(&off_request) == OFF_NONE) {
			break;
		}
		if (i == 4) {
			turn_off(OFF_FULL);
		}
		/* Voltage dips while booting: do not give up on one reading */
		atomic_set(&off_request, OFF_NONE);
		k_msleep(250);
	}
	if (!st.meter_ok) {
		LOG_ERR("H1 meter does not answer: H1 power stays off");
	}

	/* Above the menu and status loop, so that they cannot delay the current limit */
	k_thread_create(&power_thread, power_stack, K_THREAD_STACK_SIZEOF(power_stack),
			power_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(2), 0, K_NO_WAIT);
	k_thread_name_set(&power_thread, "power");
}

void power_get_status(struct power_status *out)
{
	k_mutex_lock(&st_lock, K_FOREVER);
	*out = st;
	k_mutex_unlock(&st_lock);
}

void power_request_off(bool deep_sleep_only)
{
	atomic_cas(&off_request, OFF_NONE, deep_sleep_only ? OFF_DEEP_SLEEP : OFF_FULL);
}

int power_meter_average(int32_t *ua)
{
	int64_t sum = 0;
	uint16_t mv;
	int32_t one;

	for (int i = 0; i < 16; i++) {
		int err = meter_read(&mv, &one);

		if (err) {
			return err;
		}
		sum += one;
		k_msleep(40);
	}
	*ua = (int32_t)(sum / 16);
	return 0;
}
