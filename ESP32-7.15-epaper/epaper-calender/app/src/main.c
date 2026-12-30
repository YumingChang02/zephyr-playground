#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/crc.h>
#include <esp_sleep.h>
#include <time.h>

#include "jd79665.h"
#include "gfx_canvas.h"
#include "net_calendar.h"
#include "power_mgmt.h"
#include "ui_calendar.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define RTC_DISP_MAGIC 0xCA1E075AUL
#define SYNC_RETRY_SEC 600U

typedef struct {
	uint32_t magic;
	uint32_t last_crc;
	int64_t last_refresh_epoch;
	int64_t last_changed_epoch;
} rtc_disp_state_t;

/* Survives ESP32-C5 deep sleep in lp_ram_seg (.rtc_noinit is NOLOAD, not overwritten by bootloader) */
__attribute__((section(".rtc_noinit")))
static rtc_disp_state_t rtc_state;

static const struct gpio_dt_spec led_g = GPIO_DT_SPEC_GET(DT_ALIAS(led_green), gpios);
static const struct gpio_dt_spec led_b = GPIO_DT_SPEC_GET(DT_ALIAS(led_blue), gpios);

/*
 * Covers only what the calendar draws. The next-week list (days 7..13) shows
 * titles without times, so a time change there must not trigger a refresh.
 * Titles are hashed in display order, so a change that reorders them still does.
 */
static uint32_t compute_display_crc(const cal_schedule_t *sched)
{
	uint32_t crc = 0;
	for (int d = 0; d < CAL_TOTAL_DAYS; d++) {
		const cal_day_t *day = &sched->days[d];
		crc = crc32_ieee_update(crc, (const uint8_t *)day->date_str, strlen(day->date_str));
		crc = crc32_ieee_update(crc, (const uint8_t *)day->wday_str, strlen(day->wday_str));
		crc = crc32_ieee_update(crc, &day->event_count, sizeof(day->event_count));
		for (int e = 0; e < day->event_count; e++) {
			const cal_event_t *ev = &day->events[e];
			uint8_t source = (uint8_t)ev->source;

			crc = crc32_ieee_update(crc, &source, sizeof(source));
			if (d < CAL_TIMELINE_DAYS) {
				uint8_t when[5] = {
					(uint8_t)(ev->start_min & 0xFF),
					(uint8_t)(ev->start_min >> 8),
					(uint8_t)(ev->end_min & 0xFF),
					(uint8_t)(ev->end_min >> 8),
					(uint8_t)ev->all_day,
				};
				crc = crc32_ieee_update(crc, when, sizeof(when));
			}
			crc = crc32_ieee_update(crc, (const uint8_t *)ev->title, strlen(ev->title));
		}
	}

	return crc;
}

static bool run_schedule_menu(sched_cfg_t *cfg)
{
	LOG_INF("Entering 3-key Schedule Settings Menu");
	if (jd79665_init() != 0) {
		return false;
	}

	int cursor = 0;
	bool dirty_ui = false;
	bool saved = false;

	ui_render_schedule_menu(cfg, cursor);
	jd79665_display_bw(gfx_get_buffer());

	/* Wait for initial KEY1 release */
	while (power_mgmt_is_key1_pressed()) {
		k_msleep(20);
	}

	int64_t last_key_ms = k_uptime_get();
	while ((k_uptime_get() - last_key_ms) < 60000) {
		if (power_mgmt_is_key1_pressed()) {
			cursor = (cursor + 1) % 31;
			dirty_ui = true;
			last_key_ms = k_uptime_get();
			if (gpio_is_ready_dt(&led_g)) {
				gpio_pin_set_dt(&led_g, 1);
				k_msleep(60);
				gpio_pin_set_dt(&led_g, 0);
			}
			while (power_mgmt_is_key1_pressed()) k_msleep(20);
		} else if (power_mgmt_is_key2_pressed()) {
			if (cursor < 7) {
				cfg->wday_mask ^= (1U << cursor);
			} else {
				cfg->hour_mask ^= (1UL << (cursor - 7));
			}
			dirty_ui = true;
			last_key_ms = k_uptime_get();
			if (gpio_is_ready_dt(&led_b)) {
				gpio_pin_set_dt(&led_b, 1);
				k_msleep(60);
				gpio_pin_set_dt(&led_b, 0);
			}
			while (power_mgmt_is_key2_pressed()) k_msleep(20);
		} else if (power_mgmt_is_key3_pressed()) {
			if (cfg->wday_mask != 0 && cfg->hour_mask != 0) {
				power_mgmt_save_sched_cfg(cfg);
				saved = true;
			}
			while (power_mgmt_is_key3_pressed()) k_msleep(20);
			break;
		}

		/* Re-render EPD 2.5s after user stops tapping keys */
		if (dirty_ui && (k_uptime_get() - last_key_ms) >= 2500) {
			dirty_ui = false;
			ui_render_schedule_menu(cfg, cursor);
			jd79665_display_bw(gfx_get_buffer());
			last_key_ms = k_uptime_get();
		}
		k_msleep(30);
	}

	jd79665_sleep();
	return saved;
}

int main(void)
{
	LOG_INF("ESP32-C5 7.5\" E-Paper Calendar starting...");

	if (gpio_is_ready_dt(&led_g)) gpio_pin_configure_dt(&led_g, GPIO_OUTPUT_ACTIVE);
	if (gpio_is_ready_dt(&led_b)) gpio_pin_configure_dt(&led_b, GPIO_OUTPUT_INACTIVE);

	power_mgmt_init();

	sched_cfg_t sched_cfg;
	power_mgmt_load_sched_cfg(&sched_cfg);

	uint32_t wake_causes = esp_sleep_get_wakeup_causes();
	bool key1_wake = power_mgmt_is_key1_pressed();
	if (wake_causes == 0 || key1_wake) {
		/* Force a redraw, even if it only happens after a sync retry */
		rtc_state.magic = 0;
	}
	if (key1_wake) {
		/* The driver starts Wi-Fi at boot; the sync below turns it back on */
		cal_wifi_off();
		run_schedule_menu(&sched_cfg);
	}

	power_status_t pwr;
	power_mgmt_read_battery(&pwr);

	static cal_schedule_t sched;
	int sync_ret = cal_sync_network(&sched);
	int64_t sync_uptime_ms = k_uptime_get();

	/* Turn off status LED before ~21s EPD refresh to save battery */
	if (gpio_is_ready_dt(&led_g)) {
		gpio_pin_set_dt(&led_g, 0);
	}

	if (sync_ret != 0) {
		LOG_WRN("Sync failed (%d); keeping current screen, retrying in %u s",
			sync_ret, SYNC_RETRY_SEC);
		power_mgmt_enter_deep_sleep(SYNC_RETRY_SEC);
		return 0;
	}

	struct tm next_wake_tm = sched.now_tm;
	uint32_t sleep_sec = power_mgmt_calc_sleep_sec(&sched.now_tm, &sched_cfg, &next_wake_tm);

	struct tm tmp_tm = sched.now_tm;
	int64_t now_ep = (int64_t)mktime(&tmp_tm);
	uint32_t cur_crc = compute_display_crc(&sched);

	bool cold_boot = (wake_causes == 0) || (rtc_state.magic != RTC_DISP_MAGIC);
	bool content_changed = (cur_crc != rtc_state.last_crc);
	bool daily_refresh_due = (now_ep - rtc_state.last_refresh_epoch) >= 86400;

	if (cold_boot || key1_wake || content_changed || daily_refresh_due) {
		if (cold_boot || content_changed) {
			rtc_state.last_changed_epoch = now_ep;
		}
		struct tm last_changed_tm = sched.now_tm;
		time_t chg_ep = (time_t)rtc_state.last_changed_epoch;
		if (chg_ep > 0) {
			gmtime_r(&chg_ep, &last_changed_tm);
		}

		LOG_INF("Refreshing EPD (cold=%d menu=%d changed=%d daily=%d crc=0x%08x)",
			cold_boot, key1_wake, content_changed, daily_refresh_due, cur_crc);
		if (jd79665_init() == 0) {
			ui_render_calendar(&sched, &pwr, &last_changed_tm);
			jd79665_display_bw(gfx_get_buffer());
			jd79665_sleep();

			rtc_state.magic = RTC_DISP_MAGIC;
			rtc_state.last_crc = cur_crc;
			rtc_state.last_refresh_epoch = now_ep;
		} else {
			LOG_ERR("Failed to initialize JD79665 EPD");
		}
	} else {
		LOG_INF("Display content unchanged (crc=0x%08x); skipping EPD refresh", cur_crc);
	}

	if (gpio_is_ready_dt(&led_g)) {
		gpio_pin_set_dt(&led_g, 0);
	}

	uint32_t elapsed_sec = (uint32_t)((k_uptime_get() - sync_uptime_ms) / 1000);
	if (sleep_sec > elapsed_sec + 60) {
		sleep_sec -= elapsed_sec;
	}
	power_mgmt_enter_deep_sleep(sleep_sec);
	return 0;
}
