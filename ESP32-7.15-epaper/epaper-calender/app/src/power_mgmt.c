#include "power_mgmt.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/fs/nvs.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/logging/log.h>
#include <esp_sleep.h>
#include <string.h>

LOG_MODULE_REGISTER(pwr_mgmt, LOG_LEVEL_INF);

#define NVS_ID_SCHED_CFG 1

static const struct adc_dt_spec adc_vbat = ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);
static const struct gpio_dt_spec chg_stat = GPIO_DT_SPEC_GET(DT_ALIAS(chg_stat), gpios);
static const struct gpio_dt_spec chg_full = GPIO_DT_SPEC_GET(DT_ALIAS(chg_full), gpios);
static const struct gpio_dt_spec key1 = GPIO_DT_SPEC_GET(DT_ALIAS(key1), gpios);
static const struct gpio_dt_spec key2 = GPIO_DT_SPEC_GET(DT_ALIAS(key2), gpios);
static const struct gpio_dt_spec key3 = GPIO_DT_SPEC_GET(DT_ALIAS(key3), gpios);

static struct nvs_fs nvs;
static bool nvs_ready;

int power_mgmt_init(void)
{
	if (adc_is_ready_dt(&adc_vbat)) {
		adc_channel_setup_dt(&adc_vbat);
	} else {
		LOG_WRN("ADC VBAT device not ready");
	}

	if (gpio_is_ready_dt(&chg_stat)) gpio_pin_configure_dt(&chg_stat, GPIO_INPUT);
	if (gpio_is_ready_dt(&chg_full)) gpio_pin_configure_dt(&chg_full, GPIO_INPUT);
	if (gpio_is_ready_dt(&key1)) gpio_pin_configure_dt(&key1, GPIO_INPUT);
	if (gpio_is_ready_dt(&key2)) gpio_pin_configure_dt(&key2, GPIO_INPUT);
	if (gpio_is_ready_dt(&key3)) gpio_pin_configure_dt(&key3, GPIO_INPUT);

	struct flash_pages_info info;
	nvs.flash_device = FIXED_PARTITION_DEVICE(storage_partition);
	if (device_is_ready(nvs.flash_device)) {
		nvs.offset = FIXED_PARTITION_OFFSET(storage_partition);
		if (flash_get_page_info_by_offs(nvs.flash_device, nvs.offset, &info) == 0) {
			nvs.sector_size = info.size;
			nvs.sector_count = 3U;
			if (nvs_mount(&nvs) == 0) {
				nvs_ready = true;
			}
		}
	}

	return 0;
}

bool power_mgmt_is_key1_pressed(void)
{
	return gpio_is_ready_dt(&key1) && (gpio_pin_get_dt(&key1) == 1);
}

bool power_mgmt_is_key2_pressed(void)
{
	return gpio_is_ready_dt(&key2) && (gpio_pin_get_dt(&key2) == 1);
}

bool power_mgmt_is_key3_pressed(void)
{
	return gpio_is_ready_dt(&key3) && (gpio_pin_get_dt(&key3) == 1);
}

void power_mgmt_load_sched_cfg(sched_cfg_t *cfg)
{
	cfg->hour_mask = DEFAULT_HOUR_MASK;
	cfg->wday_mask = DEFAULT_WDAY_MASK;
	if (!nvs_ready) {
		return;
	}
	sched_cfg_t stored;
	if (nvs_read(&nvs, NVS_ID_SCHED_CFG, &stored, sizeof(stored)) == sizeof(stored)) {
		if (stored.hour_mask != 0 && stored.wday_mask != 0) {
			*cfg = stored;
		}
	}
}

void power_mgmt_save_sched_cfg(const sched_cfg_t *cfg)
{
	if (!nvs_ready) {
		return;
	}
	nvs_write(&nvs, NVS_ID_SCHED_CFG, cfg, sizeof(*cfg));
	LOG_INF("Saved schedule to NVS: wday=0x%02x hour=0x%06x", cfg->wday_mask, cfg->hour_mask);
}

static int mv_to_liion_pct(int mv)
{
	static const struct {
		int mv;
		int pct;
	} lut[] = {
		{4200, 100}, {4150, 95}, {4080, 90}, {4000, 80},
		{3930, 70},  {3870, 60}, {3820, 50}, {3790, 40},
		{3750, 30},  {3700, 20}, {3620, 10}, {3300, 0},
	};

	if (mv >= lut[0].mv) {
		return 100;
	}
	for (size_t i = 0; i < ARRAY_SIZE(lut) - 1; i++) {
		if (mv >= lut[i + 1].mv) {
			int dv = lut[i].mv - lut[i + 1].mv;
			int dp = lut[i].pct - lut[i + 1].pct;
			return lut[i + 1].pct + ((mv - lut[i + 1].mv) * dp) / dv;
		}
	}
	return 0;
}

void power_mgmt_read_battery(power_status_t *status)
{
	memset(status, 0, sizeof(*status));

	if (gpio_is_ready_dt(&chg_stat)) {
		status->charging = gpio_pin_get_dt(&chg_stat) == 1;
	}
	if (gpio_is_ready_dt(&chg_full)) {
		status->charge_full = gpio_pin_get_dt(&chg_full) == 1;
	}

	if (!adc_is_ready_dt(&adc_vbat)) {
		status->vbat_mv = 0;
		status->percent = 0;
		return;
	}

	int16_t raw_buf = 0;
	struct adc_sequence seq = {
		.buffer = &raw_buf,
		.buffer_size = sizeof(raw_buf),
	};
	adc_sequence_init_dt(&adc_vbat, &seq);

	int32_t sum_mv = 0;
	const int samples = 8;
	int valid = 0;

	for (int i = 0; i < samples; i++) {
		if (adc_read_dt(&adc_vbat, &seq) == 0) {
			int32_t mv = raw_buf;
			if (adc_raw_to_millivolts_dt(&adc_vbat, &mv) == 0) {
				sum_mv += mv;
				valid++;
			}
		}
		k_msleep(2);
	}

	if (valid > 0) {
		/* R21=1M, R22=1M voltage divider -> multiply by 2 */
		status->vbat_mv = (int)((sum_mv / valid) * 2);
		status->percent = mv_to_liion_pct(status->vbat_mv);
	}

	LOG_INF("Battery: %d mV (%d%%), charging=%d, full=%d",
		status->vbat_mv, status->percent, status->charging, status->charge_full);
}

uint32_t power_mgmt_calc_sleep_sec(const struct tm *now_tm,
				   const sched_cfg_t *cfg,
				   struct tm *next_wake_tm)
{
	int sec_to_next_hr = (60 - now_tm->tm_min) * 60 - now_tm->tm_sec;
	if (sec_to_next_hr < 60) {
		sec_to_next_hr += 3600;
	}

	uint32_t sleep_sec = 86400U; /* Fallback 24h if all disabled */
	int hr_step = (sec_to_next_hr > 3600) ? 2 : 1;
	int base_hr = (now_tm->tm_hour + hr_step) % 24;
	int day_carry = (now_tm->tm_hour + hr_step) / 24;
	int base_wday = (now_tm->tm_wday + day_carry) % 7;

	for (int h_off = 0; h_off < 7 * 24; h_off++) {
		int cand_hr = (base_hr + h_off) % 24;
		int cand_wday = (base_wday + (base_hr + h_off) / 24) % 7;
		if ((cfg->wday_mask & (1U << cand_wday)) &&
		    (cfg->hour_mask & (1UL << cand_hr))) {
			sleep_sec = (uint32_t)sec_to_next_hr + (uint32_t)h_off * 3600U;
			break;
		}
	}

	if (next_wake_tm) {
		struct tm tmp = *now_tm;
		time_t now_ep = mktime(&tmp);
		time_t next_ep = now_ep + (time_t)sleep_sec;
		gmtime_r(&next_ep, next_wake_tm);
		LOG_INF("Next scheduled wake: %04d-%02d-%02d %02d:%02d (%u min)",
			next_wake_tm->tm_year + 1900, next_wake_tm->tm_mon + 1,
			next_wake_tm->tm_mday, next_wake_tm->tm_hour,
			next_wake_tm->tm_min, sleep_sec / 60);
	}

	return sleep_sec;
}

void power_mgmt_enter_deep_sleep(uint32_t sleep_sec)
{
	LOG_INF("Entering deep sleep for %u s (%u min)...", sleep_sec, sleep_sec / 60);
	k_msleep(100); /* Allow UART log flush */

	/* Wake on RTC timer (press RESET while holding KEY1 to open settings menu) */
	esp_sleep_enable_timer_wakeup((uint64_t)sleep_sec * 1000000ULL);
	sys_poweroff();
}
