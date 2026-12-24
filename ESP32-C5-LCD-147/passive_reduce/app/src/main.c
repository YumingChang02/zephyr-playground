#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/display.h>
#include <zephyr/fs/fs.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/sntp.h>
#include <zephyr/sys/timeutil.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/dfu/flash_img.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/sys_heap.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/task_wdt/task_wdt.h>
#include <zephyr/logging/log_ctrl.h>
#include <ff.h>

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <time.h>

#include <zephyr/app_version.h>

#include "build_info.h"
#include "telemetry.h"

/* ========================================================================= */
/* Firmware Version                                                          */
/* ========================================================================= */
/* The number comes from the app's VERSION file, which also versions the signed image */
#define FW_VERSION "v" APP_VERSION_STRING "-c5-dual-passive-reduce"

/* ========================================================================= */
/* Thread Priorities & Stack Sizes (Zephyr Preemptive RTOS)                  */
/* ========================================================================= */
#define PRIORITY_MOTOR_SPEED            2   /* Real-time Dual PWM & FG Counter */
#define PRIORITY_SENSOR                 4   /* Dual INA260 I2C Aggregator */
#define PRIORITY_DISPLAY                5   /* ST7789 LCD Engine */
#define PRIORITY_WIFI_HTTP              8   /* Web Server & SSE Streaming */
#define PRIORITY_SD_LOGGER              9   /* FAT32 File Logger */
#define PRIORITY_DOWNLOAD               10  /* SD File List & CSV Download */
#define PRIORITY_NTP                    11  /* Background Clock Sync */

#define STACK_MOTOR_SPEED               4096
#define STACK_SENSOR                    3072
#define STACK_DISPLAY                   4096
#define STACK_WIFI_HTTP                 10240
#define STACK_SD_LOGGER                 4096
#define STACK_DOWNLOAD                  4096
#define STACK_NTP                       2048

K_THREAD_STACK_DEFINE(motor_speed_stack, STACK_MOTOR_SPEED);
K_THREAD_STACK_DEFINE(sensor_stack, STACK_SENSOR);
K_THREAD_STACK_DEFINE(display_stack, STACK_DISPLAY);
K_THREAD_STACK_DEFINE(wifi_http_stack, STACK_WIFI_HTTP);
K_THREAD_STACK_DEFINE(sd_logger_stack, STACK_SD_LOGGER);
K_THREAD_STACK_DEFINE(download_stack, STACK_DOWNLOAD);
K_THREAD_STACK_DEFINE(ntp_stack, STACK_NTP);

static struct k_thread motor_speed_thread_data;
static struct k_thread sensor_thread_data;
static struct k_thread display_thread_data;
static struct k_thread wifi_http_thread_data;
static struct k_thread sd_logger_thread_data;
static struct k_thread download_thread_data;
static struct k_thread ntp_thread_data;

/* ========================================================================= */
/* Watchdog                                                                  */
/* ========================================================================= */
/* Each critical thread must check in within its limit or the board resets. The
 * hardware watchdog backs this up if the kernel itself hangs. The LCD, SD and NTP
 * threads are left out: a bad card or panel must not reset running motors.
 */
#define WDT_MOTOR_MS    CONFIG_TASK_WDT_MIN_TIMEOUT
#define WDT_SENSOR_MS   10000
#define WDT_HTTP_MS     30000 /* longest single wait is a 10 s OTA receive */

static int wdt_motor_ch = -1;
static int wdt_sensor_ch = -1;
static int wdt_http_ch = -1;

/* Runs in interrupt context */
static void wdt_expired(int channel_id, void *user_data)
{
	ARG_UNUSED(channel_id);
	LOG_PANIC(); /* flush logs synchronously before the reset */
	printk("\n[WDT] %s thread is stuck, resetting\n", (const char *)user_data);
	sys_reboot(SYS_REBOOT_COLD);
}

static void wdt_start(void)
{
	const struct device *hw_wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
	int rc = -ENODEV;

	if (device_is_ready(hw_wdt)) {
		rc = task_wdt_init(hw_wdt);
	}
	if (rc != 0) {
		printk("[WDT] ERROR: hardware watchdog unavailable (%d), software only\n", rc);
		rc = task_wdt_init(NULL);
	}
	if (rc == 0) {
		wdt_motor_ch = task_wdt_add(WDT_MOTOR_MS, wdt_expired, "Motor");
		wdt_sensor_ch = task_wdt_add(WDT_SENSOR_MS, wdt_expired, "Sensor");
		wdt_http_ch = task_wdt_add(WDT_HTTP_MS, wdt_expired, "HTTP");
	}
	if (wdt_motor_ch < 0 || wdt_sensor_ch < 0 || wdt_http_ch < 0) {
		printk("[WDT] ERROR: not all threads are monitored\n");
	}
}

#ifndef CONFIG_APP_TIMEZONE_OFFSET_SEC
#define CONFIG_APP_TIMEZONE_OFFSET_SEC  (8 * 3600)
#endif
#define LCD_BL_PCT                      10

/* ========================================================================= */
/* Hardware Device Specifications (ESP32-C5 Dual Motor + Dual INA260)        */
/* ========================================================================= */
static const struct pwm_dt_spec pwm_motors[NUM_MOTORS] = {
	PWM_DT_SPEC_GET(DT_ALIAS(motor1_pwm)),
	PWM_DT_SPEC_GET(DT_ALIAS(motor2_pwm)),
};

static const struct gpio_dt_spec fg_specs[NUM_MOTORS] = {
	GPIO_DT_SPEC_GET(DT_ALIAS(fg1_pin), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(fg2_pin), gpios),
};

#define INA260_ADDR_1 0x41 /* U7: A1=GND, A0=3V3 */
#define INA260_ADDR_2 0x44 /* U6: A1=3V3, A0=GND */
static const uint16_t ina260_addrs[NUM_MOTORS] = { INA260_ADDR_1, INA260_ADDR_2 };

static const struct device *const i2c0_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static const struct device *const app_timer = DEVICE_DT_GET(DT_ALIAS(app_timer));
static const struct device *const display_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
static const struct pwm_dt_spec pwm_lcd_bl = PWM_DT_SPEC_GET(DT_ALIAS(lcd_bl_pwm));
static const struct gpio_dt_spec rgb_spec = GPIO_DT_SPEC_GET(DT_ALIAS(rgb_led), gpios);

#define INA260_REG_CONFIG   0x00
#define INA260_REG_CURRENT  0x01
#define INA260_REG_BUS_VOLT 0x02
#define INA260_REG_POWER    0x03

/* ========================================================================= */
/* Inter-Thread Synchronization & IPC                                        */
/* ========================================================================= */
static K_SEM_DEFINE(timer_tick_sem, 0, 1);

static struct k_spinlock telemetry_spinlock;
static telemetry_full_t latest_telemetry;
static bool has_telemetry = false;

/* Every sample goes to the SD logger through this queue; it rides out ~3 s of slow
 * card writes at 10 Hz.
 */
K_MSGQ_DEFINE(sd_log_msgq, sizeof(telemetry_full_t), 32, 8);
static atomic_t sd_log_dropped = ATOMIC_INIT(0);
static volatile bool sdcard_mounted = false;

static struct k_spinlock pwm_ctrl_spinlock;
static pwm_profile_ctrl_t g_pwm_ctrl = {
	.t_low_sec = DEFAULT_PROF_T_LOW,
	.t_up_sec = DEFAULT_PROF_T_UP,
	.t_high_sec = DEFAULT_PROF_T_HIGH,
	.t_drop_sec = DEFAULT_PROF_T_DROP,
	.p_low_pct = DEFAULT_PROF_P_LOW,
	.p_high_pct = DEFAULT_PROF_P_HIGH,
	.action = PWM_ACTION_STOP_PROFILE,
	.manual_pwm = 0,
	.motor_mask = 0x03,
};
static uint32_t g_pwm_ctrl_seq = 0;

typedef struct {
	uint32_t motor_rpm[NUM_MOTORS];
	uint8_t  pwm_pct[NUM_MOTORS];
	uint8_t  profile_stage;
	uint16_t profile_elapsed_sec;
	uint16_t profile_total_sec;
} motor_state_t;

static struct k_spinlock motor_state_lock;
static motor_state_t g_motor_state;

typedef struct {
	uint32_t bus_mv;
	int32_t  current_ma;
	uint32_t power_mw;
	bool     ok;
} ina_reading_t;

static struct k_spinlock ina_lock;
static ina_reading_t g_ina_latest[NUM_MOTORS];

/* ========================================================================= */
/* Calibration & Closed-Loop Passive-Reduce State (Per Motor)                */
/* ========================================================================= */
static cal_data_t g_air_cal[NUM_MOTORS];
static cal_data_t g_water_cal[NUM_MOTORS];
/* Sweep in progress; copied to g_air_cal / g_water_cal only once it completes,
 * so an aborted sweep keeps the previous calibration.
 */
static cal_data_t g_cal_work[NUM_MOTORS];
/* Bits 0..1 = air M1/M2, bits 2..3 = water M1/M2: tables the SD thread must save */
static atomic_t g_cal_save_mask = ATOMIC_INIT(0);
#define CAL_SAVE_BIT(is_water, m) (((is_water) ? NUM_MOTORS : 0) + (m))

static closed_loop_ctrl_t g_closed_loop_cfg = {
	.start_pwm_pct     = DEFAULT_CL_START_PWM_PCT,
	.lower_clip_pct    = DEFAULT_CL_LOWER_CLIP_PCT,
	.check_sec         = DEFAULT_CL_CHECK_SEC,
	.gain_down_pct     = DEFAULT_CL_GAIN_DOWN_PCT,
	.dn_thresh_pct     = DEFAULT_CL_DN_THRESH_PCT,
	.cal_rpm_shift_pct = DEFAULT_CL_CAL_RPM_SHIFT,
	.cal_pwr_shift_pct = DEFAULT_CL_CAL_PWR_SHIFT,
	.dead_detect_sec   = DEFAULT_CL_DEAD_DETECT_SEC,
	.stage_total_sec   = DEFAULT_CL_STAGE_TOTAL_SEC,
	.cutoff_sec        = DEFAULT_CL_CUTOFF_SEC,
};
static uint32_t g_cl_cfg_seq = 0;

static volatile uint8_t  g_cal_req = 0; /* 0=none, 1=air, 2=water, 3=stop */
static volatile uint8_t  g_cal_status = 0; /* 0=idle, 1=air, 2=water */
static volatile uint8_t  g_cal_progress_pct = 0;

static volatile uint8_t  g_cl_ok[NUM_MOTORS] = {0, 0};
static volatile int32_t  g_cl_pwr_diff_x10[NUM_MOTORS] = {0, 0};
static volatile int32_t  g_cl_rpm_diff_x10[NUM_MOTORS] = {0, 0};

/* Wi-Fi & SSE State */
static volatile bool wifi_connected = false;
static volatile bool wifi_has_ip = false;
static char wifi_ip_addr[16] = "0.0.0.0";

/* A new image is confirmed only after the web server (needed for the next OTA) has
 * been up this long with samples flowing. Until then any reset rolls it back.
 */
#define OTA_CONFIRM_AFTER_MS 10000

#define MAX_SSE_CLIENTS 4
typedef struct {
	int      fd;
	uint32_t last_sent_id;
	uint32_t last_cal_rev;
	uint32_t fail_cnt;
} sse_client_t;

static volatile uint32_t g_cal_rev = 1;
static sse_client_t sse_clients[MAX_SSE_CLIENTS];

static void close_sse_slot(int idx)
{
	if (idx >= 0 && idx < MAX_SSE_CLIENTS && sse_clients[idx].fd >= 0) {
		zsock_close(sse_clients[idx].fd);
		sse_clients[idx].fd = -1;
		sse_clients[idx].last_sent_id = 0;
		sse_clients[idx].last_cal_rev = 0;
		sse_clients[idx].fail_cnt = 0;
	}
}

static void close_all_sse_clients(void)
{
	for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
		close_sse_slot(i);
	}
}

/* NTP Time Sync State. Only wall-clock display/logging uses this; motor control
 * runs purely on k_uptime_get(), so NTP failures can never affect it.
 */
static struct k_spinlock ntp_lock;
static volatile bool ntp_synced = false;
static int64_t ntp_base_unix_sec = 0;
static int64_t ntp_base_uptime_ms = 0;

static int64_t get_unix_time_sec(void)
{
	k_spinlock_key_t nk = k_spin_lock(&ntp_lock);
	int64_t base_sec = ntp_base_unix_sec;
	int64_t base_ms = ntp_base_uptime_ms;
	k_spin_unlock(&ntp_lock, nk);
	return base_sec + (k_uptime_get() - base_ms) / 1000LL;
}

/* OTA Reboot State */
static volatile bool ota_reboot_pending = false;

/* FG pulse capture. RPM comes from the time between the last edges of successive
 * windows, so resolution is set by the cycle counter, not by pulses per window.
 */
typedef struct {
	uint32_t count;
	uint32_t last_edge_cyc;
} fg_capture_t;

typedef struct {
	uint32_t count;
	uint32_t edge_cyc;
	uint32_t rpm;
	bool     running;
} fg_meter_t;

#define FG_STOP_TIMEOUT_MS 500 /* no edge for this long = stopped */

static struct gpio_callback fg_cb_data[NUM_MOTORS];
static volatile fg_capture_t fg_capture[NUM_MOTORS];

static inline void fg_capture_edge(int m)
{
	fg_capture[m].last_edge_cyc = k_cycle_get_32();
	fg_capture[m].count++;
}

static uint32_t fg_measure_rpm(int m, fg_meter_t *st)
{
	unsigned int key = irq_lock();
	uint32_t count = fg_capture[m].count;
	uint32_t edge = fg_capture[m].last_edge_cyc;
	uint32_t now = k_cycle_get_32();
	irq_unlock(key);

	const uint32_t hz = sys_clock_hw_cycles_per_sec();
	uint32_t pulses = count - st->count;

	if (pulses > 0U) {
		uint32_t span = edge - st->edge_cyc;
		/* The first edge after standstill is only a time reference */
		if (st->running && span > 0U) {
			st->rpm = (uint32_t)(((uint64_t)pulses * 60U * hz) /
			                     ((uint64_t)span * CONFIG_APP_MOTOR_PULSES_PER_REV));
		}
		st->running = true;
		st->count = count;
		st->edge_cyc = edge;
	} else if (st->running) {
		uint32_t idle = now - st->edge_cyc;
		if (idle >= (hz / 1000U) * FG_STOP_TIMEOUT_MS) {
			st->running = false;
			st->rpm = 0;
		} else if (idle > 0U) {
			/* No edge yet: the speed cannot be above one pulse per idle time */
			uint32_t bound = (uint32_t)((60ULL * hz) /
			                            ((uint64_t)idle * CONFIG_APP_MOTOR_PULSES_PER_REV));
			st->rpm = MIN(st->rpm, bound);
		}
	}
	return st->rpm;
}

static void fg1_isr_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	fg_capture_edge(0);
}

static void fg2_isr_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	fg_capture_edge(1);
}

/* ========================================================================= */
/* INA260 I2C Driver Helpers                                                 */
/* ========================================================================= */
static int ina260_write_reg(const struct device *i2c, uint16_t addr, uint8_t reg, uint16_t val)
{
	uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
	return i2c_write(i2c, buf, sizeof(buf), addr);
}

static int ina260_read_reg(const struct device *i2c, uint16_t addr, uint8_t reg, uint16_t *val)
{
	uint8_t rx[2] = {0};
	int ret = i2c_write_read(i2c, addr, &reg, 1, rx, sizeof(rx));
	if (ret == 0) {
		*val = ((uint16_t)rx[0] << 8) | rx[1];
	}
	return ret;
}

static int ina260_init_dev(const struct device *i2c, uint16_t addr)
{
	/* Config: avg=4 (001), vbus_ct=1.1ms (100), ish_ct=1.1ms (100), mode=continuous (111) => 0x6327 */
	return ina260_write_reg(i2c, addr, INA260_REG_CONFIG, 0x6327);
}

static int ina260_read_sample(const struct device *i2c, uint16_t addr,
                              uint32_t *bus_mv, int32_t *current_ma, uint32_t *power_mw)
{
	uint16_t raw_i = 0, raw_v = 0, raw_p = 0;
	int ret;

	ret = ina260_read_reg(i2c, addr, INA260_REG_CURRENT, &raw_i);
	if (ret != 0) return ret;

	ret = ina260_read_reg(i2c, addr, INA260_REG_BUS_VOLT, &raw_v);
	if (ret != 0) return ret;

	ret = ina260_read_reg(i2c, addr, INA260_REG_POWER, &raw_p);
	if (ret != 0) return ret;

	*current_ma = ((int32_t)(int16_t)raw_i * 5) / 4; /* 1.25 mA/LSB */
	*bus_mv     = ((uint32_t)raw_v * 5U) / 4U;       /* 1.25 mV/LSB */
	*power_mw   = (uint32_t)raw_p * 10U;             /* 10 mW/LSB */
	return 0;
}

/* ========================================================================= */
/* Calibration JSON Builder                                                  */
/* ========================================================================= */
static bool lookup_cal_point(const cal_data_t *cal, uint8_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr)
{
	if (!cal->valid) {
		return false;
	}
	int32_t pct = CLAMP((int32_t)pwm_pct, AIR_CAL_MIN_PCT, 100);
	int32_t idx = (pct - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT;
	int32_t rem = (pct - AIR_CAL_MIN_PCT) % AIR_CAL_STEP_PCT;
	int32_t rpm = cal->pts[idx].rpm;
	int32_t pwr = (int32_t)cal->pts[idx].power;

	/* Interpolate between the 5% calibration points */
	if (rem > 0 && idx + 1 < AIR_CAL_POINTS) {
		rpm += (((int32_t)cal->pts[idx + 1].rpm - rpm) * rem) / AIR_CAL_STEP_PCT;
		pwr += (((int32_t)cal->pts[idx + 1].power - pwr) * rem) / AIR_CAL_STEP_PCT;
	}
	rpm = rpm * (100 + g_closed_loop_cfg.cal_rpm_shift_pct) / 100;
	pwr = pwr * (100 + g_closed_loop_cfg.cal_pwr_shift_pct) / 100;
	*out_rpm = (uint32_t)MAX(rpm, 0);
	*out_pwr = (uint32_t)MAX(pwr, 0);
	return true;
}

static void cal_compute_max_rpm(cal_data_t *cal)
{
	uint32_t max_r = 0;
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		max_r = MAX(max_r, cal->pts[i].rpm);
	}
	cal->max_rpm_103_ceil = (max_r > 0U) ? DIV_ROUND_UP(max_r * 103U, 100U) : CONFIG_APP_MAX_FG_RPM;
}

/* Append to buf without ever moving *pos past the terminating NUL */
static void buf_appendf(char *buf, size_t max_len, size_t *pos, const char *fmt, ...)
{
	if (*pos + 1U >= max_len) return;

	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf + *pos, max_len - *pos, fmt, ap);
	va_end(ap);
	if (n > 0) {
		*pos = MIN(*pos + (size_t)n, max_len - 1U);
	}
}

static void append_cal_points(char *buf, size_t max_len, size_t *pos, const cal_data_t *cal)
{
	bool first = true;
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		if (cal->pts[i].pwm_pct == 0) continue; /* not measured (yet) */
		buf_appendf(buf, max_len, pos, "%s{\"p\":%u,\"r\":%u,\"w\":%u}",
		            first ? "" : ",",
		            cal->pts[i].pwm_pct, cal->pts[i].rpm, cal->pts[i].power);
		first = false;
	}
}

static int build_cal_json(char *buf, size_t max_len)
{
	size_t pos = 0;
	uint8_t status = g_cal_status;

	buf_appendf(buf, max_len, &pos, "{\"status\":%u,\"prog\":%u", status, g_cal_progress_pct);
	for (int m = 0; m < NUM_MOTORS; m++) {
		/* While a sweep runs, show its points as they are measured */
		buf_appendf(buf, max_len, &pos, ",\"m%d\":{\"air\":[", m + 1);
		append_cal_points(buf, max_len, &pos, (status == 1) ? &g_cal_work[m] : &g_air_cal[m]);
		buf_appendf(buf, max_len, &pos, "],\"water\":[");
		append_cal_points(buf, max_len, &pos, (status == 2) ? &g_cal_work[m] : &g_water_cal[m]);
		buf_appendf(buf, max_len, &pos, "]}");
	}
	buf_appendf(buf, max_len, &pos,
	            ",\"cl_cfg\":{\"sp\":%u,\"lc\":%u,\"cs\":%u,\"gd\":%u,\"dt\":%d,\"rs\":%d,\"ps\":%d,\"dd\":%u,\"co\":%u,\"st\":%u}}",
	            g_closed_loop_cfg.start_pwm_pct, g_closed_loop_cfg.lower_clip_pct,
	            g_closed_loop_cfg.check_sec, g_closed_loop_cfg.gain_down_pct,
	            g_closed_loop_cfg.dn_thresh_pct, g_closed_loop_cfg.cal_rpm_shift_pct,
	            g_closed_loop_cfg.cal_pwr_shift_pct, g_closed_loop_cfg.dead_detect_sec,
	            g_closed_loop_cfg.cutoff_sec, g_closed_loop_cfg.stage_total_sec);
	return (int)pos;
}

/* ========================================================================= */
/* Hardware Timer Alarm Callback                                             */
/* ========================================================================= */
static struct counter_alarm_cfg alarm_cfg;

static void timer_alarm_callback(const struct device *counter_dev,
                                 uint8_t chan_id, uint32_t ticks,
                                 void *user_data)
{
	ARG_UNUSED(chan_id);
	ARG_UNUSED(ticks);
	ARG_UNUSED(user_data);

	uint32_t freq = counter_get_frequency(counter_dev);
	uint32_t interval_ticks = freq / CONFIG_APP_SAMPLE_RATE_HZ;
	alarm_cfg.ticks = interval_ticks;
	counter_set_channel_alarm(counter_dev, 0, &alarm_cfg);

	k_sem_give(&timer_tick_sem);
}

/* ========================================================================= */
/* Time Helper                                                               */
/* ========================================================================= */
/* Returns false while the clock is not set; the result is then uptime, not a date */
static bool get_formatted_time(char *iso_buf, size_t iso_len, char *date_buf, size_t date_len)
{
	if (!ntp_synced) {
		int64_t up_s = k_uptime_get() / 1000LL;
		snprintf(iso_buf, iso_len, "UP+%llds", (long long)up_s);
		snprintf(date_buf, date_len, "1970-01-01");
		return false;
	}

	time_t now_sec = (time_t)(get_unix_time_sec() + CONFIG_APP_TIMEZONE_OFFSET_SEC);
	struct tm t;
	gmtime_r(&now_sec, &t);

	strftime(iso_buf, iso_len, "%Y-%m-%dT%H:%M:%S", &t);
	strftime(date_buf, date_len, "%Y-%m-%d", &t);
	return true;
}

/* ========================================================================= */
/* Thread 1: Real-Time Dual Motor Speed & Passive-Reduce Engine (Priority 2) */
/* ========================================================================= */
static void motor_speed_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 1: Dual Motor Engine] Started (Priority %d)\n", PRIORITY_MOTOR_SPEED);

	const gpio_callback_handler_t isr_handlers[NUM_MOTORS] = { fg1_isr_handler, fg2_isr_handler };
	for (int m = 0; m < NUM_MOTORS; m++) {
		if (!gpio_is_ready_dt(&fg_specs[m])) {
			printk("[Thread 1] ERROR: FG%d GPIO not ready!\n", m + 1);
		} else {
			gpio_pin_configure_dt(&fg_specs[m], GPIO_INPUT);
			gpio_pin_interrupt_configure_dt(&fg_specs[m], GPIO_INT_EDGE_TO_ACTIVE);
			gpio_init_callback(&fg_cb_data[m], isr_handlers[m], BIT(fg_specs[m].pin));
			gpio_add_callback(fg_specs[m].port, &fg_cb_data[m]);
			printk("[Thread 1] FG%d initialized on GPIO %d\n", m + 1, fg_specs[m].pin);
		}

		if (!pwm_is_ready_dt(&pwm_motors[m])) {
			printk("[Thread 1] ERROR: PWM%d device not ready!\n", m + 1);
		} else {
			pwm_set_dt(&pwm_motors[m], pwm_motors[m].period, 0);
			printk("[Thread 1] PWM%d initialized (period %u ns)\n", m + 1, (uint32_t)pwm_motors[m].period);
		}
	}

	/* Per-motor runtime state */
	uint32_t ema_rpm_x10[NUM_MOTORS] = {0, 0};
	fg_meter_t fg_meter[NUM_MOTORS] = {0};
	uint8_t  applied_pwm[NUM_MOTORS] = {0, 0};
	uint8_t  last_hw_pwm[NUM_MOTORS] = {255, 255};
	bool     kick_active[NUM_MOTORS] = {false, false};
	int64_t  kick_start_ms[NUM_MOTORS] = {0, 0};
	bool     kick_reset_active[NUM_MOTORS] = {false, false};
	int64_t  kick_reset_start_ms[NUM_MOTORS] = {0, 0};
	uint8_t  last_target_pwm[NUM_MOTORS] = {0, 0};

	/* Shared profile state */
	pwm_profile_ctrl_t active_prof;
	{
		k_spinlock_key_t pk = k_spin_lock(&pwm_ctrl_spinlock);
		active_prof = g_pwm_ctrl;
		k_spin_unlock(&pwm_ctrl_spinlock, pk);
	}
	uint32_t last_ctrl_seq = 0;
	uint32_t last_cl_seq = 0;
	bool     prof_running = false;
	bool     manual_mode = false;
	uint8_t  manual_pwm_val = 0;
	int64_t  prof_start_ms = 0;
	uint8_t  prof_stage = PROFILE_STAGE_IDLE;

	/* Calibration state */
	uint8_t  cal_mode = 0;
	uint8_t  cal_step_idx = 0;
	int64_t  cal_step_start_ms = 0;
	uint64_t cal_rpm_sum[NUM_MOTORS] = {0, 0};
	uint64_t cal_pwr_sum[NUM_MOTORS] = {0, 0};
	uint32_t cal_samples[NUM_MOTORS] = {0, 0};
	bool     cal_failed[NUM_MOTORS] = {false, false};

	/* Closed-loop passive_reduce state per motor */
	uint8_t  s_cl_pwm[NUM_MOTORS] = {0, 0};
	int64_t  s_cl_last_check_ms[NUM_MOTORS] = {0, 0};
	int64_t  s_cl_settle_until_ms[NUM_MOTORS] = {0, 0};
	uint32_t s_cl_last_cycle[NUM_MOTORS] = {0xFFFFFFFFU, 0xFFFFFFFFU};
	bool     s_cl_was_running = false;

	while (1) {
		k_sleep(K_MSEC(50));
		task_wdt_feed(wdt_motor_ch);
		int64_t now_ms = k_uptime_get();

		/* 1. Compute FG RPM for both motors */
		uint32_t cur_rpm[NUM_MOTORS] = {0, 0};
		for (int m = 0; m < NUM_MOTORS; m++) {
			uint32_t raw_rpm = fg_measure_rpm(m, &fg_meter[m]);
			if (raw_rpm == 0) {
				ema_rpm_x10[m] = 0; /* confirmed stopped */
			} else if (ema_rpm_x10[m] == 0) {
				ema_rpm_x10[m] = raw_rpm * 10U;
			} else {
				ema_rpm_x10[m] = (ema_rpm_x10[m] * 7U + raw_rpm * 30U) / 10U;
			}
			cur_rpm[m] = ema_rpm_x10[m] / 10U;
		}

		/* Snapshot latest INA260 readings */
		ina_reading_t ina_snap[NUM_MOTORS];
		{
			k_spinlock_key_t ik = k_spin_lock(&ina_lock);
			for (int m = 0; m < NUM_MOTORS; m++) {
				ina_snap[m] = g_ina_latest[m];
			}
			k_spin_unlock(&ina_lock, ik);
		}

		/* 2. Check incoming PWM control commands */
		{
			k_spinlock_key_t pk = k_spin_lock(&pwm_ctrl_spinlock);
			if (g_pwm_ctrl_seq != last_ctrl_seq) {
				last_ctrl_seq = g_pwm_ctrl_seq;
				active_prof = g_pwm_ctrl;
				/* Start, Stop and Manual all abort a running calibration */
				if (active_prof.action != PWM_ACTION_SET_CONFIG_ONLY && cal_mode != 0) {
					cal_mode = 0;
					g_cal_status = 0;
					g_cal_progress_pct = 0;
					g_cal_rev++;
				}
				if (active_prof.action == PWM_ACTION_START_PROFILE) {
					s_cl_was_running = false; /* always restart from Start PWM */
					manual_mode = false;
					prof_running = true;
					prof_start_ms = now_ms;
				} else if (active_prof.action == PWM_ACTION_STOP_PROFILE) {
					prof_running = false;
					manual_mode = false;
					prof_stage = PROFILE_STAGE_IDLE;
				} else if (active_prof.action == PWM_ACTION_MANUAL_PWM) {
					prof_running = false;
					manual_mode = true;
					manual_pwm_val = active_prof.manual_pwm;
					prof_stage = PROFILE_STAGE_IDLE;
				}
			}
			k_spin_unlock(&pwm_ctrl_spinlock, pk);
		}

		/* 3. Check calibration requests */
		uint8_t cal_req = g_cal_req;
		if (cal_req != 0) {
			g_cal_req = 0;
			if (cal_req == 1 || cal_req == 2) {
				prof_running = false;
				manual_mode = false;
				cal_mode = cal_req;
				g_cal_status = cal_req;
				g_cal_progress_pct = 0;
				cal_step_idx = 0;
				cal_step_start_ms = now_ms;
				for (int m = 0; m < NUM_MOTORS; m++) {
					cal_rpm_sum[m] = 0;
					cal_pwr_sum[m] = 0;
					cal_samples[m] = 0;
					cal_failed[m] = false;
					memset(&g_cal_work[m], 0, sizeof(g_cal_work[m]));
				}
				g_cal_rev++;
				printk("[Thread 1] %s Calibration Started (dual motor)\n",
				       (cal_mode == 1) ? "Air" : "Water");
			} else if (cal_req == 3) {
				cal_mode = 0;
				g_cal_status = 0;
				g_cal_progress_pct = 0;
				g_cal_rev++;
			}
		}

		/* 4. Determine target PWM per motor */
		uint8_t target_pwm[NUM_MOTORS] = {0, 0};
		uint16_t prof_elapsed = 0;
		uint16_t prof_total = g_closed_loop_cfg.stage_total_sec;

		if (cal_mode != 0) {
			/* Always sweep 100% -> 10%, independent of the configured Start PWM */
			uint8_t step_pwm = (uint8_t)(100U - (cal_step_idx * AIR_CAL_STEP_PCT));
			target_pwm[0] = step_pwm;
			target_pwm[1] = step_pwm;
			prof_stage = PROFILE_STAGE_HIGH;

			int64_t step_elapsed = now_ms - cal_step_start_ms;
			if (step_elapsed >= CONFIG_APP_CAL_WARMUP_MS) {
				for (int m = 0; m < NUM_MOTORS; m++) {
					if (!ina_snap[m].ok) continue; /* never average in a failed read */
					cal_rpm_sum[m] += cur_rpm[m];
					cal_pwr_sum[m] += ina_snap[m].power_mw;
					cal_samples[m]++;
				}
			}

			if (step_elapsed >= (CONFIG_APP_CAL_WARMUP_MS + CONFIG_APP_CAL_SETTLE_MS)) {
				int store_idx = (step_pwm - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT;
				for (int m = 0; m < NUM_MOTORS; m++) {
					if (cal_samples[m] == 0) {
						cal_failed[m] = true;
						continue;
					}
					g_cal_work[m].pts[store_idx].rpm = (uint16_t)(cal_rpm_sum[m] / cal_samples[m]);
					g_cal_work[m].pts[store_idx].power = (uint32_t)(cal_pwr_sum[m] / cal_samples[m]);
					g_cal_work[m].pts[store_idx].pwm_pct = step_pwm;
				}
				cal_step_idx++;
				g_cal_progress_pct = (uint8_t)((cal_step_idx * 100U) / AIR_CAL_POINTS);
				if (cal_step_idx >= AIR_CAL_POINTS) {
					bool is_water_cal = (cal_mode == 2);
					for (int m = 0; m < NUM_MOTORS; m++) {
						if (cal_failed[m]) {
							printk("[Thread 1] M%d %s calibration FAILED (no INA260 data), previous data kept\n",
							       m + 1, is_water_cal ? "Water" : "Air");
							continue;
						}
						g_cal_work[m].valid = true;
						cal_compute_max_rpm(&g_cal_work[m]);
						if (is_water_cal) g_water_cal[m] = g_cal_work[m];
						else g_air_cal[m] = g_cal_work[m];
						atomic_set_bit(&g_cal_save_mask, CAL_SAVE_BIT(is_water_cal, m));
					}
					printk("[Thread 1] %s Calibration Finished\n", is_water_cal ? "Water" : "Air");
					cal_mode = 0;
					g_cal_status = 0;
					g_cal_progress_pct = 100;
					target_pwm[0] = 0;
					target_pwm[1] = 0;
				} else {
					cal_step_start_ms = now_ms;
					for (int m = 0; m < NUM_MOTORS; m++) {
						cal_rpm_sum[m] = 0;
						cal_pwr_sum[m] = 0;
						cal_samples[m] = 0;
					}
				}
				g_cal_rev++; /* push the new point to the dashboard */
			}
		} else if (manual_mode) {
			for (int m = 0; m < NUM_MOTORS; m++) {
				if (active_prof.motor_mask & BIT(m)) {
					target_pwm[m] = manual_pwm_val;
				}
			}
			prof_stage = PROFILE_STAGE_IDLE;
		} else if (prof_running) {
			uint16_t cutoff = g_closed_loop_cfg.cutoff_sec;
			uint16_t stage_tot = g_closed_loop_cfg.stage_total_sec;
			if (stage_tot < 10U) stage_tot = 10U;
			prof_total = stage_tot;

			uint32_t total_el = (uint32_t)((now_ms - prof_start_ms) / 1000LL);
			uint32_t cycle_num = total_el / stage_tot;
			prof_elapsed = (uint16_t)(total_el % stage_tot);
			prof_stage = PROFILE_STAGE_HIGH;

			if (!s_cl_was_running) {
				s_cl_was_running = true;
				for (int m = 0; m < NUM_MOTORS; m++) {
					s_cl_pwm[m] = g_closed_loop_cfg.start_pwm_pct;
					s_cl_last_cycle[m] = cycle_num;
					s_cl_settle_until_ms[m] = now_ms + CONFIG_APP_OP_SETTLE_MS;
					s_cl_last_check_ms[m] = s_cl_settle_until_ms[m];
					g_cl_ok[m] = 0;
				}
			}

			for (int m = 0; m < NUM_MOTORS; m++) {
				if (!(active_prof.motor_mask & BIT(m))) {
					target_pwm[m] = 0;
					continue;
				}

				if (cycle_num != s_cl_last_cycle[m]) {
					s_cl_last_cycle[m] = cycle_num;
					s_cl_pwm[m] = g_closed_loop_cfg.start_pwm_pct;
					s_cl_settle_until_ms[m] = now_ms + CONFIG_APP_OP_SETTLE_MS;
					s_cl_last_check_ms[m] = s_cl_settle_until_ms[m];
					g_cl_ok[m] = 0;
				}

				if (g_cl_cfg_seq != last_cl_seq) {
					s_cl_pwm[m] = g_closed_loop_cfg.start_pwm_pct;
					s_cl_settle_until_ms[m] = now_ms + CONFIG_APP_OP_SETTLE_MS;
					s_cl_last_check_ms[m] = s_cl_settle_until_ms[m];
				}

				uint32_t cutoff_at = (uint32_t)g_closed_loop_cfg.dead_detect_sec + cutoff;
				if (cutoff > 0 && prof_elapsed >= cutoff_at) {
					target_pwm[m] = 0;
					g_cl_ok[m] = 0;
				} else {
					bool in_dead_time = (prof_elapsed < g_closed_loop_cfg.dead_detect_sec);
					uint32_t air_rpm = 0, air_pwr = 0, wat_rpm = 0, wat_pwr = 0;

					if (in_dead_time || s_cl_pwm[m] == 0) {
						g_cl_ok[m] = 0;
					} else if (now_ms >= s_cl_settle_until_ms[m] && ina_snap[m].ok &&
					           lookup_cal_point(&g_air_cal[m], s_cl_pwm[m], &air_rpm, &air_pwr) &&
					           air_pwr > 0U) {
						/* Each motor is judged only against its own calibration and INA260.
						 * Without a valid power reading or air calibration, PWM is held.
						 */
						int64_t live_pwr = ina_snap[m].power_mw;
						uint32_t step = g_closed_loop_cfg.gain_down_pct;
						bool should_reduce = false;

						if (lookup_cal_point(&g_water_cal[m], s_cl_pwm[m], &wat_rpm, &wat_pwr) &&
						    wat_pwr >= air_pwr) {
							/* Threshold = air + dn_thresh% of the air->water power span */
							int64_t delta_pwr = (int64_t)wat_pwr - (int64_t)air_pwr;
							int64_t pwr_thresh = (int64_t)air_pwr +
							                     (delta_pwr * g_closed_loop_cfg.dn_thresh_pct) / 100;
							if (live_pwr < pwr_thresh) {
								should_reduce = true;
								if (delta_pwr > 0) {
									step += (uint32_t)(((pwr_thresh - live_pwr) * 10) / delta_pwr);
								}
							}
						} else {
							/* No usable water calibration: compare with air only */
							int32_t pwr_diff_pct = (int32_t)(((live_pwr - (int64_t)air_pwr) * 100) / (int64_t)air_pwr);
							int32_t eff_dn_th = ((int32_t)g_closed_loop_cfg.dn_thresh_pct * (int32_t)s_cl_pwm[m] + 50) / 100;
							if (g_closed_loop_cfg.dn_thresh_pct > 0 && eff_dn_th < 1) eff_dn_th = 1;
							if (pwr_diff_pct <= eff_dn_th) {
								should_reduce = true;
								step += (uint32_t)((eff_dn_th - pwr_diff_pct) / 10);
							}
						}
						g_cl_ok[m] = should_reduce ? 0 : 1;

						int64_t check_interval_ms = (int64_t)g_closed_loop_cfg.check_sec * 1000;
						if (should_reduce && (now_ms - s_cl_last_check_ms[m]) >= check_interval_ms) {
							uint32_t l_clip_rpm = (g_air_cal[m].max_rpm_103_ceil *
							                       (uint32_t)g_closed_loop_cfg.lower_clip_pct) / 100U;
							if (step < 1U) step = 1U;
							s_cl_pwm[m] = (s_cl_pwm[m] > step) ? (uint8_t)(s_cl_pwm[m] - step) : 0;
							if (cur_rpm[m] <= l_clip_rpm || s_cl_pwm[m] < AIR_CAL_MIN_PCT) {
								s_cl_pwm[m] = 0;
							}
							s_cl_settle_until_ms[m] = now_ms + CONFIG_APP_OP_SETTLE_MS;
							s_cl_last_check_ms[m] = s_cl_settle_until_ms[m];
						}
					}
					target_pwm[m] = s_cl_pwm[m];
				}
			}
			last_cl_seq = g_cl_cfg_seq;
		} else {
			s_cl_was_running = false;
			for (int m = 0; m < NUM_MOTORS; m++) {
				g_cl_ok[m] = 0;
				target_pwm[m] = 0;
			}
			prof_stage = PROFILE_STAGE_IDLE;
		}

		/* Live-vs-air-baseline differences for the LCD and dashboard */
		for (int m = 0; m < NUM_MOTORS; m++) {
			uint32_t b_rpm = 0, b_pwr = 0;
			if (cal_mode == 0 && target_pwm[m] > 0 && ina_snap[m].ok &&
			    lookup_cal_point(&g_air_cal[m], target_pwm[m], &b_rpm, &b_pwr) &&
			    b_rpm > 0U && b_pwr > 0U) {
				g_cl_pwr_diff_x10[m] = (int32_t)((((int64_t)ina_snap[m].power_mw - b_pwr) * 1000) / b_pwr);
				g_cl_rpm_diff_x10[m] = (int32_t)((((int64_t)cur_rpm[m] - b_rpm) * 1000) / b_rpm);
			} else {
				g_cl_pwr_diff_x10[m] = 0;
				g_cl_rpm_diff_x10[m] = 0;
			}
		}

		/* 5. Apply PWM & Stall-Recovery Kick per motor */
		for (int m = 0; m < NUM_MOTORS; m++) {
			if (target_pwm[m] == 0) {
				kick_active[m] = false;
				kick_reset_active[m] = false;
				applied_pwm[m] = 0;
			} else {
				if (cur_rpm[m] == 0 && !kick_active[m] && !kick_reset_active[m] &&
				    CONFIG_APP_MOTOR_KICK_PWM_PCT > 0) {
					if (last_target_pwm[m] == 0) {
						/* Spin-up from standstill */
						kick_active[m] = true;
						kick_start_ms[m] = now_ms;
					} else {
						/* Stuck while running (e.g. after a low-PWM step):
						 * hold 0% briefly, kick, then return to target.
						 */
						kick_reset_active[m] = true;
						kick_reset_start_ms[m] = now_ms;
						printk("[Thread 1] M%d stalled at %u%%, restarting\n", m + 1, target_pwm[m]);
					}
				}
				if (kick_reset_active[m]) {
					if (now_ms - kick_reset_start_ms[m] >= CONFIG_APP_MOTOR_KICK_RESET_MS) {
						kick_reset_active[m] = false;
						kick_active[m] = true;
						kick_start_ms[m] = now_ms;
					} else {
						applied_pwm[m] = 0;
					}
				} else if (kick_active[m]) {
					if (cur_rpm[m] > 0) {
						kick_active[m] = false;
						applied_pwm[m] = target_pwm[m];
					} else if (now_ms - kick_start_ms[m] >= 3000) {
						kick_active[m] = false;
						kick_reset_active[m] = true;
						kick_reset_start_ms[m] = now_ms;
						applied_pwm[m] = 0;
					} else {
						applied_pwm[m] = (target_pwm[m] < CONFIG_APP_MOTOR_KICK_PWM_PCT) ?
						                 CONFIG_APP_MOTOR_KICK_PWM_PCT : target_pwm[m];
					}
				} else {
					applied_pwm[m] = target_pwm[m];
				}
			}
			last_target_pwm[m] = target_pwm[m];

			if (applied_pwm[m] != last_hw_pwm[m]) {
				last_hw_pwm[m] = applied_pwm[m];
				if (pwm_is_ready_dt(&pwm_motors[m])) {
					uint32_t pulse = (uint32_t)(((uint64_t)pwm_motors[m].period * applied_pwm[m]) / 100ULL);
					pwm_set_dt(&pwm_motors[m], pwm_motors[m].period, pulse);
				}
			}
		}

		/* 6. Publish motor state */
		{
			k_spinlock_key_t sk = k_spin_lock(&motor_state_lock);
			for (int m = 0; m < NUM_MOTORS; m++) {
				g_motor_state.motor_rpm[m] = cur_rpm[m];
				g_motor_state.pwm_pct[m] = applied_pwm[m];
			}
			g_motor_state.profile_stage = prof_stage;
			g_motor_state.profile_elapsed_sec = prof_elapsed;
			g_motor_state.profile_total_sec = prof_total;
			k_spin_unlock(&motor_state_lock, sk);
		}
	}
}

/* ========================================================================= */
/* Thread 2: Dual INA260 Sensor Aggregator (Priority 4)                      */
/* ========================================================================= */
static void sensor_aggregator_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 2: Dual INA260 Aggregator] Started (Priority %d)\n", PRIORITY_SENSOR);

	bool ina_ready[NUM_MOTORS] = {false, false};
	if (!device_is_ready(i2c0_dev)) {
		printk("[Thread 2] ERROR: i2c0 device not ready!\n");
	} else {
		for (int m = 0; m < NUM_MOTORS; m++) {
			if (ina260_init_dev(i2c0_dev, ina260_addrs[m]) == 0) {
				ina_ready[m] = true;
				printk("[Thread 2] INA260 #%d initialized at 0x%02X\n", m + 1, ina260_addrs[m]);
			} else {
				printk("[Thread 2] WARN: INA260 #%d not detected at 0x%02X\n", m + 1, ina260_addrs[m]);
			}
		}
	}

	uint32_t sample_counter = 0;
	uint8_t  ina_fail_cnt[NUM_MOTORS] = {0, 0};

	while (1) {
		k_sem_take(&timer_tick_sem, K_FOREVER);
		task_wdt_feed(wdt_sensor_ch);
		sample_counter++;

		ina_reading_t readings[NUM_MOTORS];
		for (int m = 0; m < NUM_MOTORS; m++) {
			memset(&readings[m], 0, sizeof(readings[m]));
			/* Retry a missing or lost sensor about once per second */
			if (!ina_ready[m] && (sample_counter % CONFIG_APP_SAMPLE_RATE_HZ) == 0U &&
			    device_is_ready(i2c0_dev) &&
			    ina260_init_dev(i2c0_dev, ina260_addrs[m]) == 0) {
				ina_ready[m] = true;
				ina_fail_cnt[m] = 0;
				printk("[Thread 2] INA260 #%d online\n", m + 1);
				continue; /* first conversion not finished yet */
			}
			if (ina_ready[m]) {
				if (ina260_read_sample(i2c0_dev, ina260_addrs[m],
				                       &readings[m].bus_mv,
				                       &readings[m].current_ma,
				                       &readings[m].power_mw) == 0) {
					readings[m].ok = true;
					ina_fail_cnt[m] = 0;
				} else {
					memset(&readings[m], 0, sizeof(readings[m]));
					if (++ina_fail_cnt[m] >= 3U) {
						ina_ready[m] = false;
						printk("[Thread 2] WARN: INA260 #%d lost\n", m + 1);
					}
				}
			}
		}

		{
			k_spinlock_key_t ik = k_spin_lock(&ina_lock);
			for (int m = 0; m < NUM_MOTORS; m++) {
				g_ina_latest[m] = readings[m];
			}
			k_spin_unlock(&ina_lock, ik);
		}

		motor_state_t ms;
		{
			k_spinlock_key_t sk = k_spin_lock(&motor_state_lock);
			ms = g_motor_state;
			k_spin_unlock(&motor_state_lock, sk);
		}

		telemetry_full_t pkt;
		memset(&pkt, 0, sizeof(pkt));
		pkt.sample_id = sample_counter;
		pkt.uptime_ms = k_uptime_get();
		pkt.profile_stage = ms.profile_stage;
		pkt.profile_elapsed_sec = ms.profile_elapsed_sec;
		pkt.profile_total_sec = ms.profile_total_sec;
		for (int m = 0; m < NUM_MOTORS; m++) {
			pkt.m[m].motor_rpm = ms.motor_rpm[m];
			pkt.m[m].pwm_pct = ms.pwm_pct[m];
			pkt.m[m].bus_mv = readings[m].bus_mv;
			pkt.m[m].current_ma = readings[m].current_ma;
			pkt.m[m].power_mw = readings[m].power_mw;
		}
		bool clock_set = get_formatted_time(pkt.iso_time, sizeof(pkt.iso_time), pkt.date_str, sizeof(pkt.date_str));

		k_spinlock_key_t tk = k_spin_lock(&telemetry_spinlock);
		latest_telemetry = pkt;
		has_telemetry = true;
		k_spin_unlock(&telemetry_spinlock, tk);

		/* Logs are filed by date, so nothing is logged until NTP has set the clock */
		if (clock_set && sdcard_mounted && k_msgq_put(&sd_log_msgq, &pkt, K_NO_WAIT) != 0) {
			atomic_inc(&sd_log_dropped);
		}
	}
}

/* ========================================================================= */
/* Thread 3: ST7789 LCD Display Engine (172x320, 4-Row Layout) (Priority 5)  */
/* ========================================================================= */
#define LCD_W           320
#define LCD_H           172

#define GAUGE_BAR_X     2
#define GAUGE_BAR_W     220
#define GAUGE_BAR_H     40

#define TIME_PANEL_X    224
#define TIME_PANEL_Y    2
#define TIME_PANEL_W    94
#define TIME_PANEL_H    168

/* Everything is drawn in horizontal strips through this one buffer, to save RAM */
#define GAUGE_STRIP_H   20
static uint16_t g_lcd_buf[GAUGE_BAR_W * GAUGE_STRIP_H];
BUILD_ASSERT(GAUGE_BAR_H % GAUGE_STRIP_H == 0);
#define TIME_STRIP_H    ((int)ARRAY_SIZE(g_lcd_buf) / TIME_PANEL_W)
#define CLEAR_STRIP_H   ((int)ARRAY_SIZE(g_lcd_buf) / LCD_W)

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
	uint16_t c = ((r & 0x1F) << 11) | ((g & 0x3F) << 5) | (b & 0x1F);
	return sys_cpu_to_be16(c);
}

static const uint8_t font_6x11[24][11] = {
	/* 0 */ { 0x1E, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x1E },
	/* 1 */ { 0x0C, 0x1C, 0x3C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x3F },
	/* 2 */ { 0x1E, 0x33, 0x03, 0x03, 0x06, 0x0C, 0x18, 0x30, 0x30, 0x33, 0x3F },
	/* 3 */ { 0x1E, 0x33, 0x03, 0x03, 0x0E, 0x03, 0x03, 0x03, 0x03, 0x33, 0x1E },
	/* 4 */ { 0x07, 0x0F, 0x1B, 0x33, 0x33, 0x3F, 0x03, 0x03, 0x03, 0x03, 0x07 },
	/* 5 */ { 0x3F, 0x30, 0x30, 0x3E, 0x03, 0x03, 0x03, 0x03, 0x03, 0x33, 0x1E },
	/* 6 */ { 0x1E, 0x33, 0x30, 0x30, 0x3E, 0x33, 0x33, 0x33, 0x33, 0x33, 0x1E },
	/* 7 */ { 0x3F, 0x03, 0x06, 0x06, 0x0C, 0x0C, 0x18, 0x18, 0x30, 0x30, 0x30 },
	/* 8 */ { 0x1E, 0x33, 0x33, 0x33, 0x1E, 0x33, 0x33, 0x33, 0x33, 0x33, 0x1E },
	/* 9 */ { 0x1E, 0x33, 0x33, 0x33, 0x1F, 0x03, 0x03, 0x03, 0x03, 0x33, 0x1E },
	/* / */ { 0x01, 0x03, 0x06, 0x06, 0x0C, 0x0C, 0x18, 0x18, 0x30, 0x30, 0x20 },
	/* : */ { 0x00, 0x00, 0x0C, 0x0C, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x00, 0x00 },
	/* - */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* + */ { 0x00, 0x00, 0x0C, 0x0C, 0x0C, 0x3F, 0x0C, 0x0C, 0x0C, 0x00, 0x00 },
	/* N */ { 0x33, 0x33, 0x3B, 0x3B, 0x37, 0x37, 0x33, 0x33, 0x33, 0x33, 0x33 },
	/* T */ { 0x3F, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C },
	/* P */ { 0x3E, 0x33, 0x33, 0x33, 0x3E, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30 },
	/* S */ { 0x1E, 0x33, 0x30, 0x30, 0x1E, 0x03, 0x03, 0x03, 0x03, 0x33, 0x1E },
	/* Y */ { 0x33, 0x33, 0x33, 0x1E, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C },
	/* C */ { 0x1E, 0x33, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x33, 0x1E },
	/* U */ { 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x1E },
	/* ' */ { 0x0C, 0x0C, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* " */ { 0x24, 0x24, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/*   */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
};

static int font_char_index(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	switch (c) {
	case '/': return 10;
	case ':': return 11;
	case '-': return 12;
	case '+': return 13;
	case 'N': case 'n': return 14;
	case 'T': case 't': return 15;
	case 'P': case 'p': return 16;
	case 'S': case 's': return 17;
	case 'Y': case 'y': return 18;
	case 'C': case 'c': return 19;
	case 'U': case 'u': return 20;
	case '\'': return 21;
	case '"':  return 22;
	default:   return 23;
	}
}

static void font_char_span(char c, int *col_start, int *col_width)
{
	switch (c) {
	case ':': case '\'': *col_start = 2; *col_width = 2; break;
	case '"': *col_start = 0; *col_width = 4; break;
	case ' ': *col_start = 0; *col_width = 2; break;
	default:  *col_start = 0; *col_width = 6; break;
	}
}

static int measure_string_scaled(const char *str, int scale, int gap_px)
{
	int w = 0;
	bool first = true;
	while (*str) {
		int cs, cw;
		font_char_span(*str++, &cs, &cw);
		if (!first) w += gap_px;
		w += cw * scale;
		first = false;
	}
	return w;
}

static void draw_string_scaled(uint16_t *buf, int buf_w, int buf_h,
                               int start_x, int start_y, const char *str,
                               uint16_t text_color, int scale, int gap_px)
{
	int cur_x = start_x;
	while (*str) {
		char ch = *str++;
		int idx = font_char_index(ch);
		int cs, cw;
		font_char_span(ch, &cs, &cw);
		for (int row = 0; row < 11; row++) {
			uint8_t bits = font_6x11[idx][row];
			for (int col = 0; col < cw; col++) {
				if (bits & (1 << (5 - (cs + col)))) {
					for (int sy = 0; sy < scale; sy++) {
						int py = start_y + row * scale + sy;
						if (py < 0 || py >= buf_h) continue;
						for (int sx = 0; sx < scale; sx++) {
							int px = cur_x + col * scale + sx;
							if (px >= 0 && px < buf_w) {
								buf[py * buf_w + px] = text_color;
							}
						}
					}
				}
			}
		}
		cur_x += cw * scale + gap_px;
	}
}

static void lcd_write_strip(int x, int y, int w, int h)
{
	struct display_buffer_descriptor desc = {
		.buf_size = w * h * sizeof(uint16_t),
		.width = w,
		.height = h,
		.pitch = w,
		.frame_incomplete = false,
	};
	display_write(display_dev, x, y, &desc, g_lcd_buf);
}

static void render_dual_gauge_bar(int x, int y, uint32_t pct1, uint32_t pct2,
                                  uint16_t fill_color1, uint16_t fill_color2)
{
	if (pct1 > 100U) pct1 = 100U;
	if (pct2 > 100U) pct2 = 100U;

	uint16_t border_color = rgb565(14, 28, 14);
	uint16_t empty_color  = rgb565(0, 0, 0);

	/* Stacked full-width bars: top (row 1..18) = M1, gap (row 19..20), bottom (row 21..38) = M2 */
	const int mid = GAUGE_BAR_H / 2; /* 20 */
	const uint32_t inner_w = GAUGE_BAR_W - 2;
	uint32_t fill_w1 = (pct1 * inner_w) / 100U;
	uint32_t fill_w2 = (pct2 * inner_w) / 100U;

	for (int row = 0; row < GAUGE_BAR_H; row++) {
		for (int col = 0; col < GAUGE_BAR_W; col++) {
			int idx = (row % GAUGE_STRIP_H) * GAUGE_BAR_W + col;
			if (row == 0 || row == GAUGE_BAR_H - 1 || col == 0 || col == GAUGE_BAR_W - 1) {
				g_lcd_buf[idx] = border_color;
			} else if (row == mid - 1 || row == mid) {
				g_lcd_buf[idx] = empty_color;
			} else if (row < mid - 1) {
				g_lcd_buf[idx] = ((uint32_t)(col - 1) < fill_w1) ? fill_color1 : empty_color;
			} else {
				g_lcd_buf[idx] = ((uint32_t)(col - 1) < fill_w2) ? fill_color2 : empty_color;
			}
		}
		if ((row + 1) % GAUGE_STRIP_H == 0) {
			lcd_write_strip(x, y + row + 1 - GAUGE_STRIP_H, GAUGE_BAR_W, GAUGE_STRIP_H);
		}
	}
}

static void render_load_bar(int x, int y, uint32_t left_pct, uint32_t right_pct,
                            uint16_t left_color, uint16_t right_color)
{
	if (left_pct > 100U) left_pct = 100U;
	if (right_pct > 100U) right_pct = 100U;

	uint16_t border_color = rgb565(14, 28, 14);
	uint16_t base_color   = rgb565(31, 63, 31);
	uint16_t empty_color  = rgb565(0, 0, 0);

	const int mid_col = GAUGE_BAR_W / 2;
	const int half_w  = mid_col - 2;
	uint32_t left_w   = (left_pct * (uint32_t)half_w) / 100U;
	uint32_t right_w  = (right_pct * (uint32_t)half_w) / 100U;

	for (int row = 0; row < GAUGE_BAR_H; row++) {
		for (int col = 0; col < GAUGE_BAR_W; col++) {
			int idx = (row % GAUGE_STRIP_H) * GAUGE_BAR_W + col;
			if (row == 0 || row == GAUGE_BAR_H - 1 || col == 0 || col == GAUGE_BAR_W - 1) {
				g_lcd_buf[idx] = border_color;
			} else if (col == mid_col - 1 || col == mid_col) {
				g_lcd_buf[idx] = base_color;
			} else if (col < mid_col - 1) {
				uint32_t dist = (uint32_t)((mid_col - 1) - col);
				g_lcd_buf[idx] = (dist <= left_w) ? left_color : empty_color;
			} else {
				uint32_t dist = (uint32_t)(col - mid_col);
				g_lcd_buf[idx] = (dist <= right_w) ? right_color : empty_color;
			}
		}
		if ((row + 1) % GAUGE_STRIP_H == 0) {
			lcd_write_strip(x, y + row + 1 - GAUGE_STRIP_H, GAUGE_BAR_W, GAUGE_STRIP_H);
		}
	}
}

static void render_time_panel(int x, int y, uint8_t mon, uint8_t day,
                              uint8_t hour, uint8_t min, uint8_t sec,
                              bool is_synced, uint32_t rem_sec)
{
	uint16_t border_color = rgb565(14, 28, 14);
	uint16_t bg_color     = rgb565(0, 0, 0);
	uint16_t sync_col     = is_synced ? rgb565(0, 63, 0) : rgb565(31, 40, 0);
	uint16_t date_col     = is_synced ? rgb565(0, 63, 31) : rgb565(31, 40, 0);
	uint16_t time_col     = rgb565(31, 63, 31);

	const char *sync_str = is_synced ? "SYNC" : "NTP";
	int sw = measure_string_scaled(sync_str, 2, 2);

	char date_str[10];
	snprintf(date_str, sizeof(date_str), "%02u/%02u", mon, day);
	int dw = measure_string_scaled(date_str, 2, 2);

	char time_str[16];
	snprintf(time_str, sizeof(time_str), "%02u:%02u:%02u", hour, min, sec);
	int tw = measure_string_scaled(time_str, 2, 1);

	char rem_str[16];
	uint32_t rm = rem_sec / 60U;
	uint32_t rs = rem_sec % 60U;
	snprintf(rem_str, sizeof(rem_str), "%02u'%02u\"", rm, rs);
	int rw = measure_string_scaled(rem_str, 2, 1);

	/* draw_string_scaled() clips text to the strip */
	for (int top = 0; top < TIME_PANEL_H; top += TIME_STRIP_H) {
		int h = MIN(TIME_STRIP_H, TIME_PANEL_H - top);
		for (int i = 0; i < h; i++) {
			int row = top + i;
			for (int col = 0; col < TIME_PANEL_W; col++) {
				bool border = row == 0 || row == TIME_PANEL_H - 1 || col == 0 || col == TIME_PANEL_W - 1;
				g_lcd_buf[i * TIME_PANEL_W + col] = border ? border_color : bg_color;
			}
		}
		draw_string_scaled(g_lcd_buf, TIME_PANEL_W, h, (TIME_PANEL_W - sw) / 2, 14 - top, sync_str, sync_col, 2, 2);
		draw_string_scaled(g_lcd_buf, TIME_PANEL_W, h, (TIME_PANEL_W - dw) / 2, 52 - top, date_str, date_col, 2, 2);
		draw_string_scaled(g_lcd_buf, TIME_PANEL_W, h, (TIME_PANEL_W - tw) / 2, 90 - top, time_str, time_col, 2, 1);
		draw_string_scaled(g_lcd_buf, TIME_PANEL_W, h, (TIME_PANEL_W - rw) / 2, 128 - top, rem_str, rgb565(0, 63, 0), 2, 1);
		lcd_write_strip(x, y + top, TIME_PANEL_W, h);
	}
}

static void clear_screen_black(void)
{
	memset(g_lcd_buf, 0, sizeof(g_lcd_buf));
	for (int y = 0; y < LCD_H; y += CLEAR_STRIP_H) {
		lcd_write_strip(0, y, LCD_W, MIN(CLEAR_STRIP_H, LCD_H - y));
	}
}

static void display_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 3: LCD Engine] Started (Priority %d)\n", PRIORITY_DISPLAY);

	if (rgb_spec.port && device_is_ready(rgb_spec.port)) {
		gpio_pin_configure_dt(&rgb_spec, GPIO_OUTPUT_INACTIVE);
	}

	if (!device_is_ready(display_dev)) {
		printk("[Thread 3] Display device not ready!\n");
		return;
	}

	clear_screen_black();
	display_blanking_off(display_dev);

	if (pwm_lcd_bl.dev && device_is_ready(pwm_lcd_bl.dev)) {
		uint32_t pulse_ns = (uint32_t)(((uint64_t)pwm_lcd_bl.period * LCD_BL_PCT) / 100ULL);
		pwm_set_dt(&pwm_lcd_bl, pwm_lcd_bl.period, pulse_ns);
	}

	uint16_t color_pwm     = rgb565(0, 63, 31);
	uint16_t color_fg      = rgb565(0, 63, 0);
	uint16_t color_rpm_red = rgb565(0, 45, 31);
	uint16_t color_pwr_inc = rgb565(31, 32, 0);

	uint32_t s_pwm1 = 0, s_pwm2 = 0, s_fg1 = 0, s_fg2 = 0;
	uint32_t s_m1_red = 0, s_m1_inc = 0;
	uint32_t s_m2_red = 0, s_m2_inc = 0;

	/* What is on the panel now; only regions whose content changed are redrawn */
	uint32_t shown_bars[4][2];
	uint32_t shown_time[7];
	memset(shown_bars, 0xFF, sizeof(shown_bars));
	memset(shown_time, 0xFF, sizeof(shown_time));

	while (1) {
		motor_state_t ms;
		{
			k_spinlock_key_t sk = k_spin_lock(&motor_state_lock);
			ms = g_motor_state;
			k_spin_unlock(&motor_state_lock, sk);
		}

		uint32_t max_rpm1 = g_air_cal[0].valid ? g_air_cal[0].max_rpm_103_ceil : CONFIG_APP_MAX_FG_RPM;
		uint32_t max_rpm2 = g_air_cal[1].valid ? g_air_cal[1].max_rpm_103_ceil : CONFIG_APP_MAX_FG_RPM;
		uint32_t fg1_pct  = (max_rpm1 > 0U) ? ((ms.motor_rpm[0] * 100U) / max_rpm1) : 0U;
		uint32_t fg2_pct  = (max_rpm2 > 0U) ? ((ms.motor_rpm[1] * 100U) / max_rpm2) : 0U;

		int32_t r1 = g_cl_rpm_diff_x10[0], p1_d = g_cl_pwr_diff_x10[0];
		int32_t r2 = g_cl_rpm_diff_x10[1], p2_d = g_cl_pwr_diff_x10[1];
		uint32_t m1_red = (r1 < 0) ? (uint32_t)((-r1) / 10) : 0U;
		uint32_t m1_inc = (p1_d > 0) ? (uint32_t)(p1_d / 10) : 0U;
		uint32_t m2_red = (r2 < 0) ? (uint32_t)((-r2) / 10) : 0U;
		uint32_t m2_inc = (p2_d > 0) ? (uint32_t)(p2_d / 10) : 0U;

		s_pwm1   = (s_pwm1 * 3 + ms.pwm_pct[0]) / 4;
		s_pwm2   = (s_pwm2 * 3 + ms.pwm_pct[1]) / 4;
		s_fg1    = (s_fg1 * 3 + fg1_pct) / 4;
		s_fg2    = (s_fg2 * 3 + fg2_pct) / 4;
		s_m1_red = (s_m1_red * 3 + m1_red) / 4;
		s_m1_inc = (s_m1_inc * 3 + m1_inc) / 4;
		s_m2_red = (s_m2_red * 3 + m2_red) / 4;
		s_m2_inc = (s_m2_inc * 3 + m2_inc) / 4;

		/* 4 Stacked Bars on Left:
		 * Row 1 (Y=2):   | pwm1 | pwm2 |
		 * Row 2 (Y=45):  | rpm1 | rpm2 |
		 * Row 3 (Y=88):  |  Motor 1 load bar  |
		 * Row 4 (Y=131): |  Motor 2 load bar  |
		 */
		const uint32_t bars[4][2] = {
			{ MIN(s_pwm1, 100U),   MIN(s_pwm2, 100U) },
			{ MIN(s_fg1, 100U),    MIN(s_fg2, 100U) },
			{ MIN(s_m1_red, 100U), MIN(s_m1_inc, 100U) },
			{ MIN(s_m2_red, 100U), MIN(s_m2_inc, 100U) },
		};
		static const int bar_y[4] = { 2, 45, 88, 131 };
		for (int b = 0; b < 4; b++) {
			if (memcmp(bars[b], shown_bars[b], sizeof(bars[b])) == 0) continue;
			memcpy(shown_bars[b], bars[b], sizeof(bars[b]));
			if (b < 2) {
				uint16_t color = (b == 0) ? color_pwm : color_fg;
				render_dual_gauge_bar(GAUGE_BAR_X, bar_y[b], bars[b][0], bars[b][1], color, color);
			} else {
				render_load_bar(GAUGE_BAR_X, bar_y[b], bars[b][0], bars[b][1], color_rpm_red, color_pwr_inc);
			}
		}

		uint8_t mon = 1, day = 1, hr = 0, mn = 0, sc = 0;
		bool synced = ntp_synced;
		if (synced) {
			time_t t_loc = (time_t)(get_unix_time_sec() + CONFIG_APP_TIMEZONE_OFFSET_SEC);
			struct tm tm_v;
			gmtime_r(&t_loc, &tm_v);
			mon = (uint8_t)(tm_v.tm_mon + 1);
			day = (uint8_t)tm_v.tm_mday;
			hr  = (uint8_t)tm_v.tm_hour;
			mn  = (uint8_t)tm_v.tm_min;
			sc  = (uint8_t)tm_v.tm_sec;
		} else {
			uint32_t up = (uint32_t)(k_uptime_get() / 1000LL);
			hr = (uint8_t)((up / 3600U) % 24U);
			mn = (uint8_t)((up / 60U) % 60U);
			sc = (uint8_t)(up % 60U);
		}
		uint32_t rem = (ms.profile_total_sec > ms.profile_elapsed_sec) ?
		               (uint32_t)(ms.profile_total_sec - ms.profile_elapsed_sec) : 0U;
		const uint32_t time_now[7] = { mon, day, hr, mn, sc, synced, rem };
		if (memcmp(time_now, shown_time, sizeof(time_now)) != 0) {
			memcpy(shown_time, time_now, sizeof(time_now));
			render_time_panel(TIME_PANEL_X, TIME_PANEL_Y, mon, day, hr, mn, sc, synced, rem);
		}

		k_sleep(K_MSEC(100));
	}
}

/* ========================================================================= */
/* Thread 4: FAT32 SD Card Logger (Priority 9)                               */
/* ========================================================================= */
static FATFS fat_fs;
static struct fs_mount_t sd_mp = {
	.type = FS_FATFS,
	.fs_data = &fat_fs,
	.mnt_point = "/SD:",
};

static const char *const cal_paths[2 * NUM_MOTORS] = {
	"/SD:/air_m1.csv", "/SD:/air_m2.csv", "/SD:/water_m1.csv", "/SD:/water_m2.csv",
};
static char cal_file_buf[768];

static cal_data_t *cal_table(int idx)
{
	return (idx < NUM_MOTORS) ? &g_air_cal[idx] : &g_water_cal[idx - NUM_MOTORS];
}

static void cal_save_sd(int idx)
{
	const cal_data_t *cal = cal_table(idx);
	size_t len = 0;
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		buf_appendf(cal_file_buf, sizeof(cal_file_buf), &len, "%u,%u,%u\n",
		            cal->pts[i].pwm_pct, cal->pts[i].rpm, cal->pts[i].power);
	}

	struct fs_file_t f;
	fs_file_t_init(&f);
	int rc = fs_open(&f, cal_paths[idx], FS_O_CREATE | FS_O_WRITE | FS_O_TRUNC);
	if (rc == 0) {
		ssize_t n = fs_write(&f, cal_file_buf, len);
		int close_rc = fs_close(&f);
		rc = (n == (ssize_t)len) ? close_rc : -EIO;
	}
	printk("[Thread 4: SD Card] Save %s: %s (%d)\n", cal_paths[idx], (rc == 0) ? "OK" : "FAILED", rc);
}

static void cal_load_sd(int idx)
{
	struct fs_file_t f;
	fs_file_t_init(&f);
	if (fs_open(&f, cal_paths[idx], FS_O_READ) != 0) return;
	ssize_t n = fs_read(&f, cal_file_buf, sizeof(cal_file_buf) - 1);
	fs_close(&f);
	if (n <= 0) return;
	cal_file_buf[n] = '\0';

	cal_data_t tmp = {0};
	char *p = cal_file_buf;
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		unsigned long v[3];
		for (int k = 0; k < 3; k++) {
			char *end;
			v[k] = strtoul(p, &end, 10);
			if (end == p || *end != ((k < 2) ? ',' : '\n')) return; /* damaged file */
			p = end + 1;
		}
		if (v[0] != (unsigned long)(AIR_CAL_MIN_PCT + i * AIR_CAL_STEP_PCT) ||
		    v[1] > UINT16_MAX || v[2] > 1000000UL) {
			return;
		}
		tmp.pts[i].pwm_pct = (uint8_t)v[0];
		tmp.pts[i].rpm = (uint16_t)v[1];
		tmp.pts[i].power = (uint32_t)v[2];
	}
	cal_compute_max_rpm(&tmp);

	cal_data_t *dst = cal_table(idx);
	*dst = tmp;
	dst->valid = true; /* last: the motor thread may preempt us here */
	g_cal_rev++;
	printk("[Thread 4: SD Card] Loaded %s\n", cal_paths[idx]);
}

static void sd_logging_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 4: SD Card Logger] Started (Priority %d)\n", PRIORITY_SD_LOGGER);
	if (fs_mount(&sd_mp) == 0) {
		sdcard_mounted = true;
		printk("[Thread 4: SD Card] Mounted at %s\n", sd_mp.mnt_point);
	} else {
		printk("[Thread 4: SD Card] Mount failed (no card or not formatted)\n");
		return;
	}
	for (int i = 0; i < 2 * NUM_MOTORS; i++) {
		cal_load_sd(i);
	}
	printk("[Thread 4: SD Card] Logging starts once NTP has set the clock\n");

	uint32_t unsynced_rows = 0;
	char cur_date[16] = "";
	struct fs_file_t file;
	fs_file_t_init(&file);
	bool file_open = false;

	while (1) {
		for (int i = 0; i < 2 * NUM_MOTORS; i++) {
			if (atomic_test_and_clear_bit(&g_cal_save_mask, i)) {
				cal_save_sd(i);
			}
		}

		telemetry_full_t pkt;
		if (k_msgq_get(&sd_log_msgq, &pkt, K_MSEC(200)) != 0) continue;

		long dropped = atomic_set(&sd_log_dropped, 0);
		if (dropped > 0) {
			printk("[Thread 4: SD Card] WARN: card too slow, %ld samples dropped\n", dropped);
		}

		if (!file_open || strcmp(cur_date, pkt.date_str) != 0) {
			if (file_open) {
				fs_close(&file);
				file_open = false;
			}
			strncpy(cur_date, pkt.date_str, sizeof(cur_date) - 1);
			char path[48];
			snprintf(path, sizeof(path), "/SD:/tel_%s.csv", cur_date);
			if (fs_open(&file, path, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND) == 0) {
				file_open = true;
				printk("[Thread 4: SD Card] Logging to %s\n", path);
				struct fs_dirent st;
				if (fs_stat(path, &st) == 0 && st.size == 0) {
					static const char hdr[] = "id,time,rpm1,pwm1,v1_mv,c1_ma,p1_mw,rpm2,pwm2,v2_mv,c2_ma,p2_mw\n";
					fs_write(&file, hdr, sizeof(hdr) - 1);
				}
			}
		}

		if (file_open) {
			char line[160];
			int n = snprintf(line, sizeof(line), "%u,%s,%u,%u,%u,%d,%u,%u,%u,%u,%d,%u\n",
			                 pkt.sample_id, pkt.iso_time,
			                 pkt.m[0].motor_rpm, pkt.m[0].pwm_pct, pkt.m[0].bus_mv, pkt.m[0].current_ma, pkt.m[0].power_mw,
			                 pkt.m[1].motor_rpm, pkt.m[1].pwm_pct, pkt.m[1].bus_mv, pkt.m[1].current_ma, pkt.m[1].power_mw);
			fs_write(&file, line, (size_t)n);
			if (++unsynced_rows >= 10U) {
				unsynced_rows = 0;
				fs_sync(&file);
			}
		}
	}
}

/* ========================================================================= */
/* Embedded Web Dashboard (Dual-Motor Passive-Reduce UI + OTA)               */
/* ========================================================================= */
static const char INDEX_HTML[] =
"HTTP/1.1 200 OK\r\n"
"Content-Type: text/html; charset=utf-8\r\n"
"Cache-Control: no-cache\r\n"
"Connection: close\r\n\r\n"
"<!DOCTYPE html><html lang='en'><head><meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>ESP32-C5 Dual-Motor Passive-Reduce</title>"
"<style>"
"*{box-sizing:border-box;margin:0;padding:0}"
"body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;padding:16px}"
".hdr{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:10px 14px;display:flex;justify-content:space-between;align-items:center;margin-bottom:14px;flex-wrap:wrap;gap:10px}"
".hdr h1{font-size:1.1rem;color:#38bdf8}"
".hdr-r{display:flex;align-items:center;gap:8px;flex-wrap:wrap}"
".badge{font-size:.75rem;padding:4px 10px;border-radius:999px;background:#0f172a;border:1px solid #334155}"
".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:14px;margin-bottom:14px}"
".card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:14px}"
".card h2{font-size:.95rem;color:#94a3b8;margin-bottom:10px;display:flex;justify-content:space-between}"
".stats{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}"
".st{background:#0f172a;padding:8px;border-radius:6px;text-align:center}"
".st .lbl{font-size:.7rem;color:#64748b}.st .val{font-size:1.05rem;font-weight:700;color:#f8fafc}"
".row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-top:8px}"
"input,select{background:#0f172a;color:#e2e8f0;border:1px solid #334155;border-radius:6px;padding:6px 8px;width:82px;font-size:.82rem}"
"button{background:#0284c7;color:#fff;border:none;border-radius:6px;padding:7px 12px;cursor:pointer;font-size:.82rem;font-weight:600}"
"button:hover{background:#0369a1}button.danger{background:#dc2626}button.warn{background:#d97706}button.ok{background:#059669}"
".fg{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:8px;margin-top:8px}"
".fi{display:flex;flex-direction:column;font-size:.74rem;color:#94a3b8;gap:3px}"
"table{width:100%;border-collapse:collapse;font-size:.75rem;margin-top:8px}"
".leg{display:flex;gap:14px;font-size:.75rem;color:#e2e8f0}.leg i{display:inline-block;width:14px;height:2px;vertical-align:middle;margin-right:5px}"
"svg.ch{width:100%;display:block;background:#0f172a;border-radius:6px;margin-top:8px}svg.ch text{fill:#94a3b8;font-size:10px}"
".rd{font-size:.75rem;color:#e2e8f0;min-height:1.2em;margin-top:4px}summary{cursor:pointer;font-size:.78rem;color:#94a3b8;margin-top:8px}"
"th,td{border-bottom:1px solid #334155;padding:4px 6px;text-align:right}th{color:#94a3b8}"
"</style></head><body>"
"<div class='hdr'><h1>ESP32-C5 Dual-Motor Passive-Reduce (" FW_VERSION ")</h1>"
"<div class='hdr-r'><span class='badge' id='st'>Connecting...</span>"
"<input type='file' id='otaf' accept='.bin' style='width:205px'>"
"<button onclick='doOta()'>Upload OTA (.signed.bin)</button>"
"<button class='danger' onclick='fetch(\"/api/reboot\",{method:\"POST\"})'>Reboot</button>"
"<span id='otast' style='font-size:.8rem'></span></div>"
"<div id='fw' style='flex-basis:100%;font-size:.78rem;color:#94a3b8'>Reading build info...</div></div>"
"<div class='grid'>"
"<div class='card'><h2><span>Motor 1 (FG1=GPIO0 / PWM1=GPIO1 / INA260@0x41)</span><span id='cl1'>--</span></h2>"
"<div class='stats'>"
"<div class='st'><div class='lbl'>RPM</div><div class='val' id='rpm1'>0</div></div>"
"<div class='st'><div class='lbl'>PWM %</div><div class='val' id='pwm1'>0%</div></div>"
"<div class='st'><div class='lbl'>Power</div><div class='val' id='pwr1'>0 mW</div></div>"
"<div class='st'><div class='lbl'>Bus V</div><div class='val' id='v1'>0.00 V</div></div>"
"<div class='st'><div class='lbl'>Current</div><div class='val' id='c1'>0 mA</div></div>"
"<div class='st'><div class='lbl'>dP / dR</div><div class='val' id='dr1'>0 / 0</div></div>"
"</div></div>"
"<div class='card'><h2><span>Motor 2 (FG2=GPIO2 / PWM2=GPIO3 / INA260@0x44)</span><span id='cl2'>--</span></h2>"
"<div class='stats'>"
"<div class='st'><div class='lbl'>RPM</div><div class='val' id='rpm2'>0</div></div>"
"<div class='st'><div class='lbl'>PWM %</div><div class='val' id='pwm2'>0%</div></div>"
"<div class='st'><div class='lbl'>Power</div><div class='val' id='pwr2'>0 mW</div></div>"
"<div class='st'><div class='lbl'>Bus V</div><div class='val' id='v2'>0.00 V</div></div>"
"<div class='st'><div class='lbl'>Current</div><div class='val' id='c2'>0 mA</div></div>"
"<div class='st'><div class='lbl'>dP / dR</div><div class='val' id='dr2'>0 / 0</div></div>"
"</div></div></div>"
"<div class='card' style='margin-bottom:14px'><h2>Control & Passive-Reduce Parameters</h2>"
"<div class='row'>"
"<select id='mmask' style='width:120px'><option value='3'>Both Motors</option><option value='1'>Motor 1 Only</option><option value='2'>Motor 2 Only</option></select>"
"<button class='ok' onclick='sendPwm(1)'>Start Passive-Reduce</button>"
"<button class='danger' onclick='sendPwm(2)'>Stop</button>"
"<input type='number' id='manpwm' value='50' min='0' max='100'>"
"<button onclick='sendPwm(3)'>Set Manual %</button>"
"<button class='warn' onclick='sendCal(\"air\")'>Cal Air</button>"
"<button class='warn' onclick='sendCal(\"water\")'>Cal Water</button>"
"<button onclick='sendCal(\"stop\")'>Stop Cal</button>"
"<span id='calst' style='font-size:.8rem;color:#fbbf24'></span>"
"</div>"
"<div class='fg'>"
"<div class='fi'>Start PWM %<input id='sp' type='number' value='80'></div>"
"<div class='fi'>Lower Clip %<input id='lc' type='number' value='25'></div>"
"<div class='fi'>Check Sec<input id='cs' type='number' value='10'></div>"
"<div class='fi'>Gain Down %<input id='gd' type='number' value='5'></div>"
"<div class='fi'>Dn Thresh %<input id='dt' type='number' value='30'></div>"
"<div class='fi'>Dead Detect s<input id='dd' type='number' value='120'></div>"
"<div class='fi'>Cutoff s<input id='co' type='number' value='360'></div>"
"<div class='fi'>Cycle Total s<input id='st_s' type='number' value='600'></div>"
"</div>"
"<div class='row'><button onclick='saveCl()'>Apply Closed-Loop Config</button></div>"
"</div>"
"<div class='grid'>"
"<div class='card'><h2><span>Motor 1 Calibration</span></h2><div id='cal1'></div></div>"
"<div class='card'><h2><span>Motor 2 Calibration</span></h2><div id='cal2'></div></div>"
"</div>"
"<div class='card'><h2><span>SD Card Logs (CSV)</span><button onclick='files()'>Refresh</button></h2>"
"<div id='files' style='font-size:.8rem;max-height:320px;overflow:auto'>Loading...</div></div>"
"<script>"
"let es,seen=0,busy=false,ota=null,inf=null,tm=0;"
"async function info(){clearTimeout(tm);let i;"
"try{i=await(await fetch('/api/info',{signal:AbortSignal.timeout(4000)})).json();}catch(e){if(ota)tm=setTimeout(info,2000);return;}"
"inf=i;document.getElementById('fw').textContent=`Version ${i.ver} | Built ${i.built} | Commit ${i.git} | Running from slot ${i.slot} (${i.confirmed?'confirmed':'on trial, not confirmed yet'}) | Slot ${1-i.slot}: ${i.other?'v'+i.other:'no image'}`;"
/* A shorter uptime than the time since the upload means the board has rebooted */
"if(ota&&i.up<(Date.now()-ota.t)/1000){const same=i.built===ota.built;"
"document.getElementById('otast').textContent=same?'Not updated: still the same build as before the upload':i.confirmed?'Update confirmed':'New build running, waiting for confirmation...';"
"if(same||i.confirmed)ota=null;}"
"if(ota||!i.confirmed)tm=setTimeout(info,2000);}"
"function conn(){if(es)es.close();seen=Date.now();es=new EventSource('/events');es.onopen=info;"
"es.onmessage=e=>{seen=Date.now();const d=JSON.parse(e.data);"
"document.getElementById('st').textContent=`${d.time} | Stage:${d.prof_sec}/${d.prof_tot}s | Clients:${d.clients}`;"
"document.getElementById('rpm1').textContent=d.rpm1;document.getElementById('pwm1').textContent=d.pwm1+'%';"
"document.getElementById('pwr1').textContent=d.p1+' mW';document.getElementById('v1').textContent=d.v1+' V';"
"document.getElementById('c1').textContent=d.c1+' mA';document.getElementById('cl1').textContent=d.cl1_ok?'WATER':'DRY';"
"document.getElementById('dr1').textContent=(d.cl1_dp/10).toFixed(1)+'% / '+(d.cl1_dr/10).toFixed(1)+'%';"
"document.getElementById('rpm2').textContent=d.rpm2;document.getElementById('pwm2').textContent=d.pwm2+'%';"
"document.getElementById('pwr2').textContent=d.p2+' mW';document.getElementById('v2').textContent=d.v2+' V';"
"document.getElementById('c2').textContent=d.c2+' mA';document.getElementById('cl2').textContent=d.cl2_ok?'WATER':'DRY';"
"document.getElementById('dr2').textContent=(d.cl2_dp/10).toFixed(1)+'% / '+(d.cl2_dr/10).toFixed(1)+'%';};"
"es.addEventListener('cal',e=>{const c=JSON.parse(e.data);"
"document.getElementById('calst').textContent=c.status?`Calibrating (${c.status===1?'Air':'Water'}): ${c.prog}%`:'';"
"drawCal('cal1',c.m1);drawCal('cal2',c.m2);});}"
/* A rebooting board never closes its connections, so reopen a silent stream */
"setInterval(()=>{if(!busy&&Date.now()-seen>10000){document.getElementById('st').textContent='Reconnecting...';conn();}},1000);"
"const COL={air:'#3987e5',water:'#d95926'},NM={air:'Air',water:'Water'};"
"function chart(d,k,t){const W=360,H=150,L=44,B=22,T=20,R=10;"
"const raw=Math.max(1,...d.air.map(q=>q[k]),...d.water.map(q=>q[k])),e=Math.pow(10,Math.floor(Math.log10(raw)));"
"const mx=[1,2,4,6,8,10].map(f=>f*e).find(v=>v>=raw)||10*e;"
"const X=p=>L+(p-10)/90*(W-L-R),Y=v=>H-B-v/mx*(H-B-T);"
"let s=`<svg class='ch' viewBox='0 0 ${W} ${H}' role='img' aria-label='${t} vs PWM'><text x='6' y='12'>${t}</text>`;"
"[0,.5,1].forEach(f=>{const y=Y(mx*f);s+=`<line x1='${L}' x2='${W-R}' y1='${y}' y2='${y}' stroke='#334155'/><text x='${L-5}' y='${y+3}' text-anchor='end'>${+(mx*f).toFixed(1)}</text>`;});"
"[10,25,50,75,100].forEach(p=>{s+=`<text x='${X(p)}' y='${H-7}' text-anchor='${p===100?'end':'middle'}'>${p}%</text>`;});"
"['air','water'].forEach(n=>{if(!d[n].length)return;"
"s+=`<polyline fill='none' stroke='${COL[n]}' stroke-width='2' points='${d[n].map(q=>X(q.p)+','+Y(q[k])).join(' ')}'/>`;"
"d[n].forEach(q=>{s+=`<circle cx='${X(q.p)}' cy='${Y(q[k])}' r='4' fill='${COL[n]}' stroke='#0f172a' stroke-width='2'/>`;});});"
"return s+`<line class='xh' y1='${T}' y2='${H-B}' stroke='#94a3b8' visibility='hidden'/></svg>`;}"
"function drawCal(id,d){const el=document.getElementById(id);"
"if(!d.air.length&&!d.water.length){el.innerHTML=\"<div class='rd'>No calibration data yet</div>\";return;}"
"const op=el.querySelector('details')?.open,at=(n,p)=>d[n].find(q=>q.p===p);"
"const ps=[...new Set([...d.air,...d.water].map(q=>q.p))].sort((a,b)=>a-b);"
"const cell=(n,p,k)=>{const q=at(n,p);return q?q[k]:'-';};"
"el.innerHTML=`<div class='leg'><span><i style='background:${COL.air}'></i>Air</span><span><i style='background:${COL.water}'></i>Water</span></div>`"
"+chart(d,'r','RPM')+chart(d,'w','Power (mW)')+`<div class='rd'>Hover or tap a chart for values</div>`"
"+`<details${op?' open':''}><summary>Data table</summary><table><tr><th>PWM</th><th>Air RPM</th><th>Air mW</th><th>Water RPM</th><th>Water mW</th></tr>`"
"+ps.map(p=>`<tr><td>${p}%</td><td>${cell('air',p,'r')}</td><td>${cell('air',p,'w')}</td><td>${cell('water',p,'r')}</td><td>${cell('water',p,'w')}</td></tr>`).join('')+'</table></details>';"
"el.querySelectorAll('svg').forEach(v=>{v.onpointermove=v.onpointerdown=ev=>{const b=v.getBoundingClientRect();"
"const x=(ev.clientX-b.left)/b.width*360,g=10+(x-44)/306*90,p=ps.reduce((a,c)=>Math.abs(c-g)<Math.abs(a-g)?c:a);"
"el.querySelectorAll('.xh').forEach(l=>{const px=44+(p-10)/90*306;l.setAttribute('x1',px);l.setAttribute('x2',px);l.setAttribute('visibility','visible');});"
"el.querySelector('.rd').textContent=`${p}% PWM`+['air','water'].map(n=>{const q=at(n,p);return q?` | ${NM[n]}: ${q.r} RPM, ${q.w} mW`:'';}).join('');};});}"
"function sendPwm(a){const m=document.getElementById('mmask').value,p=document.getElementById('manpwm').value;"
"fetch('/api/pwm',{method:'POST',body:`action=${a}&pwm=${p}&mask=${m}`});}"
"function sendCal(a){fetch('/api/cal',{method:'POST',body:`action=${a}`});}"
"function saveCl(){const b=['sp','lc','cs','gd','dt','dd','co'].map(k=>k+'='+document.getElementById(k).value).join('&')"
"+'&st='+document.getElementById('st_s').value;"
"fetch('/api/cl_cfg',{method:'POST',body:b});}"
"async function doOta(){const f=document.getElementById('otaf').files[0];if(!f)return;"
"document.getElementById('otast').textContent='Uploading...';"
"await info();const old=inf?inf.built:'';busy=true;"
"try{const r=await fetch('/api/ota',{method:'POST',body:f});"
"document.getElementById('otast').textContent=await r.text();"
"if(r.ok){ota={built:old,t:Date.now()};tm=setTimeout(info,2000);}}"
"catch(e){document.getElementById('otast').textContent='Upload failed: '+e.message;}"
"busy=false;seen=Date.now();}"
"async function files(){const el=document.getElementById('files');try{const r=await fetch('/api/files');"
"if(!r.ok){el.textContent=await r.text();return;}"
/* Newest log first, calibration files last */
"const k=f=>(f.n.startsWith('tel_')?'1':'0')+f.n,l=(await r.json()).files.sort((a,b)=>k(a)<k(b)?1:-1);"
"el.innerHTML=l.length?'<table><tr><th>File</th><th>Size</th><th></th></tr>'+l.map(f=>`<tr><td>${f.n}</td><td>${f.s<1e6?(f.s/1e3).toFixed(1)+' kB':(f.s/1e6).toFixed(1)+' MB'}</td>`"
"+`<td><a style='color:#38bdf8' href='/api/download?file=${f.n}' download>Download</a></td></tr>`).join('')+'</table>':'No CSV files yet';"
"}catch(e){el.textContent='Could not read the file list, press Refresh';}}"
"conn();files();"
"</script></body></html>";

/* ========================================================================= */
/* HTTP & Wi-Fi Helpers                                                      */
/* ========================================================================= */
static int send_all(int fd, const void *buf, size_t len)
{
	const uint8_t *p = (const uint8_t *)buf;
	size_t sent = 0;
	while (sent < len) {
		task_wdt_feed(wdt_http_ch);
		int r = zsock_send(fd, p + sent, len - sent, 0);
		if (r < 0) {
			return -1; /* includes EAGAIN: SO_SNDTIMEO expired, peer is stuck */
		}
		sent += (size_t)r;
	}
	return (int)sent;
}

static void set_socket_timeouts(int fd, int rx_ms, int tx_ms)
{
	struct zsock_timeval rx = { .tv_sec = rx_ms / 1000, .tv_usec = (rx_ms % 1000) * 1000 };
	struct zsock_timeval tx = { .tv_sec = tx_ms / 1000, .tv_usec = (tx_ms % 1000) * 1000 };

	if (zsock_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rx, sizeof(rx)) < 0 ||
	    zsock_setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tx, sizeof(tx)) < 0) {
		printk("[HTTP] WARN: cannot set socket timeouts (%d)\n", errno);
	}
}

static int send_sse_frame(int fd, const char *buf, size_t len)
{
	int r = zsock_send(fd, buf, len, ZSOCK_MSG_DONTWAIT);
	if (r < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
		return -1;
	}
	return r;
}

static bool parse_kv_int(const char *body, const char *key, int *out)
{
	size_t klen = strlen(key);
	const char *p = body;
	while ((p = strstr(p, key)) != NULL) {
		if ((p == body || *(p - 1) == '&') && p[klen] == '=') {
			*out = atoi(p + klen + 1);
			return true;
		}
		p += klen;
	}
	return false;
}

static bool parse_kv_clamped(const char *body, const char *key, int lo, int hi, int *out)
{
	if (!parse_kv_int(body, key, out)) return false;
	*out = CLAMP(*out, lo, hi);
	return true;
}

/* Version of the image in the slot that is not running, or "" if there is none */
static void read_other_slot_version(uint8_t area_id, char *out, size_t out_len)
{
	/* Start of the MCUboot image header, little endian like this CPU */
	struct {
		uint32_t magic;
		uint32_t unused[4];
		struct mcuboot_img_sem_ver ver;
	} hdr;
	const struct flash_area *fa;
	struct flash_sector sector;
	uint32_t sectors = 1;

	out[0] = '\0';
	if (flash_area_open(area_id, &fa) != 0) return;

	/* Uploads are written from the second sector, but a swap leaves the previous image
	 * at the first one. boot_read_bank_header() only handles the latter until the new
	 * image is confirmed, so look in both places, newest first.
	 */
	int rc = flash_area_get_sectors(area_id, &sectors, &sector); /* -ENOMEM: more exist */
	off_t second = ((rc == 0 || rc == -ENOMEM) && sectors == 1) ? (off_t)sector.fs_size : 0;
	const off_t starts[] = { second, 0 };

	for (size_t i = 0; i < ARRAY_SIZE(starts); i++) {
		if (flash_area_read(fa, starts[i], &hdr, sizeof(hdr)) == 0 && hdr.magic == 0x96f3b83dU) {
			snprintf(out, out_len, "%u.%u.%u", hdr.ver.major, hdr.ver.minor, hdr.ver.revision);
			break;
		}
	}
	flash_area_close(fa);
}

extern struct k_heap _system_heap; /* the kernel heap, also used by the Wi-Fi driver */

static void read_link_stats(int *rssi, uint32_t *heap_free, uint32_t *heap_low)
{
	struct sys_memory_stats heap = {0};
	struct wifi_iface_status wifi = {0};

	k_spinlock_key_t hk = k_spin_lock(&_system_heap.lock);
	sys_heap_runtime_stats_get(&_system_heap.heap, &heap);
	k_spin_unlock(&_system_heap.lock, hk);
	net_mgmt(NET_REQUEST_WIFI_IFACE_STATUS, net_if_get_default(), &wifi, sizeof(wifi));

	*rssi = wifi.rssi;
	*heap_free = (uint32_t)heap.free_bytes;
	*heap_low = (uint32_t)(heap.free_bytes + heap.allocated_bytes - heap.max_allocated_bytes);
}

static void send_build_info(int fd, bool confirmed)
{
	bool in_slot0 = boot_fetch_active_slot() == PARTITION_ID(slot0_partition);
	char other[16];
	char buf[448];
	int rssi;
	uint32_t heap_free, heap_low;

	read_link_stats(&rssi, &heap_free, &heap_low);
	read_other_slot_version(in_slot0 ? PARTITION_ID(slot1_partition) : PARTITION_ID(slot0_partition),
	                        other, sizeof(other));
	int len = snprintf(buf, sizeof(buf),
	                   "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
	                   "Cache-Control: no-store\r\nConnection: close\r\n\r\n"
	                   "{\"ver\":\"" APP_VERSION_STRING "\",\"built\":\"%s\",\"git\":\"%s\",\"slot\":%d,"
	                   "\"confirmed\":%s,\"other\":\"%s\",\"up\":%u,"
	                   "\"rssi\":%d,\"heap_free\":%u,\"heap_low\":%u}\n",
	                   build_time, build_git, in_slot0 ? 0 : 1, confirmed ? "true" : "false",
	                   other, (uint32_t)(k_uptime_get() / 1000), rssi, heap_free, heap_low);
	if (len > 0 && len < (int)sizeof(buf)) {
		send_all(fd, buf, (size_t)len);
	}
}

/* Saved networks, from credentials.conf */
#define WIFI_NET(ssid_, psk_) { .ssid = ssid_, .psk = psk_ }
static const struct {
	const char *ssid;
	const char *psk;
} wifi_nets[] = {
	WIFI_NET(CONFIG_APP_WIFI_SSID, CONFIG_APP_WIFI_PSK),
	WIFI_NET(CONFIG_APP_WIFI_SSID_2, CONFIG_APP_WIFI_PSK_2),
	WIFI_NET(CONFIG_APP_WIFI_SSID_3, CONFIG_APP_WIFI_PSK_3),
	WIFI_NET(CONFIG_APP_WIFI_SSID_4, CONFIG_APP_WIFI_PSK_4),
	WIFI_NET(CONFIG_APP_WIFI_SSID_5, CONFIG_APP_WIFI_PSK_5),
};
/* The driver copies these into fixed 32 and 64 byte fields without checking */
#define WIFI_NET_CHECK(ssid_, psk_) \
	BUILD_ASSERT(sizeof(ssid_) - 1 <= 32 && sizeof(psk_) - 1 <= 63, "Wi-Fi SSID or password too long")
WIFI_NET_CHECK(CONFIG_APP_WIFI_SSID, CONFIG_APP_WIFI_PSK);
WIFI_NET_CHECK(CONFIG_APP_WIFI_SSID_2, CONFIG_APP_WIFI_PSK_2);
WIFI_NET_CHECK(CONFIG_APP_WIFI_SSID_3, CONFIG_APP_WIFI_PSK_3);
WIFI_NET_CHECK(CONFIG_APP_WIFI_SSID_4, CONFIG_APP_WIFI_PSK_4);
WIFI_NET_CHECK(CONFIG_APP_WIFI_SSID_5, CONFIG_APP_WIFI_PSK_5);

#define WIFI_NOT_SEEN INT8_MIN
/* 5 GHz is usually far less crowded, so it comes first unless its signal is weaker than this */
#define WIFI_5G_MIN_RSSI (-75)
enum { BAND_2G, BAND_5G, NUM_BANDS }; /* 5 GHz results only ever appear on the ESP32-C5 */

/* Strongest AP of each saved network and band in the last scan */
static struct {
	int8_t rssi;
	uint8_t channel;
	uint8_t bssid[WIFI_MAC_ADDR_LEN];
} wifi_seen[ARRAY_SIZE(wifi_nets)][NUM_BANDS];
static volatile bool wifi_scan_done = false;
static volatile bool wifi_connect_failed = false;

static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

static bool using_static_ip(void)
{
	return strlen(CONFIG_APP_STATIC_IP) > 0;
}

static void publish_ip_address(struct net_if *iface)
{
	struct in_addr *addr = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
	if (addr) {
		net_addr_ntop(AF_INET, addr, wifi_ip_addr, sizeof(wifi_ip_addr));
		wifi_has_ip = true;
		printk("[Wi-Fi] IPv4 Ready: http://%s/\n", wifi_ip_addr);
	}
}

static void wifi_mgmt_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event, struct net_if *iface)
{
	if (mgmt_event == NET_EVENT_WIFI_SCAN_RESULT) {
		const struct wifi_scan_result *ap = (const struct wifi_scan_result *)cb->info;
		int band = (ap && ap->band == WIFI_FREQ_BAND_5_GHZ) ? BAND_5G : BAND_2G;
		for (size_t i = 0; ap && i < ARRAY_SIZE(wifi_nets); i++) {
			size_t len = strlen(wifi_nets[i].ssid);
			if (len > 0 && len == ap->ssid_length && memcmp(wifi_nets[i].ssid, ap->ssid, len) == 0 &&
			    ap->rssi > wifi_seen[i][band].rssi) {
				wifi_seen[i][band].rssi = ap->rssi;
				wifi_seen[i][band].channel = ap->channel;
				memcpy(wifi_seen[i][band].bssid, ap->mac, WIFI_MAC_ADDR_LEN);
			}
		}
	} else if (mgmt_event == NET_EVENT_WIFI_SCAN_DONE) {
		wifi_scan_done = true;
	} else if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
		const struct wifi_status *status = (const struct wifi_status *)cb->info;
		if (status && status->status == 0) {
			wifi_connected = true;
			printk("[Wi-Fi] Connected!\n");
			/* A static address stays on the interface across a link drop, so no
			 * ADDR_ADD event follows a reconnect. DHCP does raise one.
			 */
			if (using_static_ip()) {
				publish_ip_address(iface);
			}
		} else {
			wifi_connected = false;
			wifi_has_ip = false;
			wifi_connect_failed = true;
			printk("[Wi-Fi] Connect failed (%d)%s\n", status ? status->status : -1,
			       (status && status->conn_status == WIFI_STATUS_CONN_WRONG_PASSWORD) ?
			       ", check the password" : "");
		}
	} else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
		wifi_connected = false;
		wifi_has_ip = false;
		printk("[Wi-Fi] Disconnected\n");
	}
}

static void ipv4_mgmt_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event, struct net_if *iface)
{
	ARG_UNUSED(cb);
	/* A static address is added at boot, before the link is up */
	if (mgmt_event == NET_EVENT_IPV4_ADDR_ADD && (wifi_connected || !using_static_ip())) {
		publish_ip_address(iface);
	}
}

static int wifi_connect_to(struct net_if *iface, int idx, int band)
{
	struct wifi_connect_req_params params = {0};
	params.ssid = wifi_nets[idx].ssid;
	params.ssid_length = strlen(wifi_nets[idx].ssid);
	params.psk = wifi_nets[idx].psk;
	params.psk_length = strlen(wifi_nets[idx].psk);
	params.security = (params.psk_length > 0) ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE;
	params.channel = WIFI_CHANNEL_ANY;
	params.band = WIFI_FREQ_BAND_UNKNOWN;
	params.mfp = WIFI_MFP_OPTIONAL;
	/* The driver picks an AP by name only. Where 5 GHz is involved, name the exact AP,
	 * otherwise it could join the other band of the same network.
	 */
	if (wifi_seen[idx][BAND_5G].rssi != WIFI_NOT_SEEN) {
		params.channel = wifi_seen[idx][band].channel;
		memcpy(params.bssid, wifi_seen[idx][band].bssid, WIFI_MAC_ADDR_LEN);
	}

	return net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
}

#define WIFI_SCAN_TIMEOUT_MS    20000
#define WIFI_CONNECT_TIMEOUT_MS 20000
#define WIFI_NO_IP_TIMEOUT_MS   60000
#define WIFI_RESCAN_DELAY_MS    5000
#define WIFI_NEXT_DELAY_MS      500 /* lets late events of the previous attempt drain */

typedef struct {
	uint8_t net;
	uint8_t band;
} wifi_choice_t;

static int wifi_score(wifi_choice_t c)
{
	int rssi = wifi_seen[c.net][c.band].rssi;
	return (c.band == BAND_5G && rssi >= WIFI_5G_MIN_RSSI) ? rssi + 200 : rssi;
}

/* Fills order[] with what to try: usable 5 GHz first, then by signal strength. A saved
 * network that was not seen goes last, since a hidden one never shows up in a scan by name.
 */
static int wifi_rank_networks(wifi_choice_t *order)
{
	int n = 0;

	for (size_t i = 0; i < ARRAY_SIZE(wifi_nets); i++) {
		if (wifi_nets[i].ssid[0] == '\0') continue;
		for (int band = 0; band < NUM_BANDS; band++) {
			bool seen = wifi_seen[i][band].rssi != WIFI_NOT_SEEN;
			bool hidden = band == BAND_2G && wifi_seen[i][BAND_5G].rssi == WIFI_NOT_SEEN;
			if (!seen && !hidden) continue;
			wifi_choice_t c = { .net = (uint8_t)i, .band = (uint8_t)band };
			int pos = n++;
			while (pos > 0 && wifi_score(order[pos - 1]) < wifi_score(c)) {
				order[pos] = order[pos - 1];
				pos--;
			}
			order[pos] = c;
		}
	}
	return n;
}

/* Called from the HTTP loop. Never blocks: scan, then try each network in turn. */
static void wifi_manage(void)
{
	static enum { W_IDLE, W_SCANNING, W_NEXT, W_CONNECTING, W_UP } state = W_IDLE;
	static wifi_choice_t order[ARRAY_SIZE(wifi_nets) * NUM_BANDS];
	static int count, pos;
	static int64_t deadline; /* W_IDLE and W_NEXT: when to go on. Others: when to give up */
	struct net_if *iface = net_if_get_default();
	int64_t now = k_uptime_get();

	if (!iface) return;

	switch (state) {
	case W_IDLE:
		if (now < deadline) break;
		for (size_t i = 0; i < ARRAY_SIZE(wifi_nets); i++) {
			wifi_seen[i][BAND_2G].rssi = WIFI_NOT_SEEN;
			wifi_seen[i][BAND_5G].rssi = WIFI_NOT_SEEN;
		}
		wifi_scan_done = false;
		if (net_mgmt(NET_REQUEST_WIFI_SCAN, iface, NULL, 0) != 0) {
			printk("[Wi-Fi] Scan failed to start, trying saved networks in order\n");
			wifi_scan_done = true;
		}
		deadline = now + WIFI_SCAN_TIMEOUT_MS;
		state = W_SCANNING;
		break;
	case W_SCANNING:
		if (!wifi_scan_done && now < deadline) break;
		count = wifi_rank_networks(order);
		pos = 0;
		deadline = now;
		state = W_NEXT;
		break;
	case W_NEXT:
		if (now < deadline || wifi_connected) break;
		if (pos >= count) {
			deadline = now + WIFI_RESCAN_DELAY_MS;
			state = W_IDLE;
			break;
		}
		wifi_choice_t c = order[pos++];
		if (wifi_seen[c.net][c.band].rssi == WIFI_NOT_SEEN) {
			printk("[Wi-Fi] Trying \"%s\" (not seen in scan)\n", wifi_nets[c.net].ssid);
		} else {
			printk("[Wi-Fi] Trying \"%s\" on %s GHz (%d dBm)\n", wifi_nets[c.net].ssid,
			       (c.band == BAND_5G) ? "5" : "2.4", wifi_seen[c.net][c.band].rssi);
		}
		wifi_connect_failed = false;
		if (wifi_connect_to(iface, c.net, c.band) != 0) {
			wifi_connect_failed = true;
		}
		deadline = now + WIFI_CONNECT_TIMEOUT_MS;
		state = W_CONNECTING;
		break;
	case W_CONNECTING:
		if (wifi_connected) {
			deadline = now + WIFI_NO_IP_TIMEOUT_MS;
			state = W_UP;
		} else if (wifi_connect_failed || now >= deadline) {
			if (!wifi_connect_failed) {
				printk("[Wi-Fi] Connect timed out\n");
				net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
			}
			deadline = now + WIFI_NEXT_DELAY_MS;
			state = W_NEXT;
		}
		break;
	case W_UP:
		if (!wifi_connected) {
			deadline = now; /* link lost: another saved network may be better now */
			state = W_IDLE;
		} else if (wifi_has_ip) {
			deadline = now + WIFI_NO_IP_TIMEOUT_MS;
		} else if (now >= deadline) {
			printk("[Wi-Fi] No IP address on this network, trying the next one\n");
			net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
			deadline = now + WIFI_NEXT_DELAY_MS;
			state = W_NEXT;
		}
		break;
	}
}

/* ========================================================================= */
/* Thread 6: SD File List & CSV Download (Priority 10)                       */
/* ========================================================================= */
/* One request at a time, handed over by the HTTP thread so that a long download
 * never blocks the dashboard. The thread owns the socket until it clears dl_busy.
 */
static K_SEM_DEFINE(dl_sem, 0, 1);
static atomic_t dl_busy;
static int dl_fd;
static char dl_name[40]; /* empty: send the file list */
static char dl_buf[4096];

/* Unlike send_all(), must not feed the HTTP thread's watchdog */
static bool dl_send(const char *data, size_t len)
{
	while (len > 0) {
		ssize_t r = zsock_send(dl_fd, data, len, 0);
		if (r <= 0) return false;
		data += r;
		len -= (size_t)r;
	}
	return true;
}

static void dl_send_error(const char *status, const char *msg)
{
	size_t len = 0;
	buf_appendf(dl_buf, sizeof(dl_buf), &len, "HTTP/1.1 %s\r\nContent-Type: text/plain\r\n"
	            "Cache-Control: no-store\r\nConnection: close\r\n\r\n%s", status, msg);
	dl_send(dl_buf, len);
}

/* Copies a file name that ends at the character "end". Only plain names that end in .csv
 * are accepted, so a request cannot leave the card's top folder.
 */
static bool dl_parse_name(const char *p, char end, char *out, size_t out_len)
{
	size_t n = 0;

	while ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') ||
	       *p == '_' || *p == '-' || *p == '.') {
		if (n + 1 >= out_len) return false;
		out[n++] = *p++;
	}
	out[n] = '\0';
	return *p == end && n > 4 && strcasecmp(out + n - 4, ".csv") == 0;
}

static void dl_send_list(void)
{
	struct fs_dir_t dir;
	struct fs_dirent ent;
	size_t len = 0;
	bool first = true;

	fs_dir_t_init(&dir);
	if (fs_opendir(&dir, "/SD:") != 0) {
		dl_send_error("500 Error", "Cannot read the SD card");
		return;
	}
	buf_appendf(dl_buf, sizeof(dl_buf), &len, "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
	            "Cache-Control: no-store\r\nConnection: close\r\n\r\n{\"files\":[");
	while (fs_readdir(&dir, &ent) == 0 && ent.name[0] != '\0') {
		char name[sizeof(dl_name)];
		/* List only what the download request accepts */
		if (ent.type != FS_DIR_ENTRY_FILE || !dl_parse_name(ent.name, '\0', name, sizeof(name))) continue;
		if (len > sizeof(dl_buf) - 100) {
			if (!dl_send(dl_buf, len)) break;
			len = 0;
		}
		buf_appendf(dl_buf, sizeof(dl_buf), &len, "%s{\"n\":\"%s\",\"s\":%u}",
		            first ? "" : ",", name, (uint32_t)ent.size);
		first = false;
	}
	fs_closedir(&dir);
	buf_appendf(dl_buf, sizeof(dl_buf), &len, "]}\n");
	dl_send(dl_buf, len);
}

static void dl_send_file(void)
{
	char path[sizeof(dl_name) + 8];
	struct fs_dirent st;
	struct fs_file_t f;
	size_t len = 0;

	snprintf(path, sizeof(path), "/SD:/%s", dl_name);
	fs_file_t_init(&f);
	if (fs_stat(path, &st) != 0 || st.type != FS_DIR_ENTRY_FILE || fs_open(&f, path, FS_O_READ) != 0) {
		dl_send_error("404 Not Found", "No such file");
		return;
	}
	/* Today's log keeps growing, so send exactly the size it had at the start. With the
	 * length known, a browser reports a card error or a dropped link as a failed download.
	 */
	size_t left = st.size;
	buf_appendf(dl_buf, sizeof(dl_buf), &len, "HTTP/1.1 200 OK\r\nContent-Type: text/csv\r\n"
	            "Content-Length: %u\r\nContent-Disposition: attachment; filename=\"%s\"\r\n"
	            "Cache-Control: no-store\r\nConnection: close\r\n\r\n", (uint32_t)left, dl_name);
	int64_t start_ms = k_uptime_get();
	bool ok = dl_send(dl_buf, len);
	int64_t card_ticks = 0;
	while (ok && left > 0) {
		int64_t t0 = k_uptime_ticks();
		ssize_t n = fs_read(&f, dl_buf, MIN(left, sizeof(dl_buf)));
		card_ticks += k_uptime_ticks() - t0;
		ok = n > 0 && dl_send(dl_buf, (size_t)n);
		if (ok) left -= (size_t)n;
	}
	fs_close(&f);
	uint32_t ms = (uint32_t)MAX(k_uptime_get() - start_ms, 1);
	uint32_t sent = (uint32_t)(st.size - left);
	int rssi;
	uint32_t heap_free, heap_low;
	read_link_stats(&rssi, &heap_free, &heap_low);
	printk("[Thread 6: Download] %s: %s, %u bytes in %u ms (%u kB/s), card %u ms, %d dBm, heap low %u\n",
	       dl_name, ok ? "done" : "FAILED", sent, ms, sent / ms,
	       (uint32_t)k_ticks_to_ms_floor64(card_ticks), rssi, heap_low);
}

static void download_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		k_sem_take(&dl_sem, K_FOREVER);
		set_socket_timeouts(dl_fd, 500, 10000);
		if (!sdcard_mounted) {
			dl_send_error("503 Service Unavailable", "No SD card");
		} else if (dl_name[0] == '\0') {
			dl_send_list();
		} else {
			dl_send_file();
		}
		zsock_close(dl_fd);
		atomic_clear(&dl_busy);
	}
}

/* ========================================================================= */
/* Thread 5: Web Dashboard, SSE, & OTA Server (Priority 8)                   */
/* ========================================================================= */
static void wifi_http_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 5: HTTP Server & Wi-Fi] Started (Priority %d)\n", PRIORITY_WIFI_HTTP);

	for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
		sse_clients[i].fd = -1;
	}

	net_mgmt_init_event_callback(&wifi_cb, wifi_mgmt_handler,
	                             NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT |
	                             NET_EVENT_WIFI_SCAN_RESULT | NET_EVENT_WIFI_SCAN_DONE);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, ipv4_mgmt_handler, NET_EVENT_IPV4_ADDR_ADD);
	net_mgmt_add_event_callback(&ipv4_cb);

	if (using_static_ip()) {
		struct net_if *iface = net_if_get_default();
		struct in_addr ip, nm, gw;
		if (iface && net_addr_pton(AF_INET, CONFIG_APP_STATIC_IP, &ip) == 0 &&
		    net_addr_pton(AF_INET, CONFIG_APP_STATIC_NETMASK, &nm) == 0) {
			net_if_ipv4_addr_add(iface, &ip, NET_ADDR_MANUAL, 0);
			net_if_ipv4_set_netmask_by_addr(iface, &ip, &nm);
			if (strlen(CONFIG_APP_STATIC_GW) > 0 && net_addr_pton(AF_INET, CONFIG_APP_STATIC_GW, &gw) == 0) {
				net_if_ipv4_set_gw(iface, &gw);
			}
		}
	} else {
		struct net_if *iface = net_if_get_default();
		if (iface) net_dhcpv4_start(iface);
	}

	int server_fd = -1;
	int64_t server_up_ms = 0;
	uint32_t server_up_sample_id = 0;
	bool img_confirmed = boot_is_img_confirmed();
	if (!img_confirmed) {
		printk("[OTA] Running unconfirmed image, a reset now would roll back\n");
	}

	while (1) {
		task_wdt_feed(wdt_http_ch);
		if (ota_reboot_pending) {
			k_sleep(K_MSEC(500));
			sys_reboot(SYS_REBOOT_COLD);
		}

		wifi_manage();

		if (!wifi_has_ip) {
			close_all_sse_clients();
			if (server_fd >= 0) {
				zsock_close(server_fd);
				server_fd = -1;
			}
			k_sleep(K_MSEC(250));
			continue;
		}

		if (server_fd < 0) {
			server_fd = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
			if (server_fd >= 0) {
				int opt = 1;
				zsock_setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
				struct sockaddr_in addr = {
					.sin_family = AF_INET,
					.sin_port = htons(80),
					.sin_addr.s_addr = htonl(INADDR_ANY),
				};
				if (zsock_bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
				    zsock_listen(server_fd, 4) < 0) {
					zsock_close(server_fd);
					server_fd = -1;
					k_sleep(K_MSEC(1000));
					continue;
				}
				server_up_ms = k_uptime_get();
				k_spinlock_key_t uk = k_spin_lock(&telemetry_spinlock);
				server_up_sample_id = latest_telemetry.sample_id;
				k_spin_unlock(&telemetry_spinlock, uk);
			}
		}

		struct zsock_pollfd pfd[1 + MAX_SSE_CLIENTS];
		int pfd_to_client[MAX_SSE_CLIENTS];
		pfd[0].fd = server_fd;
		pfd[0].events = ZSOCK_POLLIN;
		int num_fds = 1;

		for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
			if (sse_clients[i].fd >= 0) {
				pfd[num_fds].fd = sse_clients[i].fd;
				pfd[num_fds].events = ZSOCK_POLLIN;
				pfd_to_client[num_fds - 1] = i;
				num_fds++;
			}
		}

		int poll_ret = zsock_poll(pfd, num_fds, 100);
		if (poll_ret > 0 && (pfd[0].revents & ZSOCK_POLLIN)) {
			struct sockaddr_in cli_addr;
			socklen_t cli_len = sizeof(cli_addr);
			int cfd = zsock_accept(server_fd, (struct sockaddr *)&cli_addr, &cli_len);
			if (cfd >= 0) {
				/* Idle connections (e.g. browser preconnect) must not block the server */
				set_socket_timeouts(cfd, 500, 2000);
				/* Without this the last partial packet of each window waits for the
				 * client's delayed ACK, which makes pages and downloads very slow
				 */
				int nodelay = 1;
				zsock_setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
				static char req[1024];
				int r = zsock_recv(cfd, req, sizeof(req) - 1, 0);
				if (r > 0) {
					req[r] = '\0';
					char *body = strstr(req, "\r\n\r\n");
					int hdr_len = body ? (int)(body - req + 4) : r;
					body = body ? (body + 4) : "";

					if (strncmp(req, "GET /events", 11) == 0) {
						int slot = -1;
						for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
							if (sse_clients[i].fd < 0) { slot = i; break; }
						}
						if (slot >= 0) {
							static const char sse_hdr[] =
								"HTTP/1.1 200 OK\r\n"
								"Content-Type: text/event-stream\r\n"
								"Cache-Control: no-cache\r\n"
								"Connection: keep-alive\r\n\r\n";
							send_all(cfd, sse_hdr, sizeof(sse_hdr) - 1);
							sse_clients[slot].fd = cfd;
							sse_clients[slot].last_sent_id = 0;
							sse_clients[slot].last_cal_rev = 0;
							sse_clients[slot].fail_cnt = 0;
						} else {
							zsock_close(cfd);
						}
					} else if (strncmp(req, "GET /api/info", 13) == 0) {
						send_build_info(cfd, img_confirmed);
						zsock_close(cfd);
					} else if (strncmp(req, "GET /api/files ", 15) == 0 ||
					           strncmp(req, "GET /api/download?file=", 23) == 0) {
						char name[sizeof(dl_name)] = "";
						bool is_file = req[9] == 'd';
						if (is_file && !dl_parse_name(req + 23, ' ', name, sizeof(name))) {
							static const char bad[] = "HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\nBad file name";
							send_all(cfd, bad, sizeof(bad) - 1);
							zsock_close(cfd);
						} else if (!atomic_cas(&dl_busy, 0, 1)) {
							static const char busy[] = "HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\nAnother download is running, try again later";
							send_all(cfd, busy, sizeof(busy) - 1);
							zsock_close(cfd);
						} else {
							strcpy(dl_name, name);
							dl_fd = cfd;
							k_sem_give(&dl_sem);
						}
					} else if (strncmp(req, "POST /api/pwm", 13) == 0) {
						int act = 0, mpwm = 0, mask = 3;
						parse_kv_int(body, "action", &act);
						parse_kv_int(body, "pwm", &mpwm);
						parse_kv_int(body, "mask", &mask);
						if (mpwm < 0) mpwm = 0;
						if (mpwm > 100) mpwm = 100;
						g_cal_req = 0; /* this command supersedes a not-yet-started calibration */
						k_spinlock_key_t pk = k_spin_lock(&pwm_ctrl_spinlock);
						g_pwm_ctrl.action = (uint8_t)act;
						g_pwm_ctrl.manual_pwm = (uint8_t)mpwm;
						g_pwm_ctrl.motor_mask = (uint8_t)(mask & 0x03);
						g_pwm_ctrl_seq++;
						k_spin_unlock(&pwm_ctrl_spinlock, pk);
						static const char ok[] = "HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\nOK";
						send_all(cfd, ok, sizeof(ok) - 1);
						zsock_close(cfd);
					} else if (strncmp(req, "POST /api/cl_cfg", 16) == 0) {
						int v;
						if (parse_kv_clamped(body, "sp", AIR_CAL_MIN_PCT, 100, &v)) g_closed_loop_cfg.start_pwm_pct = (uint8_t)v;
						if (parse_kv_clamped(body, "lc", 0, 100, &v)) g_closed_loop_cfg.lower_clip_pct = (uint8_t)v;
						if (parse_kv_clamped(body, "cs", 1, 255, &v)) g_closed_loop_cfg.check_sec = (uint8_t)v;
						if (parse_kv_clamped(body, "gd", 1, 100, &v)) g_closed_loop_cfg.gain_down_pct = (uint8_t)v;
						if (parse_kv_clamped(body, "dt", -100, 100, &v)) g_closed_loop_cfg.dn_thresh_pct = (int16_t)v;
						if (parse_kv_clamped(body, "dd", 0, 3600, &v)) g_closed_loop_cfg.dead_detect_sec = (uint16_t)v;
						if (parse_kv_clamped(body, "co", 0, 3600, &v)) g_closed_loop_cfg.cutoff_sec = (uint16_t)v;
						if (parse_kv_clamped(body, "st", 10, 3600, &v)) g_closed_loop_cfg.stage_total_sec = (uint16_t)v;
						g_cl_cfg_seq++;
						g_cal_rev++;
						static const char ok[] = "HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\nOK";
						send_all(cfd, ok, sizeof(ok) - 1);
						zsock_close(cfd);
					} else if (strncmp(req, "POST /api/cal", 13) == 0) {
						if (strstr(body, "action=air")) g_cal_req = 1;
						else if (strstr(body, "action=water")) g_cal_req = 2;
						else g_cal_req = 3;
						static const char ok[] = "HTTP/1.1 200 OK\r\nContent-Length: 2\r\nConnection: close\r\n\r\nOK";
						send_all(cfd, ok, sizeof(ok) - 1);
						zsock_close(cfd);
					} else if (strncmp(req, "POST /api/reboot", 16) == 0) {
						static const char ok[] = "HTTP/1.1 200 OK\r\nContent-Length: 9\r\nConnection: close\r\n\r\nRebooting";
						send_all(cfd, ok, sizeof(ok) - 1);
						zsock_close(cfd);
						ota_reboot_pending = true;
					} else if (strncmp(req, "POST /api/ota", 13) == 0) {
						int content_len = 0;
						char *cl_hdr = strstr(req, "Content-Length:");
						if (!cl_hdr) cl_hdr = strstr(req, "content-length:");
						if (cl_hdr) content_len = atoi(cl_hdr + 15);

						if (!img_confirmed) {
							/* The other slot still holds the rollback image */
							static const char busy[] = "HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\nNew image not confirmed yet, retry in 15 s";
							send_all(cfd, busy, sizeof(busy) - 1);
							zsock_close(cfd);
						} else if (content_len <= 0) {
							static const char err[] = "HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\nMissing Content-Length";
							send_all(cfd, err, sizeof(err) - 1);
							zsock_close(cfd);
						} else {
							struct flash_img_context ota_ctx;
							int rc = flash_img_init(&ota_ctx);
							int rx_total = r - hdr_len;
							if (rc == 0 && rx_total > 0) {
								rc = flash_img_buffered_write(&ota_ctx, (const uint8_t *)body, (size_t)rx_total, false);
							}
							static uint8_t ota_buf[1024];
							set_socket_timeouts(cfd, 10000, 2000);
							while (rc == 0 && rx_total < content_len) {
								task_wdt_feed(wdt_http_ch);
								int n = zsock_recv(cfd, ota_buf, sizeof(ota_buf), 0);
								if (n <= 0) { rc = -EIO; break; }
								rx_total += n;
								rc = flash_img_buffered_write(&ota_ctx, ota_buf, (size_t)n, false);
							}
							if (rc == 0) {
								rc = flash_img_buffered_write(&ota_ctx, NULL, 0, true);
							}
							if (rc == 0 && boot_request_upgrade(BOOT_UPGRADE_TEST) == 0) {
								static const char ok[] = "HTTP/1.1 200 OK\r\nConnection: close\r\n\r\nOTA OK, rebooting...";
								send_all(cfd, ok, sizeof(ok) - 1);
								ota_reboot_pending = true;
							} else {
								static const char err[] = "HTTP/1.1 500 Error\r\nConnection: close\r\n\r\nOTA write failed";
								send_all(cfd, err, sizeof(err) - 1);
							}
							zsock_close(cfd);
						}
					} else {
						send_all(cfd, INDEX_HTML, sizeof(INDEX_HTML) - 1);
						zsock_close(cfd);
					}
				} else {
					zsock_close(cfd);
				}
			}
		}

		if (poll_ret > 0) {
			for (int k = 1; k < num_fds; k++) {
				int c_idx = pfd_to_client[k - 1];
				int cfd = sse_clients[c_idx].fd;
				if (cfd < 0) continue;
				if (pfd[k].revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP | ZSOCK_POLLNVAL)) {
					close_sse_slot(c_idx);
				}
			}
		}

		telemetry_full_t cur;
		bool has_pkt = false;
		k_spinlock_key_t key = k_spin_lock(&telemetry_spinlock);
		if (has_telemetry) {
			cur = latest_telemetry;
			has_pkt = true;
		}
		k_spin_unlock(&telemetry_spinlock, key);

		if (!img_confirmed && wifi_has_ip && server_fd >= 0 && has_pkt &&
		    k_uptime_get() - server_up_ms >= OTA_CONFIRM_AFTER_MS &&
		    cur.sample_id - server_up_sample_id >= (CONFIG_APP_SAMPLE_RATE_HZ * 5U)) {
			int rc = boot_write_img_confirmed();
			if (rc == 0) {
				img_confirmed = true;
				printk("[OTA] Image confirmed\n");
			} else {
				printk("[OTA] ERROR: image confirm failed (%d)\n", rc);
				server_up_ms = k_uptime_get(); /* retry later */
			}
		}

		if (has_pkt) {
			int active_clients = 0;
			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0) active_clients++;
			}

			char sse_data[640];
			int sse_len = snprintf(sse_data, sizeof(sse_data),
			                       "data: {\"id\":%u,\"stage\":%u,\"prof_sec\":%u,\"prof_tot\":%u,"
			                       "\"rpm1\":%u,\"pwm1\":%u,\"v1\":\"%u.%02u\",\"c1\":%d,\"p1\":%u,"
			                       "\"cl1_ok\":%d,\"cl1_dp\":%d,\"cl1_dr\":%d,"
			                       "\"rpm2\":%u,\"pwm2\":%u,\"v2\":\"%u.%02u\",\"c2\":%d,\"p2\":%u,"
			                       "\"cl2_ok\":%d,\"cl2_dp\":%d,\"cl2_dr\":%d,"
			                       "\"uptime\":%lld,\"time\":\"%s\",\"clients\":%d,\"ntp\":%s}\n\n",
			                       cur.sample_id, cur.profile_stage, cur.profile_elapsed_sec, cur.profile_total_sec,
			                       cur.m[0].motor_rpm, cur.m[0].pwm_pct,
			                       cur.m[0].bus_mv / 1000, (cur.m[0].bus_mv % 1000) / 10,
			                       cur.m[0].current_ma, cur.m[0].power_mw,
			                       g_cl_ok[0], g_cl_pwr_diff_x10[0], g_cl_rpm_diff_x10[0],
			                       cur.m[1].motor_rpm, cur.m[1].pwm_pct,
			                       cur.m[1].bus_mv / 1000, (cur.m[1].bus_mv % 1000) / 10,
			                       cur.m[1].current_ma, cur.m[1].power_mw,
			                       g_cl_ok[1], g_cl_pwr_diff_x10[1], g_cl_rpm_diff_x10[1],
			                       (long long)cur.uptime_ms, cur.iso_time, active_clients, ntp_synced ? "true" : "false");

			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0 && sse_clients[i].last_sent_id != cur.sample_id) {
					int r = send_sse_frame(sse_clients[i].fd, sse_data, (size_t)sse_len);
					if (r < 0) {
						close_sse_slot(i);
					} else if (r == 0) {
						sse_clients[i].fail_cnt++;
						if (sse_clients[i].fail_cnt >= 10U) close_sse_slot(i);
					} else {
						sse_clients[i].fail_cnt = 0;
						sse_clients[i].last_sent_id = cur.sample_id;
					}
				}
			}
		}

		uint32_t cal_rev = g_cal_rev;
		bool need_cal = false;
		for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
			if (sse_clients[i].fd >= 0 && sse_clients[i].last_cal_rev != cal_rev) {
				need_cal = true;
				break;
			}
		}
		if (need_cal) {
			static char cal_sse[3584]; /* fits 4 x 19 points at maximum width */
			int pos = snprintf(cal_sse, sizeof(cal_sse), "event: cal\ndata: ");
			pos += build_cal_json(cal_sse + pos, sizeof(cal_sse) - pos - 4);
			pos += snprintf(cal_sse + pos, sizeof(cal_sse) - pos, "\n\n");
			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0 && sse_clients[i].last_cal_rev != cal_rev) {
					int r = send_all(sse_clients[i].fd, cal_sse, (size_t)pos);
					if (r < 0) close_sse_slot(i);
					else sse_clients[i].last_cal_rev = cal_rev;
				}
			}
		}
	}
}

/* ========================================================================= */
/* Thread 7: Decoupled NTP Client (Priority 11)                              */
/* ========================================================================= */
static void ntp_sync_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 7: NTP Client] Started (Priority %d)\n", PRIORITY_NTP);
	while (1) {
		int next_sec = 5;
		if (wifi_has_ip) {
			struct sntp_time sntp_tm;
			if (sntp_simple("pool.ntp.org", 5000, &sntp_tm) == 0) {
				int64_t now_ms = k_uptime_get();
				k_spinlock_key_t nk = k_spin_lock(&ntp_lock);
				ntp_base_unix_sec = (int64_t)sntp_tm.seconds;
				ntp_base_uptime_ms = now_ms;
				k_spin_unlock(&ntp_lock, nk);
				ntp_synced = true;
				next_sec = 3600;
				printk("[NTP] Time synced (epoch=%lld)\n", (long long)sntp_tm.seconds);
			} else if (ntp_synced) {
				/* Keep running on the last good (slowly drifting) time */
				next_sec = 60;
				printk("[NTP] Re-sync failed, keeping current time\n");
			}
		}
		k_sleep(K_SECONDS(next_sec));
	}
}

/* ========================================================================= */
/* Main Initialization & Thread Spawning                                     */
/* ========================================================================= */
int main(void)
{
	printk("\n=================================================================\n");
	printk("ESP32-C5 Dual-Motor Passive-Reduce (" FW_VERSION ")\n");
	printk("Built %s, commit %s\n", build_time, build_git);
	printk("=================================================================\n");

	if (!device_is_ready(app_timer)) {
		printk("CRITICAL: Hardware Timer not ready!\n");
		return -1;
	}

	counter_start(app_timer);
	uint32_t freq = counter_get_frequency(app_timer);
	alarm_cfg.flags = 0;
	alarm_cfg.ticks = freq / CONFIG_APP_SAMPLE_RATE_HZ;
	alarm_cfg.callback = timer_alarm_callback;
	alarm_cfg.user_data = NULL;
	counter_set_channel_alarm(app_timer, 0, &alarm_cfg);

	wdt_start();

	k_thread_create(&motor_speed_thread_data, motor_speed_stack,
	                K_THREAD_STACK_SIZEOF(motor_speed_stack),
	                motor_speed_thread_fn, NULL, NULL, NULL,
	                PRIORITY_MOTOR_SPEED, 0, K_NO_WAIT);

	k_thread_create(&sensor_thread_data, sensor_stack,
	                K_THREAD_STACK_SIZEOF(sensor_stack),
	                sensor_aggregator_thread_fn, NULL, NULL, NULL,
	                PRIORITY_SENSOR, 0, K_NO_WAIT);

	k_thread_create(&display_thread_data, display_stack,
	                K_THREAD_STACK_SIZEOF(display_stack),
	                display_thread_fn, NULL, NULL, NULL,
	                PRIORITY_DISPLAY, 0, K_NO_WAIT);

	k_thread_create(&sd_logger_thread_data, sd_logger_stack,
	                K_THREAD_STACK_SIZEOF(sd_logger_stack),
	                sd_logging_thread_fn, NULL, NULL, NULL,
	                PRIORITY_SD_LOGGER, 0, K_NO_WAIT);

	k_thread_create(&wifi_http_thread_data, wifi_http_stack,
	                K_THREAD_STACK_SIZEOF(wifi_http_stack),
	                wifi_http_thread_fn, NULL, NULL, NULL,
	                PRIORITY_WIFI_HTTP, 0, K_NO_WAIT);

	k_thread_create(&download_thread_data, download_stack,
	                K_THREAD_STACK_SIZEOF(download_stack),
	                download_thread_fn, NULL, NULL, NULL,
	                PRIORITY_DOWNLOAD, 0, K_NO_WAIT);

	k_thread_create(&ntp_thread_data, ntp_stack,
	                K_THREAD_STACK_SIZEOF(ntp_stack),
	                ntp_sync_thread_fn, NULL, NULL, NULL,
	                PRIORITY_NTP, 0, K_NO_WAIT);

	return 0;
}
