/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Waveshare ESP32-C6-LCD-1.47 Real-Time Dual-Loop Motor Controller & Telemetry System
 * Unified Single-Core RISC-V Architecture with Multithreaded Zephyr RTOS
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/display.h>
#include <zephyr/fs/fs.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/sntp.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/dfu/flash_img.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/spinlock.h>
#include <ff.h>

#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <time.h>

#include <zephyr/sys/reboot.h>
#include <soc/ledc_struct.h>
#include <soc/gpio_struct.h>
#include <soc/io_mux_reg.h>
#include <soc/lp_aon_struct.h>
#include <esp_cpu.h>
#include "telemetry.h"

/* POSIX socket aliases */
#define socket(f, t, p)             zsock_socket(f, t, p)
#define bind(s, a, l)               zsock_bind(s, a, l)
#define listen(s, b)                zsock_listen(s, b)
#define accept(s, a, l)             zsock_accept(s, a, l)
#define send(s, b, l, f)            zsock_send(s, b, l, f)
#define recv(s, b, l, f)            zsock_recv(s, b, l, f)
#define close(s)                    zsock_close(s)
#define select(n, r, w, e, t)       zsock_select(n, r, w, e, t)
#define poll(p, n, t)               zsock_poll(p, n, t)
#define setsockopt(s, l, o, v, len) zsock_setsockopt(s, l, o, v, len)

/* ========================================================================= */
/* Application Configuration & Priorities                                    */
/* ========================================================================= */
#ifndef CONFIG_APP_SAMPLE_RATE_HZ
#define CONFIG_APP_SAMPLE_RATE_HZ       10
#endif
#ifndef CONFIG_APP_MOTOR_PULSES_PER_REV
#define CONFIG_APP_MOTOR_PULSES_PER_REV 6
#endif
#ifndef CONFIG_APP_MAX_FG_RPM
#define CONFIG_APP_MAX_FG_RPM           5500
#endif
#ifndef CONFIG_APP_TIMEZONE_OFFSET_SEC
#define CONFIG_APP_TIMEZONE_OFFSET_SEC  (8 * 3600)  /* UTC+8 (28,800 s) */
#endif

#define TIMER_INTERVAL_US               (1000000 / CONFIG_APP_SAMPLE_RATE_HZ)

/* Thread Priorities (Preemptive) */
#define PRIORITY_MOTOR_SPEED            2   /* Real-time PWM & FG Counter */
#define PRIORITY_SENSOR                 4   /* INA219 Aggregator */
#define PRIORITY_DISPLAY                5   /* ST7789 LCD Engine */
#define PRIORITY_WIFI_HTTP              8   /* Web Server & SSE Streaming */
#define PRIORITY_SD_LOGGER              9   /* FAT32 File Logger (below HTTP/SSE) */
#define PRIORITY_DOWNLOAD               10  /* Background Non-blocking Download */
#define PRIORITY_NTP                    11  /* Background Clock Sync */

#define STACK_MOTOR_SPEED               3072
#define STACK_SENSOR                    3072
#define STACK_DISPLAY                   4096
#define STACK_SD_LOGGER                 4096
#define STACK_WIFI_HTTP                 4096
#define STACK_DOWNLOAD                  4096
#define STACK_NTP                       3072

#define MAX_SSE_CLIENTS                 4
#define HTTP_PORT                       80

/* ========================================================================= */
/* Device Tree Bindings & Peripherals                                        */
/* ========================================================================= */
#define TIMER_NODE      DT_ALIAS(app_timer)
#define PWM_MOTOR_NODE  DT_ALIAS(motor_pwm)
#define FG_PIN_NODE     DT_ALIAS(fg_pin)
#define LCD_BL_PWM_NODE DT_ALIAS(lcd_bl_pwm)
#define LCD_BL_PCT      5

static const struct pwm_dt_spec pwm_motor  = PWM_DT_SPEC_GET(PWM_MOTOR_NODE);
static const struct pwm_dt_spec pwm_lcd_bl = PWM_DT_SPEC_GET(LCD_BL_PWM_NODE);
static const struct gpio_dt_spec fg_spec   = GPIO_DT_SPEC_GET(FG_PIN_NODE, gpios);
static const struct gpio_dt_spec rgb_spec  = GPIO_DT_SPEC_GET(DT_ALIAS(rgb_led), gpios);
static const struct device *display_dev    = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

/* ========================================================================= */
/* Shared Thread State, Queues & Synchronization                            */
/* ========================================================================= */
typedef struct {
	uint32_t pulse_count;
	uint32_t raw_rpm;
	uint32_t rpm;
	uint32_t pwm_pct;
	uint8_t  stage;
	uint16_t elapsed_sec;
	uint16_t total_sec;
	int64_t  uptime_ms;
	uint32_t sample_id;
} motor_speed_sample_t;

typedef struct {
	char msg[192];
} console_print_pkt_t;

K_MSGQ_DEFINE(motor_speed_msgq, sizeof(motor_speed_sample_t), 4, 4);
K_MSGQ_DEFINE(csv_msgq, sizeof(telemetry_full_t), 8, 4);
K_MSGQ_DEFINE(console_print_msgq, sizeof(console_print_pkt_t), 32, 4);
static K_SEM_DEFINE(timer_tick_sem, 0, 1);

static inline void raw_console_printk(const char *s)
{
	printk("%s", s);
}

static void c6_printk(const char *fmt, ...)
{
	console_print_pkt_t pkt;
	va_list ap;
	va_start(ap, fmt);
	int len = vsnprintf(pkt.msg, sizeof(pkt.msg), fmt, ap);
	va_end(ap);

	if (len > 0) {
		if ((size_t)len >= sizeof(pkt.msg)) {
			pkt.msg[sizeof(pkt.msg) - 1] = '\0';
		}
		k_msgq_put(&console_print_msgq, &pkt, k_is_in_isr() ? K_NO_WAIT : K_MSEC(10));
	}
}

#undef printk
#define printk(fmt, ...) c6_printk(fmt, ##__VA_ARGS__)

/* Spinlocks */
static struct k_spinlock telemetry_spinlock;
static telemetry_full_t latest_telemetry;
static bool has_telemetry = false;

static struct k_spinlock time_spinlock;
static int64_t ntp_epoch_sec = 0;
static int64_t ntp_sync_uptime = 0;
static bool ntp_synced = false;
static K_SEM_DEFINE(ntp_trigger_sem, 0, 1);

/* Mutexes */
static K_MUTEX_DEFINE(sdcard_fs_mutex);
static K_MUTEX_DEFINE(csv_path_mutex);
static char active_csv_filename[64] = "";

/* Active Profile Configuration */
static struct k_spinlock profile_spinlock;
static pwm_profile_ctrl_t g_prof_cfg = {
	.t_low_sec = DEFAULT_PROF_T_LOW,
	.p_low_pct = DEFAULT_PROF_P_LOW,
	.t_up_sec = DEFAULT_PROF_T_UP,
	.t_high_sec = DEFAULT_PROF_T_HIGH,
	.p_high_pct = DEFAULT_PROF_P_HIGH,
	.t_drop_sec = DEFAULT_PROF_T_DROP,
	.action = PWM_ACTION_START_PROFILE,
	.manual_pwm = 0,
};
static volatile uint8_t  g_prof_stage = PROFILE_STAGE_LOW;
static volatile uint16_t g_prof_elapsed_sec = 0;
static volatile uint16_t g_prof_total_sec = DEFAULT_PROF_TOTAL;
static volatile uint32_t g_active_pwm_pct = 0;
static volatile bool     g_prof_log_pending = false;
static volatile uint32_t g_prof_ctrl_rx_count = 0;
static volatile uint8_t  g_last_ctrl_action = PWM_ACTION_START_PROFILE;
static volatile uint8_t  g_last_ctrl_manual_pwm = 0;

static closed_loop_ctrl_t g_closed_loop_cfg = {
	.start_pwm_pct = DEFAULT_CL_START_PWM_PCT,
	.lower_clip_pct = DEFAULT_CL_LOWER_CLIP_PCT,
	.check_sec = DEFAULT_CL_CHECK_SEC,
	.gain_down_pct = DEFAULT_CL_GAIN_DOWN_PCT,
	.dn_thresh_pct = DEFAULT_CL_DN_THRESH_PCT,
	.cal_rpm_shift_pct = DEFAULT_CL_CAL_RPM_SHIFT,
	.cal_pwr_shift_pct = DEFAULT_CL_CAL_PWR_SHIFT,
	.rpm_drop_pct = DEFAULT_CL_RPM_DROP_PCT,
	.dead_detect_sec = DEFAULT_CL_DEAD_DETECT_SEC,
	.stage_total_sec = DEFAULT_CL_STAGE_TOTAL_SEC,
	.cutoff_sec = DEFAULT_CL_CUTOFF_SEC,
};

static cal_data_t g_air_cal = { .valid = false, .max_rpm_103_ceil = CONFIG_APP_MAX_FG_RPM };
static cal_data_t g_water_cal = { .valid = false, .max_rpm_103_ceil = CONFIG_APP_MAX_FG_RPM };
static volatile bool g_air_cal_requested = false;
static volatile bool g_air_cal_active = false;
static volatile bool g_water_cal_requested = false;
static volatile bool g_water_cal_active = false;
static volatile uint8_t g_cal_step_idx = 0;

static void air_cal_compute_max_rpm(cal_data_t *cal);
static bool cal_save_sd(const char *path, const cal_data_t *cal);
static void cal_load_sd(const char *path, cal_data_t *cal);
static int sd_format_and_remount(void);
static bool air_cal_lookup(uint32_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr_mw);
static bool water_cal_lookup(uint32_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr_mw);

/* Real-Time Display Shared Values */
static volatile uint32_t g_disp_pwm_pct = 0;
static volatile uint32_t g_disp_rpm = 0;
static volatile int32_t  g_disp_current_ma = 0;
static volatile uint32_t g_disp_bus_mv = 12000;
/* Raw closed-loop comparison values (live vs air baseline), streamed via SSE */
static volatile int      g_cl_ok = 0;
static volatile uint32_t g_cl_live_pwr_mw = 0, g_cl_base_pwr_mw = 0;
static volatile uint32_t g_cl_live_rpm = 0, g_cl_base_rpm = 0;
static volatile int32_t  g_cl_pwr_diff_x10 = 0, g_cl_rpm_diff_x10 = 0;

/* Wi-Fi & SSE State */
static volatile bool wifi_connected = false;
static volatile bool wifi_has_ip = false;
static char wifi_ip_addr[16] = "0.0.0.0";

typedef struct {
	int fd;
	uint32_t last_sent_id;
	uint32_t last_cal_rev;
	uint32_t fail_cnt;
	uint32_t connect_seq;
} sse_client_t;

static volatile uint32_t g_cal_rev = 1;
static sse_client_t sse_clients[MAX_SSE_CLIENTS];

static void close_sse_slot(int idx)
{
	if (idx >= 0 && idx < MAX_SSE_CLIENTS && sse_clients[idx].fd >= 0) {
		close(sse_clients[idx].fd);
		sse_clients[idx].fd = -1;
		sse_clients[idx].last_sent_id = 0;
		sse_clients[idx].last_cal_rev = 0;
		sse_clients[idx].fail_cnt = 0;
		sse_clients[idx].connect_seq = 0;
	}
}

static void close_all_sse_clients(void)
{
	for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
		close_sse_slot(i);
	}
}

static int build_cal_json(char *buf, size_t max_len)
{
	uint32_t cal_start = (g_closed_loop_cfg.start_pwm_pct / AIR_CAL_STEP_PCT) * AIR_CAL_STEP_PCT;
	if (cal_start > 100U) cal_start = 100U;
	if (cal_start < AIR_CAL_MIN_PCT) cal_start = AIR_CAL_MIN_PCT;
	uint32_t total_steps = ((cal_start - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT) + 1U;

	int pos = snprintf(buf, max_len,
		"{\"valid\":%s,\"active\":%s,\"water_valid\":%s,\"water_active\":%s,"
		"\"step\":%u,\"total_steps\":%u,\"max_rpm_103_ceil\":%u,"
		"\"cl\":{\"start_pwm_pct\":%u,\"lower_clip_pct\":%u,\"check_sec\":%u,"
		"\"gain_down_pct\":%u,\"dn_thresh_pct\":%d,\"cal_rpm_shift_pct\":%d,"
		"\"cal_pwr_shift_pct\":%d,\"rpm_drop_pct\":%u,\"dead_detect_sec\":%u,\"stage_total_sec\":%u,\"cutoff_sec\":%u},"
		"\"points\":[",
		g_air_cal.valid ? "true" : "false",
		g_air_cal_active ? "true" : "false",
		g_water_cal.valid ? "true" : "false",
		g_water_cal_active ? "true" : "false",
		g_cal_step_idx, total_steps, g_air_cal.max_rpm_103_ceil,
		g_closed_loop_cfg.start_pwm_pct, g_closed_loop_cfg.lower_clip_pct,
		g_closed_loop_cfg.check_sec, g_closed_loop_cfg.gain_down_pct,
		g_closed_loop_cfg.dn_thresh_pct, g_closed_loop_cfg.cal_rpm_shift_pct,
		g_closed_loop_cfg.cal_pwr_shift_pct, g_closed_loop_cfg.rpm_drop_pct,
		g_closed_loop_cfg.dead_detect_sec,
		g_closed_loop_cfg.stage_total_sec, g_closed_loop_cfg.cutoff_sec);
	for (int i = 0; i < AIR_CAL_POINTS && pos < (int)max_len - 128; i++) {
		pos += snprintf(buf + pos, max_len - pos,
			"%s{\"pwm\":%u,\"rpm\":%u,\"pwr\":%u,\"wrpm\":%u,\"wpwr\":%u}",
			(i > 0) ? "," : "",
			g_air_cal.pts[i].pwm_pct,
			g_air_cal.pts[i].rpm, g_air_cal.pts[i].power,
			g_water_cal.pts[i].rpm, g_water_cal.pts[i].power);
	}
	pos += snprintf(buf + pos, max_len - pos, "]}");
	return pos;
}

/* Background CSV Download State */
static K_SEM_DEFINE(download_start_sem, 0, 1);
static volatile int g_download_client_fd = -1;
static volatile bool g_download_in_progress = false;
static char g_download_target_file[64] = "";

/* SD Card & FAT32 State */
static struct fs_mount_t mp = {
	.type = FS_FATFS,
	.fs_data = NULL,
	.mnt_point = "/SD:",
};
static FATFS fat_fs;
static bool sdcard_mounted = false;
static struct fs_file_t g_csv_file;
static bool g_csv_file_is_open = false;

/* ========================================================================= */
/* NTP & Time Formatting Helpers                                             */
/* ========================================================================= */
static void get_formatted_time(char *iso_buf, size_t iso_len, char *date_buf, size_t date_len)
{
	k_spinlock_key_t key = k_spin_lock(&time_spinlock);
	bool synced = ntp_synced;
	int64_t epoch = ntp_epoch_sec;
	int64_t uptime_ref = ntp_sync_uptime;
	k_spin_unlock(&time_spinlock, key);

	if (!synced) {
		if (iso_buf && iso_len > 0) {
			snprintf(iso_buf, iso_len, "NTP_PENDING");
		}
		if (date_buf && date_len > 0) {
			date_buf[0] = '\0';
		}
		return;
	}

	int64_t now_sec = epoch + (k_uptime_get() - uptime_ref) / 1000;
	time_t t = (time_t)(now_sec + CONFIG_APP_TIMEZONE_OFFSET_SEC);
	struct tm tm_info;
	gmtime_r(&t, &tm_info);

	int year = (int)(tm_info.tm_year % 10000) + 1900;
	int mon = (int)(tm_info.tm_mon % 12) + 1;
	int day = (int)(tm_info.tm_mday % 32);
	int hour = (int)(tm_info.tm_hour % 24);
	int min = (int)(tm_info.tm_min % 60);
	int sec = (int)(tm_info.tm_sec % 60);

	if (iso_buf && iso_len >= 26) {
		snprintf(iso_buf, iso_len, "%04d-%02d-%02dT%02d:%02d:%02d+08:00",
		         year, mon, day, hour, min, sec);
	}
	if (date_buf && date_len >= 11) {
		snprintf(date_buf, date_len, "%04d-%02d-%02d",
		         year, mon, day);
	}
}

/* Helper to reliably send all bytes across a TCP socket with bounded timeout */
static int send_all(int sock, const void *buf, size_t len)
{
	const char *p = (const char *)buf;
	int64_t deadline = k_uptime_get() + 3000;

	while (len > 0) {
		struct zsock_pollfd spfd = {
			.fd = sock,
			.events = ZSOCK_POLLOUT | ZSOCK_POLLERR | ZSOCK_POLLHUP,
			.revents = 0,
		};
		int64_t rem_ms = deadline - k_uptime_get();
		if (rem_ms <= 0) {
			return -1;
		}
		int pr = poll(&spfd, 1, (int)(rem_ms > 200 ? 200 : rem_ms));
		if (pr < 0) {
			if (errno == EINTR) {
				continue;
			}
			return -1;
		}
		if (pr == 0) {
			continue;
		}
		if (spfd.revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP | ZSOCK_POLLNVAL)) {
			return -1;
		}

		int sent = send(sock, p, len, ZSOCK_MSG_DONTWAIT);
		if (sent < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) {
				k_msleep(2);
				continue;
			}
			return -1;
		}
		if (sent == 0) {
			return -1;
		}
		p += sent;
		len -= sent;
		/* Refresh deadline whenever forward progress is made */
		deadline = k_uptime_get() + 3000;
	}
	return 0;
}

/* Non-blocking SSE pusher: skips frame on transient backpressure, drops corrupted partial frames */
static int send_sse_frame(int sock, const void *buf, size_t len)
{
	int sent = send(sock, buf, len, ZSOCK_MSG_DONTWAIT);
	if (sent < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) {
			return 0; /* Transient full queue, skip without disconnecting */
		}
		return -1; /* Fatal socket disconnect */
	}
	if ((size_t)sent != len) {
		/* Partial SSE frame corrupts the stream; close so EventSource reconnects cleanly */
		return -1;
	}
	return 1;
}

/* ========================================================================= */
/* Thread 1: Real-Time Motor Speed & Profile Engine (Priority 2)             */
/* ========================================================================= */
static volatile uint32_t g_fg_pulse_counter = 0;
static uint64_t g_total_pulses = 0;
static struct gpio_callback fg_gpio_cb;

static void fg_gpio_isr(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	g_fg_pulse_counter++;
}

static void timer_top_subroutine(const struct device *dev, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	k_sem_give(&timer_tick_sem);
}

static void motor_speed_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 1: Motor Engine] Started on RISC-V HP Core (Priority %d)\n", PRIORITY_MOTOR_SPEED);

	int64_t last_time_ms = k_uptime_get();
	uint32_t duty_cycle_pct = 0;
	g_disp_pwm_pct = duty_cycle_pct;

	if (fg_spec.port && device_is_ready(fg_spec.port)) {
		gpio_pin_configure_dt(&fg_spec, GPIO_INPUT);
		gpio_init_callback(&fg_gpio_cb, fg_gpio_isr, BIT(fg_spec.pin));
		gpio_add_callback(fg_spec.port, &fg_gpio_cb);
		gpio_pin_interrupt_configure_dt(&fg_spec, GPIO_INT_EDGE_FALLING);
		printk("[Thread 1] FG Counter initialized on GPIO %d\n", fg_spec.pin);
	}

	if (pwm_motor.dev && device_is_ready(pwm_motor.dev)) {
		pwm_set_dt(&pwm_motor, pwm_motor.period, 0);
		printk("[Thread 1] Hardware LEDC PWM initialized on period %u ns\n", (uint32_t)pwm_motor.period);
	}

	uint32_t sample_seq = 0;
	uint32_t ema_rpm = 0;

	while (1) {
		k_sem_take(&timer_tick_sem, K_FOREVER);

		int64_t current_time_ms = k_uptime_get();
		int64_t elapsed_ms = current_time_ms - last_time_ms;
		if (elapsed_ms <= 0) {
			elapsed_ms = 1;
		}
		last_time_ms = current_time_ms;

		unsigned int key = irq_lock();
		uint32_t current_pulses = g_fg_pulse_counter;
		g_fg_pulse_counter = 0;
		irq_unlock(key);

		g_total_pulses += current_pulses;

		/* Compute second of day and sub-millisecond offset */
		uint32_t cur_sec_of_day;
		uint32_t cur_sub_ms;
		k_spinlock_key_t tkey = k_spin_lock(&time_spinlock);
		bool synced = ntp_synced;
		int64_t epoch = ntp_epoch_sec;
		int64_t uptime_ref = ntp_sync_uptime;
		k_spin_unlock(&time_spinlock, tkey);

		if (synced) {
			int64_t total_day_ms = (epoch * 1000ULL + (current_time_ms - uptime_ref) + (int64_t)CONFIG_APP_TIMEZONE_OFFSET_SEC * 1000ULL);
			cur_sec_of_day = (uint32_t)((total_day_ms / 1000ULL) % 86400ULL);
			cur_sub_ms = (uint32_t)(total_day_ms % 1000ULL);
		} else {
			cur_sec_of_day = (uint32_t)(current_time_ms / 1000ULL);
			cur_sub_ms = (uint32_t)(current_time_ms % 1000ULL);
		}

		/* Read current profile configuration */
		k_spinlock_key_t pkey = k_spin_lock(&profile_spinlock);
		pwm_profile_ctrl_t cfg = g_prof_cfg;
		bool prof_log_pending = g_prof_log_pending;
		g_prof_log_pending = false;
		uint32_t ctrl_rx_cnt = g_prof_ctrl_rx_count;
		uint8_t last_action = g_last_ctrl_action;
		uint8_t last_manual = g_last_ctrl_manual_pwm;
		k_spin_unlock(&profile_spinlock, pkey);

		if (prof_log_pending) {
			const char *act_str = "UNKNOWN";
			if (last_action == PWM_ACTION_SET_CONFIG_ONLY) act_str = "SET_CFG";
			else if (last_action == PWM_ACTION_START_PROFILE) act_str = "START";
			else if (last_action == PWM_ACTION_STOP_PROFILE) act_str = "STOP";
			else if (last_action == PWM_ACTION_MANUAL_PWM) act_str = "MANUAL";
			printk("[Thread 1] PWM Profile Ctrl #%u (%s, man=%u%%): low=%u%%(%us), up=%us, high=%u%%(%us), drop=%us, total=%us\n",
			       ctrl_rx_cnt, act_str, last_manual,
			       cfg.p_low_pct, cfg.t_low_sec, cfg.t_up_sec, cfg.p_high_pct, cfg.t_high_sec, cfg.t_drop_sec,
			       cfg.t_low_sec + cfg.t_up_sec + cfg.t_high_sec + cfg.t_drop_sec);
		}

		uint32_t target_pwm = 0;
		uint8_t stage = PROFILE_STAGE_IDLE;
		uint16_t prof_elapsed = 0;
		uint32_t total = (uint32_t)g_closed_loop_cfg.stage_total_sec;
		if (total == 0) total = 90;
		g_prof_total_sec = (uint16_t)total;

		if (cfg.action == PWM_ACTION_START_PROFILE || cfg.action == PWM_ACTION_SET_CONFIG_ONLY) {
			stage = PROFILE_STAGE_HIGH;
			prof_elapsed = (uint16_t)(cur_sec_of_day % total);
			target_pwm = g_closed_loop_cfg.start_pwm_pct;
		} else if (cfg.action == PWM_ACTION_MANUAL_PWM) {
			stage = PROFILE_STAGE_IDLE;
			prof_elapsed = 0;
			target_pwm = cfg.manual_pwm;
		} else {
			stage = PROFILE_STAGE_IDLE;
			prof_elapsed = 0;
			target_pwm = 0;
		}

		/* Calibration Sweep (Air or Water) - overrides profile when active */
		static int64_t s_cal_step_start_ms = 0;
		static uint64_t s_cal_rpm_sum = 0;
		static uint64_t s_cal_pwr_sum = 0;
		static uint32_t s_cal_samples = 0;
		static bool s_cal_is_water = false;

		if (g_air_cal_requested) {
			g_air_cal_requested = false;
			g_air_cal_active = true;
			g_water_cal_active = false;
			s_cal_is_water = false;
			g_cal_step_idx = 0;
			g_air_cal.valid = false;
			memset(g_air_cal.pts, 0, sizeof(g_air_cal.pts));
			s_cal_step_start_ms = current_time_ms;
			s_cal_rpm_sum = 0;
			s_cal_pwr_sum = 0;
			s_cal_samples = 0;
			sd_format_and_remount();
			printk("[Thread 1] Air Calibration Started (Start PWM %u%% down to %u%% in %d%% steps)\n",
			       g_closed_loop_cfg.start_pwm_pct, AIR_CAL_MIN_PCT, AIR_CAL_STEP_PCT);
		} else if (g_water_cal_requested) {
			g_water_cal_requested = false;
			g_water_cal_active = true;
			g_air_cal_active = false;
			s_cal_is_water = true;
			g_cal_step_idx = 0;
			g_water_cal.valid = false;
			memset(g_water_cal.pts, 0, sizeof(g_water_cal.pts));
			s_cal_step_start_ms = current_time_ms;
			s_cal_rpm_sum = 0;
			s_cal_pwr_sum = 0;
			s_cal_samples = 0;
			printk("[Thread 1] Water Calibration Started (Start PWM %u%% down to %u%% in %d%% steps)\n",
			       g_closed_loop_cfg.start_pwm_pct, AIR_CAL_MIN_PCT, AIR_CAL_STEP_PCT);
		}

		if (g_air_cal_active || g_water_cal_active) {
			uint32_t cal_start = (g_closed_loop_cfg.start_pwm_pct / AIR_CAL_STEP_PCT) * AIR_CAL_STEP_PCT;
			if (cal_start > 100U) cal_start = 100U;
			if (cal_start < AIR_CAL_MIN_PCT) cal_start = AIR_CAL_MIN_PCT;
			uint32_t total_cal_steps = ((cal_start - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT) + 1U;

			uint32_t cal_pwm = (cal_start >= g_cal_step_idx * AIR_CAL_STEP_PCT)
				? (cal_start - g_cal_step_idx * AIR_CAL_STEP_PCT) : AIR_CAL_MIN_PCT;
			if (cal_pwm < AIR_CAL_MIN_PCT) cal_pwm = AIR_CAL_MIN_PCT;
			uint32_t point_idx = (cal_pwm - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT;

			target_pwm = cal_pwm;
			stage = PROFILE_STAGE_IDLE;
			int64_t cal_dt = current_time_ms - s_cal_step_start_ms;
			if (cal_dt >= (int64_t)CONFIG_APP_CAL_WARMUP_MS) {
				uint32_t pwr_mw = (g_disp_bus_mv * (uint32_t)(g_disp_current_ma > 0 ? g_disp_current_ma : 0)) / 1000U;
				s_cal_rpm_sum += ema_rpm;
				s_cal_pwr_sum += pwr_mw;
				s_cal_samples++;
			}
			if (cal_dt >= ((int64_t)CONFIG_APP_CAL_WARMUP_MS + (int64_t)CONFIG_APP_CAL_SETTLE_MS)) {
				uint32_t avg_rpm = (s_cal_samples > 0U) ? (uint32_t)(s_cal_rpm_sum / s_cal_samples) : ema_rpm;
				uint32_t avg_pwr = (s_cal_samples > 0U) ? (uint32_t)(s_cal_pwr_sum / s_cal_samples) : 0U;

				cal_data_t *target_cal = s_cal_is_water ? &g_water_cal : &g_air_cal;
				target_cal->pts[point_idx].pwm_pct = (uint8_t)cal_pwm;
				target_cal->pts[point_idx].rpm = (uint16_t)avg_rpm;
				target_cal->pts[point_idx].power = avg_pwr;
				g_cal_rev++;

				printk("[Thread 1] %s Cal [%u/%u] PWM=%u%% AvgRPM=%u AvgPower=%umW (%u samples)\n",
				       s_cal_is_water ? "Water" : "Air",
				       g_cal_step_idx + 1, total_cal_steps,
				       cal_pwm, avg_rpm, avg_pwr, s_cal_samples);

				g_cal_step_idx++;
				s_cal_step_start_ms = current_time_ms;
				s_cal_rpm_sum = 0;
				s_cal_pwr_sum = 0;
				s_cal_samples = 0;

				if (g_cal_step_idx >= total_cal_steps) {
					/* Extrapolate/fill remaining points above cal_start up to 100% if cal_start < 100 */
					uint32_t start_idx = (cal_start - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT;
					for (uint32_t i = start_idx + 1; i < AIR_CAL_POINTS; i++) {
						target_cal->pts[i].pwm_pct = AIR_CAL_MIN_PCT + i * AIR_CAL_STEP_PCT;
						target_cal->pts[i].rpm = target_cal->pts[start_idx].rpm;
						target_cal->pts[i].power = target_cal->pts[start_idx].power;
					}
					target_cal->valid = true;
					air_cal_compute_max_rpm(target_cal);
					g_cal_rev++;
					if (s_cal_is_water) {
						cal_save_sd("/SD:/water_cal.csv", target_cal);
						g_water_cal_active = false;
					} else {
						cal_save_sd("/SD:/air_cal.csv", target_cal);
						g_air_cal_active = false;
					}
					target_pwm = 0;
				}
			}
		}

		/* Closed-Loop Control during RUN (reduce-only) */
		static bool s_cl_active = false;
		static uint8_t s_cl_state = PROFILE_STAGE_HIGH;
		static uint32_t s_cl_pwm = 0;
		static int64_t s_cl_settle_until_ms = 0;
		static int64_t s_cl_last_check_ms = 0;
		static uint16_t s_cl_last_elapsed = 0;
		bool cal_busy = g_air_cal_active || g_water_cal_active;

		if (!cal_busy && stage == PROFILE_STAGE_HIGH && g_air_cal.valid) {
			uint16_t cutoff = g_closed_loop_cfg.cutoff_sec;
			uint16_t stage_tot = g_closed_loop_cfg.stage_total_sec;
			if (stage_tot == 0) stage_tot = 90;

			/* Check cycle boundary reset */
			bool cycle_reset = false;
			if (prof_elapsed < s_cl_last_elapsed) {
				cycle_reset = true;
			}

			if (!s_cl_active) {
				s_cl_active = true;
				s_cl_pwm = g_closed_loop_cfg.start_pwm_pct;
				s_cl_settle_until_ms = current_time_ms + (int64_t)CONFIG_APP_OP_SETTLE_MS;
				s_cl_last_check_ms = s_cl_settle_until_ms;
				s_cl_state = PROFILE_STAGE_LOW; /* Settle */
				printk("[Thread 1] Closed-Loop cycle started at %u%% (settle %d ms)\n",
				       s_cl_pwm, CONFIG_APP_OP_SETTLE_MS);
			} else if (cycle_reset) {
				/* Cycle wrapped at stage_total_sec: always reset PWM to Start PWM % */
				s_cl_pwm = g_closed_loop_cfg.start_pwm_pct;
				s_cl_settle_until_ms = current_time_ms + (int64_t)CONFIG_APP_OP_SETTLE_MS;
				s_cl_last_check_ms = s_cl_settle_until_ms;
				s_cl_state = PROFILE_STAGE_LOW; /* Settle */
				printk("[Thread 1] Closed-Loop new cycle -> Start PWM %u%%\n", s_cl_pwm);
			}

			/* Cutoff check: cutoff_sec counts after dead_detect_sec */
			uint16_t cutoff_at = (uint16_t)g_closed_loop_cfg.dead_detect_sec + cutoff;
			if (cutoff_at < stage_tot && prof_elapsed >= cutoff_at) {
				s_cl_pwm = 0U;
				s_cl_state = PROFILE_STAGE_DROP;
			} else if (s_cl_pwm > 0U) {
				bool in_dead_time = (prof_elapsed < (uint16_t)g_closed_loop_cfg.dead_detect_sec);
				bool in_settle = (current_time_ms < s_cl_settle_until_ms) || in_dead_time;
				if (!in_settle) {
					uint32_t base_rpm = 0, base_pwr_mw = 0;
					if (air_cal_lookup(s_cl_pwm, &base_rpm, &base_pwr_mw) && base_pwr_mw > 0U) {
						uint32_t live_pwr_mw = (g_disp_bus_mv * (uint32_t)(g_disp_current_ma > 0 ? g_disp_current_ma : 0)) / 1000U;
						uint32_t max_ref = (g_air_cal.valid && g_air_cal.max_rpm_103_ceil > 0U) ? g_air_cal.max_rpm_103_ceil : CONFIG_APP_MAX_FG_RPM;
						uint32_t l_clip_rpm = (max_ref * (uint32_t)g_closed_loop_cfg.lower_clip_pct) / 100U;

						bool should_reduce = false;
						uint32_t step = g_closed_loop_cfg.gain_down_pct;

						uint32_t water_rpm = 0, water_pwr_mw = 0;
						if (g_water_cal.valid && water_cal_lookup(s_cl_pwm, &water_rpm, &water_pwr_mw) && water_pwr_mw >= base_pwr_mw) {
							/* Water Calibration exists:
							 * Thresh line = base_pwr_mw + down_thresh% * (water_pwr_mw - base_pwr_mw)
							 * Reduce if power < Thresh line
							 */
							int64_t delta_pwr = (int64_t)water_pwr_mw - (int64_t)base_pwr_mw;
							int64_t pwr_thresh = (int64_t)base_pwr_mw + (delta_pwr * (int64_t)g_closed_loop_cfg.dn_thresh_pct) / 100;
							if ((int64_t)live_pwr_mw < pwr_thresh) {
								should_reduce = true;
								int64_t diff = pwr_thresh - (int64_t)live_pwr_mw;
								if (delta_pwr > 0) {
									step += (uint32_t)((diff * 10) / delta_pwr);
								}
							}
						} else {
							/* Air-only fallback */
							int32_t pwr_diff_pct = ((int32_t)live_pwr_mw - (int32_t)base_pwr_mw) * 100 / (int32_t)base_pwr_mw;
							int32_t eff_dn_th = ((int32_t)g_closed_loop_cfg.dn_thresh_pct * (int32_t)s_cl_pwm + 50) / 100;
							if (g_closed_loop_cfg.dn_thresh_pct > 0 && eff_dn_th < 1) eff_dn_th = 1;

							if (pwr_diff_pct <= eff_dn_th) {
								should_reduce = true;
								step += (uint32_t)((eff_dn_th - pwr_diff_pct) / 10);
							}
						}

						if (should_reduce) {
							/* Reduce speed */
							s_cl_state = PROFILE_STAGE_DROP;
							uint32_t check_interval_ms = (uint32_t)g_closed_loop_cfg.check_sec * 1000U;
							if (check_interval_ms == 0) check_interval_ms = 1000;
							if ((current_time_ms - s_cl_last_check_ms) >= (int64_t)check_interval_ms) {
								if (step < 1U) step = 1U;
								s_cl_pwm = (s_cl_pwm > step) ? (s_cl_pwm - step) : 0U;
								if (ema_rpm <= l_clip_rpm || s_cl_pwm < AIR_CAL_MIN_PCT) {
									s_cl_pwm = 0U;
								}
								s_cl_settle_until_ms = current_time_ms + (int64_t)CONFIG_APP_OP_SETTLE_MS;
								s_cl_last_check_ms = s_cl_settle_until_ms;
							}
						} else {
							/* Power usage above dn_thresh -> hold current PWM */
							s_cl_state = PROFILE_STAGE_HIGH;
						}
					}
				} else {
					s_cl_state = PROFILE_STAGE_LOW; /* Settle */
				}
			}
			stage = s_cl_state;
			target_pwm = s_cl_pwm;
		} else {
			s_cl_active = false;
		}
		s_cl_last_elapsed = prof_elapsed;

		/* Publish the exact live-vs-baseline values for telemetry & chart */
		{
			uint32_t d_brpm = 0, d_bpwr = 0;
			uint32_t d_pwm = target_pwm;
			if (!cal_busy && d_pwm > 0U && air_cal_lookup(d_pwm, &d_brpm, &d_bpwr) && d_bpwr > 0U && d_brpm > 0U) {
				uint32_t d_lpwr = (g_disp_bus_mv * (uint32_t)(g_disp_current_ma > 0 ? g_disp_current_ma : 0)) / 1000U;
				g_cl_live_pwr_mw = d_lpwr;
				g_cl_base_pwr_mw = d_bpwr;
				g_cl_live_rpm = ema_rpm;
				g_cl_base_rpm = d_brpm;
				g_cl_pwr_diff_x10 = ((int32_t)d_lpwr - (int32_t)d_bpwr) * 1000 / (int32_t)d_bpwr;
				g_cl_rpm_diff_x10 = ((int32_t)ema_rpm - (int32_t)d_brpm) * 1000 / (int32_t)d_brpm;
				g_cl_ok = 1;
			} else {
				g_cl_ok = 0;
			}
		}

		static uint8_t s_prev_stage = 0xFF;
		if (stage != s_prev_stage) {
			const char *st_dbg_names[] = { "IDLE", "SETTLE", "RAMP", "HOLDING", "DECREASING" };
			const char *prev_name = (s_prev_stage <= 4) ? st_dbg_names[s_prev_stage] : "INIT";
			const char *cur_name = (stage <= 4) ? st_dbg_names[stage] : "UNKNOWN";
			printk("[Thread 1] PWM Stage: %s -> %s (elapsed=%u/%us, target=%u%%, sod=%u)\n",
			       prev_name, cur_name, prof_elapsed, (uint16_t)total,
			       target_pwm, cur_sec_of_day);
			s_prev_stage = stage;
		}

		if (target_pwm > 100) target_pwm = 100;

		/* Calculate Motor RPM */
		uint32_t raw_rpm = (uint32_t)(((uint64_t)current_pulses * 60000ULL) /
		                              (CONFIG_APP_MOTOR_PULSES_PER_REV * (uint64_t)elapsed_ms));
		if (current_pulses == 0) {
#if CONFIG_APP_SAMPLE_RATE_HZ > 1
			ema_rpm = (ema_rpm * (CONFIG_APP_SAMPLE_RATE_HZ - 1)) / CONFIG_APP_SAMPLE_RATE_HZ;
#else
			ema_rpm = 0;
#endif
			if (ema_rpm < 30) ema_rpm = 0;
		} else if (ema_rpm == 0) {
			ema_rpm = raw_rpm;
		} else {
#if CONFIG_APP_SAMPLE_RATE_HZ > 1
			ema_rpm = (ema_rpm * (CONFIG_APP_SAMPLE_RATE_HZ - 1) + raw_rpm) / CONFIG_APP_SAMPLE_RATE_HZ;
#else
			ema_rpm = raw_rpm;
#endif
		}
		g_disp_rpm = ema_rpm;

		/* ----------------------------------------------------------------- */
		/* Spin-Up & Stall Recovery Kick: 0% ESC reset -> 50% PWM kick       */
		/* ----------------------------------------------------------------- */
		enum {
			KICK_STATE_IDLE = 0,
			KICK_STATE_RESET_WAIT = 1,
			KICK_STATE_KICKING = 2,
		};
		static uint8_t s_kick_state = KICK_STATE_IDLE;
		static int64_t s_kick_state_start_ms = 0;
		static int64_t s_last_kick_retry_ms = 0;
		static int64_t s_zero_pwm_since_ms = 0;

		if (target_pwm > 0) {
			if (s_kick_state == KICK_STATE_IDLE) {
				if (ema_rpm == 0 && raw_rpm == 0) {
					bool already_reset = (CONFIG_APP_MOTOR_KICK_RESET_MS == 0) ||
						(s_zero_pwm_since_ms > 0 &&
						 (current_time_ms - s_zero_pwm_since_ms) >= (int64_t)CONFIG_APP_MOTOR_KICK_RESET_MS);
					if (already_reset) {
						if (current_time_ms - s_last_kick_retry_ms > 500LL) {
							s_kick_state = KICK_STATE_KICKING;
							s_kick_state_start_ms = current_time_ms;
							printk("[Thread 1] Motor Kick/Stall Recovery Started: target=%u%% -> applying %u%% until spinning\n",
							       target_pwm, (uint32_t)CONFIG_APP_MOTOR_KICK_PWM_PCT);
						}
					} else {
						s_kick_state = KICK_STATE_RESET_WAIT;
						s_kick_state_start_ms = current_time_ms;
						printk("[Thread 1] Motor Stall Detected: target=%u%% -> holding 0%% for %d ms to reset ESC latch\n",
						       target_pwm, CONFIG_APP_MOTOR_KICK_RESET_MS);
					}
				}
			} else if (s_kick_state == KICK_STATE_RESET_WAIT) {
				if (raw_rpm > 0U || current_pulses > 0U) {
					s_kick_state = KICK_STATE_IDLE;
				} else if ((current_time_ms - s_kick_state_start_ms) >= (int64_t)CONFIG_APP_MOTOR_KICK_RESET_MS) {
					s_kick_state = KICK_STATE_KICKING;
					s_kick_state_start_ms = current_time_ms;
					printk("[Thread 1] Motor Kick/Stall Recovery Started: target=%u%% -> applying %u%% until spinning\n",
					       target_pwm, (uint32_t)CONFIG_APP_MOTOR_KICK_PWM_PCT);
				}
			} else if (s_kick_state == KICK_STATE_KICKING) {
				int64_t kick_duration = current_time_ms - s_kick_state_start_ms;
				/* Require at least 400ms kick duration so rotor overcomes inertia */
				if (kick_duration >= 400LL && (raw_rpm >= 300U || current_pulses >= 2U)) {
					s_kick_state = KICK_STATE_IDLE;
					s_last_kick_retry_ms = current_time_ms;
					printk("[Thread 1] Motor Kick Succeeded: raw_rpm=%u, ema=%u (took %lld ms) -> resuming target=%u%%\n",
					       raw_rpm, ema_rpm, (long long)kick_duration, target_pwm);
				} else if (kick_duration > 3000LL) {
					/* Timeout after 3.0s to protect mechanically jammed motor */
					s_last_kick_retry_ms = current_time_ms;
					if (CONFIG_APP_MOTOR_KICK_RESET_MS > 0) {
						s_kick_state = KICK_STATE_RESET_WAIT;
						s_kick_state_start_ms = current_time_ms;
						printk("[Thread 1] Motor Kick Timeout (3s, rpm=0) -> resetting PWM to 0%% for %d ms before retry\n",
						       CONFIG_APP_MOTOR_KICK_RESET_MS);
					} else {
						s_kick_state = KICK_STATE_IDLE;
						printk("[Thread 1] Motor Kick Timeout (3s, rpm=0) -> yielding to target=%u%% before retry\n", target_pwm);
					}
				}
			}
		} else {
			s_kick_state = KICK_STATE_IDLE;
		}

		/* Apply 0% during ESC reset wait, >=CONFIG_APP_MOTOR_KICK_PWM_PCT while kicking, otherwise target_pwm */
		uint32_t effective_pwm = target_pwm;
		if (s_kick_state == KICK_STATE_RESET_WAIT) {
			effective_pwm = 0U;
		} else if (s_kick_state == KICK_STATE_KICKING) {
			effective_pwm = (target_pwm < (uint32_t)CONFIG_APP_MOTOR_KICK_PWM_PCT)
				? (uint32_t)CONFIG_APP_MOTOR_KICK_PWM_PCT
				: target_pwm;
		}

		if (effective_pwm == 0U) {
			if (s_zero_pwm_since_ms == 0) {
				s_zero_pwm_since_ms = current_time_ms;
			}
		} else {
			s_zero_pwm_since_ms = 0;
		}

		duty_cycle_pct = effective_pwm;
		g_active_pwm_pct = duty_cycle_pct;
		g_prof_stage = stage;
		g_prof_elapsed_sec = prof_elapsed;

		/* Apply hardware PWM */
		static uint32_t s_applied_pwm_pct = 0xFFFFFFFF;
		if (duty_cycle_pct != s_applied_pwm_pct) {
			if (pwm_motor.dev && device_is_ready(pwm_motor.dev)) {
				uint32_t pulse_ns = (uint32_t)(((uint64_t)pwm_motor.period * duty_cycle_pct) / 100ULL);
				int ret = pwm_set_dt(&pwm_motor, pwm_motor.period, pulse_ns);
				uint32_t hw_duty = LEDC.channel_group[0].channel[0].duty_rd.duty_r >> 4;
				uint32_t sig_en = LEDC.channel_group[0].channel[0].conf0.sig_out_en;
				uint32_t idle_lv = LEDC.channel_group[0].channel[0].conf0.idle_lv;
				if (ret == 0) {
					s_applied_pwm_pct = duty_cycle_pct;
				}
				printk("[Thread 1] PWM HW Apply: target=%u%% (pulse=%u ns) -> ret=%d [LEDC reg: duty=%u, sig_en=%u, idle_lv=%u]\n",
				       duty_cycle_pct, pulse_ns, ret, hw_duty, sig_en, idle_lv);
			} else {
				printk("[Thread 1] PWM ERROR: pwm_motor device NOT ready!\n");
			}
		}
		g_disp_pwm_pct = duty_cycle_pct;

		if ((sample_seq % (CONFIG_APP_SAMPLE_RATE_HZ * 2)) == 0) {
			uint32_t hw_duty = LEDC.channel_group[0].channel[0].duty_rd.duty_r >> 4;
			uint32_t sig_en = LEDC.channel_group[0].channel[0].conf0.sig_out_en;
			uint32_t idle_lv = LEDC.channel_group[0].channel[0].conf0.idle_lv;
			uint32_t out_sel = GPIO.func_out_sel_cfg[0].out_sel;
			uint32_t oen_sel = GPIO.func_out_sel_cfg[0].oen_sel;
			uint32_t lp_mux = LP_AON.gpio_mux.gpio_mux_sel;
			uint32_t io_mux_g0 = REG_READ(IO_MUX_GPIO0_REG);
			printk("[Thread 1] PWM Debug: seq=%u stage=%u (%u/%us) target=%u%% applied=%u%% rx=%u [LEDC duty=%u sig=%u idle=%u] [GPIO0: out_sel=%u oen=%u lp_mux=0x%x io_mux=0x%x]\n",
			       sample_seq, stage, prof_elapsed, (uint16_t)total,
			       duty_cycle_pct, s_applied_pwm_pct,
			       ctrl_rx_cnt, hw_duty, sig_en, idle_lv,
			       out_sel, oen_sel, lp_mux, io_mux_g0);
		}

		if ((sample_seq % 6) == 0 && fg_spec.port && device_is_ready(fg_spec.port)) {
			int current_level = gpio_pin_get_dt(&fg_spec);
			printk("[Thread 1] Motor: PWM %u%% | Pulses: %u in %u ms (total: %llu) | Raw: %u | Smoothed RPM: %u | FG line: %d\n",
			       duty_cycle_pct, current_pulses, (uint32_t)elapsed_ms, (unsigned long long)g_total_pulses, raw_rpm, ema_rpm, current_level);
		}

		motor_speed_sample_t sample = {
			.pulse_count = current_pulses,
			.raw_rpm = raw_rpm,
			.rpm = ema_rpm,
			.pwm_pct = duty_cycle_pct,
			.stage = stage,
			.elapsed_sec = prof_elapsed,
			.total_sec = (uint16_t)total,
			.uptime_ms = current_time_ms,
			.sample_id = ++sample_seq,
		};
		k_msgq_put(&motor_speed_msgq, &sample, K_NO_WAIT);
	}
}

/* ========================================================================= */
/* Thread 2: INA219 Sensor Aggregator (Priority 4)                           */
/* ========================================================================= */
static void sensor_aggregator_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 2: Sensor Aggregator] Started (Priority %d)\n", PRIORITY_SENSOR);

	const struct device *const ina219_dev = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(ina219));
	if (ina219_dev && device_is_ready(ina219_dev)) {
		printk("[Thread 2] Real INA219 sensor found at 0x40 on i2c0\n");
	} else {
		printk("[Thread 2] INA219 not detected, using simulation\n");
	}

	while (1) {
		motor_speed_sample_t speed;
		k_msgq_get(&motor_speed_msgq, &speed, K_FOREVER);

		int32_t bus_mv = 12000;
		int32_t current_ma = 0;
		int32_t temp_mc = 0;

		if (ina219_dev && device_is_ready(ina219_dev)) {
			struct sensor_value v_bus, v_curr;
			if (sensor_sample_fetch(ina219_dev) == 0) {
				sensor_channel_get(ina219_dev, SENSOR_CHAN_VOLTAGE, &v_bus);
				sensor_channel_get(ina219_dev, SENSOR_CHAN_CURRENT, &v_curr);
				bus_mv = v_bus.val1 * 1000 + v_bus.val2 / 1000;
				current_ma = v_curr.val1 * 1000 + v_curr.val2 / 1000;
			}
		} else {
			/* Simulation proportional to speed */
			current_ma = (int32_t)((speed.rpm * (APP_MAX_CURRENT_MA * 8 / 10)) / CONFIG_APP_MAX_FG_RPM);
			bus_mv = 12050 - (speed.rpm / 200);
			temp_mc = 0;
		}

		/* Dynamic EMA smoothing for current (mA) scaled to CONFIG_APP_SAMPLE_RATE_HZ */
		static int32_t s_filtered_current_ma = 0;
		static bool s_current_ma_init = false;
		if (!s_current_ma_init) {
			s_filtered_current_ma = current_ma;
			s_current_ma_init = true;
		} else {
#if CONFIG_APP_SAMPLE_RATE_HZ > 1
			s_filtered_current_ma = (s_filtered_current_ma * (CONFIG_APP_SAMPLE_RATE_HZ - 1) + current_ma) / CONFIG_APP_SAMPLE_RATE_HZ;
#else
			s_filtered_current_ma = current_ma;
#endif
		}
		current_ma = s_filtered_current_ma;

		g_disp_current_ma = current_ma;
		g_disp_bus_mv = (uint32_t)bus_mv;

		telemetry_full_t full = {
			.sample_id = speed.sample_id,
			.motor_rpm = speed.rpm,
			.temp_mc = temp_mc,
			.bus_mv = (uint32_t)bus_mv,
			.current_ma = current_ma,
			.uptime_ms = speed.uptime_ms,
			.pwm_pct = (uint8_t)speed.pwm_pct,
			.profile_stage = speed.stage,
			.profile_elapsed_sec = speed.elapsed_sec,
			.profile_total_sec = speed.total_sec,
		};
		get_formatted_time(full.iso_time, sizeof(full.iso_time),
		                   full.date_str, sizeof(full.date_str));

		/* Enqueue to SD Card logger only after real wall-clock time is locked by NTP */
		if (ntp_synced) {
			k_msgq_put(&csv_msgq, &full, K_NO_WAIT);
		}

		/* Update latest telemetry for SSE clients */
		k_spinlock_key_t key = k_spin_lock(&telemetry_spinlock);
		latest_telemetry = full;
		has_telemetry = true;
		k_spin_unlock(&telemetry_spinlock, key);
	}
}

/* ========================================================================= */
/* Thread 3: ST7789 LCD Display Engine (172x320) (Priority 5)               */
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

static uint16_t g_bar_buf[GAUGE_BAR_W * GAUGE_BAR_H];
static uint16_t g_time_buf[TIME_PANEL_W * TIME_PANEL_H];

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
	uint16_t c = ((r & 0x1F) << 11) | ((g & 0x3F) << 5) | (b & 0x1F);
	return sys_cpu_to_be16(c);
}

/* 6x11 Monochrome Font with Numbers, Delimiters and Quotes */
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
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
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
	case ':':
	case '\'':
		*col_start = 2;
		*col_width = 2;
		break;
	case '"':
		*col_start = 0;
		*col_width = 4;
		break;
	case ' ':
		*col_start = 0;
		*col_width = 2;
		break;
	default:
		*col_start = 0;
		*col_width = 6;
		break;
	}
}

static int measure_string_scaled(const char *str, int scale, int gap_px)
{
	int w = 0;
	bool first = true;
	while (*str) {
		int col_start, col_width;
		font_char_span(*str++, &col_start, &col_width);
		if (!first) {
			w += gap_px;
		}
		w += col_width * scale;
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
		int col_start, col_width;
		font_char_span(ch, &col_start, &col_width);
		for (int r = 0; r < 11; r++) {
			uint8_t row_bits = font_6x11[idx][r];
			for (int c = 0; c < col_width; c++) {
				if (!((row_bits >> (5 - (col_start + c))) & 1)) {
					continue;
				}
				for (int sy = 0; sy < scale; sy++) {
					int y = start_y + r * scale + sy;
					if (y < 0 || y >= buf_h) continue;
					for (int sx = 0; sx < scale; sx++) {
						int x = cur_x + c * scale + sx;
						if (x < 0 || x >= buf_w) continue;
						buf[y * buf_w + x] = text_color;
					}
				}
			}
		}
		cur_x += col_width * scale + gap_px;
	}
}

static void render_gauge_bar(int x, int y, uint32_t pct, uint16_t fill_color)
{
	if (pct > 100) {
		pct = 100;
	}

	uint16_t border_color = rgb565(14, 28, 14);
	uint16_t empty_color  = rgb565(0, 0, 0);
	uint32_t fill_w = (pct * (GAUGE_BAR_W - 2)) / 100;

	for (int row = 0; row < GAUGE_BAR_H; row++) {
		for (int col = 0; col < GAUGE_BAR_W; col++) {
			int idx = row * GAUGE_BAR_W + col;
			if (row == 0 || row == GAUGE_BAR_H - 1 || col == 0 || col == GAUGE_BAR_W - 1) {
				g_bar_buf[idx] = border_color;
			} else {
				int inner_col = col - 1;
				if ((uint32_t)inner_col < fill_w) {
					g_bar_buf[idx] = fill_color;
				} else {
					g_bar_buf[idx] = empty_color;
				}
			}
		}
	}

	struct display_buffer_descriptor desc = {
		.buf_size = sizeof(g_bar_buf),
		.width = GAUGE_BAR_W,
		.height = GAUGE_BAR_H,
		.pitch = GAUGE_BAR_W,
		.frame_incomplete = false,
	};
	display_write(display_dev, x, y, &desc, g_bar_buf);
}

static void render_load_bar(int x, int y, uint32_t left_pct, uint32_t right_pct,
                            uint16_t left_color, uint16_t right_color)
{
	if (left_pct > 100U) left_pct = 100U;
	if (right_pct > 100U) right_pct = 100U;

	uint16_t border_color = rgb565(14, 28, 14);
	uint16_t base_color   = rgb565(31, 63, 31); /* White center baseline */
	uint16_t empty_color  = rgb565(0, 0, 0);

	const int mid_col = GAUGE_BAR_W / 2;
	const int half_w  = mid_col - 2;
	uint32_t left_w   = (left_pct * (uint32_t)half_w) / 100U;
	uint32_t right_w  = (right_pct * (uint32_t)half_w) / 100U;

	for (int row = 0; row < GAUGE_BAR_H; row++) {
		for (int col = 0; col < GAUGE_BAR_W; col++) {
			int idx = row * GAUGE_BAR_W + col;
			if (row == 0 || row == GAUGE_BAR_H - 1 || col == 0 || col == GAUGE_BAR_W - 1) {
				g_bar_buf[idx] = border_color;
			} else if (col == mid_col - 1 || col == mid_col) {
				g_bar_buf[idx] = base_color;
			} else if (col < mid_col - 1) {
				uint32_t dist = (uint32_t)((mid_col - 1) - col);
				g_bar_buf[idx] = (dist <= left_w) ? left_color : empty_color;
			} else {
				uint32_t dist = (uint32_t)(col - mid_col);
				g_bar_buf[idx] = (dist <= right_w) ? right_color : empty_color;
			}
		}
	}

	struct display_buffer_descriptor desc = {
		.buf_size = sizeof(g_bar_buf),
		.width = GAUGE_BAR_W,
		.height = GAUGE_BAR_H,
		.pitch = GAUGE_BAR_W,
		.frame_incomplete = false,
	};
	display_write(display_dev, x, y, &desc, g_bar_buf);
}

static void render_time_panel(int x, int y, uint8_t mon, uint8_t day,
                              uint8_t hour, uint8_t min, uint8_t sec,
                              bool is_synced,
                              uint8_t stage, uint32_t rem_sec)
{
	uint16_t border_col = rgb565(14, 28, 14);
	uint16_t bg_col     = rgb565(0, 0, 0);

	for (int row = 0; row < TIME_PANEL_H; row++) {
		for (int col = 0; col < TIME_PANEL_W; col++) {
			int idx = row * TIME_PANEL_W + col;
			if (row == 0 || row == TIME_PANEL_H - 1 || col == 0 || col == TIME_PANEL_W - 1) {
				g_time_buf[idx] = border_col;
			} else {
				g_time_buf[idx] = bg_col;
			}
		}
	}

	char date_str[12];
	char time_str[12];
	if (!is_synced || mon == 0 || day == 0) {
		snprintf(date_str, sizeof(date_str), "--/--");
	} else {
		snprintf(date_str, sizeof(date_str), "%02u/%02u", mon, day);
	}
	snprintf(time_str, sizeof(time_str), "%02u:%02u:%02u", hour, min, sec);

	/* Top Sync Indicator (at y = 14, 2x scale: 12x22) */
	const char *sync_str = is_synced ? "NTP" : "SYNC";
	uint16_t sync_col = is_synced ? rgb565(0, 50, 10) : rgb565(20, 25, 0);
	int sync_x = (TIME_PANEL_W - measure_string_scaled(sync_str, 2, 2)) / 2;
	draw_string_scaled(g_time_buf, TIME_PANEL_W, TIME_PANEL_H, sync_x, 14, sync_str, sync_col, 2, 2);

	/* Date MM/DD (at y = 52, 2x scale) */
	uint16_t date_color = rgb565(0, 56, 31); /* Cool Mint / Cyan */
	int date_x = (TIME_PANEL_W - measure_string_scaled(date_str, 2, 2)) / 2;
	draw_string_scaled(g_time_buf, TIME_PANEL_W, TIME_PANEL_H, date_x, 52, date_str, date_color, 2, 2);

	/* Time HH:MM:SS (at y = 90, 2x scale, 1px gap = 87px wide in 94px panel) */
	uint16_t time_color = rgb565(31, 55, 0); /* Warm Amber / Gold */
	int time_x = (TIME_PANEL_W - measure_string_scaled(time_str, 2, 1)) / 2;
	draw_string_scaled(g_time_buf, TIME_PANEL_W, TIME_PANEL_H, time_x, 90, time_str, time_color, 2, 1);

	/* Bottom: Stage Remaining Countdown MM' SS'' (at y = 128, 2x scale) */
	uint16_t stage_col;
	switch (stage) {
	case PROFILE_STAGE_LOW:
		stage_col = rgb565(9, 49, 31);   /* Cyan / Sky Blue (Stage 1: Low)   */
		break;
	case PROFILE_STAGE_UP:
		stage_col = rgb565(31, 46, 10);  /* Amber / Gold (Stage 2: Ramp Up)  */
		break;
	case PROFILE_STAGE_HIGH:
		stage_col = rgb565(16, 50, 16);  /* Vibrant Green (Stage 3: High)    */
		break;
	case PROFILE_STAGE_DROP:
		stage_col = rgb565(31, 14, 14);  /* Coral Red (Stage 4: Drop)        */
		break;
	default:
		stage_col = rgb565(14, 28, 14);  /* Dim Grey (Idle)                  */
		break;
	}

	char rem_str[16];
	if (stage != PROFILE_STAGE_IDLE) {
		uint32_t mm = rem_sec / 60;
		uint32_t ss = rem_sec % 60;
		if (mm > 99) {
			mm = 99;
		}
		snprintf(rem_str, sizeof(rem_str), "%02u' %02u''", mm, ss);
	} else {
		snprintf(rem_str, sizeof(rem_str), "--' --''");
	}
	int text_w = measure_string_scaled(rem_str, 2, 1);
	int start_x = (TIME_PANEL_W - text_w) / 2;
	if (start_x < 2) {
		start_x = 2;
	}
	draw_string_scaled(g_time_buf, TIME_PANEL_W, TIME_PANEL_H, start_x, 128, rem_str, stage_col, 2, 1);

	struct display_buffer_descriptor desc = {
		.buf_size = sizeof(g_time_buf),
		.width = TIME_PANEL_W,
		.height = TIME_PANEL_H,
		.pitch = TIME_PANEL_W,
		.frame_incomplete = false,
	};
	display_write(display_dev, x, y, &desc, g_time_buf);
}

static void clear_screen_black(void)
{
	memset(g_bar_buf, 0, sizeof(g_bar_buf));
	const int strip_h = 20;
	struct display_buffer_descriptor desc = {
		.buf_size = LCD_W * strip_h * sizeof(uint16_t),
		.width = LCD_W,
		.height = strip_h,
		.pitch = LCD_W,
		.frame_incomplete = false,
	};

	for (int y = 0; y < LCD_H; y += strip_h) {
		int h = (y + strip_h <= LCD_H) ? strip_h : (LCD_H - y);
		desc.height = h;
		desc.buf_size = LCD_W * h * sizeof(uint16_t);
		display_write(display_dev, 0, y, &desc, g_bar_buf);
	}
}

static inline void ws2812_delay_cycles(uint32_t start, uint32_t cycles)
{
	while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cycles) {
	}
}

static void ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
	if (!rgb_spec.port || !device_is_ready(rgb_spec.port)) {
		return;
	}
	/* Waveshare ESP32-C6-LCD-1.47 onboard RGB LED expects RGB byte order */
	uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
	uint32_t pin_mask = BIT(rgb_spec.pin);

	unsigned int key = irq_lock();
	for (int i = 23; i >= 0; i--) {
		uint32_t start = esp_cpu_get_cycle_count();
		GPIO.out_w1ts.val = pin_mask;
		if ((rgb >> i) & 1U) {
			/* '1' bit: ~800 ns high (128 cycles @ 160MHz), ~450 ns low (72 cycles) */
			ws2812_delay_cycles(start, 128U);
			GPIO.out_w1tc.val = pin_mask;
			ws2812_delay_cycles(start, 200U);
		} else {
			/* '0' bit: ~350 ns high (56 cycles @ 160MHz), ~900 ns low (144 cycles) */
			ws2812_delay_cycles(start, 56U);
			GPIO.out_w1tc.val = pin_mask;
			ws2812_delay_cycles(start, 200U);
		}
	}
	irq_unlock(key);
}

static void update_stage_rgb_led(uint8_t stage)
{
	static uint8_t s_last_led_stage = 0xFF;
	if (stage == s_last_led_stage) {
		return;
	}
	s_last_led_stage = stage;

	switch (stage) {
	case PROFILE_STAGE_LOW:
		ws2812_set_rgb(0, 36, 50);   /* Cyan / Sky Blue (Stage 1: Low) */
		break;
	case PROFILE_STAGE_UP:
		ws2812_set_rgb(50, 28, 0);   /* Amber / Gold (Stage 2: Ramp Up) */
		break;
	case PROFILE_STAGE_HIGH:
		ws2812_set_rgb(0, 50, 0);    /* Vibrant Green (Stage 3: High) */
		break;
	case PROFILE_STAGE_DROP:
		ws2812_set_rgb(50, 0, 0);    /* Coral Red (Stage 4: Drop) */
		break;
	default:
		ws2812_set_rgb(6, 6, 6);     /* Dim Grey (Idle) */
		break;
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
		k_busy_wait(100);
		update_stage_rgb_led(PROFILE_STAGE_IDLE);
		printk("[Thread 3] Onboard WS2812 RGB LED initialized on GPIO %d\n", rgb_spec.pin);
	}

	if (!display_dev || !device_is_ready(display_dev)) {
		printk("[Thread 3] Display device not ready!\n");
		return;
	}

	/* 1. Flush full 320x172 screen with solid black before turning on backlight or unblanking */
	clear_screen_black();
	printk("[Thread 3] LCD screen flushed to solid black\n");

	/* 2. Unblank the display controller */
	display_blanking_off(display_dev);

	/* 3. Turn on backlight cleanly */
	if (pwm_lcd_bl.dev && device_is_ready(pwm_lcd_bl.dev)) {
		uint32_t pulse_ns = (uint32_t)(((uint64_t)pwm_lcd_bl.period * LCD_BL_PCT) / 100ULL);
		pwm_set_dt(&pwm_lcd_bl, pwm_lcd_bl.period, pulse_ns);
		printk("[Thread 3] LCD Backlight PWM set to %d%% on GPIO 22\n", LCD_BL_PCT);
	}

	uint16_t color_pwm     = rgb565(0, 63, 31); /* Row 1: Cyan (PWM Target %) */
	uint16_t color_fg      = rgb565(0, 63, 0);  /* Row 2: Green (FG RPM %) */
	uint16_t color_rpm_red = rgb565(0, 45, 31); /* Load Left: Sky Blue (RPM Reduction %) */
	uint16_t color_pwr_inc = rgb565(31, 32, 0); /* Load Right: Amber (Power Increase %) */

	static uint32_t s_smooth_pwm = 0;
	static uint32_t s_smooth_fg = 0;
	static uint32_t s_smooth_m1_rpm_red = 0;
	static uint32_t s_smooth_m1_pwr_inc = 0;
	static uint32_t s_smooth_m2_rpm_red = 0;
	static uint32_t s_smooth_m2_pwr_inc = 0;

	while (1) {
		uint32_t pwm_pct = g_disp_pwm_pct;
		uint32_t rpm = g_disp_rpm;

		uint32_t max_rpm_scale = g_air_cal.valid ? g_air_cal.max_rpm_103_ceil : CONFIG_APP_MAX_FG_RPM;
		uint32_t fg_pct = (max_rpm_scale > 0U) ? ((rpm * 100U) / max_rpm_scale) : 0U;

		int32_t rpm_diff_x10 = g_cl_rpm_diff_x10;
		int32_t pwr_diff_x10 = g_cl_pwr_diff_x10;
		uint32_t m1_rpm_red = (rpm_diff_x10 < 0) ? (uint32_t)((-rpm_diff_x10) / 10) : 0U;
		uint32_t m1_pwr_inc = (pwr_diff_x10 > 0) ? (uint32_t)(pwr_diff_x10 / 10) : 0U;
		if (m1_rpm_red > 100U) m1_rpm_red = 100U;
		if (m1_pwr_inc > 100U) m1_pwr_inc = 100U;

		uint32_t m2_rpm_red = 0U;
		uint32_t m2_pwr_inc = 0U;

		s_smooth_pwm        = (s_smooth_pwm * 3 + pwm_pct) / 4;
		s_smooth_fg         = (s_smooth_fg * 3 + fg_pct) / 4;
		s_smooth_m1_rpm_red = (s_smooth_m1_rpm_red * 3 + m1_rpm_red) / 4;
		s_smooth_m1_pwr_inc = (s_smooth_m1_pwr_inc * 3 + m1_pwr_inc) / 4;
		s_smooth_m2_rpm_red = (s_smooth_m2_rpm_red * 3 + m2_rpm_red) / 4;
		s_smooth_m2_pwr_inc = (s_smooth_m2_pwr_inc * 3 + m2_pwr_inc) / 4;

		/* 4 Stacked Bars on Left: Y = 2..41, 45..84, 88..127, 131..170 */
		render_gauge_bar(GAUGE_BAR_X, 2, s_smooth_pwm, color_pwm);
		render_gauge_bar(GAUGE_BAR_X, 45, s_smooth_fg, color_fg);
		render_load_bar(GAUGE_BAR_X, 88, s_smooth_m1_rpm_red, s_smooth_m1_pwr_inc, color_rpm_red, color_pwr_inc);
		render_load_bar(GAUGE_BAR_X, 131, s_smooth_m2_rpm_red, s_smooth_m2_pwr_inc, color_rpm_red, color_pwr_inc);

		/* Compute continuous local time (real wall-clock if NTP locked, uptime if pending) */
		int64_t now_ms = k_uptime_get();
		k_spinlock_key_t key = k_spin_lock(&time_spinlock);
		bool synced = ntp_synced;
		int64_t epoch = ntp_epoch_sec;
		int64_t uptime_ref = ntp_sync_uptime;
		k_spin_unlock(&time_spinlock, key);

		uint8_t disp_mon = 0, disp_day = 0;
		uint8_t disp_hour = 0, disp_min = 0, disp_sec = 0;
		uint32_t cur_sec_of_day;

		if (synced) {
			int64_t now_sec = epoch + (now_ms - uptime_ref) / 1000;
			time_t t_local = (time_t)(now_sec + CONFIG_APP_TIMEZONE_OFFSET_SEC);
			struct tm tm_val;
			gmtime_r(&t_local, &tm_val);
			disp_mon  = (uint8_t)(tm_val.tm_mon + 1);
			disp_day  = (uint8_t)tm_val.tm_mday;
			disp_hour = (uint8_t)tm_val.tm_hour;
			disp_min  = (uint8_t)tm_val.tm_min;
			disp_sec  = (uint8_t)tm_val.tm_sec;
			cur_sec_of_day = (uint32_t)disp_hour * 3600U +
			                 (uint32_t)disp_min * 60U +
			                 (uint32_t)disp_sec;
		} else {
			/* Elapsed uptime before NTP lock */
			uint32_t up_s = (uint32_t)(now_ms / 1000);
			disp_hour = (uint8_t)((up_s / 3600U) % 24U);
			disp_min  = (uint8_t)((up_s % 3600U) / 60U);
			disp_sec  = (uint8_t)(up_s % 60U);
			cur_sec_of_day = up_s;
		}

		/* Compute remaining seconds in active stage */
		uint32_t total = (uint32_t)g_closed_loop_cfg.stage_total_sec;
		if (total == 0) total = 90;

		uint8_t stage = g_prof_stage;
		uint32_t rem_sec = 0;
		if (stage != PROFILE_STAGE_IDLE && total > 0) {
			uint32_t elapsed_sec = cur_sec_of_day % total;
			rem_sec = (total > elapsed_sec) ? (total - elapsed_sec) : 0;
		}

		render_time_panel(TIME_PANEL_X, TIME_PANEL_Y,
		                  disp_mon, disp_day,
		                  disp_hour, disp_min, disp_sec,
		                  synced,
		                  stage, rem_sec);

		update_stage_rgb_led(stage);

		k_msleep(100); /* 10 Hz refresh */
	}
}

/* ========================================================================= */
/* Thread 4: FAT32 SD Card CSV Logger (Priority 7)                           */
/* ========================================================================= */
static void air_cal_compute_max_rpm(cal_data_t *cal)
{
	uint32_t max_r = 0;
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		if (cal->pts[i].rpm > max_r) max_r = cal->pts[i].rpm;
	}
	if (max_r > 0) {
		uint32_t r103 = (max_r * 103U + 99U) / 100U;
		cal->max_rpm_103_ceil = ((r103 + 99U) / 100U) * 100U;
	} else {
		cal->max_rpm_103_ceil = CONFIG_APP_MAX_FG_RPM;
	}
}

static bool cal_save_sd(const char *path, const cal_data_t *cal)
{
	k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
	if (!sdcard_mounted) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return false;
	}
	struct fs_file_t f;
	fs_file_t_init(&f);
	fs_unlink(path);
	int res = fs_open(&f, path, FS_O_CREATE | FS_O_WRITE);
	if (res != 0) {
		printk("[SD] Failed to open %s for write (%d)\n", path, res);
		k_mutex_unlock(&sdcard_fs_mutex);
		return false;
	}
	char line[96];
	int len = snprintf(line, sizeof(line), "pwm_pct,rpm,power\n");
	fs_write(&f, line, len);
	for (int i = 0; i < AIR_CAL_POINTS; i++) {
		len = snprintf(line, sizeof(line), "%u,%u,%u\n",
			       cal->pts[i].pwm_pct,
			       cal->pts[i].rpm,
			       cal->pts[i].power);
		fs_write(&f, line, len);
	}
	fs_close(&f);
	k_mutex_unlock(&sdcard_fs_mutex);
	printk("[SD] Saved calibration to %s (%d points, max_103=%u RPM)\n",
	       path, AIR_CAL_POINTS, cal->max_rpm_103_ceil);
	return true;
}

static void cal_load_sd(const char *path, cal_data_t *cal)
{
	k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
	if (!sdcard_mounted) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return;
	}
	struct fs_file_t f;
	fs_file_t_init(&f);
	if (fs_open(&f, path, FS_O_READ) != 0) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return;
	}
	char buf[1280];
	ssize_t n = fs_read(&f, buf, sizeof(buf) - 1);
	fs_close(&f);
	k_mutex_unlock(&sdcard_fs_mutex);
	if (n <= 0) {
		return;
	}
	buf[n] = '\0';
	int idx = 0;
	char *p = buf;
	while (*p && idx < AIR_CAL_POINTS) {
		char *nl = strchr(p, '\n');
		if (nl) *nl = '\0';
		if (p[0] >= '0' && p[0] <= '9') {
			unsigned int pwm = 0, rup = 0, pup = 0, rdn = 0, pdn = 0;
			int parsed = sscanf(p, "%u,%u,%u,%u,%u", &pwm, &rup, &pup, &rdn, &pdn);
			if (parsed >= 3) {
				cal->pts[idx].pwm_pct = (uint8_t)pwm;
				cal->pts[idx].rpm = (parsed >= 5) ? (uint16_t)rdn : (uint16_t)rup;
				cal->pts[idx].power = (parsed >= 5) ? (uint32_t)pdn : (uint32_t)pup;
				idx++;
			}
		}
		if (!nl) break;
		p = nl + 1;
	}
	if (idx == AIR_CAL_POINTS) {
		cal->valid = true;
		air_cal_compute_max_rpm(cal);
		printk("[SD] Loaded calibration from %s (max_103=%u RPM)\n",
		       path, cal->max_rpm_103_ceil);
	}
}

static int sd_format_and_remount(void)
{
	k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
	if (g_csv_file_is_open) {
		fs_close(&g_csv_file);
		g_csv_file_is_open = false;
	}
	if (sdcard_mounted) {
		fs_unmount(&mp);
		sdcard_mounted = false;
	}
	int res = fs_mkfs(FS_FATFS, (uintptr_t)"SD", NULL, 0);
	if (res == 0) {
		mp.fs_data = &fat_fs;
		res = fs_mount(&mp);
		if (res == 0) {
			sdcard_mounted = true;
			printk("[SD] Formatted full SD card and remounted at %s\n", mp.mnt_point);
		} else {
			printk("[SD] Remount after format failed (%d)\n", res);
		}
	} else {
		printk("[SD] fs_mkfs failed (%d)\n", res);
	}
	k_mutex_unlock(&sdcard_fs_mutex);
	return res;
}

static bool cal_lookup(const cal_data_t *cal, uint32_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr_mw)
{
	if (!cal || !cal->valid) {
		return false;
	}
	if (pwm_pct < AIR_CAL_MIN_PCT) pwm_pct = AIR_CAL_MIN_PCT;
	if (pwm_pct > 100U) pwm_pct = 100U;
	uint32_t idx = (pwm_pct - AIR_CAL_MIN_PCT) / AIR_CAL_STEP_PCT;
	uint32_t rem = (pwm_pct - AIR_CAL_MIN_PCT) % AIR_CAL_STEP_PCT;
	uint32_t rpm = cal->pts[idx].rpm;
	uint32_t pwr = cal->pts[idx].power;
	if (rem > 0U && idx + 1U < AIR_CAL_POINTS) {
		uint32_t r1 = cal->pts[idx + 1U].rpm;
		uint32_t p1 = cal->pts[idx + 1U].power;
		rpm = rpm + ((int32_t)(r1 - rpm) * (int32_t)rem) / (int32_t)AIR_CAL_STEP_PCT;
		pwr = pwr + ((int32_t)(p1 - pwr) * (int32_t)rem) / (int32_t)AIR_CAL_STEP_PCT;
	}
	int32_t sr = (int32_t)rpm * (100 + g_closed_loop_cfg.cal_rpm_shift_pct) / 100;
	int32_t sp = (int32_t)pwr * (100 + g_closed_loop_cfg.cal_pwr_shift_pct) / 100;
	*out_rpm = (sr > 0) ? (uint32_t)sr : 0U;
	*out_pwr_mw = (sp > 0) ? (uint32_t)sp : 0U;
	return true;
}

static bool air_cal_lookup(uint32_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr_mw)
{
	return cal_lookup(&g_air_cal, pwm_pct, out_rpm, out_pwr_mw);
}

static bool water_cal_lookup(uint32_t pwm_pct, uint32_t *out_rpm, uint32_t *out_pwr_mw)
{
	return cal_lookup(&g_water_cal, pwm_pct, out_rpm, out_pwr_mw);
}

static void init_sdcard_fat32(void)
{
	k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
	if (sdcard_mounted) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return;
	}
	mp.fs_data = &fat_fs;
	int res = fs_mount(&mp);
	if (res == 0) {
		sdcard_mounted = true;
		printk("[Thread 4: SD Card] Mounted successfully at %s\n", mp.mnt_point);
	} else {
		printk("[Thread 4: SD Card] Mount failed (%d)\n", res);
	}
	k_mutex_unlock(&sdcard_fs_mutex);
	if (sdcard_mounted) {
		cal_load_sd("/SD:/air_cal.csv", &g_air_cal);
		cal_load_sd("/SD:/water_cal.csv", &g_water_cal);
	}
}

static void prune_old_csv_files(void)
{
	k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
	if (!sdcard_mounted) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return;
	}

	struct fs_dir_t dirp;
	fs_dir_t_init(&dirp);
	int res = fs_opendir(&dirp, "/SD:");
	if (res != 0) {
		k_mutex_unlock(&sdcard_fs_mutex);
		return;
	}

	char csv_files[32][32];
	int count = 0;
	struct fs_dirent entry;

	while (fs_readdir(&dirp, &entry) == 0 && entry.name[0] != '\0') {
		if (entry.type == FS_DIR_ENTRY_FILE &&
		    strncmp(entry.name, "telemetry_", 10) == 0 &&
		    strstr(entry.name, ".csv") != NULL) {
			if (count < 32) {
				strncpy(csv_files[count], entry.name, sizeof(csv_files[count]) - 1);
				csv_files[count][sizeof(csv_files[count]) - 1] = '\0';
				count++;
			}
		}
	}
	fs_closedir(&dirp);

	/* Keep latest 7 files */
	if (count > 7) {
		for (int i = 0; i < count - 1; i++) {
			for (int j = i + 1; j < count; j++) {
				if (strcmp(csv_files[i], csv_files[j]) > 0) {
					char tmp[32];
					strcpy(tmp, csv_files[i]);
					strcpy(csv_files[i], csv_files[j]);
					strcpy(csv_files[j], tmp);
				}
			}
		}
		int to_delete = count - 7;
		for (int i = 0; i < to_delete; i++) {
			char fullpath[128];
			snprintf(fullpath, sizeof(fullpath), "/SD:/%.31s", csv_files[i]);
			fs_unlink(fullpath);
			printk("[SD Card] Pruned old log: %s\n", fullpath);
		}
	}
	k_mutex_unlock(&sdcard_fs_mutex);
}

static void sd_logging_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 4: SD Card Logger] Started (Priority %d)\n", PRIORITY_SD_LOGGER);
	init_sdcard_fat32();

	char current_day_str[24] = "";
	fs_file_t_init(&g_csv_file);
	int64_t last_mount_attempt = k_uptime_get();
	static bool s_ntp_csv_ready = false;

	while (1) {
		telemetry_full_t packet;
		k_msgq_get(&csv_msgq, &packet, K_FOREVER);

		/* Wait until NTP locks real wall-clock time before creating/opening CSV file */
		if (!ntp_synced) {
			continue;
		}

		if (!s_ntp_csv_ready) {
			s_ntp_csv_ready = true;
			printk("[SD Card] NTP locked! Initializing daily CSV telemetry logging...\n");
		}

		if (!sdcard_mounted) {
			int64_t now = k_uptime_get();
			if (now - last_mount_attempt > 10000) {
				last_mount_attempt = now;
				init_sdcard_fat32();
			}
			if (!sdcard_mounted) continue;
		}

		const char *day_str = packet.date_str;

		/* Daily rotation, or reopen if closed/recreated */
		if (strcmp(day_str, current_day_str) != 0 || !g_csv_file_is_open) {
			k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
			if (g_csv_file_is_open) {
				fs_close(&g_csv_file);
				fs_file_t_init(&g_csv_file);
				g_csv_file_is_open = false;
			}
			k_mutex_unlock(&sdcard_fs_mutex);

			prune_old_csv_files();

			strncpy(current_day_str, day_str, sizeof(current_day_str));
			char filepath[64];
			snprintf(filepath, sizeof(filepath), "/SD:/telemetry_%s.csv", current_day_str);

			k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
			struct fs_dirent entry;
			bool exists = (fs_stat(filepath, &entry) == 0);

			int res = fs_open(&g_csv_file, filepath, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
			if (res == 0) {
				g_csv_file_is_open = true;
				if (!exists || entry.size == 0) {
					const char *hdr = "timestamp_iso,uptime_ms,sample_id,rpm,temp_c,bus_volt_v,curr_ma\n";
					fs_write(&g_csv_file, hdr, strlen(hdr));
					fs_sync(&g_csv_file);
				}
				printk("[SD Card] Opened CSV log: %s\n", filepath);
				k_mutex_lock(&csv_path_mutex, K_FOREVER);
				strncpy(active_csv_filename, filepath, sizeof(active_csv_filename) - 1);
				active_csv_filename[sizeof(active_csv_filename) - 1] = '\0';
				k_mutex_unlock(&csv_path_mutex);
			} else {
				fs_file_t_init(&g_csv_file);
				g_csv_file_is_open = false;
				printk("[SD Card] Failed to open CSV log: %s (err %d)\n", filepath, res);
			}
			k_mutex_unlock(&sdcard_fs_mutex);
		}

		if (g_csv_file_is_open) {
			int32_t t_int = packet.temp_mc / 1000;
			int32_t t_frac = abs(packet.temp_mc % 1000);
			uint32_t v_int = packet.bus_mv / 1000;
			uint32_t v_frac = packet.bus_mv % 1000;

			char line[128];
			int len = snprintf(line, sizeof(line), "%s,%lld,%u,%u,%d.%03d,%u.%03u,%d\n",
			                   packet.iso_time,
			                   (long long)packet.uptime_ms,
			                   packet.sample_id,
			                   packet.motor_rpm,
			                   t_int, t_frac,
			                   v_int, v_frac,
			                   packet.current_ma);

			k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
			if (g_csv_file_is_open) {
				fs_write(&g_csv_file, line, len);
				if ((packet.sample_id % 10) == 0) {
					fs_sync(&g_csv_file);
				}
			}
			k_mutex_unlock(&sdcard_fs_mutex);
		}
	}
}

/* ========================================================================= */
/* Thread 5: Web Dashboard & SSE Streaming (Priority 8)                      */
/* ========================================================================= */
static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
"<title>ESP32-C6-LCD-1.47 Live Telemetry</title>"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<style>"
"body{font-family:system-ui,-apple-system,sans-serif;background:#121212;color:#e0e0e0;margin:0;padding:16px}"
"h1{font-size:1.3rem;color:#4fc3f7;margin:0 0 6px 0}"
".sub{font-size:0.75rem;color:#888;margin-bottom:12px}"
".badge{display:inline-block;padding:4px 10px;border-radius:4px;font-size:0.75rem;margin-right:6px;background:#333;color:#aaa}"
".badge.ok{background:#1b5e20;color:#81c784}"
".badge.err{background:#b71c1c;color:#ef9a9a}"
".cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:10px;margin-bottom:14px}"
".card{background:#1e1e1e;border:1px solid #333;border-radius:6px;padding:10px}"
".label{font-size:0.65rem;color:#9e9e9e;text-transform:uppercase}"
".val{font-size:1.25rem;font-weight:700;margin-top:2px}"
".box{background:#1e1e1e;border:1px solid #333;border-radius:6px;padding:10px;margin-bottom:12px;position:relative}"
".box-title{font-size:0.8rem;color:#bbb;margin-bottom:6px}"
"canvas{width:100%;height:180px;display:block;cursor:crosshair}"
"#tip{position:fixed;display:none;background:#212121ee;border:1px solid #555;padding:8px 12px;border-radius:6px;font-size:0.75rem;pointer-events:none;z-index:999;box-shadow:0 4px 12px rgba(0,0,0,0.6)}"
"</style></head><body>"
"<h1>ESP32-C6-LCD-1.47 Telemetry Dashboard</h1>"
"<div class=\"sub\">Zephyr RTOS &bull; Unified RISC-V Motor Engine &bull; FatFS CSV Logger &bull; SSE Live Stream</div>"
"<div style=\"margin-bottom:10px\">"
"<span id=\"badge-wifi\" class=\"badge ok\">Wi-Fi: Connected</span>"
"<span id=\"badge-sse\" class=\"badge\">SSE: Connecting...</span>"
"<span id=\"badge-ntp\" class=\"badge\">NTP: Syncing...</span>"
"<span id=\"badge-sd\" class=\"badge ok\">SD: Logging</span>"
"</div>"
"<div style=\"display:flex;align-items:center;gap:10px;flex-wrap:wrap;background:#1e1e1e;padding:8px 12px;border-radius:6px;border:1px solid #333;margin-bottom:14px\">"
"<span style=\"font-size:0.75rem;font-weight:600;color:#aaa\">&#x1F4BE; CSV Log:</span>"
"<select id=\"csv-select\" style=\"background:#2a2a2a;color:#fff;border:1px solid #555;border-radius:4px;padding:3px 8px;font-size:0.75rem\"><option value=\"\">Loading logs...</option></select>"
"<button type=\"button\" onclick=\"downloadSelectedCsv()\" style=\"padding:3px 10px;background:#0288d1;color:#fff;border:none;border-radius:4px;font-size:0.75rem;font-weight:600;cursor:pointer\">&#x1F4E5; Download</button>"
"<button type=\"button\" id=\"btn-refresh\" onclick=\"loadCsvList(true)\" style=\"padding:3px 10px;background:#455a64;color:#fff;border:none;border-radius:4px;font-size:0.75rem;font-weight:600;cursor:pointer\">&#x21BB; Refresh</button>"
"<span style=\"border-left:1px solid #444;height:18px;margin:0 4px\"></span>"
"<span style=\"font-size:0.75rem;font-weight:600;color:#aaa\">&#x1F5D1;&#xFE0F; Cleanup:</span>"
"<select id=\"clean-select\" style=\"background:#2a2a2a;color:#fff;border:1px solid #555;border-radius:4px;padding:3px 8px;font-size:0.75rem\"><option value=\"\">Select log...</option></select>"
"<button type=\"button\" onclick=\"deleteSelectedCsv()\" style=\"padding:3px 10px;background:#d32f2f;color:#fff;border:none;border-radius:4px;font-size:0.75rem;font-weight:600;cursor:pointer\">&#x2716; Delete</button>"
"<span style=\"border-left:1px solid #444;height:18px;margin:0 4px\"></span>"
"<button type=\"button\" id=\"btn-toggle-run\" onclick=\"toggleProfile()\" style=\"padding:3px 14px;background:#2e7d32;color:#fff;border:none;border-radius:4px;font-size:0.75rem;font-weight:600;cursor:pointer\">&#x25B6; Start</button>"
"<span style=\"border-left:1px solid #444;height:18px;margin:0 4px\"></span>"
"<button type=\"button\" onclick=\"confirmReboot()\" style=\"padding:3px 10px;background:#e65100;color:#fff;border:none;border-radius:4px;font-size:0.75rem;font-weight:600;cursor:pointer\">&#x1F504; Reboot</button>"
"</div>"
"<div class=\"cards\">"
"<div class=\"card\"><div class=\"label\">Motor Speed</div><div class=\"val\"><span id=\"v-rpm\">--</span> <small style=\"font-size:0.7rem;font-weight:400\">RPM</small></div></div>"
"<div class=\"card\"><div class=\"label\">Active PWM</div><div class=\"val\"><span id=\"v-pwm\">--</span> <small style=\"font-size:0.7rem;font-weight:400\">%</small></div></div>"
"<div class=\"card\"><div class=\"label\">Profile Stage</div><div class=\"val\" id=\"v-stage\" style=\"color:#aaa\">Idle</div></div>"
"<div class=\"card\"><div class=\"label\">Stage Progress (RGB LED)</div><div class=\"val\"><span id=\"v-sec\">--</span> <small style=\"font-size:0.7rem;font-weight:400\" id=\"v-tot\">/ -- s</small></div><div style=\"font-size:11px;margin-top:4px;line-height:1.3\"><span style=\"color:#aaa\">&#x25CF; Idle(Grey)</span> <span style=\"color:#4fc3f7\">&#x25CF; Settle(Cyan)</span><br><span style=\"color:#ffb74d\">&#x25CF; Ramp(Amber)</span> <span style=\"color:#81c784\">&#x25CF; Hold(Green)</span> <span style=\"color:#ef5350\">&#x25CF; Drop(Red)</span></div></div>"
"<div class=\"card\"><div class=\"label\">Bus Voltage</div><div class=\"val\"><span id=\"v-volt\">--</span> <small style=\"font-size:0.7rem;font-weight:400\">V</small></div></div>"
"<div class=\"card\"><div class=\"label\">Current</div><div class=\"val\"><span id=\"v-curr\">--</span> <small style=\"font-size:0.7rem;font-weight:400\">mA</small></div></div>"
"</div>"
"<div class=\"box\">"
"<div class=\"box-title\">Motor RPM History (0 &ndash; " STRINGIFY(CONFIG_APP_MAX_FG_RPM) " RPM Scale)</div>"
"<canvas id=\"c-rpm\"></canvas>"
"</div>"
"<div class=\"box\">"
"<div class=\"box-title\">Voltage & Current History (Current 0 &ndash; " STRINGIFY(APP_MAX_CURRENT_MA) " mA)</div>"
"<canvas id=\"c-pwr\"></canvas>"
"</div>"
"<div class=\"box\">"
"<div class=\"box-title\">4-Stage PWM Profile Curve (Low &rarr; Ramp Up &rarr; High &rarr; Drop)</div>"
"<canvas id=\"c-curve\" style=\"height:130px;margin-bottom:10px\"></canvas>"
"<div style=\"display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:10px\">"
"<div><div class=\"label\">1. Low Time (s)</div><input id=\"t-low\" type=\"number\" min=\"0\" max=\"32768\" value=\"" STRINGIFY(DEFAULT_PROF_T_LOW) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"<div><div class=\"label\">Target Low PWM (%)</div><input id=\"p-low\" type=\"number\" min=\"0\" max=\"100\" value=\"" STRINGIFY(DEFAULT_PROF_P_LOW) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"<div><div class=\"label\">2. Ramp Up Time (s)</div><input id=\"t-up\" type=\"number\" min=\"0\" max=\"32768\" value=\"" STRINGIFY(DEFAULT_PROF_T_UP) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"<div><div class=\"label\">3. High Time (s)</div><input id=\"t-high\" type=\"number\" min=\"0\" max=\"32768\" value=\"" STRINGIFY(DEFAULT_PROF_T_HIGH) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"<div><div class=\"label\">Target High PWM (%)</div><input id=\"p-high\" type=\"number\" min=\"0\" max=\"100\" value=\"" STRINGIFY(DEFAULT_PROF_P_HIGH) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"<div><div class=\"label\">4. Drop Time (s)</div><input id=\"t-drop\" type=\"number\" min=\"0\" max=\"32768\" value=\"" STRINGIFY(DEFAULT_PROF_T_DROP) "\" style=\"width:100%;background:#2a2a2a;border:1px solid #444;color:#fff;padding:4px 6px;border-radius:4px;box-sizing:border-box\"></div>"
"</div>"
"<div style=\"display:flex;align-items:center;gap:10px;flex-wrap:wrap\">"
"<button id=\"btn-run\" onclick=\"startProfile()\" style=\"padding:6px 16px;background:#2e7d32;color:#fff;border:none;border-radius:4px;font-weight:600;cursor:pointer\">&#x25B6; Run Profile (Loop)</button>"
"<button id=\"btn-stop\" onclick=\"stopProfile()\" style=\"padding:6px 16px;background:#c62828;color:#fff;border:none;border-radius:4px;font-weight:600;cursor:pointer\">&#x23F9; Stop (0%)</button>"
"<span id=\"prof-status\" style=\"font-size:0.8rem;color:#81c784\">Status: Loop Active</span>"
"</div>"
"</div>"
"<div class=\"box\">"
"<div class=\"box-title\">OTA Firmware Update (Upload zephyr.signed.bin)</div>"
"<div style=\"display:flex;align-items:center;gap:10px;flex-wrap:wrap\">"
"<input id=\"ota-file\" type=\"file\" accept=\".bin\" style=\"font-size:0.8rem;color:#ccc\">"
"<button type=\"button\" id=\"btn-ota\" onclick=\"uploadOta()\" style=\"padding:6px 16px;background:#6a1b9a;color:#fff;border:none;border-radius:4px;font-weight:600;cursor:pointer\">&#x2B06; Upload &amp; Reboot</button>"
"<span id=\"ota-status\" style=\"font-size:0.8rem;color:#aaa\">Ready</span>"
"</div>"
"</div>"
"<div id=\"tip\"></div>"
"<script>"
"const MAX_PTS=300;let pts=[];"
"const cR=document.getElementById('c-rpm'),xR=cR.getContext('2d');"
"const cP=document.getElementById('c-pwr'),xP=cP.getContext('2d');"
"const cC=document.getElementById('c-curve'),xC=cC.getContext('2d');"
"const tip=document.getElementById('tip');"
"let hoverIdx=-1;"
"function resize(){cR.width=cR.clientWidth*window.devicePixelRatio||1;cR.height=cR.clientHeight*window.devicePixelRatio||1;cP.width=cP.clientWidth*window.devicePixelRatio||1;cP.height=cP.clientHeight*window.devicePixelRatio||1;cC.width=cC.clientWidth*window.devicePixelRatio||1;cC.height=cC.clientHeight*window.devicePixelRatio||1;render();drawCurve(-1);}"
"window.addEventListener('resize',resize);"
"function handleMove(e,c){"
"const r=c.getBoundingClientRect();"
"const x=(e.clientX-r.left)/r.width;"
"if(pts.length>1){"
"hoverIdx=Math.max(0,Math.min(pts.length-1,Math.round(x*(pts.length-1))));"
"tip.style.display='block';"
"tip.style.left=(e.clientX+14)+'px';"
"tip.style.top=(e.clientY+14)+'px';"
"const p=pts[hoverIdx];"
"tip.innerHTML='<b>'+(p.time||'Sample #'+p.id)+'</b><br>RPM: '+p.rpm+'<br>Bus: '+p.volt+' V<br>Current: '+p.curr+' mA';"
"render();"
"}}"
"function handleLeave(){hoverIdx=-1;tip.style.display='none';render();}"
"[cR,cP].forEach(c=>{"
"c.addEventListener('mousemove',e=>handleMove(e,c));"
"c.addEventListener('mouseleave',handleLeave);"
"c.addEventListener('touchmove',e=>{if(e.touches.length>0)handleMove(e.touches[0],c);},{passive:true});"
"c.addEventListener('touchend',handleLeave);"
"});"
"function drawGrid(ctx,w,h){ctx.strokeStyle='#262626';ctx.lineWidth=1;ctx.beginPath();for(let y=h*0.25;y<h;y+=h*0.25){ctx.moveTo(0,y);ctx.lineTo(w,y);}ctx.stroke();}"
"function render(){"
"const wR=cR.width,hR=cR.height,wP=cP.width,hP=cP.height;"
"xR.clearRect(0,0,wR,hR);xP.clearRect(0,0,wP,hP);"
"drawGrid(xR,wR,hR);drawGrid(xP,wP,hP);"
"if(pts.length<2)return;"
"let maxR=" STRINGIFY(CONFIG_APP_MAX_FG_RPM) ";pts.forEach(p=>{if(p.rpm>maxR)maxR=p.rpm;});"
"xR.fillStyle='#666';xR.font=(9*window.devicePixelRatio)+'px sans-serif';"
"xR.fillText(maxR+' RPM',6,12*window.devicePixelRatio);"
"xR.fillText('0 RPM',6,hR-4);"
"xR.strokeStyle='#4fc3f7';xR.lineWidth=2*window.devicePixelRatio;xR.beginPath();"
"pts.forEach((p,i)=>{const x=(i/(pts.length-1))*wR;const y=hR-(Math.min(p.rpm,maxR)/maxR)*hR;if(i===0)xR.moveTo(x,y);else xR.lineTo(x,y);});xR.stroke();"
"let maxV=15,minI=0,maxI=" STRINGIFY(APP_MAX_CURRENT_MA) ";pts.forEach(p=>{if(p.volt>maxV)maxV=p.volt;if(p.curr>maxI)maxI=p.curr;if(p.curr<minI)minI=p.curr;});"
"const spanI=(maxI-minI)||1;"
"xP.fillStyle='#81c784';xP.font=(9*window.devicePixelRatio)+'px sans-serif';xP.fillText(maxV+' V',6,12*window.devicePixelRatio);"
"xP.fillStyle='#ffb74d';xP.fillText(maxI+' mA',wP-(55*window.devicePixelRatio),12*window.devicePixelRatio);"
"if(minI<0){xP.fillText(minI+' mA',wP-(55*window.devicePixelRatio),hP-4);const y0=hP-((0-minI)/spanI)*hP;xP.strokeStyle='#ffb74d44';xP.lineWidth=1;xP.setLineDash([2,2]);xP.beginPath();xP.moveTo(0,y0);xP.lineTo(wP,y0);xP.stroke();xP.setLineDash([]);}"
"xP.strokeStyle='#81c784';xP.lineWidth=2*window.devicePixelRatio;xP.beginPath();"
"pts.forEach((p,i)=>{const x=(i/(pts.length-1))*wP;const y=hP-(p.volt/maxV)*hP;if(i===0)xP.moveTo(x,y);else xP.lineTo(x,y);});xP.stroke();"
"xP.strokeStyle='#ffb74d';xP.lineWidth=2*window.devicePixelRatio;xP.beginPath();"
"pts.forEach((p,i)=>{const x=(i/(pts.length-1))*wP;const y=hP-((p.curr-minI)/spanI)*hP;if(i===0)xP.moveTo(x,y);else xP.lineTo(x,y);});xP.stroke();"
"const maxR_p=(typeof calData!=='undefined'&&calData&&calData.max_rpm_103_ceil)?calData.max_rpm_103_ceil:" STRINGIFY(CONFIG_APP_MAX_FG_RPM) ";"
"xP.strokeStyle='#4fc3f7';xP.lineWidth=2*window.devicePixelRatio;xP.beginPath();"
"pts.forEach((p,i)=>{const x=(i/(pts.length-1))*wP;const y=hP-(p.rpm/maxR_p)*hP;if(i===0)xP.moveTo(x,y);else xP.lineTo(x,y);});xP.stroke();"
"xP.fillStyle='#4fc3f7';xP.font=(10*window.devicePixelRatio)+'px sans-serif';xP.fillText(maxR_p+' RPM',wP-65*window.devicePixelRatio,12*window.devicePixelRatio);xP.fillText('0 RPM',wP-45*window.devicePixelRatio,hP-4*window.devicePixelRatio);"
"if(hoverIdx>=0&&hoverIdx<pts.length){"
"const xR_c=(hoverIdx/(pts.length-1))*wR;"
"const xP_c=(hoverIdx/(pts.length-1))*wP;"
"[xR,xP].forEach((ctx,idx)=>{const x=(idx===0)?xR_c:xP_c;const h=(idx===0)?hR:hP;"
"ctx.strokeStyle='#ffffff66';ctx.lineWidth=1;ctx.setLineDash([4,4]);ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke();ctx.setLineDash([]);});"
"}}"
"const secIds=['t-low','t-up','t-high','t-drop'];"
"const pwmIds=['p-low','p-high'];"
"secIds.forEach(id=>{"
"const el=document.getElementById(id);"
"el.addEventListener('input',()=>{"
"let v=parseInt(el.value);if(isNaN(v)||v<0)el.value=0;else if(v>32768)el.value=32768;"
"drawCurve(-1);saveConfig();"
"});});"
"pwmIds.forEach(id=>{"
"const el=document.getElementById(id);"
"el.addEventListener('input',()=>{"
"let v=parseInt(el.value);if(isNaN(v)||v<0)el.value=0;else if(v>100)el.value=100;"
"drawCurve(-1);saveConfig();"
"});});"
"let saveTimer=null;"
"function saveConfig(){"
"if(saveTimer)clearTimeout(saveTimer);"
"saveTimer=setTimeout(()=>{"
"const t1=parseInt(document.getElementById('t-low').value)||0;"
"const t2=parseInt(document.getElementById('t-up').value)||0;"
"const t3=parseInt(document.getElementById('t-high').value)||0;"
"const t4=parseInt(document.getElementById('t-drop').value)||0;"
"const pL=parseInt(document.getElementById('p-low').value)||0;"
"const pH=parseInt(document.getElementById('p-high').value)||0;"
"fetch('/api/profile/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'t_low='+t1+'&p_low='+pL+'&t_up='+t2+'&t_high='+t3+'&p_high='+pH+'&t_drop='+t4}).catch(e=>{});"
"},300);"
"}"
"function drawCurve(curSec){"
"const w=cC.width,h=cC.height;"
"xC.clearRect(0,0,w,h);drawGrid(xC,w,h);"
"const t1=parseInt(document.getElementById('t-low').value)||0;"
"const t2=parseInt(document.getElementById('t-up').value)||0;"
"const t3=parseInt(document.getElementById('t-high').value)||0;"
"const t4=parseInt(document.getElementById('t-drop').value)||0;"
"const pL=parseInt(document.getElementById('p-low').value)||0;"
"const pH=parseInt(document.getElementById('p-high').value)||0;"
"const total=t1+t2+t3+t4;"
"if(total<=0){xC.fillStyle='#666';xC.font='11px sans-serif';xC.fillText('Set durations > 0s to view curve',10,h/2);return;}"
"const toX=s=>(s/total)*(w-50)+35;"
"const toY=p=>h-16-(p/100)*(h-32);"
"const x0=toX(0),x1=toX(t1),x2=toX(t1+t2),x3=toX(t1+t2+t3),x4=toX(total);"
"const yL=toY(pL),yH=toY(pH);"
"xC.strokeStyle='#ffffff22';xC.lineWidth=1;xC.setLineDash([3,3]);"
"[x1,x2,x3].forEach(x=>{xC.beginPath();xC.moveTo(x,6);xC.lineTo(x,h-16);xC.stroke();});"
"xC.setLineDash([]);"
"xC.fillStyle='#888';xC.font=(10*window.devicePixelRatio)+'px sans-serif';"
"if(t1>0)xC.fillText('Low ('+pL+'%)',x0+4,16);"
"if(t2>0)xC.fillText('Ramp Up',x1+4,16);"
"if(t3>0)xC.fillText('High ('+pH+'%)',x2+4,16);"
"if(t4>0)xC.fillText('Drop',x3+4,16);"
"xC.fillStyle='#555';xC.fillText('100%',4,toY(100)+4);xC.fillText('0%',12,toY(0)+4);"
"const grad=xC.createLinearGradient(0,0,0,h);"
"grad.addColorStop(0,'#00e5ff55');grad.addColorStop(1,'#00e5ff05');"
"xC.fillStyle=grad;xC.beginPath();xC.moveTo(x0,toY(0));"
"xC.lineTo(x0,yL);xC.lineTo(x1,yL);xC.lineTo(x2,yH);xC.lineTo(x3,yH);xC.lineTo(x4,yL);xC.lineTo(x4,toY(0));"
"xC.closePath();xC.fill();"
"xC.strokeStyle='#00e5ff';xC.lineWidth=2.5*window.devicePixelRatio;"
"xC.beginPath();xC.moveTo(x0,yL);xC.lineTo(x1,yL);xC.lineTo(x2,yH);xC.lineTo(x3,yH);xC.lineTo(x4,yL);xC.stroke();"
"if(curSec>=0&&curSec<=total){"
"const cx=toX(curSec);"
"let cp=pL;"
"if(curSec<=t1)cp=pL;"
"else if(curSec<=t1+t2)cp=pL+(pH-pL)*(t2>0?(curSec-t1)/t2:1);"
"else if(curSec<=t1+t2+t3)cp=pH;"
"else cp=pH-(pH-pL)*(t4>0?(curSec-t1-t2-t3)/t4:1);"
"const cy=toY(cp);"
"xC.strokeStyle='#ff5252';xC.lineWidth=1.5;xC.setLineDash([2,2]);"
"xC.beginPath();xC.moveTo(cx,6);xC.lineTo(cx,h-16);xC.stroke();xC.setLineDash([]);"
"xC.fillStyle='#ff5252';xC.beginPath();xC.arc(cx,cy,5*window.devicePixelRatio,0,Math.PI*2);xC.fill();"
"xC.fillStyle='#fff';xC.fillText(Math.round(cp)+'% ('+curSec+'s)',cx+6,cy-4);"
"}}"
"let isMotorRunning=false;"
"function updateStartStopButtons(running){"
"isMotorRunning=running;"
"const b1=document.getElementById('btn-toggle-run');if(b1){b1.innerHTML=running?'&#x23F9; Stop (0%)':'&#x25B6; Start';b1.style.background=running?'#c62828':'#2e7d32';}"
"}"
"function toggleProfile(){if(isMotorRunning)stopProfile();else startProfile();}"
"function startProfile(){"
"fetch('/api/profile/start',{method:'POST'}).then(r=>r.json()).then(j=>{"
"updateStartStopButtons(true);"
"}).catch(e=>{});"
"}"
"function stopProfile(){"
"fetch('/api/profile/stop',{method:'POST'}).then(r=>r.json()).then(j=>{"
"updateStartStopButtons(false);"
"drawCurve(-1);"
"}).catch(e=>{});"
"}"
"resize();"
"fetch('/api/profile/config').then(r=>r.json()).then(cfg=>{"
"if(cfg.t_low!==undefined){"
"document.getElementById('t-low').value=cfg.t_low;"
"document.getElementById('p-low').value=cfg.p_low;"
"document.getElementById('t-up').value=cfg.t_up;"
"document.getElementById('t-high').value=cfg.t_high;"
"document.getElementById('p-high').value=cfg.p_high;"
"document.getElementById('t-drop').value=cfg.t_drop;"
"drawCurve(-1);"
"}"
"}).catch(e=>{});"
"const evt=new EventSource('/events');"
"evt.onmessage=e=>{"
"try{"
"const d=JSON.parse(e.data);"
"pts.push(d);"
"if(pts.length>MAX_PTS)pts.shift();"
"const lp=pts[pts.length-1];"
"window.lastLive={pwm:d.cl_ok?d.pwm:(lp.pwm||0),rpm:d.cl_ok?d.cl_rpm:(lp.rpm||0),pwr:d.cl_ok?d.cl_pwr:Math.round((lp.volt||0)*Math.max(0,lp.curr||0))};"
"const de=document.getElementById('cl-diff');if(de){if(d.cl_ok){const fp=d.cl_dp/10,fr=d.cl_dr/10;de.innerText='| Live Diff: Power '+(fp>=0?'+':'')+fp.toFixed(1)+'% | RPM '+(fr>=0?'+':'')+fr.toFixed(1)+'% | Power '+d.cl_pwr+'/'+d.cl_bpwr+' mW | RPM '+d.cl_rpm+'/'+d.cl_brpm+' (live/air)';}else{de.innerText='| Live Diff: n/a';}}"
"if(typeof drawCalChart==='function')drawCalChart();"
"if(typeof drawStageTimeline==='function')drawStageTimeline(d.stage>0?d.prof_sec:-1);"
"const sI=(id,v)=>{const el=document.getElementById(id);if(el&&v!==undefined)el.innerText=v;};"
"sI('v-rpm',d.rpm);"
"sI('v-volt',d.volt);"
"sI('v-curr',d.curr);"
"sI('v-pwm',d.pwm);"
"if(d.stage!==undefined){"
"const stNames=['Idle','Settle / Testing','Increasing','Holding Steady','Decreasing'];"
"const stColors=['#aaa','#4fc3f7','#81c784','#ffb74d','#ef5350'];"
"const sName=stNames[d.stage]||('Stage '+d.stage);"
"const elS=document.getElementById('v-stage');"
"if(elS){elS.innerText=sName;elS.style.color=stColors[d.stage]||'#fff';}"
"if(d.stage>0){"
"updateStartStopButtons(true);"
"sI('v-sec',(d.prof_sec||0)+'s');"
"sI('v-tot','/ '+(d.prof_tot||0)+' s');"
"const ps=document.getElementById('prof-status');if(ps)ps.innerHTML='<b style=\"color:'+(stColors[d.stage]||'#81c784')+'\">Loop Active &bull; '+sName+' ('+d.pwm+'% PWM) &bull; '+(d.prof_sec||0)+'s / '+(d.prof_tot||0)+'s</b>';"
"if(typeof drawCurve==='function')drawCurve(d.prof_sec);"
"}else{"
"updateStartStopButtons(false);"
"sI('v-sec','--');"
"sI('v-tot','/ -- s');"
"const ps=document.getElementById('prof-status');if(ps)ps.innerText='Status: Idle ('+d.pwm+'% PWM)';"
"if(typeof drawCurve==='function')drawCurve(-1);"
"}"
"}"
"if(d.clients!==undefined)document.getElementById('badge-sse').innerText='SSE: '+d.clients+' Client'+(d.clients===1?'':'s');"
"if(d.ntp!==undefined){const nb=document.getElementById('badge-ntp');if(d.ntp){nb.className='badge ok';nb.innerText='NTP: Synced';}else{nb.className='badge';nb.innerText='NTP: Syncing...';}}"
"render();"
"}catch(err){}"
"};"
"evt.onerror=()=>{document.getElementById('badge-sse').className='badge err';document.getElementById('badge-sse').innerText='SSE: Reconnecting...';};"
"evt.onopen=()=>{document.getElementById('badge-sse').className='badge ok';};"
"function loadCsvList(manual){"
"const btn=document.getElementById('btn-refresh');"
"if(manual&&btn){btn.innerText='Refreshing...';btn.disabled=true;}"
"fetch('/api/csv/list').then(r=>r.json()).then(files=>{"
"const dl=document.getElementById('csv-select'),cl=document.getElementById('clean-select');"
"if(!dl||!cl)return;"
"const curDl=dl.value,curCl=cl.value;"
"dl.innerHTML='';cl.innerHTML='<option value=\"\">Select log...</option>';"
"if(!files||files.length===0){dl.innerHTML='<option value=\"\">No logs found</option>';return;}"
"files.forEach(f=>{"
"const sz=f.size>1048576?(f.size/1048576).toFixed(1)+' MB':(f.size<1024?f.size+' B':Math.round(f.size/1024)+' KB');"
"const o1=document.createElement('option');o1.value=f.name;"
"o1.textContent=f.name+' ('+sz+')'+(f.is_today?' [Today]':'');"
"if(curDl?f.name===curDl:f.is_today)o1.selected=true;dl.appendChild(o1);"
"const fnLower=f.name.toLowerCase();"
"if(fnLower!=='air_cal.csv'&&fnLower!=='water_cal.csv'){"
"const o2=document.createElement('option');o2.value=f.name;"
"o2.textContent=f.name+' ('+sz+')'+(f.is_today?' [Today: Recreate]':'');"
"if(f.name===curCl)o2.selected=true;cl.appendChild(o2);"
"}"
"});"
"}).catch(e=>{}).finally(()=>{"
"if(btn){btn.innerHTML='&#x21BB; Refresh';btn.disabled=false;}"
"});"
"}"
"function downloadSelectedCsv(){"
"const s=document.getElementById('csv-select');"
"const fn=s&&s.value?s.value:'';"
"const url=fn?('/download?file='+encodeURIComponent(fn)):'/api/download/csv';"
"const a=document.createElement('a');"
"a.href=url;"
"if(fn)a.download=fn;"
"a.style.display='none';"
"document.body.appendChild(a);"
"a.click();"
"setTimeout(()=>document.body.removeChild(a),1000);"
"}"
"function deleteSelectedCsv(){"
"const s=document.getElementById('clean-select');if(!s||!s.value){alert('Select a log file to delete');return;}"
"const fn=s.value;"
"if(!confirm('Delete '+fn+'?\\n(If today\\'s log, it will be cleared & recreated)'))return;"
"fetch('/api/csv/delete',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'file='+encodeURIComponent(fn)})"
".then(r=>r.json()).then(j=>{alert('File '+(j.recreated?'cleared & recreated':'deleted'));loadCsvList();}).catch(e=>{alert('Error deleting');});"
"}"
"function confirmReboot(){"
"if(!confirm('Reboot ESP32 controller?'))return;"
"fetch('/api/reboot',{method:'POST'}).catch(e=>{});"
"document.body.innerHTML='<div style=\"font-family:sans-serif;background:#121212;color:#fff;display:flex;flex-direction:column;align-items:center;justify-content:center;height:100vh;margin:0\"><h2 style=\"color:#ffb74d\">&#x1F504; Rebooting Controller...</h2><p style=\"color:#aaa\">Reconnecting to dashboard in <span id=\"cd\">5</span>s</p></div>';"
"let cnt=5;const tm=setInterval(()=>{cnt--;const el=document.getElementById('cd');if(el)el.innerText=cnt;if(cnt<=0){clearInterval(tm);window.location.reload();}},1000);"
"}"
"function uploadOta(){"
"const fi=document.getElementById('ota-file'),st=document.getElementById('ota-status'),btn=document.getElementById('btn-ota');"
"if(!fi||!fi.files||fi.files.length===0){alert('Select a zephyr.signed.bin file first');return;}"
"const f=fi.files[0];"
"if(!confirm('Flash '+f.name+' ('+Math.round(f.size/1024)+' KB) and reboot?'))return;"
"btn.disabled=true;st.style.color='#ffb74d';st.innerText='Uploading 0%...';"
"const xhr=new XMLHttpRequest();"
"xhr.open('POST','/api/ota',true);"
"xhr.upload.onprogress=e=>{if(e.lengthComputable)st.innerText='Uploading '+Math.round(e.loaded*100/e.total)+'% ('+Math.round(e.loaded/1024)+' KB)...';};"
"xhr.onload=()=>{btn.disabled=false;if(xhr.status===200){st.style.color='#81c784';st.innerText='OTA complete! Rebooting into new firmware...';"
"setTimeout(()=>{document.body.innerHTML='<div style=\"font-family:sans-serif;background:#121212;color:#fff;display:flex;flex-direction:column;align-items:center;justify-content:center;height:100vh;margin:0\"><h2 style=\"color:#81c784\">&#x2705; OTA Complete &bull; Rebooting...</h2><p style=\"color:#aaa\">MCUboot swapping image, reconnecting in <span id=\"cd\">12</span>s</p></div>';"
"let cnt=12;const tm=setInterval(()=>{cnt--;const el=document.getElementById('cd');if(el)el.innerText=cnt;if(cnt<=0){clearInterval(tm);window.location.reload();}},1000);},400);"
"}else{st.style.color='#ef9a9a';st.innerText='OTA failed: '+xhr.status+' '+xhr.responseText;}};"
"xhr.onerror=()=>{btn.disabled=false;st.style.color='#ef9a9a';st.innerText='OTA upload error';};"
"xhr.send(f);"
"}"
"loadCsvList();"
"(function(){"
"const card=document.createElement('div');card.className='box';"
"card.innerHTML='<div class=\"box-title\">Air/Water Calibration &amp; Closed-Loop Control</div>'"
"+'<div style=\"display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:10px\">'"
"+'<button class=\"btn\" onclick=\"startAirCal()\">Run Air Cal (Format SD)</button>'"
"+'<button class=\"btn\" style=\"background:#0288d1\" onclick=\"startWaterCal()\">Run Water Cal (Optional)</button>'"
"+'<span id=\"cl-badge\" class=\"badge\">Air Cal: --</span>'"
"+'<span id=\"water-badge\" class=\"badge\">Water Cal: --</span>'"
"+'<span id=\"cal-stat\" style=\"color:#aaa;font-size:13px\">Loading...</span>'"
"+'<span id=\"cl-diff\" style=\"color:#4fc3f7;font-size:13px;font-weight:bold\"></span></div>'"
"+'<canvas id=\"stageTimeline\" width=\"1280\" height=\"72\" style=\"width:100%;height:72px;background:#1a1a1a;border-radius:6px;margin-bottom:10px\"></canvas>'"
"+'<canvas id=\"calChart\" width=\"1280\" height=\"800\" style=\"width:100%;height:620px;background:#1a1a1a;border-radius:6px;margin-bottom:10px\"></canvas>'"
"+'<div style=\"display:grid;grid-template-columns:repeat(6,1fr);gap:8px;font-size:12px\">'"
"+'<style>.cl-in{width:100%;box-sizing:border-box;margin-top:2px;}</style>'"
"+'<label>Start PWM %<input class=\"cl-in\" id=\"cl-spwm\" type=\"number\" min=\"10\" max=\"100\"></label>'"
"+'<label>Lower Speed Clip %<input class=\"cl-in\" id=\"cl-clip\" type=\"number\" min=\"0\" max=\"100\"></label>'"
"+'<label>Check seconds<input class=\"cl-in\" id=\"cl-csec\" type=\"number\" min=\"1\" max=\"60\"></label>'"
"+'<label>Gain Down %<input class=\"cl-in\" id=\"cl-gdn\" type=\"number\" min=\"1\" max=\"50\"></label>'"
"+'<label>Down Thresh %<input class=\"cl-in\" id=\"cl-dth\" type=\"number\"></label>'"
"+'<label>RPM Shift %<input class=\"cl-in\" id=\"cl-rsh\" type=\"number\" min=\"-50\" max=\"50\"></label>'"
"+'<label>Power Shift %<input class=\"cl-in\" id=\"cl-psh\" type=\"number\" min=\"-50\" max=\"50\"></label>'"
"+'<label>RPM Drop %<input class=\"cl-in\" id=\"cl-rdp\" type=\"number\" min=\"0\" max=\"50\"></label>'"
"+'<label>Dead Detect (s)<input class=\"cl-in\" id=\"cl-ddet\" type=\"number\" min=\"0\" max=\"300\"></label>'"
"+'<label>Stage Total (s)<input class=\"cl-in\" id=\"cl-stot\" type=\"number\" min=\"1\" max=\"3600\"></label>'"
"+'<label>Cutoff (s)<input class=\"cl-in\" id=\"cl-scut\" type=\"number\" min=\"1\" max=\"3600\"></label>'"
"+'</div><button class=\"btn\" style=\"margin-top:8px\" onclick=\"saveCL()\">Apply Closed-Loop</button>';"
"document.querySelectorAll('.box').forEach(b=>{const t=b.querySelector('.box-title');if(t&&(t.textContent.includes('4-Stage PWM')||t.textContent.includes('Motor RPM History')))b.style.display='none';if(t&&t.textContent.includes('Voltage'))t.innerHTML='Voltage, Current &amp; Motor RPM History (Dual Y-Axis)';});"
"document.body.appendChild(card);"
"})();"
"let calData=null;"
"function startAirCal(){if(!confirm('Format SD card and run air calibration (Start PWM -> 10%)?'))return;fetch('/api/cal_start?type=air').then(()=>pollCal());}"
"function startWaterCal(){if(!confirm('Run water calibration (Start PWM -> 10%) without formatting SD?'))return;fetch('/api/cal_start?type=water').then(()=>pollCal());}"
"function saveCL(){"
"const ddet=parseInt(document.getElementById('cl-ddet').value)||0;"
"const scut=parseInt(document.getElementById('cl-scut').value)||1;"
"let stot=parseInt(document.getElementById('cl-stot').value)||1;"
"if(stot<scut+ddet){stot=scut+ddet;document.getElementById('cl-stot').value=stot;}"
"const q='start_pwm_pct='+document.getElementById('cl-spwm').value"
"+'&lower_clip_pct='+document.getElementById('cl-clip').value"
"+'&check_sec='+document.getElementById('cl-csec').value"
"+'&gain_down_pct='+document.getElementById('cl-gdn').value"
"+'&dn_thresh_pct='+document.getElementById('cl-dth').value"
"+'&cal_rpm_shift_pct='+document.getElementById('cl-rsh').value"
"+'&cal_pwr_shift_pct='+document.getElementById('cl-psh').value"
"+'&rpm_drop_pct='+document.getElementById('cl-rdp').value"
"+'&dead_detect_sec='+ddet"
"+'&stage_total_sec='+stot"
"+'&cutoff_sec='+scut;"
"fetch('/api/closed_loop?'+q).then(()=>pollCal());"
"}"
"let lastProfSec=-1;"
"function drawStageTimeline(curSec){"
"if(curSec!==undefined)lastProfSec=curSec;"
"const c=document.getElementById('stageTimeline');if(!c||!calData||!calData.cl)return;"
"const ctx=c.getContext('2d');const W=c.width,H=c.height;"
"ctx.clearRect(0,0,W,H);ctx.fillStyle='#1a1a1a';ctx.fillRect(0,0,W,H);"
"const cl=calData.cl,tot=Math.max(1,cl.stage_total_sec||90),dd=Math.max(0,cl.dead_detect_sec||0),cut=Math.max(0,cl.cutoff_sec||0);"
"const cutAt=Math.min(tot,dd+cut),pad=24,bw=W-pad*2,y0=28,bh=24;"
"const x0=pad,x1=pad+(dd/tot)*bw,x2=pad+(cutAt/tot)*bw,x3=pad+bw;"
"ctx.fillStyle='#ccc';ctx.font='bold 12px sans-serif';ctx.textAlign='center';"
"ctx.fillText('Stage Total: '+tot+'s',pad+bw/2,18);"
"if(dd>0){ctx.fillStyle='rgba(79,195,247,0.35)';ctx.fillRect(x0,y0,x1-x0,bh);ctx.strokeStyle='#4fc3f7';ctx.strokeRect(x0,y0,x1-x0,bh);ctx.fillStyle='#4fc3f7';ctx.fillText('Dead Detect ('+dd+'s)',(x0+x1)/2,y0+16);}"
"if(cutAt>dd){ctx.fillStyle='rgba(129,199,132,0.35)';ctx.fillRect(x1,y0,x2-x1,bh);ctx.strokeStyle='#81c784';ctx.strokeRect(x1,y0,x2-x1,bh);ctx.fillStyle='#81c784';ctx.fillText('Active / Cutoff ('+cut+'s)',(x1+x2)/2,y0+16);}"
"if(tot>cutAt){ctx.fillStyle='rgba(239,83,80,0.3)';ctx.fillRect(x2,y0,x3-x2,bh);ctx.strokeStyle='#ef5350';ctx.strokeRect(x2,y0,x3-x2,bh);ctx.fillStyle='#ef5350';ctx.fillText('Off ('+(tot-cutAt)+'s)',(x2+x3)/2,y0+16);}"
"ctx.fillStyle='#888';ctx.font='11px sans-serif';ctx.textAlign='left';ctx.fillText('0s',x0,H-5);"
"if(dd>0){ctx.textAlign='center';ctx.fillText(dd+'s',x1,H-5);}"
"if(cutAt>dd&&cutAt<tot){ctx.textAlign='center';ctx.fillText(cutAt+'s',x2,H-5);}"
"ctx.textAlign='right';ctx.fillText(tot+'s',x3,H-5);"
"if(lastProfSec>=0&&lastProfSec<=tot){const xc=pad+(lastProfSec/tot)*bw;ctx.strokeStyle='#ffeb3b';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(xc,y0-4);ctx.lineTo(xc,y0+bh+4);ctx.stroke();ctx.lineWidth=1;}"
"ctx.textAlign='left';"
"}"
"function drawCalChart(){"
"const c=document.getElementById('calChart');if(!c||!calData)return;const ctx=c.getContext('2d');const W=c.width,H=c.height;"
"ctx.clearRect(0,0,W,H);ctx.fillStyle='#1a1a1a';ctx.fillRect(0,0,W,H);"
"const pts=calData.points||[];if(pts.length<2)return;"
"const maxR=calData.max_rpm_103_ceil||5500;let maxP=100;"
"pts.forEach(p=>{if((p.pwr||0)>maxP)maxP=p.pwr;if((p.wpwr||0)>maxP)maxP=p.wpwr;});maxP=Math.ceil(maxP*1.2);"
"const px=pwm=>40+(pwm/100)*(W-80),pyR=r=>H-25-(r/maxR)*(H-45),pyP=p=>H-25-(p/maxP)*(H-45);"
"/* Water Drifting Range Shading if water cal exists */"
"if(calData.water_valid){"
"ctx.fillStyle='rgba(3,169,244,0.12)';"
"ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyR(p.rpm||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});"
"for(let i=pts.length-1;i>=0;i--){const p=pts[i];ctx.lineTo(px(p.pwm),pyR(p.wrpm||p.rpm||0));}"
"ctx.closePath();ctx.fill();"
"ctx.fillStyle='rgba(255,152,0,0.12)';"
"ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyP(p.pwr||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});"
"for(let i=pts.length-1;i>=0;i--){const p=pts[i];ctx.lineTo(px(p.pwm),pyP(p.wpwr||p.pwr||0));}"
"ctx.closePath();ctx.fill();"
"/* Water Curves */"
"ctx.strokeStyle='#0288d1';ctx.lineWidth=1.5;ctx.setLineDash([4,2]);ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyR(p.wrpm||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();ctx.setLineDash([]);"
"ctx.strokeStyle='#f57c00';ctx.lineWidth=1.5;ctx.setLineDash([4,2]);ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyP(p.wpwr||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();ctx.setLineDash([]);"
"}"
"/* Air Curves */"
"ctx.strokeStyle='#4fc3f7';ctx.lineWidth=2;ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyR(p.rpm||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();"
"ctx.strokeStyle='#ffb74d';ctx.lineWidth=2;ctx.beginPath();"
"pts.forEach((p,i)=>{const x=px(p.pwm),y=pyP(p.pwr||0);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();"
"/* Down Threshold Curve */"
"const cl=calData.cl||{};const dth=cl.dn_thresh_pct||25;"
"ctx.strokeStyle='#e53935';ctx.lineWidth=1.5;ctx.setLineDash([3,3]);ctx.beginPath();"
"pts.forEach((p,i)=>{"
"let pdnTh=0;"
"if(calData.water_valid&&typeof p.wpwr!=='undefined'){"
"const bp=p.pwr||0,wp=p.wpwr||0;"
"pdnTh=bp+((wp-bp)*dth)/100;"
"}else{"
"const effDn=Math.max(1,(dth*p.pwm+50)/100);"
"pdnTh=(p.pwr||0)*(1+effDn/100);"
"}"
"const x=px(p.pwm),y=pyP(pdnTh);"
"if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);"
"});ctx.stroke();ctx.setLineDash([]);"
"ctx.font='11px sans-serif';ctx.fillStyle='#4fc3f7';ctx.fillText('\u2022 Air RPM',px(10),18);"
"ctx.fillStyle='#ffb74d';ctx.fillText('\u2022 Air Power (mW)',px(28),18);"
"if(calData.water_valid){ctx.fillStyle='#0288d1';ctx.fillText('--- Water RPM',px(48),18);ctx.fillStyle='#f57c00';ctx.fillText('--- Water Power',px(66),18);}"
"ctx.fillStyle='#e53935';ctx.fillText('--- Decrease Thresh',px(82),18);"
"if(typeof pts!=='undefined'&&window.lastLive){const lp=window.lastLive;ctx.fillStyle='#66bb6a';ctx.beginPath();ctx.arc(px(lp.pwm),pyR(lp.rpm),5,0,Math.PI*2);ctx.fill();ctx.fillStyle='#ef5350';ctx.beginPath();ctx.arc(px(lp.pwm),pyP(lp.pwr),5,0,Math.PI*2);ctx.fill();}"
"}"
"function applyCalData(d){"
"calData=d;"
"const st=document.getElementById('cal-stat');"
"const cb=document.getElementById('cl-badge');"
"if(cb){cb.className=d.valid?'badge ok':'badge';cb.innerText=d.valid?'Air Cal: Loaded':'Air Cal: Needed';}"
"const wb=document.getElementById('water-badge');"
"if(wb){wb.className=d.water_valid?'badge ok':'badge';wb.innerText=d.water_valid?'Water Cal: Loaded':'Water Cal: None';}"
"let statTxt='';"
"if(d.active)statTxt='Air Calibrating step '+(d.step+1)+'/'+d.total_steps+' (Ramp DOWN)...';"
"else if(d.water_active)statTxt='Water Calibrating step '+(d.step+1)+'/'+d.total_steps+' (Ramp DOWN)...';"
"else if(d.valid)statTxt='Air Cal Loaded (Max: '+d.max_rpm_103_ceil+' RPM)'+(d.water_valid?' + Water Cal Loaded':'');"
"else statTxt='Not calibrated';"
"if(st)st.innerText=statTxt;"
"if(d.cl&&!document.activeElement.id.startsWith('cl-')){"
"document.getElementById('cl-spwm').value=d.cl.start_pwm_pct;"
"document.getElementById('cl-clip').value=d.cl.lower_clip_pct;"
"document.getElementById('cl-csec').value=d.cl.check_sec;"
"document.getElementById('cl-gdn').value=d.cl.gain_down_pct;"
"document.getElementById('cl-dth').value=d.cl.dn_thresh_pct;"
"document.getElementById('cl-rsh').value=d.cl.cal_rpm_shift_pct;"
"document.getElementById('cl-psh').value=d.cl.cal_pwr_shift_pct;"
"document.getElementById('cl-rdp').value=d.cl.rpm_drop_pct;"
"document.getElementById('cl-ddet').value=d.cl.dead_detect_sec!==undefined?d.cl.dead_detect_sec:5;"
"document.getElementById('cl-stot').value=d.cl.stage_total_sec;"
"document.getElementById('cl-scut').value=d.cl.cutoff_sec;"
"}"
"drawCalChart();"
"drawStageTimeline();"
"}"
"function pollCal(){fetch('/api/cal_data').then(r=>r.json()).then(applyCalData).catch(()=>{});}"
"if(typeof evt!=='undefined')evt.addEventListener('cal',e=>{try{applyCalData(JSON.parse(e.data));}catch(err){}});"
"pollCal();"
"</script></body></html>";

static int get_query_param_int(const char *req, const char *param, int default_val)
{
	char needle[32];
	snprintf(needle, sizeof(needle), "%s=", param);
	size_t nlen = strlen(needle);

	const char *search_start = strstr(req, "\r\n\r\n");
	const char *query_start = strchr(req, '?');
	const char *scan = req;
	if (query_start && (!search_start || query_start < search_start)) {
		scan = query_start + 1;
	} else if (search_start) {
		scan = search_start + 4;
	}

	const char *p = strstr(scan, needle);
	while (p) {
		if (p == scan || p[-1] == '&' || p[-1] == '?' || p[-1] == '\n' || p[-1] == '\r') {
			p += nlen;
			if ((*p >= '0' && *p <= '9') || *p == '-') {
				return atoi(p);
			}
			return default_val;
		}
		p = strstr(p + 1, needle);
	}
	return default_val;
}

static bool get_query_param_str(const char *req, const char *param, char *out_buf, size_t out_size)
{
	char needle[32];
	snprintf(needle, sizeof(needle), "%s=", param);
	const char *p = strstr(req, needle);
	if (!p) {
		return false;
	}
	p += strlen(needle);
	size_t idx = 0;
	while (*p && *p != '&' && *p != ' ' && *p != '\r' && *p != '\n' && idx + 1 < out_size) {
		out_buf[idx++] = *p++;
	}
	out_buf[idx] = '\0';
	return (idx > 0);
}

/* ========================================================================= */
/* Wi-Fi Management, Diagnostics & Auto-Reconnect Supervisor                */
/* ========================================================================= */
static struct net_mgmt_event_callback wifi_mgmt_cb;
static struct net_mgmt_event_callback ipv4_mgmt_cb;
static uint32_t wifi_attempt_count = 0;
static volatile bool wifi_connecting = false;
static int64_t last_connect_start_ms = 0;
static int64_t last_reconnect_attempt = 0;

static void trigger_wifi_connect(void)
{
	struct net_if *iface = net_if_get_default();
	if (!iface) {
		printk("[Wi-Fi] ERROR: No default network interface found!\n");
		return;
	}

	/* Guard: Never invoke connect if already connected or if a connection is actively in flight */
	if (wifi_connected || wifi_connecting) {
		return;
	}

	wifi_attempt_count++;
	wifi_connecting = true;
	last_connect_start_ms = k_uptime_get();

	char mac_str[18] = "Unknown MAC";
	struct net_linkaddr *link_addr = net_if_get_link_addr(iface);
	if (link_addr && link_addr->len == 6) {
		snprintk(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
		         link_addr->addr[0], link_addr->addr[1], link_addr->addr[2],
		         link_addr->addr[3], link_addr->addr[4], link_addr->addr[5]);
	}

#if defined(CONFIG_APP_WIFI_SSID)
	if (strlen(CONFIG_APP_WIFI_SSID) == 0) {
		printk("[Wi-Fi] WARNING: CONFIG_APP_WIFI_SSID is empty! Please configure credentials.conf\n");
		wifi_connecting = false;
		return;
	}
	const char *ssid = CONFIG_APP_WIFI_SSID;
	const char *psk = CONFIG_APP_WIFI_PSK;
	size_t psk_len = strlen(psk);

	enum wifi_security_type sec_type = (psk_len > 0) ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE;
	const char *sec_str = (psk_len > 0) ? "WPA2-PSK" : "Open";

	uint8_t target_channel = 0;
#if defined(CONFIG_APP_WIFI_CHANNEL)
	target_channel = (uint8_t)CONFIG_APP_WIFI_CHANNEL;
#endif

	printk("\n[Wi-Fi] -----------------------------------------------------\n");
	printk("[Wi-Fi] Connection Attempt #%u\n", wifi_attempt_count);
	printk("[Wi-Fi]   SSID        : '%s'\n", ssid);
	printk("[Wi-Fi]   Security    : %s\n", sec_str);
	if (target_channel > 0) {
		printk("[Wi-Fi]   Target CH   : Channel %u (Fast-Connect)\n", target_channel);
	} else {
		printk("[Wi-Fi]   Target CH   : All Channels (Scan)\n");
	}
#if defined(CONFIG_APP_STATIC_IP)
	if (sizeof(CONFIG_APP_STATIC_IP) > 1 && CONFIG_APP_STATIC_IP[0] != '\0') {
		printk("[Wi-Fi]   IPv4 Mode   : Static IP (%s)\n", CONFIG_APP_STATIC_IP);
	} else {
		printk("[Wi-Fi]   IPv4 Mode   : DHCPv4 (Dynamic)\n");
	}
#else
	printk("[Wi-Fi]   IPv4 Mode   : DHCPv4 (Dynamic)\n");
#endif
	printk("[Wi-Fi]   Station MAC : %s\n", mac_str);
	printk("[Wi-Fi] -----------------------------------------------------\n");

	struct wifi_connect_req_params params = {
		.ssid = (const uint8_t *)ssid,
		.ssid_length = strlen(ssid),
		.psk = (const uint8_t *)psk,
		.psk_length = psk_len,
		.channel = target_channel,
		.security = sec_type,
	};

	printk("[Wi-Fi] Connecting to SSID: '%s'...\n", ssid);
	int ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
	if (ret != 0) {
		wifi_connecting = false;
		printk("[Wi-Fi] Connect request returned: %d\n", ret);
	}
#else
	printk("[Wi-Fi] WARNING: No SSID configured! Please configure credentials.conf\n");
	wifi_connecting = false;
#endif
}

static bool apply_static_ip_if_configured(struct net_if *iface)
{
#if defined(CONFIG_APP_STATIC_IP)
	if (sizeof(CONFIG_APP_STATIC_IP) > 1 && CONFIG_APP_STATIC_IP[0] != '\0') {
		struct in_addr ip_addr;
		struct in_addr netmask;
		struct in_addr gw;

		if (net_addr_pton(AF_INET, CONFIG_APP_STATIC_IP, &ip_addr) < 0) {
			printk("[Wi-Fi] ERROR: Invalid static IP address format: '%s'\n", CONFIG_APP_STATIC_IP);
			return false;
		}

		/* Subnet mask (default 255.255.255.0 if not specified or invalid) */
		const char *nm_str = "255.255.255.0";
#if defined(CONFIG_APP_STATIC_NETMASK)
		if (sizeof(CONFIG_APP_STATIC_NETMASK) > 1 && CONFIG_APP_STATIC_NETMASK[0] != '\0') {
			nm_str = CONFIG_APP_STATIC_NETMASK;
		}
#endif
		if (net_addr_pton(AF_INET, nm_str, &netmask) < 0) {
			net_addr_pton(AF_INET, "255.255.255.0", &netmask);
		}

		/* Gateway */
#if defined(CONFIG_APP_STATIC_GW)
		if (sizeof(CONFIG_APP_STATIC_GW) > 1 && CONFIG_APP_STATIC_GW[0] != '\0') {
			if (net_addr_pton(AF_INET, CONFIG_APP_STATIC_GW, &gw) == 0) {
				net_if_ipv4_set_gw(iface, &gw);
			}
		}
#endif

		/* Add unicast static IP */
		struct net_if_addr *if_addr = net_if_ipv4_addr_add(iface, &ip_addr, NET_ADDR_MANUAL, 0);
		if (!if_addr) {
			if_addr = net_if_ipv4_addr_lookup(&ip_addr, &iface);
		}
		if (!if_addr) {
			printk("[Wi-Fi] ERROR: Failed to assign static IP '%s' to network interface!\n",
			       CONFIG_APP_STATIC_IP);
			return false;
		}

		/* Set netmask for this address */
		net_if_ipv4_set_netmask_by_addr(iface, &ip_addr, &netmask);

		/* Reconfigure DNS resolver if gateway or public DNS available */
#if defined(CONFIG_DNS_RESOLVER)
		const char *dns_servers[3] = { NULL, NULL, NULL };
		int dns_idx = 0;
#if defined(CONFIG_APP_STATIC_GW)
		if (sizeof(CONFIG_APP_STATIC_GW) > 1 && CONFIG_APP_STATIC_GW[0] != '\0') {
			dns_servers[dns_idx++] = CONFIG_APP_STATIC_GW;
		}
#endif
		dns_servers[dns_idx++] = "8.8.8.8";
		dns_servers[dns_idx] = NULL;
		dns_resolve_reconfigure(dns_resolve_get_default(), dns_servers, NULL, DNS_SOURCE_MANUAL);
#endif

		snprintk(wifi_ip_addr, sizeof(wifi_ip_addr), "%s", CONFIG_APP_STATIC_IP);
		wifi_has_ip = true;
		printk("[Wi-Fi] Static IPv4 configured: %s (Netmask: %s)\n", CONFIG_APP_STATIC_IP, nm_str);
		return true;
	}
#endif
	return false;
}

static void wifi_mgmt_event_handler(struct net_mgmt_event_callback *cb,
                                    uint64_t mgmt_event, struct net_if *iface)
{
	switch (mgmt_event) {
	case NET_EVENT_WIFI_CONNECT_RESULT: {
		wifi_connecting = false;
		const struct wifi_status *status = (const struct wifi_status *)cb->info;
		if (status && status->status == 0) {
			wifi_connected = true;
			printk("\n============================================================\n");
			printk("[Wi-Fi] Connected successfully to '%s'!\n", CONFIG_APP_WIFI_SSID);
			printk("============================================================\n");
			if (apply_static_ip_if_configured(iface)) {
				printk("  [IP Address]   : %s\n", wifi_ip_addr);
				printk("  [Web URL]      : http://%s/\n", wifi_ip_addr);
				printk("  [SSE Stream]   : http://%s/events\n", wifi_ip_addr);
				printk("============================================================\n\n");
				k_sem_give(&ntp_trigger_sem);
			} else {
				printk("[Wi-Fi] Link UP -> Requesting DHCP IPv4 lease from router...\n");
				net_dhcpv4_start(iface);
			}
		} else {
			wifi_connected = false;
			wifi_has_ip = false;
			wifi_ip_addr[0] = '\0';
			last_reconnect_attempt = k_uptime_get();
			int code = status ? status->status : -1;
			printk("\n============================================================\n");
			printk("[Wi-Fi] Connection failed with status: %d, will retry in 10s...\n", code);
			printk("============================================================\n");
		}
		break;
	}
	case NET_EVENT_WIFI_DISCONNECT_RESULT: {
		printk("\n============================================================\n");
		printk("[Wi-Fi] Disconnected from network! Auto-reconnect active...\n");
		printk("============================================================\n");
		wifi_connected = false;
		wifi_connecting = false;
		wifi_has_ip = false;
		wifi_ip_addr[0] = '\0';
		last_reconnect_attempt = k_uptime_get();
#if defined(CONFIG_APP_STATIC_IP)
		if (sizeof(CONFIG_APP_STATIC_IP) > 1 && CONFIG_APP_STATIC_IP[0] != '\0') {
			struct in_addr ip_addr;
			if (net_addr_pton(AF_INET, CONFIG_APP_STATIC_IP, &ip_addr) == 0) {
				net_if_ipv4_addr_rm(iface, &ip_addr);
			}
		} else {
			net_dhcpv4_stop(iface);
		}
#else
		net_dhcpv4_stop(iface);
#endif
		break;
	}
	case NET_EVENT_IPV4_DHCP_START: {
		printk("[DHCP] Client active: sending DHCP Discover to router...\n");
		break;
	}
	case NET_EVENT_IPV4_DHCP_BOUND: {
		printk("[DHCP] Offer accepted: DHCPv4 lease acquired successfully!\n");
		break;
	}
	case NET_EVENT_IPV4_DHCP_STOP: {
		printk("[DHCP] Client stopped.\n");
		break;
	}
	case NET_EVENT_IPV4_ADDR_ADD: {
		struct net_if_config *cfg = net_if_get_config(iface);
		if (!cfg || !cfg->ip.ipv4) {
			break;
		}
		for (int i = 0; i < NET_IF_MAX_IPV4_ADDR; i++) {
			if (cfg->ip.ipv4->unicast[i].ipv4.addr_type == NET_ADDR_DHCP ||
			    cfg->ip.ipv4->unicast[i].ipv4.addr_type == NET_ADDR_MANUAL ||
			    cfg->ip.ipv4->unicast[i].ipv4.is_used) {
				char ip_str[INET_ADDRSTRLEN];
				net_addr_ntop(AF_INET,
				              &cfg->ip.ipv4->unicast[i].ipv4.address.in_addr,
				              ip_str, sizeof(ip_str));
				strncpy(wifi_ip_addr, ip_str, sizeof(wifi_ip_addr) - 1);
				wifi_has_ip = true;

				char nm_str[INET_ADDRSTRLEN] = "0.0.0.0";
				char gw_str[INET_ADDRSTRLEN] = "0.0.0.0";
				net_addr_ntop(AF_INET, &cfg->ip.ipv4->unicast[i].netmask,
				              nm_str, sizeof(nm_str));
				net_addr_ntop(AF_INET, &cfg->ip.ipv4->gw,
				              gw_str, sizeof(gw_str));

				printk("\n=================================================================\n");
				printk(">>> ESP32-C6-LCD-1.47 Web Dashboard is LIVE! <<<\n");
				printk("=================================================================\n");
				printk("  [IP Address]   : %s\n", ip_str);
				printk("  [Subnet Mask]  : %s\n", nm_str);
				printk("  [Gateway]      : %s\n", gw_str);
				printk("  [Web URL]      : http://%s/\n", ip_str);
				printk("  [SSE Stream]   : http://%s/events\n", ip_str);
				printk("  [Download CSV] : http://%s/api/download/csv\n", ip_str);
				printk("=================================================================\n\n");
				k_sem_give(&ntp_trigger_sem);
				break;
			}
		}
		break;
	}
	case NET_EVENT_IPV4_ADDR_DEL: {
		printk("[Wi-Fi] IPv4 address lease released / expired (%s)\n", wifi_ip_addr);
		wifi_ip_addr[0] = '\0';
		wifi_has_ip = false;
		break;
	}
	default:
		break;
	}
}

static void wifi_http_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 5: HTTP Server & Wi-Fi] Started (Priority %d)\n", PRIORITY_WIFI_HTTP);

	struct net_if *iface = net_if_get_default();

	net_mgmt_init_event_callback(&wifi_mgmt_cb, wifi_mgmt_event_handler,
	                             NET_EVENT_WIFI_CONNECT_RESULT |
	                             NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_mgmt_cb);

	net_mgmt_init_event_callback(&ipv4_mgmt_cb, wifi_mgmt_event_handler,
	                             NET_EVENT_IPV4_ADDR_ADD | NET_EVENT_IPV4_ADDR_DEL |
	                             NET_EVENT_IPV4_DHCP_START | NET_EVENT_IPV4_DHCP_BOUND |
	                             NET_EVENT_IPV4_DHCP_STOP);
	net_mgmt_add_event_callback(&ipv4_mgmt_cb);

	for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
		sse_clients[i].fd = -1;
		sse_clients[i].last_sent_id = 0;
		sse_clients[i].connect_seq = 0;
		sse_clients[i].fail_cnt = 0;
	}

	int server_fd = -1;

	last_reconnect_attempt = k_uptime_get();

	/* Trigger initial connection attempt */
	trigger_wifi_connect();

	uint32_t wifi_retry_fail_cnt = 0;

	while (1) {
		int64_t now = k_uptime_get();

		/* Auto-reconnect supervisor: non-blocking, guarded against overlapping connection attempts */
		if (wifi_connected) {
			wifi_retry_fail_cnt = 0;
		} else {
			if (wifi_connecting) {
				/* Watchdog: If in-flight connection has been waiting > 15s without driver callback, reset driver state */
				if (now - last_connect_start_ms > 15000) {
					printk("[Wi-Fi] Connection attempt timed out (15s). Resetting driver state...\n");
					net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
					wifi_connecting = false;
					wifi_retry_fail_cnt++;
					last_reconnect_attempt = now;
				}
			} else {
				if (wifi_retry_fail_cnt >= 10U) {
					printk("[Wi-Fi] %u consecutive reconnect failures -> rebooting to reset radio...\n",
					       wifi_retry_fail_cnt);
					k_msleep(200);
					sys_reboot(SYS_REBOOT_COLD);
				}
				/* Spaced backoff: 10s, 20s, 30s, 60s max to prevent AP log clutter */
				int64_t backoff_ms = 10000LL;
				if (wifi_retry_fail_cnt >= 4U) {
					backoff_ms = 60000LL;
				} else if (wifi_retry_fail_cnt >= 2U) {
					backoff_ms = 30000LL;
				} else if (wifi_retry_fail_cnt >= 1U) {
					backoff_ms = 20000LL;
				}
				if (now - last_reconnect_attempt > backoff_ms) {
					last_reconnect_attempt = now;
					wifi_retry_fail_cnt++;
					trigger_wifi_connect();
				}
			}
		}

		/* If disconnected or IP lost, clean up dead client sockets */
		if (!wifi_has_ip) {
			close_all_sse_clients();
			if (server_fd >= 0) {
				close(server_fd);
				server_fd = -1;
			}
			k_sleep(K_MSEC(250));
			continue;
		}

		/* Initialize listening server socket once IP is acquired */
		if (server_fd < 0) {
			server_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
			if (server_fd < 0) {
				printk("[HTTP Server] Socket creation failed\n");
				k_sleep(K_MSEC(1000));
				continue;
			}

			int opt = 1;
			setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

			struct sockaddr_in bind_addr = {
				.sin_family = AF_INET,
				.sin_port = htons(HTTP_PORT),
				.sin_addr.s_addr = htonl(INADDR_ANY),
			};

			if (bind(server_fd, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
				printk("[HTTP Server] Bind failed on port %d, retrying in 1s...\n", HTTP_PORT);
				close(server_fd);
				server_fd = -1;
				k_sleep(K_MSEC(1000));
				continue;
			}

			listen(server_fd, 5);
			printk("[HTTP Server] Listening on http://%s:%d/\n", wifi_ip_addr, HTTP_PORT);
		}

		struct zsock_pollfd pfd[1 + MAX_SSE_CLIENTS];
		int pfd_to_client[MAX_SSE_CLIENTS];
		int num_fds = 0;

		pfd[0].fd = server_fd;
		pfd[0].events = ZSOCK_POLLIN;
		pfd[0].revents = 0;
		num_fds = 1;

		for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
			if (sse_clients[i].fd >= 0) {
				pfd[num_fds].fd = sse_clients[i].fd;
				pfd[num_fds].events = ZSOCK_POLLIN | ZSOCK_POLLERR | ZSOCK_POLLHUP;
				pfd[num_fds].revents = 0;
				pfd_to_client[num_fds - 1] = i;
				num_fds++;
			}
		}

		int poll_ret = poll(pfd, num_fds, 100);

		if (poll_ret > 0 && (pfd[0].revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP | ZSOCK_POLLNVAL))) {
			printk("[HTTP Server] Server listening socket error, recycling server & SSE sockets...\n");
			close_all_sse_clients();
			close(server_fd);
			server_fd = -1;
			k_sleep(K_MSEC(250));
			continue;
		}

		if (poll_ret > 0 && (pfd[0].revents & ZSOCK_POLLIN)) {
			struct sockaddr_in client_addr;
			socklen_t client_len = sizeof(client_addr);
			int client_fd = accept(server_fd, (struct sockaddr *)&client_addr, &client_len);

			if (client_fd >= 0) {
				static char rx_buf[1536];
				rx_buf[0] = '\0';

				struct zsock_pollfd init_pfd = {
					.fd = client_fd,
					.events = ZSOCK_POLLIN | ZSOCK_POLLERR | ZSOCK_POLLHUP,
					.revents = 0,
				};
				int init_pr = poll(&init_pfd, 1, 1000);
				if (init_pr <= 0 || (init_pfd.revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP | ZSOCK_POLLNVAL))) {
					close(client_fd);
					continue;
				}

				int rlen = recv(client_fd, rx_buf, sizeof(rx_buf) - 1, ZSOCK_MSG_DONTWAIT);
				if (rlen <= 0) {
					close(client_fd);
					continue;
				}
				if (rlen > 0) {
					rx_buf[rlen] = '\0';
					if (strncmp(rx_buf, "POST /api/ota", 13) == 0) {
						/* Ensure full HTTP headers are received before streaming binary OTA body */
						char *hdr_end = strstr(rx_buf, "\r\n\r\n");
						int64_t hdr_deadline = k_uptime_get() + 500;
						while (!hdr_end && rlen < (int)sizeof(rx_buf) - 1 && k_uptime_get() < hdr_deadline) {
							struct zsock_pollfd rpfd = { .fd = client_fd, .events = ZSOCK_POLLIN };
							if (poll(&rpfd, 1, 50) > 0) {
								int more = recv(client_fd, rx_buf + rlen, sizeof(rx_buf) - 1 - rlen, 0);
								if (more <= 0) break;
								rlen += more;
								rx_buf[rlen] = '\0';
								hdr_end = strstr(rx_buf, "\r\n\r\n");
							}
						}

						int content_len = 0;
						if (hdr_end) {
							const char *cl = strstr(rx_buf, "Content-Length:");
							if (!cl) cl = strstr(rx_buf, "content-length:");
							if (cl && cl < hdr_end) {
								content_len = atoi(cl + 15);
							}
						}

						if (!hdr_end || content_len <= 0 || content_len > (1792 * 1024)) {
							const char *bad = "HTTP/1.1 400 Bad Request\r\nContent-Length: 23\r\nConnection: close\r\n\r\nInvalid OTA image size\n";
							send_all(client_fd, bad, strlen(bad));
							close(client_fd);
							continue;
						}

						int hdr_len = (int)(hdr_end - rx_buf) + 4;
						static struct flash_img_context ota_ctx;
						memset(&ota_ctx, 0, sizeof(ota_ctx));
						int ota_rc = flash_img_init(&ota_ctx);
						int total_rx = 0;
						printk("[OTA] Receiving %d bytes into slot1...\n", content_len);

						int initial_body = rlen - hdr_len;
						if (ota_rc == 0 && initial_body > 0) {
							int to_write = (initial_body > content_len) ? content_len : initial_body;
							ota_rc = flash_img_buffered_write(&ota_ctx, (const uint8_t *)(rx_buf + hdr_len),
							                                  (size_t)to_write, false);
							total_rx += to_write;
						}

						static uint8_t ota_chunk[1024];
						while (ota_rc == 0 && total_rx < content_len) {
							struct zsock_pollfd opfd = { .fd = client_fd, .events = ZSOCK_POLLIN };
							int pr = poll(&opfd, 1, 5000);
							if (pr <= 0) {
								ota_rc = -ETIMEDOUT;
								break;
							}
							int rem = content_len - total_rx;
							int want = (rem > (int)sizeof(ota_chunk)) ? (int)sizeof(ota_chunk) : rem;
							int n = recv(client_fd, ota_chunk, (size_t)want, 0);
							if (n < 0) {
								if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
									continue;
								}
								ota_rc = -errno;
								break;
							}
							if (n == 0) {
								ota_rc = -ECONNRESET;
								break;
							}
							ota_rc = flash_img_buffered_write(&ota_ctx, ota_chunk, (size_t)n, false);
							total_rx += n;
						}

						if (ota_rc == 0) {
							ota_rc = flash_img_buffered_write(&ota_ctx, NULL, 0, true);
						}

						if (ota_ctx.flash_area != NULL) {
							flash_area_close(ota_ctx.flash_area);
							ota_ctx.flash_area = NULL;
						}

						if (ota_rc == 0) {
							ota_rc = boot_request_upgrade(BOOT_UPGRADE_TEST);
						}

						if (ota_rc == 0) {
							printk("[OTA] Wrote %d bytes, upgrade requested! Rebooting...\n", total_rx);
							char ok_body[96];
							int blen = snprintf(ok_body, sizeof(ok_body),
							                    "{\"status\":\"ok\",\"bytes\":%d,\"rebooting\":true}\r\n", total_rx);
							char ok_hdr[160];
							int hlen = snprintf(ok_hdr, sizeof(ok_hdr),
							                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: %d\r\nConnection: close\r\n\r\n",
							                    blen);
							send_all(client_fd, ok_hdr, hlen);
							send_all(client_fd, ok_body, blen);
							k_msleep(200);
							close(client_fd);

							k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
							if (g_csv_file_is_open) {
								fs_sync(&g_csv_file);
							}
							k_mutex_unlock(&sdcard_fs_mutex);
							sys_reboot(SYS_REBOOT_COLD);
						} else {
							printk("[OTA] Failed (rc=%d, rx=%d/%d)\n", ota_rc, total_rx, content_len);
							char err_body[96];
							int eblen = snprintf(err_body, sizeof(err_body),
							                     "OTA write failed (rc=%d, rx=%d/%d)\n",
							                     ota_rc, total_rx, content_len);
							char err_hdr[128];
							int ehlen = snprintf(err_hdr, sizeof(err_hdr),
							                     "HTTP/1.1 500 Internal Server Error\r\nContent-Length: %d\r\nConnection: close\r\n\r\n",
							                     eblen);
							send_all(client_fd, err_hdr, ehlen);
							send_all(client_fd, err_body, eblen);
							close(client_fd);
						}
						continue;
					} else if (strncmp(rx_buf, "POST ", 5) == 0) {
						int64_t rx_deadline = k_uptime_get() + 200;
						while (rlen < (int)sizeof(rx_buf) - 1) {
							char *hdr_end = strstr(rx_buf, "\r\n\r\n");
							if (hdr_end) {
								int hdr_len = (int)(hdr_end - rx_buf) + 4;
								int content_len = 0;
								const char *cl = strstr(rx_buf, "Content-Length:");
								if (!cl) cl = strstr(rx_buf, "content-length:");
								if (cl && cl < hdr_end) {
									content_len = atoi(cl + 15);
								}
								if (rlen >= hdr_len + content_len) {
									break;
								}
							}
							if (k_uptime_get() >= rx_deadline) {
								break;
							}
							struct zsock_pollfd rpfd = { .fd = client_fd, .events = ZSOCK_POLLIN };
							if (poll(&rpfd, 1, 20) > 0) {
								int more = recv(client_fd, rx_buf + rlen, sizeof(rx_buf) - 1 - rlen, 0);
								if (more <= 0) {
									break;
								}
								rlen += more;
								rx_buf[rlen] = '\0';
							}
						}
					}
				}

				if (strncmp(rx_buf, "GET /events", 11) == 0) {
					const char *hdr = "HTTP/1.1 200 OK\r\n"
					                  "Content-Type: text/event-stream\r\n"
					                  "Cache-Control: no-cache\r\n"
					                  "Connection: keep-alive\r\n"
					                  "Access-Control-Allow-Origin: *\r\n\r\n";
					if (send_all(client_fd, hdr, strlen(hdr)) < 0) {
						close(client_fd);
						continue;
					}

					int slot = -1;
					for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
						if (sse_clients[i].fd < 0) {
							slot = i;
							break;
						}
					}
						if (slot >= 0) {
						int one = 1;
						zsock_setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
						sse_clients[slot].fd = client_fd;
						sse_clients[slot].last_sent_id = 0;
						sse_clients[slot].last_cal_rev = 0;
					} else {
						close(client_fd);
					}
				} else if (strncmp(rx_buf, "GET /api/download/csv", 21) == 0 ||
				           strncmp(rx_buf, "GET /download", 13) == 0 ||
				           strncmp(rx_buf, "GET /telemetry.csv", 18) == 0) {
					if (g_download_in_progress) {
						const char *busy = "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 17\r\n\r\nDownload in use\r\n";
						send_all(client_fd, busy, strlen(busy));
						close(client_fd);
					} else {
						char req_file[64] = "";
						if (get_query_param_str(rx_buf, "file", req_file, sizeof(req_file))) {
							const char *c = strrchr(req_file, '/');
							if (c) {
								c++;
							} else {
								c = req_file;
							}
							k_mutex_lock(&csv_path_mutex, K_FOREVER);
							strncpy(g_download_target_file, c, sizeof(g_download_target_file) - 1);
							g_download_target_file[sizeof(g_download_target_file) - 1] = '\0';
							k_mutex_unlock(&csv_path_mutex);
						} else {
							k_mutex_lock(&csv_path_mutex, K_FOREVER);
							g_download_target_file[0] = '\0';
							k_mutex_unlock(&csv_path_mutex);
						}
						g_download_client_fd = client_fd;
						g_download_in_progress = true;
						k_sem_give(&download_start_sem);
					}
				} else if (strncmp(rx_buf, "GET /api/csv/list", 17) == 0) {
					static char list_resp[2048];
					int offset = snprintf(list_resp, sizeof(list_resp), "[");

					if (sdcard_mounted) {
						k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
						if (g_csv_file_is_open) {
							fs_sync(&g_csv_file);
						}
						struct fs_dir_t dirp;
						fs_dir_t_init(&dirp);
						int rc = fs_opendir(&dirp, "/SD:");
						if (rc == 0) {
							bool first = true;
							struct fs_dirent entry;
							while (fs_readdir(&dirp, &entry) == 0) {
								if (entry.name[0] == '\0') {
									break;
								}
								if (entry.type == FS_DIR_ENTRY_FILE) {
									size_t nlen = strlen(entry.name);
									if (nlen > 4 && strcmp(entry.name + nlen - 4, ".csv") == 0) {
										char today_base[64] = "";
										k_mutex_lock(&csv_path_mutex, K_FOREVER);
										const char *slash = strrchr(active_csv_filename, '/');
										if (slash) {
											strncpy(today_base, slash + 1, sizeof(today_base) - 1);
										} else {
											strncpy(today_base, active_csv_filename, sizeof(today_base) - 1);
										}
										k_mutex_unlock(&csv_path_mutex);

										bool is_today = (strlen(today_base) > 0 && strcmp(entry.name, today_base) == 0);

										int written = snprintf(list_resp + offset, sizeof(list_resp) - offset,
										                      "%s{\"name\":\"%s\",\"size\":%zu,\"is_today\":%s}",
										                      first ? "" : ",",
										                      entry.name,
										                      entry.size,
										                      is_today ? "true" : "false");
										if (written > 0 && offset + written < sizeof(list_resp) - 4) {
											offset += written;
											first = false;
										}
									}
								}
							}
							fs_closedir(&dirp);
						}
						k_mutex_unlock(&sdcard_fs_mutex);
					}

					if (offset < sizeof(list_resp) - 3) {
						list_resp[offset++] = ']';
						list_resp[offset++] = '\r';
						list_resp[offset++] = '\n';
						list_resp[offset] = '\0';
					}

					char header[160];
					int hlen = snprintf(header, sizeof(header),
					                    "HTTP/1.1 200 OK\r\n"
					                    "Content-Type: application/json\r\n"
					                    "Access-Control-Allow-Origin: *\r\n"
					                    "Content-Length: %d\r\n"
					                    "Connection: close\r\n\r\n", offset);
					send_all(client_fd, header, hlen);
					send_all(client_fd, list_resp, offset);
					close(client_fd);
				} else if (strncmp(rx_buf, "POST /api/csv/delete", 20) == 0 ||
				           strncmp(rx_buf, "GET /api/csv/delete", 19) == 0) {
					char target_file[64] = "";
					get_query_param_str(rx_buf, "file", target_file, sizeof(target_file));
					const char *clean_name = strrchr(target_file, '/');
					if (clean_name) {
						clean_name++;
					} else {
						clean_name = target_file;
					}

					bool success = false;
					bool recreated = false;

					if (strlen(clean_name) > 4 && strcmp(clean_name + strlen(clean_name) - 4, ".csv") == 0 && sdcard_mounted) {
						char fullpath[80];
						snprintf(fullpath, sizeof(fullpath), "/SD:/%s", clean_name);

						char today_path[64] = "";
						k_mutex_lock(&csv_path_mutex, K_FOREVER);
						strncpy(today_path, active_csv_filename, sizeof(today_path) - 1);
						k_mutex_unlock(&csv_path_mutex);

						bool is_today = (strlen(today_path) > 0 && strcmp(fullpath, today_path) == 0);

						k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
						if (is_today) {
							if (g_csv_file_is_open) {
								fs_close(&g_csv_file);
								fs_file_t_init(&g_csv_file);
								g_csv_file_is_open = false;
							}
							fs_unlink(fullpath);
							int res = fs_open(&g_csv_file, fullpath, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
							if (res == 0) {
								const char *hdr = "timestamp_iso,uptime_ms,sample_id,rpm,temp_c,bus_volt_v,curr_ma\n";
								fs_write(&g_csv_file, hdr, strlen(hdr));
								fs_sync(&g_csv_file);
								g_csv_file_is_open = true;
								success = true;
								recreated = true;
								printk("[HTTP] Recreated active today CSV: %s\n", fullpath);
							} else {
								fs_file_t_init(&g_csv_file);
								g_csv_file_is_open = false;
								printk("[HTTP] Failed to recreate active CSV: %s (err %d)\n", fullpath, res);
							}
						} else {
							int ures = fs_unlink(fullpath);
							if (ures == 0) {
								success = true;
								printk("[HTTP] Deleted old CSV: %s\n", fullpath);
							}
						}
						k_mutex_unlock(&sdcard_fs_mutex);
					}

					char body[128];
					int blen = snprintf(body, sizeof(body),
					                    "{\"status\":\"%s\",\"recreated\":%s}\r\n",
					                    success ? "ok" : "error",
					                    recreated ? "true" : "false");
					char header[160];
					int hlen = snprintf(header, sizeof(header),
					                    "HTTP/1.1 %s\r\n"
					                    "Content-Type: application/json\r\n"
					                    "Access-Control-Allow-Origin: *\r\n"
					                    "Content-Length: %d\r\n"
					                    "Connection: close\r\n\r\n",
					                    success ? "200 OK" : "400 Bad Request", blen);
					send_all(client_fd, header, hlen);
					send_all(client_fd, body, blen);
					close(client_fd);
				} else if (strncmp(rx_buf, "POST /api/profile/config", 24) == 0 ||
				           strncmp(rx_buf, "GET /api/profile/config", 23) == 0) {
					k_spinlock_key_t pkey = k_spin_lock(&profile_spinlock);
					if (strstr(rx_buf, "t_low=")) {
						g_prof_cfg.t_low_sec  = get_query_param_int(rx_buf, "t_low", g_prof_cfg.t_low_sec);
						g_prof_cfg.p_low_pct  = get_query_param_int(rx_buf, "p_low", g_prof_cfg.p_low_pct);
						g_prof_cfg.t_up_sec   = get_query_param_int(rx_buf, "t_up", g_prof_cfg.t_up_sec);
						g_prof_cfg.t_high_sec = get_query_param_int(rx_buf, "t_high", g_prof_cfg.t_high_sec);
						g_prof_cfg.p_high_pct = get_query_param_int(rx_buf, "p_high", g_prof_cfg.p_high_pct);
						g_prof_cfg.t_drop_sec = get_query_param_int(rx_buf, "t_drop", g_prof_cfg.t_drop_sec);
					}
					g_last_ctrl_action = PWM_ACTION_SET_CONFIG_ONLY;
					g_prof_ctrl_rx_count++;
					g_prof_log_pending = true;
					pwm_profile_ctrl_t cfg = g_prof_cfg;
					k_spin_unlock(&profile_spinlock, pkey);

					char body[128];
					int blen = snprintf(body, sizeof(body),
					                    "{\"t_low\":%u,\"p_low\":%u,\"t_up\":%u,\"t_high\":%u,\"p_high\":%u,\"t_drop\":%u}\r\n",
					                    cfg.t_low_sec, cfg.p_low_pct, cfg.t_up_sec, cfg.t_high_sec, cfg.p_high_pct, cfg.t_drop_sec);
					char hdr[128];
					int hlen = snprintf(hdr, sizeof(hdr),
					                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %d\r\nConnection: close\r\n\r\n", blen);
					send_all(client_fd, hdr, hlen);
					send_all(client_fd, body, blen);
					close(client_fd);
				} else if (strncmp(rx_buf, "POST /api/profile/start", 23) == 0 ||
				           strncmp(rx_buf, "GET /api/profile/start", 22) == 0) {
					k_spinlock_key_t pkey = k_spin_lock(&profile_spinlock);
					if (strstr(rx_buf, "t_low=")) {
						g_prof_cfg.t_low_sec  = get_query_param_int(rx_buf, "t_low", g_prof_cfg.t_low_sec);
						g_prof_cfg.p_low_pct  = get_query_param_int(rx_buf, "p_low", g_prof_cfg.p_low_pct);
						g_prof_cfg.t_up_sec   = get_query_param_int(rx_buf, "t_up", g_prof_cfg.t_up_sec);
						g_prof_cfg.t_high_sec = get_query_param_int(rx_buf, "t_high", g_prof_cfg.t_high_sec);
						g_prof_cfg.p_high_pct = get_query_param_int(rx_buf, "p_high", g_prof_cfg.p_high_pct);
						g_prof_cfg.t_drop_sec = get_query_param_int(rx_buf, "t_drop", g_prof_cfg.t_drop_sec);
					}
					g_prof_cfg.action = PWM_ACTION_START_PROFILE;
					g_last_ctrl_action = PWM_ACTION_START_PROFILE;
					g_prof_ctrl_rx_count++;
					g_prof_log_pending = true;
					k_spin_unlock(&profile_spinlock, pkey);

					const char *res = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 17\r\nConnection: close\r\n\r\n{\"status\":\"started\"}\r\n";
					send_all(client_fd, res, strlen(res));
					close(client_fd);
				} else if (strncmp(rx_buf, "POST /api/profile/stop", 22) == 0 ||
				           strncmp(rx_buf, "GET /api/profile/stop", 21) == 0) {
					k_spinlock_key_t pkey = k_spin_lock(&profile_spinlock);
					g_prof_cfg.action = PWM_ACTION_STOP_PROFILE;
					g_last_ctrl_action = PWM_ACTION_STOP_PROFILE;
					g_prof_ctrl_rx_count++;
					g_prof_log_pending = true;
					k_spin_unlock(&profile_spinlock, pkey);

					const char *res = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 17\r\nConnection: close\r\n\r\n{\"status\":\"stopped\"}\r\n";
					send_all(client_fd, res, strlen(res));
					close(client_fd);
				} else if (strncmp(rx_buf, "GET /api/cal_start", 18) == 0) {
					if (strstr(rx_buf, "type=water")) {
						g_water_cal_requested = true;
					} else {
						g_air_cal_requested = true;
					}
					const char *res = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"status\":\"started\"}";
					send_all(client_fd, res, strlen(res));
					close(client_fd);
				} else if (strncmp(rx_buf, "GET /api/cal_data", 17) == 0) {
					static char cal_json[3072];
					int pos = snprintf(cal_json, sizeof(cal_json),
						"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n");
					pos += build_cal_json(cal_json + pos, sizeof(cal_json) - pos);
					send_all(client_fd, cal_json, pos);
					close(client_fd);
				} else if (strncmp(rx_buf, "GET /api/closed_loop", 20) == 0) {
					g_closed_loop_cfg.start_pwm_pct = (uint8_t)get_query_param_int(rx_buf, "start_pwm_pct", g_closed_loop_cfg.start_pwm_pct);
					g_closed_loop_cfg.lower_clip_pct = (uint8_t)get_query_param_int(rx_buf, "lower_clip_pct", g_closed_loop_cfg.lower_clip_pct);
					g_closed_loop_cfg.check_sec = (uint8_t)get_query_param_int(rx_buf, "check_sec", g_closed_loop_cfg.check_sec);
					g_closed_loop_cfg.gain_down_pct = (uint8_t)get_query_param_int(rx_buf, "gain_down_pct", g_closed_loop_cfg.gain_down_pct);
					g_closed_loop_cfg.dn_thresh_pct = (int16_t)get_query_param_int(rx_buf, "dn_thresh_pct", g_closed_loop_cfg.dn_thresh_pct);
					g_closed_loop_cfg.cal_rpm_shift_pct = (int8_t)get_query_param_int(rx_buf, "cal_rpm_shift_pct", g_closed_loop_cfg.cal_rpm_shift_pct);
					g_closed_loop_cfg.cal_pwr_shift_pct = (int8_t)get_query_param_int(rx_buf, "cal_pwr_shift_pct", g_closed_loop_cfg.cal_pwr_shift_pct);
					g_closed_loop_cfg.rpm_drop_pct = (uint8_t)get_query_param_int(rx_buf, "rpm_drop_pct", g_closed_loop_cfg.rpm_drop_pct);
					g_closed_loop_cfg.dead_detect_sec = (uint8_t)get_query_param_int(rx_buf, "dead_detect_sec", g_closed_loop_cfg.dead_detect_sec);
					g_closed_loop_cfg.stage_total_sec = (uint16_t)get_query_param_int(rx_buf, "stage_total_sec", g_closed_loop_cfg.stage_total_sec);
					g_closed_loop_cfg.cutoff_sec = (uint16_t)get_query_param_int(rx_buf, "cutoff_sec", g_closed_loop_cfg.cutoff_sec);
					if (g_closed_loop_cfg.stage_total_sec < (uint16_t)g_closed_loop_cfg.cutoff_sec + (uint16_t)g_closed_loop_cfg.dead_detect_sec) {
						g_closed_loop_cfg.stage_total_sec = (uint16_t)g_closed_loop_cfg.cutoff_sec + (uint16_t)g_closed_loop_cfg.dead_detect_sec;
					}
					g_cal_rev++;
					const char *res = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"status\":\"ok\"}";
					send_all(client_fd, res, strlen(res));
					close(client_fd);
				} else if (strncmp(rx_buf, "POST /api/reboot", 16) == 0 ||
				           strncmp(rx_buf, "POST /api/reset", 15) == 0 ||
				           strncmp(rx_buf, "GET /api/reboot", 15) == 0) {
					const char *res =
						"HTTP/1.1 200 OK\r\n"
						"Content-Type: application/json\r\n"
						"Access-Control-Allow-Origin: *\r\n"
						"Content-Length: 23\r\n"
						"Connection: close\r\n\r\n"
						"{\"status\":\"rebooting\"}\r\n";
					send_all(client_fd, res, strlen(res));
					k_msleep(50);
					close(client_fd);

					k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
					if (g_csv_file_is_open) {
						fs_sync(&g_csv_file);
					}
					k_mutex_unlock(&sdcard_fs_mutex);

					/* Stop motor PWM before reboot */
					k_spinlock_key_t pkey = k_spin_lock(&profile_spinlock);
					g_prof_cfg.action = PWM_ACTION_STOP_PROFILE;
					k_spin_unlock(&profile_spinlock, pkey);
					if (pwm_motor.dev && device_is_ready(pwm_motor.dev)) {
						pwm_set_dt(&pwm_motor, pwm_motor.period, 0);
					}

					printk("[System] Reboot requested! Restarting SoC in 200ms...\n");
					k_msleep(200);
					sys_reboot(SYS_REBOOT_COLD);
				} else {
					/* Serve main dashboard HTML */
					char hdr[128];
					int hlen = snprintf(hdr, sizeof(hdr),
					                    "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: %d\r\nConnection: close\r\n\r\n", (int)sizeof(INDEX_HTML) - 1);
					send_all(client_fd, hdr, hlen);
					send_all(client_fd, INDEX_HTML, sizeof(INDEX_HTML) - 1);
					close(client_fd);
				}
			}
		}

		/* Check for SSE client disconnects */
		if (poll_ret > 0) {
			for (int k = 1; k < num_fds; k++) {
				int c_idx = pfd_to_client[k - 1];
				int cfd = sse_clients[c_idx].fd;
				if (cfd < 0) continue;

				if (pfd[k].revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP | ZSOCK_POLLNVAL)) {
					close_sse_slot(c_idx);
				} else if (pfd[k].revents & ZSOCK_POLLIN) {
					char dummy[16];
					int r = recv(cfd, dummy, sizeof(dummy), ZSOCK_MSG_DONTWAIT);
					if (r <= 0) {
						if (r == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
							close_sse_slot(c_idx);
						}
					}
				}
			}
		}

		/* Push SSE frame */
		telemetry_full_t cur;
		bool has_pkt = false;
		k_spinlock_key_t key = k_spin_lock(&telemetry_spinlock);
		if (has_telemetry) {
			cur = latest_telemetry;
			has_pkt = true;
		}
		k_spin_unlock(&telemetry_spinlock, key);

		if (has_pkt) {
			int active_clients = 0;
			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0) {
					active_clients++;
				}
			}

			char sse_data[420];
			int sse_len = snprintf(sse_data, sizeof(sse_data),
			                       "data: {\"id\":%u,\"rpm\":%u,\"pwm\":%u,\"stage\":%u,\"prof_sec\":%u,\"prof_tot\":%u,\"temp\":%d.%d,\"volt\":%u.%02u,\"curr\":%d,\"uptime\":%lld,\"time\":\"%s\",\"clients\":%d,\"ntp\":%s,\"cl_ok\":%d,\"cl_pwr\":%u,\"cl_bpwr\":%u,\"cl_rpm\":%u,\"cl_brpm\":%u,\"cl_dp\":%d,\"cl_dr\":%d}\n\n",
			                       cur.sample_id, cur.motor_rpm, cur.pwm_pct, cur.profile_stage,
			                       cur.profile_elapsed_sec, cur.profile_total_sec,
			                       cur.temp_mc / 1000, abs(cur.temp_mc % 1000) / 100,
			                       cur.bus_mv / 1000, (cur.bus_mv % 1000) / 10,
			                       cur.current_ma, (long long)cur.uptime_ms, cur.iso_time,
			                       active_clients, ntp_synced ? "true" : "false",
			                       g_cl_ok, g_cl_live_pwr_mw, g_cl_base_pwr_mw, g_cl_live_rpm, g_cl_base_rpm,
			                       g_cl_pwr_diff_x10, g_cl_rpm_diff_x10);

			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0 && sse_clients[i].last_sent_id != cur.sample_id) {
					int r = send_sse_frame(sse_clients[i].fd, sse_data, sse_len);
					if (r < 0) {
						close_sse_slot(i);
					} else if (r == 0) {
						sse_clients[i].fail_cnt++;
						if (sse_clients[i].fail_cnt >= 10U) {
							close_sse_slot(i);
						}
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
			static char cal_sse[1536];
			int pos = snprintf(cal_sse, sizeof(cal_sse), "event: cal\ndata: ");
			pos += build_cal_json(cal_sse + pos, sizeof(cal_sse) - pos - 4);
			pos += snprintf(cal_sse + pos, sizeof(cal_sse) - pos, "\n\n");
			for (int i = 0; i < MAX_SSE_CLIENTS; i++) {
				if (sse_clients[i].fd >= 0 && sse_clients[i].last_cal_rev != cal_rev) {
					int r = send_all(sse_clients[i].fd, cal_sse, pos);
					if (r < 0) {
						close(sse_clients[i].fd);
						sse_clients[i].fd = -1;
					} else {
						sse_clients[i].last_cal_rev = cal_rev;
					}
				}
			}
		}
	}
}

/* ========================================================================= */
/* Thread 6: Non-blocking Background CSV Download (Priority 9)               */
/* ========================================================================= */
static uint8_t s_download_buf[4096];

static void csv_download_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 6: CSV Downloader] Started (Priority %d)\n", PRIORITY_DOWNLOAD);

	while (1) {
		k_sem_take(&download_start_sem, K_FOREVER);
		int client_fd = g_download_client_fd;
		if (client_fd < 0) continue;

		char target_file[80];
		k_mutex_lock(&csv_path_mutex, K_FOREVER);
		if (strlen(g_download_target_file) > 0) {
			snprintf(target_file, sizeof(target_file), "/SD:/%s", g_download_target_file);
			g_download_target_file[0] = '\0';
		} else {
			strncpy(target_file, active_csv_filename, sizeof(target_file) - 1);
			target_file[sizeof(target_file) - 1] = '\0';
		}
		k_mutex_unlock(&csv_path_mutex);

		if (strlen(target_file) == 0) {
			const char *nf = "HTTP/1.1 404 Not Found\r\nContent-Length: 14\r\n\r\nNo CSV Active\r\n";
			send_all(client_fd, nf, strlen(nf));
			close(client_fd);
			g_download_in_progress = false;
			continue;
		}

		k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
		struct fs_file_t rfile;
		fs_file_t_init(&rfile);
		int res = fs_open(&rfile, target_file, FS_O_READ);
		k_mutex_unlock(&sdcard_fs_mutex);

		if (res != 0) {
			const char *err = "HTTP/1.1 500 Internal Error\r\nContent-Length: 16\r\n\r\nCannot Open Log\r\n";
			send_all(client_fd, err, strlen(err));
			close(client_fd);
			g_download_in_progress = false;
			continue;
		}

		int one = 1;
		zsock_setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

		const char *fname = strrchr(target_file, '/');
		fname = fname ? fname + 1 : target_file;

		char header[256];
		int hlen = snprintf(header, sizeof(header),
		                    "HTTP/1.1 200 OK\r\n"
		                    "Content-Type: text/csv\r\n"
		                    "Content-Disposition: attachment; filename=\"%s\"\r\n"
		                    "Connection: close\r\n\r\n", fname);
		send_all(client_fd, header, hlen);

		uint32_t chunk_count = 0;
		while (1) {
			k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
			ssize_t bytes_read = fs_read(&rfile, s_download_buf, sizeof(s_download_buf));
			k_mutex_unlock(&sdcard_fs_mutex);

			if (bytes_read <= 0) break;
			if (send_all(client_fd, s_download_buf, (size_t)bytes_read) < 0) break;

			chunk_count++;
			if ((chunk_count % 4) == 0) {
				/* Brief 1ms rest every 16 KB to let Wi-Fi buffers and other threads breathe */
				k_msleep(1);
			} else {
				k_yield();
			}
		}

		k_mutex_lock(&sdcard_fs_mutex, K_FOREVER);
		fs_close(&rfile);
		k_mutex_unlock(&sdcard_fs_mutex);

		close(client_fd);
		g_download_in_progress = false;
	}
}

/* ========================================================================= */
/* Thread 7: Decoupled NTP Client (Priority 10)                              */
/* ========================================================================= */
static void ntp_sync_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printk("[Thread 7: NTP Client] Started (Priority %d)\n", PRIORITY_NTP);

	while (1) {
		k_sem_take(&ntp_trigger_sem, K_FOREVER);
		printk("[NTP] Querying pool.ntp.org...\n");

		struct sntp_time sntp_time;
		int ret = sntp_simple("pool.ntp.org", 5000, &sntp_time);
		if (ret == 0) {
			k_spinlock_key_t key = k_spin_lock(&time_spinlock);
			ntp_epoch_sec = sntp_time.seconds;
			ntp_sync_uptime = k_uptime_get();
			ntp_synced = true;
			k_spin_unlock(&time_spinlock, key);

			char iso[32], date[16];
			get_formatted_time(iso, sizeof(iso), date, sizeof(date));
			printk("[NTP] Synchronized! Local (UTC+8): %s (epoch %lld)\n",
			       iso, (long long)sntp_time.seconds);
		} else {
			printk("[NTP] Sync failed (%d), retrying in 30s\n", ret);
			k_sleep(K_SECONDS(30));
			if (wifi_has_ip) k_sem_give(&ntp_trigger_sem);
			continue;
		}

		k_sleep(K_SECONDS(3600)); /* Periodic 1-hour sync */
		if (wifi_has_ip) k_sem_give(&ntp_trigger_sem);
	}
}

/* ========================================================================= */
/* Thread Definitions                                                        */
/* ========================================================================= */
K_THREAD_DEFINE(thread_motor_speed, STACK_MOTOR_SPEED, motor_speed_thread_fn,
                NULL, NULL, NULL, PRIORITY_MOTOR_SPEED, 0, 0);

static void console_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	console_print_pkt_t pkt;
	while (1) {
		if (k_msgq_get(&console_print_msgq, &pkt, K_FOREVER) == 0) {
			size_t mlen = strlen(pkt.msg);
			raw_console_printk(pkt.msg);
			if (mlen > 0 && pkt.msg[mlen - 1] != '\n') {
				raw_console_printk("\n");
			}
			if (k_msgq_num_used_get(&console_print_msgq) > 0) {
				k_msleep(2);
			}
		}
	}
}

K_THREAD_DEFINE(thread_console, 1536, console_thread_fn,
                NULL, NULL, NULL, 6, 0, 0);

K_THREAD_DEFINE(thread_sensor, STACK_SENSOR, sensor_aggregator_thread_fn,
                NULL, NULL, NULL, PRIORITY_SENSOR, 0, 0);

K_THREAD_DEFINE(thread_display, STACK_DISPLAY, display_thread_fn,
                NULL, NULL, NULL, PRIORITY_DISPLAY, 0, 0);

K_THREAD_DEFINE(thread_sd_logger, STACK_SD_LOGGER, sd_logging_thread_fn,
                NULL, NULL, NULL, PRIORITY_SD_LOGGER, 0, 0);

K_THREAD_DEFINE(thread_wifi_http, STACK_WIFI_HTTP, wifi_http_thread_fn,
                NULL, NULL, NULL, PRIORITY_WIFI_HTTP, 0, 0);

K_THREAD_DEFINE(thread_csv_download, STACK_DOWNLOAD, csv_download_thread_fn,
                NULL, NULL, NULL, PRIORITY_DOWNLOAD, 0, 0);

K_THREAD_DEFINE(thread_ntp, STACK_NTP, ntp_sync_thread_fn,
                NULL, NULL, NULL, PRIORITY_NTP, 0, 0);

/* ========================================================================= */
/* Main Entry Point                                                          */
/* ========================================================================= */
int main(void)
{
	printk("=================================================================\n");
	printk("Waveshare ESP32-C6-LCD-1.47 Unified Real-Time Motor Engine\n");
	printk("Target: esp32c6_lcd_1_47/esp32c6/hpcore (RISC-V 160MHz)\n");
	printk("=================================================================\n");

	if (!boot_is_img_confirmed()) {
		int rc = boot_write_img_confirmed();
		printk("[OTA] Confirmed running MCUboot image (rc=%d)\n", rc);
	}

	const struct device *const timer_dev = DEVICE_DT_GET(TIMER_NODE);
	if (!timer_dev || !device_is_ready(timer_dev)) {
		printk("[MAIN] Timer counter device not ready!\n");
	} else {
		struct counter_top_cfg top_cfg = {
			.ticks = counter_us_to_ticks(timer_dev, TIMER_INTERVAL_US),
			.callback = timer_top_subroutine,
			.user_data = NULL,
			.flags = 0,
		};
		counter_set_top_value(timer_dev, &top_cfg);
		counter_start(timer_dev);
		printk("[MAIN] Periodic counter started at %d Hz\n", CONFIG_APP_SAMPLE_RATE_HZ);
	}

	while (1) {
		k_sleep(K_SECONDS(30));
		printk("[Supervisor] Uptime: %lld s | IP: %s | Wi-Fi: %s | NTP: %s\n",
		       (long long)(k_uptime_get() / 1000),
		       wifi_has_ip ? wifi_ip_addr : "0.0.0.0",
		       wifi_connected ? "Connected" : "Disconnected",
		       ntp_synced ? "Synced" : "Pending");
	}
	return 0;
}
