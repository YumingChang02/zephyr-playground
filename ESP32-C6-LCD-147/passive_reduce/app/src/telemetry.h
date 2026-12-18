#ifndef TELEMETRY_H_
#define TELEMETRY_H_

#include <stdint.h>
#include <stdbool.h>

#ifndef STRINGIFY
#define STRINGIFY_HELPER(x) #x
#define STRINGIFY(x)        STRINGIFY_HELPER(x)
#endif

#define NUM_MOTORS 2

/* Profile Actions */
#define PWM_ACTION_SET_CONFIG_ONLY  0
#define PWM_ACTION_START_PROFILE    1
#define PWM_ACTION_STOP_PROFILE     2
#define PWM_ACTION_MANUAL_PWM       3

/* Profile Stages */
#define PROFILE_STAGE_IDLE          0
#define PROFILE_STAGE_LOW           1
#define PROFILE_STAGE_UP            2
#define PROFILE_STAGE_HIGH          3
#define PROFILE_STAGE_DROP          4

typedef struct {
	uint32_t motor_rpm;
	uint32_t bus_mv;
	int32_t  current_ma;
	uint32_t power_mw;
	uint8_t  pwm_pct;
} motor_telemetry_t;

typedef struct {
	uint32_t          sample_id;
	motor_telemetry_t m[NUM_MOTORS];
	int64_t           uptime_ms;
	uint8_t           profile_stage;
	uint16_t          profile_elapsed_sec;
	uint16_t          profile_total_sec;
	char              iso_time[32];
	char              date_str[16];
} telemetry_full_t;

#ifndef CONFIG_APP_MAX_FG_RPM
#define CONFIG_APP_MAX_FG_RPM 5500
#endif

#ifndef CONFIG_APP_DEFAULT_P_HIGH_PCT
#define CONFIG_APP_DEFAULT_P_HIGH_PCT 80
#endif

#define DEFAULT_PROF_T_LOW   0
#define DEFAULT_PROF_P_LOW   0
#define DEFAULT_PROF_T_UP    0
#define DEFAULT_PROF_T_HIGH  90
#define DEFAULT_PROF_P_HIGH  CONFIG_APP_DEFAULT_P_HIGH_PCT
#define DEFAULT_PROF_T_DROP  0
#define DEFAULT_PROF_TOTAL   (DEFAULT_PROF_T_LOW + DEFAULT_PROF_T_UP + DEFAULT_PROF_T_HIGH + DEFAULT_PROF_T_DROP)

#define APP_MAX_CURRENT_MA   2000

typedef struct __attribute__((packed)) {
	uint16_t t_low_sec;
	uint16_t t_up_sec;
	uint16_t t_high_sec;
	uint16_t t_drop_sec;
	uint8_t  p_low_pct;
	uint8_t  p_high_pct;
	uint8_t  action;               /* PWM_ACTION_* */
	uint8_t  manual_pwm;           /* 0..100% when action == PWM_ACTION_MANUAL_PWM */
	uint8_t  motor_mask;           /* bit 0 = M1, bit 1 = M2 (0x03 = both) */
} pwm_profile_ctrl_t;

#ifndef CONFIG_APP_CAL_WARMUP_MS
#define CONFIG_APP_CAL_WARMUP_MS 6500
#endif

#ifndef CONFIG_APP_CAL_SETTLE_MS
#define CONFIG_APP_CAL_SETTLE_MS 3500
#endif

#ifndef CONFIG_APP_OP_SETTLE_MS
#define CONFIG_APP_OP_SETTLE_MS 3500
#endif

#define AIR_CAL_MIN_PCT     10
#define AIR_CAL_STEP_PCT    5
#define AIR_CAL_POINTS      19 /* 10%, 15%, 20%, ..., 100% */

typedef struct {
	uint8_t  pwm_pct;
	uint16_t rpm;
	uint32_t power;
} cal_point_t;

typedef struct {
	bool        valid;
	uint32_t    max_rpm_103_ceil;
	cal_point_t pts[AIR_CAL_POINTS];
} cal_data_t;

#define DEFAULT_CL_START_PWM_PCT    80
#define DEFAULT_CL_LOWER_CLIP_PCT   25
#define DEFAULT_CL_CHECK_SEC        10
#define DEFAULT_CL_GAIN_DOWN_PCT    5
#define DEFAULT_CL_DN_THRESH_PCT    30
#define DEFAULT_CL_CAL_RPM_SHIFT    0
#define DEFAULT_CL_CAL_PWR_SHIFT    0
#define DEFAULT_CL_RPM_DROP_PCT     3
#define DEFAULT_CL_DEAD_DETECT_SEC  120
#define DEFAULT_CL_STAGE_TOTAL_SEC  600
#define DEFAULT_CL_CUTOFF_SEC       360

typedef struct {
	uint8_t  start_pwm_pct;
	uint8_t  lower_clip_pct;
	uint8_t  check_sec;
	uint8_t  gain_down_pct;
	int16_t  dn_thresh_pct;
	int8_t   cal_rpm_shift_pct;
	int8_t   cal_pwr_shift_pct;
	uint8_t  rpm_drop_pct;
	uint8_t  dead_detect_sec;
	uint16_t stage_total_sec;
	uint16_t cutoff_sec;
} closed_loop_ctrl_t;

#endif /* TELEMETRY_H_ */
