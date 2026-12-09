#ifndef POWER_MGMT_H
#define POWER_MGMT_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

/* Default schedule: Mon-Fri (bits 1..5), 08:00..18:00 (bits 8..18) */
#define DEFAULT_WDAY_MASK 0x3EU
#define DEFAULT_HOUR_MASK 0x0007FF00UL

typedef struct {
	uint32_t hour_mask; /* Bit h (0..23): 1 = update at hour h:00 */
	uint8_t wday_mask;  /* Bit d (0=Sun..6=Sat): 1 = update on weekday d */
} sched_cfg_t;

typedef struct {
	int vbat_mv;
	int percent;
	bool charging;
	bool charge_full;
} power_status_t;

int power_mgmt_init(void);
void power_mgmt_read_battery(power_status_t *status);

void power_mgmt_load_sched_cfg(sched_cfg_t *cfg);
void power_mgmt_save_sched_cfg(const sched_cfg_t *cfg);

bool power_mgmt_is_key1_pressed(void);
bool power_mgmt_is_key2_pressed(void);
bool power_mgmt_is_key3_pressed(void);

uint32_t power_mgmt_calc_sleep_sec(const struct tm *now_tm,
				   const sched_cfg_t *cfg,
				   struct tm *next_wake_tm);
void power_mgmt_enter_deep_sleep(uint32_t sleep_sec);

#endif /* POWER_MGMT_H */
