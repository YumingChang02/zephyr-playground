#ifndef NET_CALENDAR_H
#define NET_CALENDAR_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

#define CAL_TOTAL_DAYS        14
#define CAL_MAX_EVENTS_DAY    8
#define CAL_TITLE_LEN         36

typedef enum {
	CAL_SRC_EXCHANGE = 0,
	CAL_SRC_GOOGLE   = 1,
} cal_source_t;

typedef struct {
	uint16_t start_min; /* Minutes from 00:00 (0..1440) */
	uint16_t end_min;   /* Minutes from 00:00 (0..1440) */
	cal_source_t source;
	bool all_day;
	char title[CAL_TITLE_LEN];
} cal_event_t;

typedef struct {
	char date_str[12]; /* YYYY-MM-DD */
	char wday_str[4];  /* MON, TUE, ... */
	uint8_t event_count;
	cal_event_t events[CAL_MAX_EVENTS_DAY];
} cal_day_t;

typedef struct {
	bool synced_from_net;
	struct tm now_tm;
	cal_day_t days[CAL_TOTAL_DAYS];
} cal_schedule_t;

void cal_load_sample_data(cal_schedule_t *sched, const struct tm *now_tm);
int cal_sync_network(cal_schedule_t *sched);

#endif /* NET_CALENDAR_H */
