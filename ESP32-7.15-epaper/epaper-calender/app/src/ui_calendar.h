#ifndef UI_CALENDAR_H
#define UI_CALENDAR_H

#include "net_calendar.h"
#include "power_mgmt.h"
#include <time.h>

void ui_render_calendar(const cal_schedule_t *sched,
			const power_status_t *pwr,
			const struct tm *last_changed_tm);

void ui_render_schedule_menu(const sched_cfg_t *cfg, int cursor_idx);

#endif /* UI_CALENDAR_H */
