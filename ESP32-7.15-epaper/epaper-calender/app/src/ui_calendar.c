#include "ui_calendar.h"
#include "gfx_canvas.h"
#include <stdio.h>
#include <string.h>

/* Layout geometry for 800x480 */
#define STATUS_BAR_H    39
#define BODY_Y          STATUS_BAR_H
#define BODY_H          (EPD_HEIGHT - STATUS_BAR_H) /* 441 */
#define DAY_COL_W       84
#define TIMELINE_X      (DAY_COL_W + 6)             /* 90 */
#define TIMELINE_W      378                         /* Fixed 378 px width for both 06-18 and 06-24 */
#define TIMELINE_START_MIN 360                      /* 06:00 */
#define LEFT_W          (TIMELINE_X + TIMELINE_W + 6) /* 474 */
#define RIGHT_X         LEFT_W
#define RIGHT_W         (EPD_WIDTH - LEFT_W)        /* 326 */

static void check_weekend_visibility(const cal_schedule_t *sched,
				     bool *show_sat, bool *show_sun)
{
	*show_sat = false;
	*show_sun = false;
	for (int d = 0; d < CAL_TOTAL_DAYS; d++) {
		if (sched->days[d].event_count == 0) {
			continue;
		}
		if (strcmp(sched->days[d].wday_str, "SAT") == 0) {
			*show_sat = true;
		} else if (strcmp(sched->days[d].wday_str, "SUN") == 0) {
			*show_sun = true;
		}
	}
}

static bool is_day_hidden(const cal_day_t *day, bool show_sat, bool show_sun)
{
	if (!show_sat && strcmp(day->wday_str, "SAT") == 0) {
		return true;
	}
	if (!show_sun && strcmp(day->wday_str, "SUN") == 0) {
		return true;
	}
	return false;
}

static bool has_evening_events(const cal_schedule_t *sched)
{
	for (int d = 0; d < 7; d++) {
		const cal_day_t *day = &sched->days[d];
		for (int e = 0; e < day->event_count; e++) {
			if (!day->events[e].all_day && day->events[e].end_min > 1080) {
				return true;
			}
		}
	}
	return false;
}

static void draw_status_bar(const cal_schedule_t *sched,
			    const power_status_t *pwr,
			    const struct tm *last_changed_tm,
			    bool show_evening)
{
	gfx_fill_rect(0, 0, EPD_WIDTH, STATUS_BAR_H, GFX_BLACK);

	/* Interleaved left title: WED  (06)  MM-DD  (12)  SYNC:OK  (18)  [(24)] */
	gfx_draw_text(18, 12, sched->days[0].wday_str, GFX_WHITE, GFX_BLACK, 2);

	const char *sync_str = sched->synced_from_net ? "SYNC:OK" : "SYNC:DEMO";
	int sync_w = (int)strlen(sync_str) * 12;

	if (show_evening) {
		/* 06 (90), 12 (216), 18 (342), 24 (468) */
		gfx_draw_text(126, 12, sched->days[0].date_str + 5, GFX_WHITE, GFX_BLACK, 2);
		gfx_draw_text(222 + (114 - sync_w) / 2, 12, sync_str, GFX_WHITE, GFX_BLACK, 2);
		const char *hrs[] = {"06", "12", "18", "24"};
		for (int i = 0; i < 4; i++) {
			int tx = TIMELINE_X + (i * TIMELINE_W) / 3 -
				 (i == 3 ? 12 : (i > 0 ? 6 : 0));
			gfx_draw_text(tx, 28, hrs[i], GFX_WHITE, GFX_BLACK, 1);
		}
	} else {
		/* 06 (90), 12 (279), 18 (468) */
		gfx_draw_text(157, 12, sched->days[0].date_str + 5, GFX_WHITE, GFX_BLACK, 2);
		gfx_draw_text(285 + (171 - sync_w) / 2, 12, sync_str, GFX_WHITE, GFX_BLACK, 2);
		const char *hrs[] = {"06", "12", "18"};
		for (int i = 0; i < 3; i++) {
			int tx = TIMELINE_X + (i * TIMELINE_W) / 2 -
				 (i == 2 ? 12 : (i > 0 ? 6 : 0));
			gfx_draw_text(tx, 28, hrs[i], GFX_WHITE, GFX_BLACK, 1);
		}
	}

	/* Last content-change timestamp and 5-bucket battery on right */
	const char *chg_tag = pwr->charge_full ? "FULL" : (pwr->charging ? "CHG" : "BAT");
	char right_buf[64];
	int len = snprintf(right_buf, sizeof(right_buf), "LAST %02d/%02d %02d:%02d %s %d%%",
			   last_changed_tm->tm_mon + 1, last_changed_tm->tm_mday,
			   last_changed_tm->tm_hour, last_changed_tm->tm_min,
			   chg_tag, pwr->percent);
	int rx = EPD_WIDTH - 8 - len * 12;
	gfx_draw_text(rx, 12, right_buf, GFX_WHITE, GFX_BLACK, 2);
}

static void draw_7day_timeline(const cal_schedule_t *sched,
			      bool show_sat, bool show_sun, bool show_evening)
{
	int tl_hours = show_evening ? 18 : 12;
	int tl_span_min = tl_hours * 60;
	int tl_end_min = TIMELINE_START_MIN + tl_span_min;
	int vis_rows = 5 + (show_sat ? 1 : 0) + (show_sun ? 1 : 0);
	int row_h = BODY_H / vis_rows; /* 88 px (5d), 73 px (6d), 63 px (7d) */
	int row_idx = 0;

	for (int d = 0; d < 7; d++) {
		const cal_day_t *day = &sched->days[d];
		if (is_day_hidden(day, show_sat, show_sun)) {
			continue;
		}
		int ry = BODY_Y + row_idx * row_h;

		/* Row separator */
		if (row_idx > 0) {
			gfx_draw_hline(0, ry, LEFT_W, GFX_BLACK);
		}
		row_idx++;

		/* Day label column */
		if (d == 0) {
			gfx_fill_rect(4, ry + 4, DAY_COL_W - 8, row_h - 8, GFX_BLACK);
			gfx_draw_text(10, ry + 12, day->wday_str, GFX_WHITE, GFX_BLACK, 2);
			gfx_draw_text(10, ry + 34, day->date_str + 5, GFX_WHITE, GFX_BLACK, 1);
		} else {
			gfx_draw_text(10, ry + 12, day->wday_str, GFX_BLACK, GFX_WHITE, 2);
			gfx_draw_text(10, ry + 34, day->date_str + 5, GFX_BLACK, GFX_WHITE, 1);
		}

		/* 06-18h (or 06-24h) timeline track */
		int bar_y = ry + 4;
		int bar_h = row_h - 8;
		gfx_draw_rect(TIMELINE_X, bar_y, TIMELINE_W, bar_h, GFX_BLACK);

		/* 6h tick marks (12, and 18 when 06-24) */
		for (int h = 12; h < 6 + tl_hours; h += 6) {
			int tx = TIMELINE_X + ((h - 6) * TIMELINE_W) / tl_hours;
			gfx_draw_vline(tx, bar_y - 2, bar_h + 4, GFX_BLACK);
		}

		/* Check if day mixes all-day and timed events */
		bool has_allday = false;
		bool has_timed = false;
		for (int e = 0; e < day->event_count; e++) {
			if (day->events[e].all_day) {
				has_allday = true;
			} else {
				has_timed = true;
			}
		}

		/* Track last end pixel in 2 timed sub-lanes to avoid overlapping bars */
		int lane_end[2] = {-1, -1};
		int ev_sx[CAL_MAX_EVENTS_DAY];
		int ev_w[CAL_MAX_EVENTS_DAY];
		int ev_ey[CAL_MAX_EVENTS_DAY];
		int ev_eh[CAL_MAX_EVENTS_DAY];

		/* Pass 1: Render event bars on timeline */
		for (int e = 0; e < day->event_count; e++) {
			const cal_event_t *ev = &day->events[e];
			int s_min = ev->all_day ? TIMELINE_START_MIN : ev->start_min;
			int e_min = ev->all_day ? tl_end_min : ev->end_min;
			if (e_min <= TIMELINE_START_MIN || s_min >= tl_end_min) {
				ev_w[e] = 0;
				continue;
			}
			if (s_min < TIMELINE_START_MIN) {
				s_min = TIMELINE_START_MIN;
			}
			if (e_min > tl_end_min) {
				e_min = tl_end_min;
			}

			int sx = TIMELINE_X + ((s_min - TIMELINE_START_MIN) * TIMELINE_W) / tl_span_min;
			int ex = TIMELINE_X + ((e_min - TIMELINE_START_MIN) * TIMELINE_W) / tl_span_min;
			int w = ex - sx;
			if (w < 6) {
				w = 6;
			}
			if (sx + w > TIMELINE_X + TIMELINE_W - 1) {
				w = TIMELINE_X + TIMELINE_W - 1 - sx;
			}

			int ey = bar_y + 2;
			int eh = bar_h - 4; /* 49 px */

			if (has_allday && has_timed) {
				if (ev->all_day) {
					eh = 18;
				} else {
					ey = bar_y + 21;
					eh = bar_h - 23; /* 30 px */
				}
			} else if (!ev->all_day) {
				bool overlaps_next = (e + 1 < day->event_count &&
						      !day->events[e + 1].all_day &&
						      day->events[e + 1].start_min < ev->end_min);
				if (sx < lane_end[0]) {
					ey = bar_y + 2 + (eh / 2) + 1;
					eh = eh - (eh / 2) - 1;
					lane_end[1] = sx + w;
				} else if (overlaps_next) {
					eh = eh / 2;
					lane_end[0] = sx + w;
				} else {
					lane_end[0] = sx + w;
				}
			}

			ev_sx[e] = sx;
			ev_w[e] = w;
			ev_ey[e] = ey;
			ev_eh[e] = eh;

			if (ev->source == CAL_SRC_EXCHANGE) {
				gfx_fill_rect(sx, ey, w, eh, GFX_BLACK);
			} else {
				gfx_fill_hatched_rect(sx, ey, w, eh, GFX_BLACK, GFX_WHITE);
				gfx_draw_rect(sx, ey, w, eh, GFX_BLACK);
			}
		}

		/* Pass 2: Draw full event title centered at each bar's midpoint */
		int vis_cnt = 0;
		for (int e = 0; e < day->event_count; e++) {
			if (ev_w[e] > 0) {
				vis_cnt++;
			}
		}

		int prev_lbl_end = -1;
		int prev_lbl_y = -1;
		int vis_idx = 0;
		for (int e = 0; e < day->event_count; e++) {
			if (ev_w[e] <= 0) {
				continue;
			}
			const cal_event_t *ev = &day->events[e];
			int sx = ev_sx[e];
			int w = ev_w[e];
			int ey = ev_ey[e];
			int eh = ev_eh[e];

			int tw = gfx_measure_utf8_width(ev->title);
			int max_lbl_w = TIMELINE_W - 6;
			int draw_w = (tw < max_lbl_w) ? tw : max_lbl_w;

			int mid_x = sx + w / 2;
			int tx = mid_x - draw_w / 2;
			if (tx < TIMELINE_X + 3) {
				tx = TIMELINE_X + 3;
			}
			if (tx + draw_w > TIMELINE_X + TIMELINE_W - 3) {
				tx = TIMELINE_X + TIMELINE_W - 3 - draw_w;
			}

			int ty = ey + (eh - 16) / 2;
			if (vis_cnt == 2 && eh >= 40) {
				/* Two items in row: place 1st up, 2nd down */
				ty = (vis_idx == 0) ? (ey + 3) : (ey + eh - 19);
			} else if (eh >= 40 && tx < prev_lbl_end && prev_lbl_y >= 0) {
				/* Stagger vertically if adjacent labels would overlap horizontally */
				if (prev_lbl_y <= ey + eh / 2 - 8) {
					ty = ey + eh - 19;
				} else {
					ty = ey + 3;
				}
			}
			vis_idx++;

			bool fits_inside = (w >= draw_w + 6);
			if (fits_inside && ev->source == CAL_SRC_EXCHANGE) {
				gfx_draw_utf8_clipped(tx, ty, draw_w, ev->title,
						      GFX_WHITE, GFX_BLACK);
			} else {
				gfx_fill_rect(tx - 2, ty - 1, draw_w + 4, 18, GFX_WHITE);
				gfx_draw_utf8_clipped(tx, ty, draw_w, ev->title,
						      GFX_BLACK, GFX_WHITE);
			}

			prev_lbl_end = tx + draw_w + 4;
			prev_lbl_y = ty;
		}
	}
}

static void draw_next_week_list(const cal_schedule_t *sched,
				bool show_sat, bool show_sun)
{
	/* Vertical divider */
	gfx_fill_rect(RIGHT_X - 1, BODY_Y, 2, BODY_H, GFX_BLACK);

	int list_y = BODY_Y;
	int vis_rows = 5 + (show_sat ? 1 : 0) + (show_sun ? 1 : 0);
	int day_h = (EPD_HEIGHT - list_y) / vis_rows; /* 88 px (5d), 73 px (6d), 63 px (7d) */
	int row_idx = 0;

	for (int i = 0; i < 7; i++) {
		int d = 7 + i;
		const cal_day_t *day = &sched->days[d];
		if (is_day_hidden(day, show_sat, show_sun)) {
			continue;
		}
		int ry = list_y + row_idx * day_h;

		if (row_idx > 0) {
			gfx_draw_hline(RIGHT_X + 4, ry, RIGHT_W - 8, GFX_BLACK);
		}
		row_idx++;

		char hdr[24];
		snprintf(hdr, sizeof(hdr), "%s %s", day->wday_str, day->date_str + 5);
		gfx_draw_text(RIGHT_X + 8, ry + 4, hdr, GFX_BLACK, GFX_WHITE, 1);

		if (day->event_count == 0) {
			gfx_draw_text(RIGHT_X + 12, ry + 16, "- No events", GFX_BLACK, GFX_WHITE, 1);
			continue;
		}

		int ey = ry + 12;
		int max_ey = ry + day_h;
		int shown = 0;
		for (int e = 0; e < day->event_count; e++) {
			if (ey + 16 > max_ey) {
				break;
			}
			const cal_event_t *ev = &day->events[e];
			char item[44];
			snprintf(item, sizeof(item), "%c %s",
				 ev->source == CAL_SRC_EXCHANGE ? '*' : 'o', ev->title);
			int next_y = gfx_draw_utf8_wrapped(RIGHT_X + 8, ey, RIGHT_W - 14,
							   max_ey - ey, item,
							   GFX_BLACK, GFX_WHITE);
			ey = (next_y > ey) ? next_y : (ey + 16);
			shown++;
		}
		if (shown < day->event_count && ey + 8 <= max_ey) {
			char more[16];
			snprintf(more, sizeof(more), "+%d more", day->event_count - shown);
			gfx_draw_text(RIGHT_X + 10, ey + 1, more, GFX_BLACK, GFX_WHITE, 1);
		}
	}
}

void ui_render_calendar(const cal_schedule_t *sched,
			const power_status_t *pwr,
			const struct tm *last_changed_tm)
{
	bool show_sat = false, show_sun = false;
	check_weekend_visibility(sched, &show_sat, &show_sun);
	bool show_evening = has_evening_events(sched);
	gfx_clear(GFX_WHITE);
	draw_status_bar(sched, pwr, last_changed_tm, show_evening);
	draw_7day_timeline(sched, show_sat, show_sun, show_evening);
	draw_next_week_list(sched, show_sat, show_sun);
}

void ui_render_schedule_menu(const sched_cfg_t *cfg, int cursor_idx)
{
	static const char *const wdays[7] = {
		"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"
	};

	gfx_clear(GFX_WHITE);

	/* Header */
	gfx_fill_rect(0, 0, EPD_WIDTH, 42, GFX_BLACK);
	gfx_draw_text(16, 13, "UPDATE SCHEDULE SETTINGS (NVS)", GFX_WHITE, GFX_BLACK, 2);

	/* Section 1: Weekdays (items 0..6) */
	gfx_draw_text(16, 54, "ACTIVE WEEKDAYS:", GFX_BLACK, GFX_WHITE, 2);
	int box_w = 104;
	int box_h = 44;
	for (int d = 0; d < 7; d++) {
		int x = 16 + d * 110;
		int y = 80;
		bool sel = (cursor_idx == d);
		bool on = (cfg->wday_mask & (1U << d)) != 0;
		uint8_t fg = sel ? GFX_WHITE : GFX_BLACK;
		uint8_t bg = sel ? GFX_BLACK : GFX_WHITE;

		gfx_fill_rect(x, y, box_w, box_h, bg);
		gfx_draw_rect(x, y, box_w, box_h, GFX_BLACK);
		if (sel) {
			gfx_draw_rect(x + 2, y + 2, box_w - 4, box_h - 4, GFX_WHITE);
		}
		char lbl[16];
		snprintf(lbl, sizeof(lbl), "[%c] %s", on ? 'X' : ' ', wdays[d]);
		gfx_draw_text(x + 12, y + 15, lbl, fg, bg, 1);
	}

	/* Section 2: Hours 00..23 (items 7..30) in 4x6 grid */
	gfx_draw_text(16, 142, "ACTIVE HOURS (00:00 - 23:00):", GFX_BLACK, GFX_WHITE, 2);
	int hw = 122;
	int hh = 54;
	for (int h = 0; h < 24; h++) {
		int col = h % 6;
		int row = h / 6;
		int x = 16 + col * 128;
		int y = 172 + row * 62;
		bool sel = (cursor_idx == (7 + h));
		bool on = (cfg->hour_mask & (1UL << h)) != 0;
		uint8_t fg = sel ? GFX_WHITE : GFX_BLACK;
		uint8_t bg = sel ? GFX_BLACK : GFX_WHITE;

		gfx_fill_rect(x, y, hw, hh, bg);
		gfx_draw_rect(x, y, hw, hh, GFX_BLACK);
		if (sel) {
			gfx_draw_rect(x + 2, y + 2, hw - 4, hh - 4, GFX_WHITE);
		}
		char lbl[16];
		snprintf(lbl, sizeof(lbl), "[%c] %02d:00", on ? 'X' : ' ', h);
		gfx_draw_text(x + 12, y + 20, lbl, fg, bg, 1);
	}

	/* Footer legend */
	gfx_fill_rect(0, 434, EPD_WIDTH, 46, GFX_BLACK);
	gfx_draw_text(16, 449, "KEY1: Next  |  KEY2: Toggle  |  KEY3: Save & Exit",
		      GFX_WHITE, GFX_BLACK, 2);
}
