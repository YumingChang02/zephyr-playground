#ifndef GFX_CANVAS_H
#define GFX_CANVAS_H

#include <stdint.h>
#include <stdbool.h>
#include "jd79665.h"

#define GFX_BLACK 0
#define GFX_WHITE 1

void gfx_clear(uint8_t color);
uint8_t *gfx_get_buffer(void);

void gfx_draw_pixel(int x, int y, uint8_t color);
void gfx_draw_hline(int x, int y, int w, uint8_t color);
void gfx_draw_vline(int x, int y, int h, uint8_t color);
void gfx_draw_rect(int x, int y, int w, int h, uint8_t color);
void gfx_fill_rect(int x, int y, int w, int h, uint8_t color);
void gfx_fill_hatched_rect(int x, int y, int w, int h, uint8_t fg, uint8_t bg);

void gfx_draw_char(int x, int y, char c, uint8_t fg, uint8_t bg, int scale);
void gfx_draw_text(int x, int y, const char *str, uint8_t fg, uint8_t bg, int scale);
void gfx_draw_text_clipped(int x, int y, int max_w, const char *str, uint8_t fg, uint8_t bg, int scale);

int gfx_measure_utf8_width(const char *str);
void gfx_draw_utf8_clipped(int x, int y, int max_w, const char *str, uint8_t fg, uint8_t bg);
int gfx_draw_utf8_wrapped(int x, int y, int max_w, int max_h, const char *str, uint8_t fg, uint8_t bg);

#endif /* GFX_CANVAS_H */
