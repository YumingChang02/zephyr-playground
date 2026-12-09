#ifndef FONT_ZH16_H
#define FONT_ZH16_H

#include <stdint.h>

/**
 * Look up a 16px-tall bitmap glyph for Unicode code point `cp`.
 * Sets `*out_w` to 8 (1 byte/row, 16 bytes total) or 16 (2 bytes/row, 32 bytes total).
 * Falls back to a replacement glyph if `cp` is not in the font tables.
 */
const uint8_t *font_zh16_get_glyph(uint32_t cp, int *out_w);

#endif /* FONT_ZH16_H */
