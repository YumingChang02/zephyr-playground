#ifndef PANEL_H_
#define PANEL_H_

#include <stdint.h>

#define PANEL_W 240
#define PANEL_H 320

/**
 * @brief Power up and initialise the ST7789 screen (takes about half a second).
 *
 * Works after every panel_off(); Zephyr's own driver can only do this once.
 */
int panel_on(void);

/**
 * @brief Turn the screen off with all its signals low, so that they cannot feed it.
 */
void panel_off(void);

/**
 * @brief Write big-endian RGB565 pixels to full-width rows.
 */
int panel_write_rows(uint16_t y, uint16_t rows, const uint16_t *pixels);

#endif /* PANEL_H_ */
