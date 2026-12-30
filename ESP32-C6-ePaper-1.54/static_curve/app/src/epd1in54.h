#ifndef EPD_1IN54_H_
#define EPD_1IN54_H_

#include <stdint.h>
#include <stdbool.h>

#define EPD_WIDTH       200
#define EPD_HEIGHT      200
#define EPD_BUFFER_SIZE ((EPD_WIDTH * EPD_HEIGHT) / 8) // 5000 bytes

int board_power_init(void); /* Call first in main(): latches battery power */
int epd_init(void);
void epd_clear_black(void);
void epd_clear_white(void);
void epd_draw_pixel(int x, int y, bool colored);
void epd_display_frame(void);
void epd_deep_sleep(void);
void epd_power_off(void);
void epd_battery_power_off(void);

#endif /* EPD_1IN54_H_ */
