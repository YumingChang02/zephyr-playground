#ifndef JD79665_H
#define JD79665_H

#include <stdint.h>
#include <stddef.h>

#define EPD_WIDTH   800
#define EPD_HEIGHT  480

/* 1-bpp framebuffer in RAM (48,000 bytes): bit=1 White, bit=0 Black */
#define EPD_BW_BUF_SIZE ((EPD_WIDTH * EPD_HEIGHT) / 8)

/* JD79665 2-bpp pixel codes: 0b00=Black, 0b01=White, 0b10=Yellow, 0b11=Red */
#define EPD_COLOR_BLACK  0
#define EPD_COLOR_WHITE  1
#define EPD_COLOR_YELLOW 2
#define EPD_COLOR_RED    3

int jd79665_init(void);
void jd79665_display_bw(const uint8_t *bw_fb);
void jd79665_sleep(void);

#endif /* JD79665_H */
