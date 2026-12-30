#ifndef POWER_CHIPS_H_
#define POWER_CHIPS_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Register access for the three I2C chips. See sections 5, 6 and 8 of
 * wireless-uart-firmware-guide.md. All functions return 0 or a negative errno.
 */

/* ---- BQ25601 charger ---- */

struct charger_status {
	bool usb_ok;    /* input power good */
	uint8_t charge; /* 0 not charging, 1 pre-charge, 2 fast charge, 3 done */
	bool hot_chip;  /* slowed down by its own temperature */
	uint8_t fault;  /* REG09 as read, 0 = none */
};

/** Write every setting that is wrong; *fixed counts them. Checks the part number. */
int charger_configure(uint16_t usb_limit_ma, int *fixed);
int charger_read(struct charger_status *out);
/** Cut the battery off from the board in about 10 s, or cancel that. */
int charger_ship_mode(bool enter);

/* ---- MAX17048 fuel gauge ---- */

int gauge_wake(void);
int gauge_sleep(void);
int gauge_read(uint16_t *mv, uint8_t *pct);
/** Clear a pending low-battery alert, which holds the power button line low. */
int gauge_clear_alert(bool *was_pending);

/* ---- INA226 meter on the H1 supply ---- */

int meter_run(bool on);
int meter_read(uint16_t *mv, int32_t *ua); /* current without calibration */

#endif /* POWER_CHIPS_H_ */
