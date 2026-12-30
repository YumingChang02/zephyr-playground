#ifndef POWER_H_
#define POWER_H_

#include "app_config.h"

#include <stdbool.h>
#include <stdint.h>

struct power_status {
	/* Chips that answered last time */
	bool charger_ok;
	bool gauge_ok;
	bool meter_ok;

	enum app_h1_vcc vcc;
	const char *vcc_off_reason; /* why H1 was switched off by itself, or NULL */
	uint16_t h1_mv;
	int32_t h1_ma;

	bool usb;
	uint8_t charge; /* see struct charger_status */
	bool charger_hot;
	uint8_t charger_fault;
	uint16_t batt_mv; /* 0 = no battery or unknown */
	uint8_t batt_pct;
	bool batt_low;
};

/**
 * @brief Set up charger, gauge and meter, and start watching them. H1 stays off.
 *
 * Does not return if the battery is empty and there is no USB power.
 * @param on_short_press Called from the power thread; must not block.
 */
void power_init(void (*on_short_press)(void));

/**
 * @brief Switch the H1 supply (blocks up to 5 s while H1 drains). Not saved.
 * @return 0, -ENODEV without a working meter, -EBUSY if H1 does not drain,
 *         -EPERM if the battery is too low.
 */
int power_set_vcc(enum app_h1_vcc want);

void power_get_status(struct power_status *out);

/** Text for the last result of power_set_vcc(). */
const char *power_strerror(int err);

/** Ask the power thread to turn the board off: fully on battery, deep sleep on USB. */
void power_request_off(bool deep_sleep_only);

/** Average H1 current without calibration, for `wuart cal`. */
int power_meter_average(int32_t *ua);

#endif /* POWER_H_ */
