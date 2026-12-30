#include "power_chips.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#define CHARGER_ADDR 0x6B
#define GAUGE_ADDR 0x36
#define METER_ADDR 0x40

static const struct device *const bus = DEVICE_DT_GET(DT_NODELABEL(i2c0));

static int read16(uint8_t addr, uint8_t reg, uint16_t *val)
{
	uint8_t buf[2];
	int err = i2c_write_read(bus, addr, &reg, 1, buf, sizeof(buf));

	if (err == 0) {
		*val = sys_get_be16(buf);
	}
	return err;
}

static int write16(uint8_t addr, uint8_t reg, uint16_t val)
{
	uint8_t buf[3] = {reg, val >> 8, val & 0xFF};

	return i2c_write(bus, buf, sizeof(buf), addr);
}

/* ---- BQ25601 ---- */

#define BQ_INPUT 0x00
#define BQ_CHARGE_CURRENT 0x02
#define BQ_CHARGE_VOLTAGE 0x04
#define BQ_TIMERS 0x05
#define BQ_POWER_PATH 0x07
#define BQ_STATUS 0x08
#define BQ_FAULT 0x09
#define BQ_PART 0x0B

int charger_configure(uint16_t usb_limit_ma, int *fixed)
{
	/* Watchdog off first, or the charge current goes back to 2.04 A after 40 s */
	const uint8_t want[][2] = {
		{BQ_TIMERS, 0x8D},         /* watchdog off, 10 h timer, 90 C chip limit */
		{BQ_CHARGE_CURRENT, 0x91}, /* 1020 mA */
		{BQ_CHARGE_VOLTAGE, 0x58}, /* 4.208 V */
		{BQ_INPUT, (usb_limit_ma - 100U) / 100U}, /* also clears EN_HIZ */
	};
	uint8_t val;
	int err = i2c_reg_read_byte(bus, CHARGER_ADDR, BQ_PART, &val);

	*fixed = 0;
	if (err) {
		return err;
	}
	if (((val >> 3) & 0x0F) != 0x02) {
		return -ENODEV;
	}
	for (size_t i = 0; i < ARRAY_SIZE(want); i++) {
		err = i2c_reg_read_byte(bus, CHARGER_ADDR, want[i][0], &val);
		if (err) {
			return err;
		}
		if (val == want[i][1]) {
			continue;
		}
		err = i2c_reg_write_byte(bus, CHARGER_ADDR, want[i][0], want[i][1]);
		if (err) {
			return err;
		}
		(*fixed)++;
	}
	return 0;
}

int charger_read(struct charger_status *out)
{
	uint8_t val;
	int err = i2c_reg_read_byte(bus, CHARGER_ADDR, BQ_STATUS, &val);

	if (err) {
		return err;
	}
	out->usb_ok = (val & BIT(2)) != 0U;
	out->charge = (val >> 3) & 0x03;
	out->hot_chip = (val & BIT(1)) != 0U;
	return i2c_reg_read_byte(bus, CHARGER_ADDR, BQ_FAULT, &out->fault);
}

int charger_ship_mode(bool enter)
{
	return i2c_reg_write_byte(bus, CHARGER_ADDR, BQ_POWER_PATH, enter ? 0x6C : 0x4C);
}

/* ---- MAX17048 ---- */

#define MAX_VCELL 0x02
#define MAX_SOC 0x04
#define MAX_MODE 0x06
#define MAX_CONFIG 0x0C
#define MAX_CONFIG_SLEEP BIT(7)
#define MAX_CONFIG_ALERT BIT(5)

int gauge_wake(void)
{
	uint16_t cfg;
	int err = read16(GAUGE_ADDR, MAX_CONFIG, &cfg);

	if (err == 0 && (cfg & MAX_CONFIG_SLEEP)) {
		err = write16(GAUGE_ADDR, MAX_CONFIG, cfg & ~MAX_CONFIG_SLEEP);
	}
	return err ? err : write16(GAUGE_ADDR, MAX_MODE, 0x0000);
}

int gauge_sleep(void)
{
	uint16_t cfg;
	int err = write16(GAUGE_ADDR, MAX_MODE, 0x2000);

	if (err == 0) {
		err = read16(GAUGE_ADDR, MAX_CONFIG, &cfg);
	}
	return err ? err : write16(GAUGE_ADDR, MAX_CONFIG, cfg | MAX_CONFIG_SLEEP);
}

int gauge_read(uint16_t *mv, uint8_t *pct)
{
	uint16_t v;
	uint16_t soc;
	int err = read16(GAUGE_ADDR, MAX_VCELL, &v);

	if (err == 0) {
		err = read16(GAUGE_ADDR, MAX_SOC, &soc);
	}
	if (err == 0) {
		*mv = (uint16_t)((uint32_t)v * 5U / 64U); /* 78.125 uV */
		*pct = (uint8_t)MIN((soc + 128U) >> 8, 100U);
	}
	return err;
}

int gauge_clear_alert(bool *was_pending)
{
	uint16_t cfg;
	int err = read16(GAUGE_ADDR, MAX_CONFIG, &cfg);

	*was_pending = err == 0 && (cfg & MAX_CONFIG_ALERT);
	return *was_pending ? write16(GAUGE_ADDR, MAX_CONFIG, cfg & ~MAX_CONFIG_ALERT) : err;
}

/* ---- INA226 ---- */

#define INA_CONFIG 0x00
#define INA_SHUNT 0x01
#define INA_BUS 0x02
#define INA_MAKER 0xFE

int meter_run(bool on)
{
	uint16_t id;
	int err = read16(METER_ADDR, INA_MAKER, &id);

	if (err == 0 && id != 0x5449) {
		err = -ENODEV;
	}
	/* On: 16-sample average, a new value about every 35 ms */
	return err ? err : write16(METER_ADDR, INA_CONFIG, on ? 0x4527 : 0x4520);
}

int meter_read(uint16_t *mv, int32_t *ua)
{
	uint16_t v;
	uint16_t shunt;
	int err = read16(METER_ADDR, INA_BUS, &v);

	if (err == 0) {
		err = read16(METER_ADDR, INA_SHUNT, &shunt);
	}
	if (err == 0) {
		*mv = (uint16_t)((uint32_t)v * 5U / 4U); /* 1.25 mV */
		*ua = (int32_t)(int16_t)shunt * 125;     /* 2.5 uV over 20 mOhm */
	}
	return err;
}
