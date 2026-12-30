# Wireless UART board: firmware guide

Written 2026-12-30 for `PCB1_1` / `Schematic1_1`, ESP32-C5-WROOM-1-N16R8 (V1.2), ESP-IDF 6.x.

Pin assignments come from the board's own netlist. Register values come from the BQ25601 and TPS63802 datasheets. MAX17048 details come from SparkFun's MAX1704x library, not the datasheet. **The code has not been compiled or run, and the board has not been built.** Items marked **[check]** need confirming on hardware.

## 1. Rules that protect the hardware

1. **Set `VCC_SEL` before `VCC_EN`.** Never change the voltage while the output is on.
2. **Turn H1 off and wait 200 ms before changing its voltage.** The board drains H1 to near 0 V whenever `VCC_EN` is low (Q2, Q3, R35). A target with very large capacitors needs longer.
3. **Set the charge current at every boot.** The charger's own default is 2.04 A, too much if only one cell is connected. Use 1 A.
4. **Turn the charger watchdog off.** Otherwise it expires after 40 s and the charge current goes back to 2.04 A.
5. **Drive all LCD signals low before turning LCD power off.** Otherwise the pins feed power into the unpowered screen.
6. **Never set `OTG_CONFIG`** (REG01 bit 5). It makes the charger drive 5 V out of the USB-C connector.
7. **Leave UART flow control off by default.** `CTS` is pulled high, so with nothing connected the transmitter would stall.

## 2. Pin map

| GPIO | Net | Direction | Notes |
|---|---|---|---|
| 0 | `PWR_INT` | in | Power button, charger INT and gauge alert, all active low. 10 k pull-up. The only button that can wake deep sleep |
| 1 | `RTS` | out | To H1 `RTS` |
| 2 | `SCK` | I2C clock | 4.7 k pull-up |
| 3 | `SDA` | I2C data | 4.7 k pull-up |
| 4 | `LCD_EN` | out | High = LCD power on. 100 k pull-down, so off by default |
| 5 | `MOSI` | out | LCD data |
| 6 | `SCLK` | out | LCD clock |
| 7 | `VCC_EN` | out | High = H1 `VCC` on. 100 k pull-down, so off by default |
| 8 | `LCD_DC` | out | |
| 9 | `LCD_CS` | out | Active low |
| 10 | `LCD_BL` | out (PWM) | Backlight, probably active high **[check]** |
| 11 | `TX` | out | To H1 `TX` |
| 12 | `RX` | in | From H1 `RX` |
| 13 / 14 | USB D- / D+ | USB | Flashing, console and JTAG. Do not reuse |
| 23 | `CTS` | in | From H1 `CTS` |
| 24 | `C-S1` | in | Wheel, one direction. Active low, 10 k + 100 nF |
| 25 | `CC-S1` | in | Wheel, other direction. Active low, 10 k + 100 nF |
| 26 | `T-S1` | in | Wheel push. Active low, 10 k + 100 nF |
| 27 | `VCC_SEL` | out | **High = 5 V, low = 3.3 V** |
| 28 | `BOOT` | in | Boot button SW2, active low. Usable as a button after boot |

- If the wheel feels reversed, swap GPIO 24 and 25 in software.
- GPIO 7, 25, 26, 27 and 28 are strapping pins. The board's resistors suit normal boot, so configure them only after startup.
- H1 pin order: `VCC`, `TX`, `RX`, `GND`, `RTS`, `CTS`. Names are from this board's side, so H1 `TX` goes to the target's RX.

**Buttons:** SW1 = power, SW2 = boot, SW3 = reset. To enter download mode, hold SW2, tap SW3, then release SW2.

## 3. I2C devices (400 kHz maximum)

| Device | Address | Job |
|---|---|---|
| BQ25601 | `0x6B` | Charger, power path, full power-off |
| MAX17048 | `0x36` | Battery voltage and percentage |
| INA226 | `0x40` | H1 voltage and current |

BQ25601 registers are 8-bit. MAX17048 and INA226 registers are 16-bit, high byte first.

## 4. Startup order

1. Set safe outputs: `VCC_EN` = 0, `LCD_EN` = 0, all LCD signals low.
2. Start I2C and configure the charger (section 5).
3. Read the gauge (section 6). Stop here if the battery is too low.
4. Turn on the LCD (section 7).
5. Set up the UART, **then** turn on H1 `VCC` if the saved settings ask for it (sections 8 and 9).
6. Start Wi-Fi or Bluetooth.

```c
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum { PIN_INT=0, PIN_RTS=1, PIN_SCL=2, PIN_SDA=3, PIN_LCD_EN=4, PIN_MOSI=5,
       PIN_SCLK=6, PIN_VCC_EN=7, PIN_DC=8, PIN_CS=9, PIN_BL=10, PIN_TX=11,
       PIN_RX=12, PIN_CTS=23, PIN_WHEEL_A=24, PIN_WHEEL_B=25, PIN_WHEEL_OK=26,
       PIN_VCC_SEL=27, PIN_BOOT=28 };

static void out_low(int p) {
    gpio_set_level(p, 0);
    gpio_set_direction(p, GPIO_MODE_OUTPUT);
}

void board_safe_init(void) {
    // After deep sleep, wake pin GPIO0 must be handed back to normal GPIO use.
    rtc_gpio_deinit(PIN_INT);
    const int low[] = { PIN_VCC_EN, PIN_VCC_SEL, PIN_LCD_EN, PIN_MOSI,
                        PIN_SCLK, PIN_DC, PIN_CS, PIN_BL };
    for (int i = 0; i < sizeof low / sizeof low[0]; i++) out_low(low[i]);

    gpio_config_t in = {
        .pin_bit_mask = 1ULL<<PIN_INT | 1ULL<<PIN_WHEEL_A | 1ULL<<PIN_WHEEL_B |
                        1ULL<<PIN_WHEEL_OK | 1ULL<<PIN_BOOT,
        .mode = GPIO_MODE_INPUT };          // pull-ups are on the board
    gpio_config(&in);
}
```

## 5. Charger: BQ25601 (`0x6B`)

### Values to write at every boot

| Register | Write | Meaning |
|---|---|---|
| `0x05` | `0x8D` | Watchdog off, safety timer 10 h, chip temperature limit 90 °C (default 110 °C) |
| `0x02` | `0x91` | Charge current 1020 mA |
| `0x04` | `0x58` | Charge to 4.208 V (default) |
| `0x00` | `0x04` | Input limit 500 mA, `EN_HIZ` cleared |

- **Charge current** = value x 60 mA in bits 5:0, with bit 7 kept at 1. `0x91` = 1020 mA, `0x99` = 1500 mA. Stay within the rating of the **smaller single cell**: if one cell disconnects, the other takes all the current.
- **Input limit** = 100 mA + value x 100 mA in bits 4:0. `0x04` = 500 mA, `0x0E` = 1500 mA.
- The board starts at a 500 mA input limit, so charging stays slow until you raise it. The firmware cannot read what the USB-C source offers, so make 1500 mA a user setting. If a weak source sags, the charger backs off by itself at 4.5 V.
- **After waking from full power-off, `EN_HIZ` is 1 and USB is ignored.** Writing REG00 at boot fixes this.
- **Battery temperature sensors (TH1 and TH2, factory-fitted in the current order files; R33 is left empty).** The charger (U6) handles them in hardware: charging stops below about 0 °C and above about 60 °C, slows down below about 10 °C, and uses a lower voltage above about 45 °C. Both sensors share its single input, so it sees a blend of the two cells. Firmware cannot read the temperature, only the state in register `0x09`.
  - **If you build a board without the sensors:** fit R33 (4.99 k) instead. The charger always sees "normal", so do not charge where cells may be below 0 °C or above 45 °C.
  - **Sensors fitted (normal build):** `NCP15XH103F03RC` (0402, 10 k) at **both** TH1 (under BT2) and TH2 (under BT1), with **R33 left empty**. Do not use a 0603 part: it is too tall and would press on the cell. With only one fitted, the charger reads too cold and slows or stops charging.
  - **Limit:** if only one cell overheats while the other stays at 25 to 45 °C, charging stops only when the hot one reaches about 70 to 78 °C.
  - The sensors do nothing while the battery is discharging.

### Status

| Register | Bits | Meaning |
|---|---|---|
| `0x08` | 7:5 | 000 no input, 001 USB 500 mA, 011 adapter |
| `0x08` | 4:3 | 00 not charging, 01 pre-charge, 10 fast charge, 11 done |
| `0x08` | 2 | Input power good |
| `0x08` | 1 | Slowing down because the chip is hot |
| `0x09` | 5:4 | 00 OK, 01 input fault, 10 overheated, 11 safety timer expired |
| `0x09` | 3 | Battery over-voltage |
| `0x09` | 2:0 | Battery temperature: 000 normal, 010 warm, 011 cool, 101 cold, 110 hot |
| `0x0B` | 6:3 | Part number, must read `0010` |

```c
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t chg, gauge, meter;

esp_err_t bq_write(uint8_t r, uint8_t v) {
    uint8_t b[2] = { r, v };
    return i2c_master_transmit(chg, b, 2, 100);
}
esp_err_t bq_read(uint8_t r, uint8_t *v) {
    return i2c_master_transmit_receive(chg, &r, 1, v, 1, 100);
}

void i2c_start(void) {
    i2c_master_bus_config_t c = {
        .i2c_port = -1, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7 };
    ESP_ERROR_CHECK(i2c_new_master_bus(&c, &bus));
    i2c_device_config_t d = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                              .device_address = 0x6B, .scl_speed_hz = 400000 };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &d, &chg));
    d.device_address = 0x36;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &d, &gauge));
    d.device_address = 0x40;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &d, &meter));
}

esp_err_t charger_init(void) {
    uint8_t id;
    esp_err_t e = bq_read(0x0B, &id);
    if (e != ESP_OK) return e;
    if (((id >> 3) & 0x0F) != 0x02) return ESP_ERR_NOT_FOUND;
    if ((e = bq_write(0x05, 0x8D)) != ESP_OK) return e;   // watchdog off first
    if ((e = bq_write(0x02, 0x91)) != ESP_OK) return e;   // 1020 mA
    if ((e = bq_write(0x04, 0x58)) != ESP_OK) return e;   // 4.208 V
    return bq_write(0x00, 0x04);                          // 500 mA in, HIZ off
}
```

If `charger_init()` fails, retry it and show an error. Do not continue silently: the charge current would still be 2.04 A.

## 6. Fuel gauge: MAX17048 (`0x36`)

| Register | Name | Conversion |
|---|---|---|
| `0x02` | `VCELL` | x 78.125 µV |
| `0x04` | `SOC` | / 256 = percent |
| `0x06` | `MODE` | `0x4000` quick start, `0x2000` allow sleep |
| `0x0C` | `CONFIG` | Default `0x971C`. Bit 7 sleep, bit 5 alert flag, bits 4:0 low-battery level (32 - value, in %) |
| `0x16` | `CRATE` | Signed, x 0.208 % per hour |
| `0x1A` | `STATUS` | Bit 8 = the gauge has just powered up |

```c
esp_err_t max_read(uint8_t r, uint16_t *v) {
    uint8_t b[2];
    esp_err_t e = i2c_master_transmit_receive(gauge, &r, 1, b, 2, 100);
    if (e == ESP_OK) *v = b[0] << 8 | b[1];
    return e;
}
esp_err_t max_write(uint8_t r, uint16_t v) {
    uint8_t b[3] = { r, v >> 8, v & 0xFF };
    return i2c_master_transmit(gauge, b, 3, 100);
}
esp_err_t gauge_wake(void) {               // call at every boot
    uint16_t c;
    esp_err_t e = max_read(0x0C, &c);
    if (e != ESP_OK) return e;
    if (c & 0x0080) e = max_write(0x0C, c & ~0x0080);
    return e == ESP_OK ? max_write(0x06, 0x0000) : e;
}
esp_err_t gauge_sleep(void) {              // only before full power-off
    uint16_t c;
    esp_err_t e = max_write(0x06, 0x2000);
    if (e == ESP_OK) e = max_read(0x0C, &c);
    return e == ESP_OK ? max_write(0x0C, c | 0x0080) : e;
}
esp_err_t battery_read(float *volts, float *pct) {
    uint16_t v, s;
    esp_err_t e = max_read(0x02, &v);
    if (e == ESP_OK) e = max_read(0x04, &s);
    if (e == ESP_OK) { *volts = v * 78.125e-6f; *pct = s / 256.0f; }
    return e;
}
```

- Limit the displayed value to 0 to 100 %.
- One gauge covers both cells, because they share one voltage. It cannot tell if one cell is weak or disconnected. In that case the percentage still looks right, but run time roughly halves.
- Suggested limits: warn at 15 %, turn H1 `VCC` off below 3.2 V, power off below 3.0 V. Average a few readings, because voltage dips under load.
- **Low-battery alerts hold GPIO 0 low until you clear `CONFIG` bit 5.** Until then the power button cannot be read and deep sleep wakes immediately.

## 7. LCD: 2.0 inch, 240 x 320, ST7789

I could not open the screen's datasheet. The controller comes from distributor listings, so confirm the init sequence, colour order, inversion and SPI mode **[check]**.

**Turn on**
1. Keep `CS`, `DC`, `SCLK`, `MOSI` and `BL` low, then set `LCD_EN` = 1.
2. Wait 150 ms. Reset is released by the board about 10 ms after power, and the controller needs time after that.
3. Set `CS` high and start SPI. Begin at 20 MHz and raise it only if the picture stays clean.
4. Send software reset (`0x01`), wait 150 ms, send sleep out (`0x11`), wait 120 ms, then the init commands.
5. Clear the screen, turn the display on (`0x29`), then the backlight.

**Turn off**
1. Backlight off.
2. Delete the SPI device and bus, so the driver lets go of the pins.
3. Set `CS`, `DC`, `SCLK`, `MOSI` and `BL` to output low.
4. Set `LCD_EN` = 0.

The screen has **no reset GPIO**: pass `reset_gpio_num = -1` to `esp_lcd`. To recover a frozen screen, turn it off, wait 100 ms, and turn it on again. Repeat the full init after every power-on.

## 8. H1 power: 3.3 V, 5 V or off

```c
typedef enum { VCC_OFF, VCC_3V3, VCC_5V } vcc_t;
static vcc_t vcc_now = VCC_OFF;

// The board drains H1 while VCC_EN is low.
void vcc_set(vcc_t want) {
    if (want == vcc_now) return;
    gpio_set_level(PIN_VCC_EN, 0);
    if (want != VCC_OFF) {
        vTaskDelay(pdMS_TO_TICKS(200));            // let H1 drain
        gpio_set_level(PIN_VCC_SEL, want == VCC_5V);
        vTaskDelay(pdMS_TO_TICKS(5));
        gpio_set_level(PIN_VCC_EN, 1);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    vcc_now = want;
}
```

- H1 should fall from 5 V to below 0.2 V in about 80 ms with nothing attached. Each extra 1000 µF in the target adds roughly 1.5 s. These times are calculated, so measure them **[check]**.
- **Always start with H1 off or at 3.3 V**, and ask for confirmation before 5 V.
- The converter turns off by itself during reset and deep sleep.
- **Current limits (estimates):**

| Output | Continuous | Short peaks |
|---|---|---|
| 5 V | 1 A | 2 A for a few seconds, battery above about 3.5 V |
| 3.3 V | 1.5 A | 2 A |

- At 5 V and 2 A the converter could heat up by about 80 °C if run continuously. It shuts down at 150 °C and restarts by itself. The hardware does not enforce these limits, so use the meter below to do it.
- Do not feed power **into** H1 `VCC` from the target. While H1 is off, the drain circuit would also draw about 10 mA from a 5 V target.

### H1 meter: INA226 (`0x40`)

It measures the voltage at H1 and the current through R36 (20 mΩ). The calibration register is not needed: read the raw values and convert them.

| Register | Name | Conversion |
|---|---|---|
| `0x00` | Config | `0x4527` = run, 16-sample average, new value about every 35 ms. `0x4520` = power-down |
| `0x01` | Shunt voltage | Signed, x 0.125 = mA |
| `0x02` | Bus voltage | x 1.25 = mV |
| `0xFE` | Maker ID | Must read `0x5449` |

```c
static float meter_zero_ma = 0, meter_gain = 1.0f;   // load from NVS

esp_err_t ina_read(uint8_t r, uint16_t *v) {
    uint8_t b[2];
    esp_err_t e = i2c_master_transmit_receive(meter, &r, 1, b, 2, 100);
    if (e == ESP_OK) *v = b[0] << 8 | b[1];
    return e;
}
esp_err_t meter_run(bool on) {
    uint8_t b[3] = { 0x00, 0x45, on ? 0x27 : 0x20 };
    return i2c_master_transmit(meter, b, 3, 100);
}
esp_err_t meter_read(float *volts, float *ma) {
    uint16_t v, s;
    esp_err_t e = ina_read(0x02, &v);
    if (e == ESP_OK) e = ina_read(0x01, &s);
    if (e == ESP_OK) {
        *volts = v * 1.25e-3f;
        *ma = ((int16_t)s * 0.125f - meter_zero_ma) * meter_gain;
    }
    return e;
}
```

- Call `meter_run(true)` at boot and wait 50 ms before the first reading.
- **Call `meter_run(false)` before deep sleep.** Otherwise the meter adds about 0.33 mA, several times the rest of the board.
- **Calibrate once per board, because R36 is a 1 % part.** With H1 on and nothing connected, save the reading as `meter_zero_ma`. Then connect a load of about 0.5 A in series with a good multimeter, and set `meter_gain` = multimeter / reading.
- Before calibration, expect up to about 1.1 % plus 0.5 mA of current error at room temperature. Voltage error is at most 7.5 mV plus 0.1 %.
- **Suggested limits:** at 5 V, turn H1 off after 5 s above 1 A, or 100 ms above 2 A. At 3.3 V, use 1.5 A and 2 A. This is too slow to protect against a short circuit. The converter's own limit does that.
- The meter's alert pin is not connected, so firmware has to poll it.

## 9. UART

```c
void uart_start(int baud) {
    uart_config_t c = { .baud_rate = baud, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .rx_flow_ctrl_thresh = 100,
        .source_clk = UART_SCLK_DEFAULT };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 8192, 8192, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &c));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, PIN_TX, PIN_RX, PIN_RTS, PIN_CTS));
    gpio_pullup_en(PIN_RX);    // RX floats while H1 VCC is off
}
```

- **H1 `VCC` powers the level shifter.** With `VCC` off, no data passes in either direction.
- Start the UART before turning `VCC` on, so the target sees an idle line instead of a break.
- Discard received data for about 10 ms after turning `VCC` on.
- Offer `UART_HW_FLOWCTRL_CTS_RTS` as an option only.
- **Boot messages:** the ESP32's built-in boot text goes out on the same `TX` pin. `VCC` is off and drained during a restart, so little or none of it should get out **[check]**.

Put the console on USB, not on the UART:

```
CONFIG_IDF_TARGET="esp32c5"
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG_SPIRAM=y
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
```

The USB port disappears from the computer during deep sleep and returns on wake.

## 10. Power button (GPIO 0)

Three sources share this line, so check which one fired:

1. **Charger:** a very short pulse. Ignore anything under 30 ms, then read `0x08` and `0x09`.
2. **Gauge alert:** stays low. Read `CONFIG`, and if bit 5 is set, handle it and clear the bit.
3. **Button:** low for more than 30 ms with no gauge alert.

| Press | Suggested action |
|---|---|
| Short | Screen on or off, or wake |
| 2 to 4 s | Full power-off |
| 8 to 12 s, on battery | The charger cuts all power and restarts. This is in hardware and works even if firmware hangs |

## 11. Sleep and power-off

| State | Estimated battery draw | Wakes by |
|---|---|---|
| Screen off, radio on | depends on Wi-Fi settings | anything |
| Deep sleep, LCD off | about 0.1 mA | Power button |
| Full power-off | lowest, only the battery-side chips | Hold power about 1.5 s, or plug in USB |

```c
void prepare_off(void) {
    vcc_set(VCC_OFF);
    lcd_off();                              // section 7
    meter_run(false);                       // section 8
    while (gpio_get_level(PIN_INT) == 0)    // button released, no alert pending
        vTaskDelay(pdMS_TO_TICKS(20));
}

void deep_sleep(void) {
    prepare_off();
    rtc_gpio_pullup_dis(PIN_INT);           // the board has its own pull-up
    rtc_gpio_pulldown_dis(PIN_INT);
    esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_INT, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}

esp_err_t power_off(void) {                 // battery only, not with USB in
    uint8_t s;
    esp_err_t e = bq_read(0x08, &s);
    if (e != ESP_OK) return e;
    if (s & 0x04) return ESP_ERR_INVALID_STATE;   // USB present: use deep_sleep
    prepare_off();
    gauge_sleep();
    return bq_write(0x07, 0x6C);            // power is cut about 10 s later
}
```

- `prepare_off()` waits forever if a gauge alert is pending, so clear alerts first.
- Stay idle during the 10 s before power is cut. To cancel, write `0x4C` to register `0x07` and call `gauge_wake()`.
- Only GPIO 0 to 6 can wake the chip. The wheel and boot button cannot.
- H1 `VCC` cannot stay on in deep sleep. If the target must stay powered, keep the ESP32 awake or use light sleep.
- Call `gauge_wake()` at every boot. If the gauge stays asleep, the percentage freezes.

## 12. Bring-up checklist

Do these in order, with nothing connected to H1.

1. **Before inserting cells:** check for shorts from `VBAT`, `VSYS`, `3V3` and H1 `VCC` to GND.
2. **Matched cells:** same model and age, within 0.05 V of each other. Insert one and test before adding the second. Do not use J1 together with BT1.
3. **USB only:** check 3.3 V, then flash a blink or log test over USB.
4. **I2C scan:** expect `0x36`, `0x40` and `0x6B`.
5. **Charger:** read back registers `0x00`, `0x02`, `0x04` and `0x05`. Then measure the charge current.
6. **H1 voltage:** measure 3.3 V, off, 5 V, off. **Time how long 5 V takes to fall below 0.2 V.** Compare the meter with a multimeter, then calibrate it (section 8).
7. **UART loopback:** connect H1 `TX` to `RX` at 3.3 V, then at 5 V.
8. **LCD:** backlight polarity, colours, rotation, and several off/on cycles.
9. **Heat:** run 5 V at 1 A for 15 min and charge at your chosen current for 15 min. Check U12, L2 and U6. Lower the limits if any passes about 80 °C.
10. **Sleep current:** measure deep sleep and full power-off, then test waking from both.

## 13. Sources

- BQ25601 datasheet (TI SLUSCK5A), TPS63802 (TI SLVSEU9D), TXU0204 (TI SCES936A), INA226 (TI SBOS547C)
- ESP32-C5-WROOM-1 datasheet v1.3
- [ESP-IDF sleep modes, ESP32-C5](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-reference/system/sleep_modes.html)
- [ESP-IDF GPIO, ESP32-C5](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-reference/peripherals/gpio.html)
- [ESP-IDF USB Serial/JTAG console](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-guides/usb-serial-jtag-console.html)
- [SparkFun MAX1704x library](https://github.com/sparkfun/SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library)
- [HS20S010B screen listing](https://www.lcsc.com/product-detail/C5329586.html)
