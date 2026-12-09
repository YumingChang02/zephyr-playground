# ESP32-C5 7.5" (7.15") 4-Color E-Paper Board — Complete Hardware & Zephyr Reference

This document consolidates **all** hardware, electrical, mechanical, optical, schematic, and Zephyr RTOS development data for the **ESP32-C5 + 7.5" E-Paper** board (`ESP32-7.15-epaper/`) so no external PDF datasheets are needed for future development.

---

## 1. Core Hardware Summary

| Subsystem | Component / Part Number | Verified Details |
|---|---|---|
| **MCU Module (`U1`)** | Schematic: `ESP32-C5-WROOM-1U_N8R4`<br>Detected Silicon: **`ESP32-C5HR8` (rev v1.0)** | RISC-V HP Core (240 MHz) + LP Core, 48 MHz XTAL, Wi-Fi 6 (2.4/5 GHz), BLE 5, IEEE 802.15.4, external IPEX antenna (`P1`) |
| **Memory** | **8 MB SPI Flash** + **8 MB Embedded PSRAM** | Flash: 80 MHz DIO; PSRAM: `AP_3v3` at 40 MHz (`&psram0 { size = <DT_SIZE_M(8)>; }`) |
| **E-Paper Panel** | Jiangxi Xingtai / SEEKINK **`HINK-E075A121`**<br>(P/N `9000512057`, BOE `FL075WVQ-N70`, Rev `A0`/`X0`) | 7.5" active area (`163.2 × 97.92 mm`, 124 DPI), **800 × 480**, **4-Color B/W/R/Y** (2 bpp), Driver IC **`JD79665`** |
| **USB-C (`U5`)** | `TYPE-C-31-M-12` | `R1`/`R3` = `5.1 kΩ` CC1/CC2 pull-downs, `D1`/`D2` (`BE2FUC5VB`), `D3` (`BE2F7VB`) |
| **USB-UART (`U29`)** | `CH340C` + `XC6206P332MR` (`U9`) | Connected to `UART0` (`TXD0`/`RXD0`), auto-reset/boot via `Q8`/`Q9` (`S8050` + `10 kΩ`). Powered **only** from `VBUS_5V` (zero battery drain when unplugged) |
| **Charger (`U8`)** | `TP4056H_28V` | Li-ion charger from `VBUS_5V`; `R14` = `1 kΩ` (`PROG`, ~1 A charge), `CE` tied to `VBUS_5V`, `TEMP` grounded, `CHRG` (`IO6`), `STDBY` (`IO7`/`IO24`) |
| **Power Path & LDO** | `AO3401A` (`Q1`) + `SS24` (`D23`) + `ME6217C33M5G` (`U28`) | `D23` (`VBUS_5V → VBAT+`), `Q1` P-MOSFET (`R55` `10 kΩ` gate pull-down) switches battery/USB, `U28` 3.3V LDO (`R58` `10 kΩ` `EN` pull-up) |

---

## 2. Complete `U1` (`ESP32-C5-WROOM-1U`) Pin Map

> Verified from the zoomed-in schematic `U1` block and confirmed on physical hardware.

| `U1` Pin | Module Pad | Schematic Net | Direction / Polarity | Peripheral / Function |
|---:|---|---|---|---|
| 1, 28, 29, 31 | `GND` | `GND` | Power | Ground |
| 2 | `3V3` | `3.3V` | Power | Main 3.3V supply (`C10` 22 µF, `C11` 100 nF) |
| 3 | `EN` | `EN` / `RESET` | Input (Active-Low) | Chip enable; `S4` (`RESET`) + `R61` (10 kΩ) + `C19` (100 nF) + `D18` (`BE2F5VB2`) + `Q8` auto-reset |
| **4** | **`IO2`** | **`VBAT_DET`** | Analog Input (`ADC1_CH1`) | Battery divider: `R21` = 1 MΩ (`VBAT+` to `IO2`), `R22` = 1 MΩ (`IO2` to `GND`), `C30` = 100 nF (`V_BAT = 2 × V_ADC`) |
| **5** | **`IO3`** | **`LCD_SDA`** | Output (`SPIM2_MOSI_GPIO3`) | EPD 4-wire SPI MOSI (`J3` pin 11 `SDA`) |
| **6** | **`IO0`** | **`LCD_SCL`** | Output (`SPIM2_SCLK_GPIO0`) | EPD 4-wire SPI SCLK (`J3` pin 12 `SCL`) |
| **7** | **`IO1`** | **`KEY2`** | Input (Active-Low) | Tactile switch `S2` (`TS24CA`, `R17` 1 kΩ + `D11` `BE2F5VB2`); enable internal `GPIO_PULL_UP` |
| **8** | **`IO6`** | **`CHARGING`** | Input (Active-Low) | `TP4056H` pin 7 (`CHRG`, open-drain); enable internal `GPIO_PULL_UP` |
| **9** | **`IO7`** | **`LCD_CS`** | Output (Active-Low) | EPD Chip Select (`J3` pin 13 `CS#`) |
| **10** | **`IO8`** | **`LCD_DC`** | Output | EPD Data/Command (`J3` pin 14 `D/C#`: `1` = Data, `0` = Command) |
| **11** | **`IO9`** | **`LCD_RST`** | Output (Active-Low) | EPD Hardware Reset (`J3` pin 15 `RES#`) |
| **12** | **`IO10`** | **`BUSY_N`** | Input (Active-Low Busy) | EPD Busy status (`J3` pin 16 `BUSY`: `0` = Busy, `1` = Idle); enable `GPIO_PULL_UP` |
| 13 | `IO13` | `DM` | USB D- | Native ESP32-C5 USB D- (routed to 4-pin header `P4`, **not** `U5` USB-C) |
| 14 | `IO14` | `DP` | USB D+ | Native ESP32-C5 USB D+ (routed to 4-pin header `P4`, **not** `U5` USB-C) |
| **15** | **`IO28`** | **`BOOT`** | Input (Active-Low) | Strapping boot pin driven by `Q9` (`S8050`) auto-download circuit |
| **16** | **`IO5`** | **`KEY1`** | Input (Active-Low) | Tactile switch `S1` (`TS24CA`, `R16` 1 kΩ + `D10` `BE2F5VB2`); enable internal `GPIO_PULL_UP` |
| **17** | **`IO4`** | **`KEY3`** | Input (Active-Low) | Tactile switch `S3` (`TS24CA`, `R18` 1 kΩ + `D12` `BE2F5VB2`); enable internal `GPIO_PULL_UP` |
| 18 | `IO27` | — | Unused | Unconnected |
| 19, 20, 22 | `NC` | — | Unused | Unconnected (`NC/IO15`, `NC`, `NC1`) |
| **21** | **`IO23`** | **`LED_B`** | Output (Active-Low) | RGB LED (`D13` `E6C0606RGBC3UDA`) Blue cathode via `R13` (1 kΩ) to `3.3V` |
| **23** | **`IO24`** | **`CHARG_FULL`** | Input (Active-Low) | `TP4056H` pin 6 (`STDBY`, open-drain); enable internal `GPIO_PULL_UP` |
| 24 | `RXD0` | `DEBUG_RX` | Input (`UART0_RX`, GPIO12) | Connected to `CH340C` `TXD` and header `P3` pin 2 |
| 25 | `TXD0` | `DEBUG_TX` | Output (`UART0_TX`, GPIO11) | Connected to `CH340C` `RXD` and header `P3` pin 3 |
| **26** | **`IO25`** | **`LED_G`** | Output (Active-Low) | RGB LED (`D13`) Green cathode via `R6` (1 kΩ) to `3.3V` |
| **27** | **`IO26`** | **`LED_R`** | Output (Active-Low) | RGB LED (`D13`) Red cathode via `R5` (1 kΩ) to `3.3V` |
| 30 | `ANT` | `WFRF` | RF | Routed to IPEX connector `P1` |

### Connectors & Headers
- **`BAT` (2-pin)**: `1 = VBAT+`, `2 = GND` (Li-ion battery).
- **`P1` (RF)**: IPEX external antenna connector (`WFRF`).
- **`P3` (4-pin `2P_0`)**: `1 = 3.3V`, `2 = DEBUG_RX`, `3 = DEBUG_TX`, `4 = GND`.
- **`P4` (4-pin `2P_0`)**: `DP` (`IO14`), `DM` (`IO13`), `VBAT`, `GND`.

---

## 3. E-Paper Panel (`HINK-E075A121` / `JD79665`) Specifications

### 3.1 Mechanical Specifications
| Parameter | Specification |
|---|---|
| Screen Size / Resolution | **7.5"** / **800(H) × 480(V)** (`480 gate × 800 source`, **124 DPI**) |
| Active Area (`AA`) | `163.2(H) × 97.92(V) mm` (`±0.1 mm`) |
| Border Area / Outline (`TFT OD`) | `165.24 × 99.74 mm` / `170.2(H) × 111.2(V) × 0.9(D) mm` (`±0.2 mm`; total `1.10 ± 0.15 mm` no protective film) |
| Pixel Pitch / Shape | `0.204 × 0.204 mm`, Rectangle |
| Weight | `31 ± 0.2 g` |
| FPC Dimensions | 24-pin `0.5 mm` pitch, `12.50 ± 0.10 mm` width, `24.00 ± 0.2 mm` length, `6.00 ± 0.3 mm` PI stiffener (`0.30 ± 0.03 mm` thick) |

### 3.2 24-Pin FPC Mapping (`J3`: `FPC-05F-24PH20` vs. Panel)
| Panel Pin | `J3` Pin | Signal | Board Connection / External Component |
|---:|---:|---|---|
| 1 | 24 | `NC` | Open |
| 2 | 23 | `GDR` | NMOS gate (`Q2` `CJ3400` + `R60` `10 kΩ` to GND) |
| 3 | 22 | `RESE` | Current sense (`R54` `0.47 Ω` to GND, `Q2` source) |
| 4 | 21 | `NC` | Open |
| 5 | 20 | `VSH2` | `C136` `1 µF/25V` to GND |
| 6 | 19 | `GND` (`TSCL`) | Grounded (`R51`/`R52` `0 Ω`, internal temp sensor used) |
| 7 | 18 | `GND` (`TSDA`) | Grounded |
| 8 | 17 | `BS1` | Grounded via `R53` `0 Ω` → **4-line SPI mode** |
| 9 | 16 | `BUSY` | `BUSY_N` → **`IO10`** (LOW = busy, HIGH = idle) |
| 10 | 15 | `RES#` | `LCD_RST` → **`IO9`** (active-LOW reset) |
| 11 | 14 | `D/C#` | `LCD_DC` → **`IO8`** (HIGH = data, LOW = command) |
| 12 | 13 | `CS#` | `LCD_CS` → **`IO7`** (active-LOW chip select) |
| 13 | 12 | `SCL` | `LCD_SCL` → **`IO0`** (SPI SCLK) |
| 14 | 11 | `SDA` | `LCD_SDA` → **`IO3`** (SPI MOSI) |
| 15 | 10 | `VDDIO` | `3.3V` (`C131` `1 µF/25V`) |
| 16 | 9 | `VCI` | `3.3V` (`C130` `1 µF/25V`, `C128` `10 µF`) |
| 17 | 8 | `VSS` | `GND` |
| 18 | 7 | `VDD` | `C133` `1 µF/25V` to GND |
| 19 | 6 | `VPP` | `C132` `1 µF/25V` to GND (OTP programming) |
| 20 | 5 | `VSH1` | `C134` `4.7 µF/25V` to GND |
| 21 | 4 | `VGH` | Boost output (`L4` `10 µH`, `R30` `10 Ω`, `D15`/`D16` `MBR0530T1G`, `C137` `4.7 µF/25V`) |
| 22 | 3 | `VSL` | `C135` `4.7 µF/25V` to GND |
| 23 | 2 | `VGL` | Negative boost (`D17` `MBR0530T1G`, `C138` `4.7 µF/25V`, `C139` `4.7 µF/25V`) |
| 24 | 1 | `VCOM` | `C129` `10 µF` to GND (factory OTP VCOM) |

### 3.3 Electrical, Environmental & Optical Ratings
- **Absolute Max**: `VCC, VDDIO = -0.3 ~ 6.0 V`; `TOPR = 0 ~ 40 °C` (`45~70 %RH`); `TSTG = -25 ~ 50 °C`.
- **DC Characteristics (`25 °C, VCC=3.0V`)**:
  - `VDD`: `2.4 ~ 3.6 V` (typ `3.0 V`)
  - `VIH`: `0.7 × VIO ~ VIO` | `VIL`: `GND ~ 0.3 × VDD`
  - `Iupdate`: `3 mA` typ | `Isleep` (`VCI=3.3V`): `3 µA` max
  - Update Energy: `≤ 800 mAs` per update at `25 °C`.
- **Optical Characteristics**:
  - White Reflectance: `30%` min, `35%` typ | Contrast Ratio: `10` typ.
  - `L*a*b*`: Black `L*=9..14, a*≤7`; White `L*=60..65, b*=2.5`; Red `L*=23..28, a*=38..40`; Yellow `L*=55..65, b*=60..68`.
- **Usage & Handling Rules**:
  - **Note 8-4**: Single-pixel effect above `35 °C` is not guaranteed; refresh at least **once every 24 hours**.
  - **Note 8-5**: **Never** render white characters on yellow or yellow characters on white.
  - **Storage**: Update screen to **full white** before long-term storage.
  - **Handling**: Keep flat/rigid; avoid acetic-acid or chlorine-containing enclosure plastics; do not apply acetone/toluene/alcohol to the front PS film (IPA only on active area/back glass).

### 3.4 Framebuffer, Colors & Verified Command Sequence
- **Native 2-bpp Color Codes** (4 pixels/byte, MSB-first, `96,000 bytes` via `0x10`):
  - `0b00` = **Black** | `0b01` = **White** | `0b10` = **Yellow** | `0b11` = **Red**
  - *(For B/W mode: store 1-bpp `48,000 bytes` and expand row-by-row to `0b00`/`0b01` on SPI transmit.)*
- **Verified Sequence (4-line SPI Mode 0, 4 MHz)**:
  1. **Reset**: `RST=1` (20 ms) → `RST=0` (10 ms) → `RST=1` (20 ms) → wait `BUSY_N == 1` (*~90 ms*).
  2. **Init**: `0x4D: 0x78` → `0x00: 0x0F, 0x29` → `0x01: 0x07, 0x00` → `0x03: 0x10, 0x54, 0x44` → `0x06: 0x0F, 0x0A, 0x2F, 0x25, 0x22, 0x2E, 0x21` → `0x50: 0x37` → `0x60: 0x02, 0x02` → `0x61: 0x03, 0x20, 0x01, 0xE0` → `0xE7: 0x1C` → `0xE3: 0x22` → `0xB6: 0x6F` → `0xB4: 0xD0` → `0xE9: 0x01` → `0x30: 0x08`.
  3. **Power On**: `0x04` → wait `BUSY_N == 1` (*~120 ms*).
  4. **Data & Refresh**: `0x10` + 96,000 bytes (*~250 ms*) → `0x12 (0x00)` → wait `BUSY_N == 1` (*~16.66 s*).
  5. **Power Off & Deep Sleep**: `0x02 (0x00)` → wait `BUSY_N == 1` (*~80 ms*) → `0x07 (0xA5)` (*≤ 3 µA*).

---

## 4. Zephyr RTOS Bring-Up Notes & Reusable `app.overlay`

- **Console UART**: Use `zephyr,console = &uart0;` (`CH340C`), **not** `&usb_serial` (`IO13`/`IO14` are on `P4`, not `U5`).
- **Battery ADC**: Sample `&adc0` channel `1` (`IO2`, `ADC_GAIN_1_4`, `ADC_REF_INTERNAL`, 12-bit) and multiply millivolts by **`2`**.
- **PSRAM**: Enable `CONFIG_ESP_SPIRAM=y` and place large buffers in `__attribute__((section(".ext_ram.bss")))` to preserve internal SRAM (~378 KB) for Wi-Fi/TCP.
- **TLS / `mbedTLS`**: With `CONFIG_MBEDTLS_SSL_IN_CONTENT_LEN=16384`, set `CONFIG_NET_BUF_RX_COUNT >= 80` and `CONFIG_ZVFS_POLL_MAX >= 8`.

```dts
#include <zephyr/dt-bindings/pinctrl/esp32c5-pinctrl.h>
#include <zephyr/dt-bindings/gpio/gpio.h>

/ {
	chosen {
		zephyr,console = &uart0;
		zephyr,shell-uart = &uart0;
	};

	aliases {
		led-red = &led_r_pin;
		led-green = &led_g_pin;
		led-blue = &led_b_pin;
		key1 = &key1_pin;
		key2 = &key2_pin;
		key3 = &key3_pin;
		chg-stat = &chg_pin;
		chg-full = &chg_full_pin;
	};

	zephyr,user {
		io-channels = <&adc0 1>; /* VBAT_DET on IO2 */
	};

	leds {
		compatible = "gpio-leds";
		led_r_pin: led_r { gpios = <&gpio0 26 GPIO_ACTIVE_LOW>; };
		led_g_pin: led_g { gpios = <&gpio0 25 GPIO_ACTIVE_LOW>; };
		led_b_pin: led_b { gpios = <&gpio0 23 GPIO_ACTIVE_LOW>; };
	};

	keys {
		compatible = "gpio-keys";
		key1_pin: key1 { gpios = <&gpio0 5 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>; };
		key2_pin: key2 { gpios = <&gpio0 1 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>; };
		key3_pin: key3 { gpios = <&gpio0 4 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>; };
		chg_pin: chg_stat { gpios = <&gpio0 6 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>; };
		chg_full_pin: chg_full { gpios = <&gpio0 24 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>; };
	};
};

&psram0 {
	size = <DT_SIZE_M(8)>;
};

&uart0 { status = "okay"; };
&gpio0 { status = "okay"; };

&pinctrl {
	spim2_default: spim2_default {
		group1 {
			pinmux = <SPIM2_SCLK_GPIO0>,
				 <SPIM2_MOSI_GPIO3>;
		};
	};
};

&spi2 {
	#address-cells = <1>;
	#size-cells = <0>;
	status = "okay";
	pinctrl-0 = <&spim2_default>;
	pinctrl-names = "default";
};

&adc0 {
	status = "okay";
	#address-cells = <1>;
	#size-cells = <0>;

	channel@1 {
		reg = <1>;
		zephyr,gain = "ADC_GAIN_1_4";
		zephyr,reference = "ADC_REF_INTERNAL";
		zephyr,acquisition-time = <ADC_ACQ_TIME_DEFAULT>;
		zephyr,resolution = <12>;
	};
};
```

---

## 5. Build, Flash & Monitor Commands

```bash
# Initial / pristine build
uv run west build -p always -b esp32c5_devkitc/esp32c5/hpcore app

# Incremental build
uv run west build app

# Flash & serial monitor (115200 baud via CH340C on /dev/ttyUSB0)
uv run west flash
uv run west espressif monitor
```
