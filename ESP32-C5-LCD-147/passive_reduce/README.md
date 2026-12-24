# Waveshare ESP32-C5-LCD-1.47 Dual-Motor Passive-Reduce & Telemetry System

A single-core multithreaded Zephyr RTOS application for the **Waveshare ESP32-C5-LCD-1.47** development board (`esp32c5_devkitc/esp32c5/hpcore`), supporting dual BLDC motor PWM/FG control, dual `INA260` power telemetry, closed-loop `passive_reduce` control, ST7789 LCD display, FAT32 MicroSD logging, Wi-Fi HTTP/SSE dashboard, and MCUboot OTA updates.

---

## 1. Hardware Architecture & Schematic Reference

### Power Tree
| Stage | Component | Details |
| :--- | :--- | :--- |
| **12V Input** | `DC1` (`DC-005-5A-2.5-SMT`) | 12V DC barrel jack with `C9` (100 µF) bulk capacitor and `D2` (`SMAJ15A`) TVS protection |
| **12V → 5V Buck** | `U3` (`AP63205WU-7`) | Synchronous buck converter (`L1` 4.7 µH, `C8` 10 µF, `C12` 100 nF BST, `C13`+`C14` 22 µF × 2) feeding `U10` `5V` (pin 9) |
| **3.3V Logic Rail** | `U10` onboard LDO | `3V3` (pin 7) powers `INA260` `VS`, `I2C` pull-ups (`R9`, `R12`), and `FG` pull-ups (`R1`, `R2`) |

### On-board Peripherals (`U10`: Waveshare ESP32-C5-LCD-1.47)
| Function | GPIO Pin | Description |
| :--- | :--- | :--- |
| **SPI2 SCLK** | `GPIO 7` | Shared SPI2 Clock (LCD + MicroSD) |
| **SPI2 MOSI** | `GPIO 6` | Shared SPI2 MOSI Data Out (LCD + MicroSD) |
| **SPI2 MISO** | `GPIO 5` | Shared SPI2 MISO Data In (MicroSD, left NC on carrier header) |
| **LCD CS** | `GPIO 23` | ST7789 Display Chip Select |
| **LCD DC** | `GPIO 24` | ST7789 Data / Command Control |
| **LCD RST** | `GPIO 26` | ST7789 Hardware Reset |
| **LCD BL** | `GPIO 10` | LCD Backlight PWM (LEDC CH2, 25 kHz, Active-High) |
| **SD CS** | `GPIO 4` | MicroSD Card Chip Select (FAT32, left NC on carrier header) |
| **RGB LED** | `GPIO 8` | On-board WS2812 User RGB LED |

### Carrier Board Header Connections (`U10`)
| Signal | `U10` Pin | GPIO | Schematic Details |
| :--- | :--- | :--- | :--- |
| **5V** | Pin 9 | — | 5V input from `U3` (`AP63205WU-7`) |
| **GND** | Pin 8, `MOUNT1..4` | — | Common ground |
| **3V3** | Pin 7 | — | 3.3V output to pull-ups & `INA260` `VS` |
| **FG1** | Pin 6 | `GPIO 0` | Motor 1 tachometer input (`R1` 10 kΩ pull-up to `3V3`, falling-edge ISR) |
| **PWM1** | Pin 5 | `GPIO 1` | Motor 1 PWM output (LEDC CH0, 25 kHz, Active-Low / inverted) |
| **FG2** | Pin 4 | `GPIO 2` | Motor 2 tachometer input (`R2` 10 kΩ pull-up to `3V3`, falling-edge ISR) |
| **PWM2** | Pin 3 | `GPIO 3` | Motor 2 PWM output (LEDC CH1, 25 kHz, Active-Low / inverted) |
| **SDA** | — | `GPIO 9` | `I2C0` Data (`R12` 3.3 kΩ pull-up to `3V3`) |
| **SCL** | — | `GPIO 15` | `I2C0` Clock (`R9` 3.3 kΩ pull-up to `3V3`) |
| **TX / RX** | Pins 10, 11 | `TX` / `RX` | Routed to 3-pin UART header `H1` (`PZ254V-11-03P`: 1=`GND`, 2=`TX`, 3=`RX`) |
| **NC** | Pins 1, 2, 12–14, 17, 18 | `GPIO 5`, `GPIO 4`, `USB_P/N`, `RST`, `BOOT` | Intentionally unconnected on carrier |

### Dual `INA260AIPW` Current / Voltage / Power Sensors
Both sensors share `I2C0` (`SDA = GPIO 9`, `SCL = GPIO 15`, 400 kHz fast mode) with `VS = 3V3` and 100 nF decoupling (`C5`, `C4`), `VBUS` tied to `12V` (`IN+`), and `ALERT` unconnected:

| Channel | RefDes | `A1` (Pin 4) | `A0` (Pin 5) | I2C Addr | Shunt Path |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Motor 1** | `U7` | `GND` | `3V3` (`R17` 10 kΩ) | `0x41` | `12V` (`IN+` pins 1–3) → `IN1-` (`IN-` pins 14–16) |
| **Motor 2** | `U6` | `3V3` (`R14` 10 kΩ) | `GND` | `0x44` | `12V` (`IN+` pins 1–3) → `IN2-` (`IN-` pins 14–16) |

### Motor Connectors (`B5B-PH-K-S(LF)(SN)`, 5-pin JST-PH)
| Pin | `U9` (Motor 1) | `U8` (Motor 2) | Notes |
| :--- | :--- | :--- | :--- |
| **1** | `GND` | `GND` | Common ground |
| **2** | `IN1-` | `IN2-` | 12V motor power via `INA260` |
| **3** | `FG1` | `FG2` | Tachometer output (10 kΩ pull-up to `3V3`) |
| **4** | `PWM1` | `PWM2` | 25 kHz PWM control (Active-Low) |
| **5** | `NC` | `NC` | Unconnected |

> **Notes:**
> - **ESP32-C5 vs ESP32-C6 Pinout:** The ESP32-C5-LCD-1.47 does **not** share the same pinout as the ESP32-C6-LCD-1.47 (e.g., LCD `DC`/`RST`/`BL` are on `GPIO 24`/`26`/`10` instead of `15`/`21`/`22`, and `I2C0` is on `GPIO 9`/`15` instead of `GPIO 23`/`20`).
> - **3.3V Logic Only:** All ESP32-C5 GPIOs are 3.3V. `FG1`/`FG2` and `SDA`/`SCL` are pulled up to `3V3`, never `12V` or `5V`.

---

## 2. Wi-Fi Configuration

Wi-Fi credentials are stored in `app/credentials.conf` (ignored by Git):

1. Copy the template:
   ```bash
   cp app/credentials.conf.template app/credentials.conf
   ```
2. Edit `app/credentials.conf`:
   ```ini
   CONFIG_APP_WIFI_SSID="YourNetworkSSID"
   CONFIG_APP_WIFI_PSK="YourNetworkPassword"

   # Optional: up to four more networks (_2 to _5)
   CONFIG_APP_WIFI_SSID_2="SecondSSID"
   CONFIG_APP_WIFI_PSK_2="SecondPassword"
   ```

The board scans and tries the saved networks it finds, strongest first, each with its own password.
If one fails, or gives no IP address within 60 seconds, it tries the next. Saved networks missing
from the scan are tried last, so hidden networks work too. Once connected it stays on that network
until the link drops, then scans again.

5 GHz networks at -75 dBm or better come first, even if a 2.4 GHz signal is stronger. This also
applies when both bands share one name. If 5 GHz fails or is too weak, the board uses 2.4 GHz.

A static IP, if set, applies to every saved network.

---

## 3. Building, Flashing & OTA

From `ESP32-C5-LCD-147/`:

```bash
# Build (sysbuild + MCUboot signed OTA image)
./build_ota.sh passive_reduce -p

# Incremental build
./build_ota.sh passive_reduce

# Flash via west
west flash -d passive_reduce/build

# Over-the-air update (once device is on Wi-Fi)
ESP32_IP=<device-ip> ./ota.sh passive_reduce
```

After an OTA update the new image runs unconfirmed until it has served the dashboard for about
10 seconds. If it is reset before that (crash, power loss, or no Wi-Fi), MCUboot restores the
previous image on the next boot.

To check an update, look at the line under the dashboard title, or run
`curl http://<device-ip>/api/info`. It shows the version, build time, git commit (`-dirty` means
uncommitted changes), slot and whether the image is confirmed. The build time changes on every
build. The version comes from `app/VERSION`, so raise it there for each release.

The running image is always in slot 0, because MCUboot swaps the new image into it. Slot 1 holds
the previous image after an update.

A watchdog resets the board if the motor (2 s), sensor (10 s) or web server (30 s) thread stops
responding, or if the whole system hangs. Motors stay off after a reset until started again.

### Downloading CSV logs

The dashboard lists the CSV files on the SD card, each with a download link. From a terminal:

```bash
curl http://<device-ip>/api/files
curl -OJ "http://<device-ip>/api/download?file=tel_2026-12-24.csv"
```

One download runs at a time. Today's log can be downloaded while it is still recording; you get
what was saved when the download started. The serial log shows the speed of each download.

Logging starts once NTP has set the clock, so without internet access nothing is logged.

### Serial output

App logs go to both ports at the same time:

- **USB:** the board's USB-C port (USB Serial/JTAG, usually `/dev/ttyACM0`, any baud rate)
- **UART:** the TX/RX pins (TX = `GPIO 11`, RX = `GPIO 12`, 115200 8N1, 3.3 V)

MCUboot's own messages only go to the TX/RX pins.
