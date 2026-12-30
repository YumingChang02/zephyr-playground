# Waveshare ESP32-C6-ePaper-1.54 SoftAP QR Display & Deep Sleep Application

A battery-optimized Zephyr RTOS application for the **Waveshare ESP32-C6-ePaper-1.54** development board.

---

## 1. Features

- **Ultra-low Battery Consumption**:
  - On battery, the board is **fully powered off** between uses: releasing the battery latch (`TCA9554 EXIO5`) cuts all power, and pressing the **PWR button** is a cold start.
  - On USB, it enters **ESP32-C6 Deep Sleep** instead, and the PWR button (`GPIO 2`) wakes it (`ESP_EXT1_WAKEUP_ANY_LOW`).
  - The audio rail is kept off, and the E-Paper is only powered while a QR code is drawn, after Wi-Fi has stopped.
  - Powers off after 60 s with no phone connected, or 180 s after a connected phone's last page request. An OTA upload in progress keeps it awake.
  - E-Paper displays are bistable; the rendered QR code remains visibly frozen on screen with zero battery draw.
- **Standalone Wi-Fi SoftAP & Captive Web Interface**:
  - Hosts a Wi-Fi Access Point: **`ESP32-ePaper-QR`** (Open, Channel 1, `192.168.4.1`).
  - Integrated DHCPv4 server assigns IPs to connecting phones or laptops (`192.168.4.10+`).
  - Embedded lightweight HTTP socket server serves a mobile-optimized UI at `http://192.168.4.1`.
- **Typo Prevention Confirmation Dialog**:
  - The web UI requires the user to click **Review & Print QR**, opening a preview modal to verify the text before submitting.
  - Prevents accidental display refreshes on typos.
- **Embedded QR Code Generator & 1.54" EPD Driver**:
  - QR Code matrix generator (Nayuki Project QR generator).
  - Native driver for the onboard 200x200 SSD1681 / GDEH0154A07 electronic paper panel.
  - Automatically calculates optimal module scaling and centers the QR code with clear margins.

---

## 2. Hardware Architecture & Pinout

| Peripheral | Signal / Pin | Function |
| :--- | :--- | :--- |
| **Wakeup Button** | `GPIO 2` | PWR button, wakes device from deep sleep on active-low |
| **I2C SDA** | `GPIO 18` | Shared I2C0 Bus Data |
| **I2C SCL** | `GPIO 8` | Shared I2C0 Bus Clock |
| **TCA9554 Expander** | `I2C 0x20` | Controls power gating for onboard peripherals |
| **EPD Power Gate** | `TCA9554 EXIO0` | E-Paper power switch (1 = Powered, 0 = Power Off) |
| **Audio Power Gate** | `TCA9554 EXIO1` | Audio power switch, on by default via pull-up; driven to 0 |
| **Battery Latch** | `TCA9554 EXIO5` | Keeps battery power on (1 = On, 0 = Board Off) |
| **EPD SPI MOSI** | `GPIO 5` | SPI2 MOSI Data Out |
| **EPD SPI SCK** | `GPIO 6` | SPI2 Clock |
| **EPD SPI CS** | `GPIO 7` | E-Paper SPI Chip Select |
| **EPD DC** | `GPIO 15` | Data / Command control pin |
| **EPD RST** | `GPIO 11` | Hardware reset pin |
| **EPD BUSY** | `GPIO 10` | Busy status feedback pin (High = Busy) |

---

## 3. Workflow & Usage

1. **Wake Up Device**:
   - Press the **PWR button** (`GPIO 2`) on the side of the board.
   - The device wakes up from deep sleep and starts the Wi-Fi SoftAP **`ESP32-ePaper-QR`**.
2. **Connect Mobile Device**:
   - On your smartphone, connect to Wi-Fi SSID: `ESP32-ePaper-QR`.
   - Open a browser and navigate to `http://192.168.4.1`.
3. **Input and Confirm**:
   - Enter your text or URL in the text box.
   - Click **Review & Print QR**.
   - Verify the content in the confirmation dialog. If satisfied, click **Confirm & Print**.
4. **Automatic Deep Sleep**:
   - The ESP32-C6 renders the QR code onto the 1.54" e-Paper display.
   - Once completed, the screen power rail is cut and the ESP32-C6 immediately returns to deep sleep to conserve battery.

---

## 4. Building & Flashing

From the workspace root or the project directory:

```bash
cd /home/markchang/zephyr-playground/ESP32-C6-ePaper-1.54

# Build firmware (with the MCUboot bootloader; add --ota to print the OTA image path):
./build.sh

# Flash to the connected board:
./flash.sh

# Or flash and open the serial monitor:
./flash.sh -m
```
