# Wireless UART (`wireless_uart`)

Bidirectional wireless UART bridge between **Waveshare ESP32-C6-LCD-1.47** and/or **Waveshare ESP32-S3-GEEK** boards over **BLE (Nordic UART Service)** with **Just Works** pairing/bonding, **USB Serial/JTAG** dedicated to logging, an on-board **ST7789 LCD status & TX/RX bps** display, and an on-demand **Wi-Fi SoftAP web configuration portal** triggered by the `BOOT` (`sw0`) button.

## Pinout & Interfaces
| Interface | ESP32-C6-LCD-1.47 | ESP32-S3-GEEK | Function |
| :--- | :--- | :--- | :--- |
| **USB Serial/JTAG** | USB-C (`&usb_serial`) | USB-A (`&usb_serial`) | Zephyr `LOG_*` console only |
| **Hardware UART0** | `GPIO 16` (TXD), `GPIO 17` (RXD) | `GPIO 43` (TXD), `GPIO 44` (RXD) | Data UART bridged over BLE |
| **Trigger Button (`sw0`)** | `GPIO 9` (BOOT) | `GPIO 0` (BOOT) | **Short press**: BLE Just Works pairing<br>**Long press (>= 1.5s)**: Toggle SoftAP Web UI |
| **ST7789 LCD** | 320x172 (`SPI2`) | 240x136 (`SPI2`) | Role, BLE/SoftAP mode, baud, live TX/RX bps |

## Build & Flash

### ESP32-C6-LCD-1.47
```bash
cd ~/zephyr-playground/ESP32-C6-LCD-147/wireless_uart
uv run west build -p always -b esp32c6_lcd_1_47/esp32c6/hpcore -d build app
uv run west flash -d build
```

### ESP32-S3-GEEK
```bash
cd ~/zephyr-playground/ESP32-C6-LCD-147/wireless_uart
uv run west build -p always -b esp32s3_geek/esp32s3/procpu -d build_s3 app
uv run west flash -d build_s3
```

## Quick Start
1. Flash two boards (any mix of `ESP32-C6-LCD-1.47` and `ESP32-S3-GEEK`).
2. Hold `BOOT` (`>= 1.5s`) on each board to start SoftAP (`ESP32C6-UART-CFG`), open `http://192.168.4.1/`, set one to **Peripheral** and the other to **Central**, adjust UART0 baud rate if needed (**Apply Baud Now** or **Save & Reboot**).
3. Short-press `BOOT` on both boards to open the 60s Just Works pairing window. They will bond in NVS and auto-reconnect on future boots.
4. Monitor logs over USB Serial/JTAG with `uv run west espressif monitor -d build` (or `build_s3`).
