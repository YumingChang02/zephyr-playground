# ESP32-S3-GEEK Wireless UART (`wireless_uart`)

Bidirectional wireless UART bridge for the **Waveshare ESP32-S3-GEEK** (`esp32s3_geek/esp32s3/procpu`) over **BLE (Nordic UART Service)** with **Just Works** pairing/bonding, **USB Serial/JTAG** dedicated to logging, an on-board **240x136 ST7789 LCD status & TX/RX bps** display, and an on-demand **Wi-Fi SoftAP web configuration portal** triggered by `GPIO 0` (`BOOT`).

## Pinout & Interfaces
| Interface | Pins / Device | Function |
| :--- | :--- | :--- |
| **USB Serial/JTAG** | USB-A (`&usb_serial`) | Zephyr `LOG_*` console only |
| **Hardware UART0** | `GPIO 43` (TXD), `GPIO 44` (RXD) | Data UART bridged over BLE |
| **Trigger Button (`sw0`)** | `GPIO 0` (BOOT) | **Short press**: BLE Just Works pairing<br>**Long press (>= 1.5s)**: Toggle SoftAP Web UI |
| **ST7789 LCD** | 240x136 (`SPI2`, BL `GPIO 7`) | Role, BLE/SoftAP mode, baud, live TX/RX bps |

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-S3-GEEK/wireless_uart
uv run west build -p always -b esp32s3_geek/esp32s3/procpu -d build app
uv run west flash -d build
uv run west espressif monitor -d build
```

## Quick Start
1. Hold `GPIO 0` (BOOT) for `>= 1.5s` to start SoftAP (`ESP32S3-UART-CFG`), open `http://192.168.4.1/`, select **Peripheral** or **Central**, and set the UART0 baud rate (**Apply Baud Now** or **Save & Reboot**).
2. Short-press `GPIO 0` on both peers to open the 60s Just Works pairing window. They will bond in NVS and auto-reconnect on future boots.
