# ESP32-C6-LCD-1.47 Wireless UART (`wireless_uart`)

Bidirectional wireless UART bridge for the **Waveshare ESP32-C6-LCD-1.47** (`esp32c6_lcd_1_47/esp32c6/hpcore`) over **BLE (Nordic UART Service)** with **Just Works** pairing/bonding, **USB Serial/JTAG** dedicated to logging, an on-board **320x172 ST7789 LCD status & TX/RX bps** display, and an on-demand **Wi-Fi SoftAP web configuration portal** triggered by `GPIO 9` (`BOOT`).

## Pinout & Interfaces
| Interface | Pins / Device | Function |
| :--- | :--- | :--- |
| **USB Serial/JTAG** | USB-C (`&usb_serial`) | Zephyr `LOG_*` console only |
| **Hardware UART0** | `GPIO 16` (TXD), `GPIO 17` (RXD) | Data UART bridged over BLE |
| **Trigger Button (`sw0`)** | `GPIO 9` (BOOT) | **Short press**: BLE Just Works pairing<br>**Long press (>= 1.5s)**: Toggle SoftAP Web UI |
| **ST7789 LCD** | 320x172 (`SPI2`) | Role, BLE/SoftAP mode, baud, live TX/RX bps |

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-C6-LCD-147/wireless_uart
uv run west build -p always -b esp32c6_lcd_1_47/esp32c6/hpcore -d build app
uv run west flash -d build
uv run west espressif monitor -d build
```

## Quick Start
1. Hold `GPIO 9` (BOOT) for `>= 1.5s` to start SoftAP (`ESP32C6-UART-CFG`), open `http://192.168.4.1/`, select **Peripheral** or **Central**, and set the UART0 baud rate (**Apply Baud Now** or **Save & Reboot**).
2. Short-press `GPIO 9` on both peers to open the 60s Just Works pairing window. They will bond in NVS and auto-reconnect on future boots.
