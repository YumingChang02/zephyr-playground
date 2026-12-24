# ESP32-C5-WROOM-1-N8R8 Wireless UART (`wireless_uart`)

Port of [`ESP32-S3-GEEK/wireless_uart`](../../ESP32-S3-GEEK/wireless_uart/README.md): a bidirectional UART bridge over **BLE (Nordic UART Service)** or **ESP-NOW**, with a `wuart` shell on USB. The radio protocol is identical, so a C5 can be paired with a C5 or an S3 running the same firmware generation. Protocol details (ARQ, FEC, `SYNC`, PIN pairing) are in the S3 README.

Status: builds without warnings and passes the ESP-NOW protocol simulation; **not yet run on hardware**.

## Pinout & Interfaces
Board target: `esp32c5_devkitc/esp32c5/hpcore` (ESP32-C5-DevKitC-1 or a bare module wired the same way).

| Interface | Pins | Function |
| :--- | :--- | :--- |
| **USB Serial/JTAG** | `GPIO 13` (D-), `GPIO 14` (D+) | Logs & `wuart` shell |
| **Hardware UART1** | `GPIO 24` (TXD), `GPIO 23` (RXD) | Bridged data UART |
| **Trigger button (`sw0`)** | `GPIO 28` (BOOT) | Opens the 60 s pairing window |
| **LCD (optional)** | SCLK `6`, MOSI `8`, CS `10`, DC `5`, RST `9`, BL `11` | 240x136 ST7789, same screen as the S3 |
| **3-way switch (optional)** | Left `0`, Right `1`, Push `4` (to GND) | Menu, with the LCD only |

- The bridge does not use UART0 (`GPIO 11/12`), because the chip's ROM prints its boot message there at every reset, before any firmware runs. The ROM prints the same message on USB. This also avoids the DevKitC's on-board USB-UART chip, which is wired to UART0.
- `GPIO 24` is not driven until the firmware starts. If the attached device sees stray bytes at reset, add a 10 kΩ pull-up from it to 3.3 V.

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-C5-WROOM-1-N8R8/wireless_uart
uv run west build -p always -b esp32c5_devkitc/esp32c5/hpcore -d build app
uv run west flash -d build
uv run west espressif monitor -d build
```

With the optional LCD and switch (check the pins in `app/lcd.overlay` first):
```bash
uv run west build -p always -b esp32c5_devkitc/esp32c5/hpcore -d build app -- \
  -DEXTRA_CONF_FILE=lcd.conf -DEXTRA_DTC_OVERLAY_FILE=lcd.overlay
```

## Quick Start
1. In the shell, set `wuart role <central|peripheral>`, `wuart baud <rate>` and `wuart mode <ble|espnow>`.
2. Press BOOT or run `wuart pair` on both boards. They bond and reconnect on later boots.
3. With `wuart sec on` and no LCD, read the PIN from the `pin=` line of `wuart status` on the Peripheral.

ESP-NOW only pairs boards with the same device name. The default is `ESP32S3-WUART` here too, so that C5 and S3 pair without setup.

## Memory
| | ESP32-S3-GEEK | ESP32-C5-WROOM-1-N8R8 |
| :--- | :--- | :--- |
| PSRAM | 2 MB | 8 MB |
| UART RX queue | 1792 KB (~19 s at 921600 baud) | **7872 KB (~87 s at 921600 baud)** |
| Free internal RAM | ~100 KB | ~45 KB (~28 KB with LCD) |

- Queue size is `CONFIG_APP_UART_PSRAM_RB_SIZE`. The other PSRAM users are the Wi-Fi heap (256 KB) and ~32 KB of smaller buffers; an oversized queue fails at link time.
- The C5 has only 384 KB of internal RAM and its BLE controller needs more of it. ARQ, FEC, ESP-NOW and UART TX buffers therefore live in PSRAM (`app_mem.h`), and two Wi-Fi speed options are off.
- Free internal RAM is also the `malloc` heap used by pairing crypto, which peaks at about 5-10 KB. Keep at least 16 KB free when adding features.
- The RX queue is not cleared at boot and does not survive a reset.

## Can the LP core help?
**Not for an always-on bridge, so it is not used.** The C5's LP core is a 24 MHz RISC-V core with about 15 KB of usable RAM.

| Idea | Verdict |
| :--- | :--- |
| Run the radio, ARQ, FEC or crypto | No. The Wi-Fi and BLE stacks run only on the main (HP) core and do not fit in LP RAM. |
| Receive the UART for the HP core | No. The LP UART has a 16-byte FIFO (128 on UART1) and fixed pins `GPIO 4/5`, and the HP core would still have to copy every byte. |
| Save power while bridging | No. The radio must keep listening for the peer, so the HP core cannot sleep. |
| Wake a sleeping battery node on UART or button activity | Yes. The LP core can hold the first bytes while the HP core boots, but the node cannot hear its peer while asleep. |

The last case would be a separate low-power mode with a second firmware image (sysbuild). If UART bytes are ever lost while flash is being written, UART DMA is the better fix.
