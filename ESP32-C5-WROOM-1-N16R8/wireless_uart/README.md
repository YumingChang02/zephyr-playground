# ESP32-C5-WROOM-1-N16R8 Wireless UART (`wireless_uart`)

A UART bridge over **BLE** or **ESP-NOW** for the custom board `PCB1_1`: battery, charger, 2.0" LCD, wheel, and a target connector (H1) that can supply 3.3 V or 5 V. It is a port of [`ESP32-S3-GEEK/wireless_uart`](../../ESP32-S3-GEEK/wireless_uart/README.md) with the same radio protocol, so a C5 also pairs with an S3 running the same firmware generation. That README explains the protocol, the ESP-NOW send rates and updates over the radio.

The hardware rules, pin map and bring-up checklist are in the [firmware guide](wireless-uart-firmware-guide.md).

Status: builds, and the H1, battery and button logic passes a simulation with fake chips. **Not yet run on hardware**, and the board has not been built.

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-C5-WROOM-1-N16R8
./build.sh wireless_uart
./flash.sh wireless_uart -p /dev/ttyACM0 -m
```
To enter download mode, hold SW2 (BOOT), tap SW3 (reset), then release SW2.

## Controls

| Control | Action |
| :--- | :--- |
| **Power button**, short | Screen on or off; wakes the board from sleep |
| **Power button**, hold 2 s | Turn off. Let go when the screen goes dark. On USB this is deep sleep, because the charger cannot cut the power then |
| **Wheel** | Turn to move, push to open the menu or select, hold to go back |
| **BOOT** | Open the 60 s pairing window |

## H1 Power
**H1 power is off by default, and no UART data passes until you turn it on**, because H1 `VCC` also powers the level shifter. The LCD then shows `UART NEEDS H1 POWER`.

| Command | What it does |
| :--- | :--- |
| `wuart vcc 3v3` | 3.3 V on, also after every restart |
| `wuart vcc 5v yes` | 5 V on, until the next restart. After that H1 stays off |
| `wuart vcc off` | Off, also after a restart |
| `wuart flow <on\|off>` | RTS/CTS. Leave it off unless the target drives `CTS`, or nothing is sent |

H1 `VCC` can also be set in the wheel menu.

- **Any restart cuts H1 power**, including `wuart mode`, `wuart ota push` to this board, and a crash. If the target runs from H1, it loses power too. After an update over the radio, 5 V must be turned on again **at this board**.
- The firmware turns H1 off by itself, and says why on the LCD and in `wuart status`:

| Reason | Limit |
| :--- | :--- |
| Too much current | 2 A for 0.1 s, or 5 s above 1 A (at 5 V) or 1.5 A (at 3.3 V) |
| Battery low | Below 3.2 V |
| Current meter not answering | About 0.2 s. H1 cannot be turned on without the meter |

- Before turning on, it waits until H1 is below 0.5 V, for up to 5 s. If it stays higher, the target is probably feeding H1, and power stays off.

## Battery

| Command | What it does |
| :--- | :--- |
| `wuart status` | Also shows battery, charger and H1 |
| `wuart usb <500..1500>` | USB input limit in mA (default 500). Charging is slow at 500; raise it only for a source that can deliver more |
| `wuart cal zero` | Zero the H1 meter, with H1 on and nothing connected |
| `wuart cal <mA>` | Match the H1 meter to a multimeter in series with a load of about 0.5 A |
| `wuart sleep`, `wuart off` | Deep sleep, or full power-off |

- Charging is set to 1020 mA and 4.2 V. The settings are checked every second, because the charger can pick its own USB limit when a cable is plugged in.
- The battery warning is at 15 %. Below 3.0 V without USB the board turns off.
- **If the charger does not answer, it may charge at its own default of 2.04 A.** The LCD shows `CHARGER NOT ANSWERING`: unplug USB if you use a single small cell.

## Transmit Power
As on the S3-GEEK, ESP-NOW connects at 20 dBm and then uses only the power the other board needs. `wuart power <2..20>` fixes the power and `wuart power auto` (the default) goes back; both are saved. `wuart status` shows the current power and how well the other board hears this one (`peer_rssi`). Both boards need firmware with this feature, otherwise they stay at 20 dBm. The limits were measured on the S3-GEEK, not on this board.

## Differences from the Guide
- The guide's code is for ESP-IDF; this is Zephyr. Register values and timings are the same.
- The LCD backlight is on or off, without dimming.
- If the LCD picture is wrong, change `CONFIG_APP_LCD_INVERT` (looks like a negative) or `CONFIG_APP_LCD_MADCTL` (red and blue swapped, or upside down) in `app/prj.conf`.

## Memory
- **Flash**: 16 MB, with two 7.75 MB firmware slots.
- **PSRAM**: 8 MB, of which 7872 KB is the UART receive queue (about 87 s at 921600 baud). It is not cleared at boot and does not survive a reset.
- **Internal RAM**: about 27 KB is free. This is also the `malloc` heap used by pairing crypto, which peaks at about 5-10 KB, so keep at least 16 KB free when adding features. Large buffers live in PSRAM (`app_mem.h`).
- The C5's LP core is not used: it cannot run the radio, and the main core has to stay awake to listen for the peer.
