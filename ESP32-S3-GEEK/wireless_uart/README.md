# ESP32-S3-GEEK Wireless UART (`wireless_uart`)

Bidirectional wireless UART bridge for the **Waveshare ESP32-S3-GEEK** (`esp32s3_geek/esp32s3/procpu`) over **BLE (Nordic UART Service)** or **ESP-NOW**, with **USB Serial/JTAG** (`wuart` shell + logging) and an on-board **240x136 ST7789 LCD status & TX/RX bps** display.

## Pinout & Interfaces
| Interface | Pins / Device | Function |
| :--- | :--- | :--- |
| **USB Serial/JTAG** | USB-A (`&usb_serial`) | Zephyr `LOG_*` console & `wuart` shell |
| **Hardware UART0** | `GPIO 43` (TXD), `GPIO 44` (RXD) | Data UART bridged over BLE or ESP-NOW |
| **Trigger Button (`sw0`)** | `GPIO 0` (BOOT) | Press to open 60s pairing/discovery window |
| **ST7789 LCD** | 240x136 (`SPI2`, BL `GPIO 7`) | Role, transport mode, baud, live TX/RX bps, FEC & pkt size; ESP-NOW signal & transmit power |

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-S3-GEEK/wireless_uart
uv run west build -p always --sysbuild -b esp32s3_geek/esp32s3/procpu -d build app
uv run west flash -d build
uv run west espressif monitor
```

`--sysbuild` adds the MCUboot bootloader that updates over the radio need. Settings and pairing survive the change. Without it the firmware works the same but has no `wuart ota`.

## Quick Start
1. Open the USB-ACM shell (`uv run west espressif monitor`) and configure `wuart role <central|peripheral>`, `wuart baud <rate>`, and `wuart mode <ble|espnow>`.
2. Press `GPIO 0` (`BOOT`) or run `wuart pair` on both peers to pair/discover. They will bond/save and auto-connect on future boots.

## Update the Other Board over the Radio
`wuart ota push` copies the firmware **running on this board** to its peer, over BLE or ESP-NOW.

1. Once only: flash both boards over USB with a `--sysbuild` build. On ESP-NOW without a PIN, also run `wuart ota allow on` on the board that will be updated, or pair with `wuart sec on`.
2. From then on, flash the board at the PC over USB and wait until the link is ready.
3. Run `wuart ota push`. Follow it in the log, on the LCD or with `wuart ota status`.
4. The peer reboots, and the bootloader installs the image. Then `wuart ota status` should show `(same firmware)` and no `(trial)`.

- **If the new firmware is bad**: it is on trial until the radio link has been up for 5 s. If it crashes, hangs, or finds no link within 5 minutes (`CONFIG_APP_OTA_TRIAL_SEC`), the peer goes back to the previous version. Keep the PC board on meanwhile.
- **Interrupted transfers** resume when the link returns, or on the next push. The installed firmware is untouched until the whole image is verified.
- **Pause traffic on the updated board's UART.** Writing flash stalls it for tens of ms at a time, so incoming bytes can be lost, and the bridge is down during the reboot. The ROM also prints its boot message on UART0.
- **Do not change the radio protocol in one step.** The peer must understand the new firmware on the PC board to receive it.
- **Security**: images are signed with MCUboot's public example key, which protects against damage, not attackers. The encrypted link is what controls access. For your own key, set `SB_CONFIG_BOOT_SIGNATURE_KEY_FILE` in `app/sysbuild.conf` and flash both boards over USB again.

## ESP-NOW Send Rate
`wuart rate <auto|2m|1m|lr>` (default `auto`). `lr` is Espressif's Long Range mode at 250 kbps, enough for about 115200 baud in one direction. `wuart status` shows the rate in use and the signal (`rssi`).

In `auto`, each board picks its own rate when the link opens: 2 Mbps above -82 dBm, 1 Mbps down to -88 dBm, Long Range below that. It speeds up again when the signal is 6 dB better. When losses rise, it reacts in this order:
1. FEC `N=10`, then `N=6`.
2. If the signal is weak, the next slower rate.
3. If the signal is good, the loss is probably interference: the rate stays and the log suggests another channel.
4. Smaller packets, down to 128 B.

Pairing itself always runs at 1 Mbps, so pair the boards close together. Long Range is only used if both boards support it.

## ESP-NOW Packet Size
ESP-NOW packets are up to 1470 B (1459 B of UART data) at the 2 Mbps rate, if both boards have firmware that supports it. At 1 Mbps and Long Range, or with older firmware on the peer, they are up to 250 B. BLE packets stay at up to 244 B.

- When losses persist, packets shrink in steps: `1459 B → 700 B → 238 B → 128 B`. `wuart status` shows the current `pkt_size`.
- At most 6000 B are un-ACKed at a time, so with big packets fewer than `wuart txwin` are in flight.
- At high baud rates, up to 10 ms of data is collected to fill a packet. At 115200 baud and below the delay is the same as before.

The `SYNC`, `POWER` and PIN handshakes below are for ESP-NOW only. BLE has its own connection, pairing and power control.

## ESP-NOW Transmit Power
`wuart power <auto|2..20>` in dBm (default `auto`). It is saved. A number is used all the time, also while connecting.

At 18 dBm and above, a board's own transmitter can corrupt bytes arriving on its UART0 RX pin. The radio's retries cannot repair that. So `auto` works like this:
1. Connect and pair at 20 dBm.
2. Once linked, the boards tell each other how much signal is lost on the way (`POWER` packets, 0x18). After three reports each board drops to the power at which the other hears it at about -65 dBm.
3. It stays at or below 14 dBm unless the other board would hear less than -75 dBm. Far apart, reaching the peer matters more than a clean pin.
4. If losses persist despite FEC, power goes up 6 dB at a time, to at most 14 dBm, before the rate or packet size changes. It comes down again when losses stop.
5. If the link drops or the reports stop for 5 s, it returns to 20 dBm.

`wuart status` shows the power in use and `peer_rssi`, the signal the other board gets. A peer with older firmware sends no reports, so the power then stays at 20 dBm.

## Protocol, ACK Piggybacking & Dynamic XOR FEC
- **8-byte ARQ Header + ACK Piggybacking**: Every BLE frame uses an 8-byte header (`magic`, `type | WUART_FLAG_ACK`, `seq`, `ack_seq`, `crc16`). Pending cumulative ACKs are piggybacked onto outgoing `DATA`, `FEC`, or resent packets, with a `2 ms` delayed standalone `ACK` fallback (or immediate `ACK` every `tx_win / 2` packets) for one-way traffic.
- **Head-Only Resend, Fast Retransmit & Reconnect Preservation**: Default `tx_win = 12` (matching the controller's 12 ACL TX buffers). Only the oldest un-ACKed packet is resent: immediately (once) after 3 duplicate ACKs, otherwise on timeout. The receiver buffers out-of-order packets in `fec_rx_ring`. Un-ACKed `tx_win` payloads and PSRAM RX data (`1664 KB` `.ext_ram.bss`) are preserved, in order, across reconnects; over BLE, packets whose ACK was lost at that moment may be delivered twice (for ESP-NOW see `RESUME` below).
- **ESP-NOW Session Handshake (`SYNC`, 0x16)**: Each side picks a random session ID whenever its ARQ state restarts (boot, give-up). Data flows only after both sides have echoed each other's ID, so a reboot or long outage resets sequence numbers on both ends together.
- **Resuming After a Dropout (`RESUME`, 0x19)**: After about 3.6 s without an ACK a board restarts the session. Each side then reports how much it had already received, so only the missing data is sent again. If a board reboots, that record is gone and some data can be lost or arrive twice. Until the link is back, automatic power stays at 14 dBm or less for the first 10 s (unless it was already higher).
- **ESP-NOW PIN Pairing (`PAKE`, 0x17)**: With `wuart sec on`, the 6-digit PIN authenticates an EC J-PAKE (P-256) exchange that yields the CCMP key. A recorded pairing cannot be used to guess the PIN, and the Peripheral shows a new PIN after each failed attempt.
- **Compatibility**: Both boards must run the same firmware generation. PIN bonds made by older firmware are ignored and must be paired again.
- **Dynamic XOR FEC & Packet-Size Adaptation**:
  - Uses dual-timescale EMAs (`8 s` fast EMA for tightening at `>= retry_hi`, `60 s` slow EMA for recovery at `<= retry_lo`) with asymmetric cooldowns (`10 s` tighten / `30 s` recover).
  - ESP-NOW uses the shorter ladder described above; the full ladder below is for BLE.
  - **Tighten ladder**: Enables/tightens XOR parity `FEC` first (`OFF → N=10 → N=6 → N=4`), then steps down packet size (`232 B → 180 B → 128 B → 64 B`). Partial groups (`>= 2` packets) flush parity after `20 ms` (`fec_flush_work`).
  - **Recovery ladder**: Relaxes `FEC` (`N=4 → N=6 → N=10 → OFF`) at the current packet size, then steps packet size up starting at `FEC N=6` to cushion the transition.
  - **LCD & Logs**: The ST7789 LCD shows `F:OFF`/`F:10`/`F:6`/`F:4` + 4 tier boxes next to `TX`, and `<size>B` + 4 tier boxes next to `RX`. In ESP-NOW mode it also shows `SIG` (how strongly this board hears the other one: green above -75 dBm, amber to -82 dBm, then red; `--` when not linked) and `PWR` (this board's current transmit power).

### Packet Structure (8-Byte ARQ Header)
```text
 0        1               2       3   4       5   6       7   8 ... (<= 244 B)
+--------+---------------+-----------+-----------+-----------+------------------+
| Magic  | Type | Flags  |    seq    |  ack_seq  |   crc16   |     Payload      |
| (0xA5) | 0x01/02/03    |  (LE16)   |  (LE16)   |  (LE16)   | (0..236 B)       |
+--------+---------------+-----------+-----------+-----------+------------------+
           `- bit 7 (0x80): WUART_FLAG_ACK (ack_seq valid)
           `- bits 0..6: 0x01=DATA, 0x02=ACK, 0x03=FEC

WUART_PKT_FEC (0x03) Payload:
+----------+--------------+----------------------------------+
| group_n  | xor_len      | XOR parity bytes                 |
| (1 B)    | (2 B, LE16)  | (max_member_len B)               |
+----------+--------------+----------------------------------+
```

### ACK Piggybacking Flow
```mermaid
flowchart TD
    RX["Receive valid DATA seq"] --> INORDER{"In-order & buffered?"}
    INORDER -- "No (out-of-order/dup)" --> IMM["Cancel ack_work & send standalone ACK"]
    INORDER -- "Yes" --> SET["Set ack_pending=true, ack_pending_seq=rx_expected_seq-1, ack_unacked_cnt++"]
    SET --> HALF{"ack_unacked_cnt >= tx_win/2?"}
    HALF -- "Yes" --> IMM
    HALF -- "No" --> SCHED["Schedule ack_work (2 ms)"]

    SCHED --> RACE{"Outgoing DATA, FEC, or retx within 2 ms?"}
    RACE -- "Yes (ble_uart_send / fec_send / retx)" --> PIGGY["Set WUART_FLAG_ACK (0x80), write ack_pending_seq into ack_seq, cancel ack_work"]
    RACE -- "No (2 ms timer expires)" --> FALLBACK["ack_work_handler sends standalone WUART_PKT_ACK (0x02)"]
    PIGGY --> ERR{"ble_raw_send -ENOMEM/-EAGAIN?"}
    ERR -- "Yes" --> RESTORE["Restore ack_pending=true & reschedule ack_work (2 ms)"]
    ERR -- "No" --> DONE["ACK delivered with next TX"]
```

## Logging & Continuous Testing
- **ESP32 Console Logs** (USB Serial/JTAG, `wuart status` / `wuart tlog on`):
  - `BLE FEC enabled/tightened|relaxed -> N=<n> (loss=<pct>%)`
  - `BLE pkt size decreased|increased -> tier <t> (<size> B, loss=<pct>%)`
  - `ARQ resend seq=<n> (<len> B, err=<err>)`
- **Host Test Scripts**:
  - Continuous stress + ESP32 FEC/packet-size/CSV logger:
    ```bash
    uv run python utils/wireless_uart/test_uart_continuous.py /dev/ttyUSB0 /dev/ttyACM0 --baud 921600 --csv continuous.csv
    ```
  - Correctness, latency, and sustained sweep, with the far board's TXD jumpered to RXD. `wuart loop on` on the far board does the same inside the chip, so comparing the two shows whether the pins or wiring are at fault:
    ```bash
    uv run python utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --csv loopback.csv
    ```
  - The same with an adapter on each board (no jumper). Tests both directions, and both at once:
    ```bash
    uv run python utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --port2 /dev/ttyUSB1 --baud 921600
    ```
