# ESP32-S3-GEEK Wireless UART (`wireless_uart`)

Bidirectional wireless UART bridge for the **Waveshare ESP32-S3-GEEK** (`esp32s3_geek/esp32s3/procpu`) over **BLE (Nordic UART Service)** or **ESP-NOW**, with **USB Serial/JTAG** (`wuart` shell + logging) and an on-board **240x136 ST7789 LCD status & TX/RX bps** display.

## Pinout & Interfaces
| Interface | Pins / Device | Function |
| :--- | :--- | :--- |
| **USB Serial/JTAG** | USB-A (`&usb_serial`) | Zephyr `LOG_*` console & `wuart` shell |
| **Hardware UART0** | `GPIO 43` (TXD), `GPIO 44` (RXD) | Data UART bridged over BLE or ESP-NOW |
| **Trigger Button (`sw0`)** | `GPIO 0` (BOOT) | Press to open 60s pairing/discovery window |
| **ST7789 LCD** | 240x136 (`SPI2`, BL `GPIO 7`) | Role, transport mode, baud, live TX/RX bps, FEC & pkt size |

## Build & Flash
```bash
cd ~/zephyr-playground/ESP32-S3-GEEK/wireless_uart
uv run west build -p always -b esp32s3_geek/esp32s3/procpu -d build app
uv run west flash -d build
uv run west espressif monitor -d build
```

## Quick Start
1. Open the USB-ACM shell (`uv run west espressif monitor -d build`) and configure `wuart role <central|peripheral>`, `wuart baud <rate>`, and `wuart mode <ble|espnow>`.
2. Press `GPIO 0` (`BOOT`) or run `wuart pair` on both peers to pair/discover. They will bond/save and auto-connect on future boots.

## Protocol, ACK Piggybacking & Dynamic XOR FEC
- **8-byte ARQ Header + ACK Piggybacking**: Every BLE frame uses an 8-byte header (`magic`, `type | WUART_FLAG_ACK`, `seq`, `ack_seq`, `crc16`). Pending cumulative ACKs are piggybacked onto outgoing `DATA`, `FEC`, or resent packets, with a `2 ms` delayed standalone `ACK` fallback (or immediate `ACK` every `tx_win / 2` packets) for one-way traffic.
- **Head-Only Resend, Fast Retransmit & Reconnect Preservation**: Default `tx_win = 12` (matching the controller's 12 ACL TX buffers). Only the oldest un-ACKed packet is resent: immediately (once) after 3 duplicate ACKs, otherwise on timeout. The receiver buffers out-of-order packets in `fec_rx_ring`. Un-ACKed `tx_win` payloads and PSRAM RX data (`1792 KB` `.ext_ram.bss`) are preserved, in order, across reconnects; packets whose ACK was lost at that moment may be delivered twice.
- **ESP-NOW Session Handshake (`SYNC`, 0x16)**: Each side picks a random session ID whenever its ARQ state restarts (boot, give-up). Data flows only after both sides have echoed each other's ID, so a reboot or long outage resets sequence numbers on both ends together.
- **ESP-NOW PIN Pairing (`PAKE`, 0x17)**: With `wuart sec on`, the 6-digit PIN authenticates an EC J-PAKE (P-256) exchange that yields the CCMP key. A recorded pairing cannot be used to guess the PIN, and the Peripheral shows a new PIN after each failed attempt.
- **Compatibility**: Both boards must run the same firmware generation. PIN bonds made by older firmware are ignored and must be paired again.
- **Dynamic XOR FEC & Packet-Size Adaptation**:
  - Uses dual-timescale EMAs (`8 s` fast EMA for tightening at `>= retry_hi`, `60 s` slow EMA for recovery at `<= retry_lo`) with asymmetric cooldowns (`10 s` tighten / `30 s` recover).
  - **Tighten ladder**: Enables/tightens XOR parity `FEC` first (`OFF → N=10 → N=6 → N=4`), then steps down packet size (`232 B → 180 B → 128 B → 64 B`). Partial groups (`>= 2` packets) flush parity after `20 ms` (`fec_flush_work`).
  - **Recovery ladder**: Relaxes `FEC` (`N=4 → N=6 → N=10 → OFF`) at the current packet size, then steps packet size up starting at `FEC N=6` to cushion the transition.
  - **LCD & Logs**: The ST7789 LCD shows `F:OFF`/`F:10`/`F:6`/`F:4` + 4 tier boxes next to `TX`, and `<size>B` + 4 tier boxes next to `RX`.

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
  - Correctness, latency, and sustained sweep:
    ```bash
    uv run python utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --csv loopback.csv
    ```
