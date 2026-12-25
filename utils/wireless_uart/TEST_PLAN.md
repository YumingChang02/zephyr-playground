# Wireless UART hardware test list

For a Claude Code session on the machine the two ESP32-S3-GEEK boards are plugged into. Work through the tests in order, stop where a step says so, and finish with the report at the end.

## Background

- **Near board** (Central): its UART0 is wired to a USB-UART adapter on this machine.
- **Far board** (Peripheral): a jumper connects its UART0 TX (`GPIO 43`) to RX (`GPIO 44`), so it echoes everything.
- **Problem**: at 921600 baud, 0.04–0.2% of the bytes are lost. ESP-NOW loses none. They disappear between the far board's TX and RX, where `rx_line_errs` rose to 3973 while the near board had 0. Losses are about 270 bytes apart.
- **Suspects**: radio bursts disturbing the pin or jumper (`rssi` is about -5, so the boards are very close together), or a firmware bug in `ESP32-S3-GEEK/wireless_uart/app/src/uart_bridge.c`. Commit `0b1b46c` changed how that file fills the TX FIFO, and `rx_line_errs` was 0 before it.
- **New tool**: `wuart loop on` connects TX to RX inside the chip and ignores the RX pin. The jumper can stay in place.

## Rules

- Run everything from `~/zephyr-playground` with `uv run`, as `agents.md` says.
- You cannot move boards or wires. Steps marked **[user]** need the user: ask, then wait.
- Only one program can use a serial port. If a port is busy, ask the user to close their monitor; do not kill it.
- Do not run `wuart unpair`, `wuart pair`, `wuart sec` or `wuart role`, do not erase flash, and do not edit the firmware. Undo every setting a test changes.
- Do not commit or push. Save output under `/tmp/wuart-tests/`.

## 0. Set up

- [ ] `git pull`, then `mkdir -p /tmp/wuart-tests` and note `git log --oneline -1`.
- [ ] `ls -l /dev/ttyACM* /dev/ttyUSB* /dev/serial/by-id/`. Expect two `ttyACM` ports (boards) and one `ttyUSB` (adapter). If a board is missing, ask the user to plug it in.
- [ ] Find out which board is which:
  ```bash
  uv run utils/wireless_uart/wuart_cmd.py /dev/ttyACM0 wuart status
  uv run utils/wireless_uart/wuart_cmd.py /dev/ttyACM1 wuart status
  ```
  `role=Central` is NEAR and `role=Peripheral` is FAR. Use those ports below. They can change when a board is replugged, so check `role=` again after flashing.
- [ ] Build, then flash both boards:
  ```bash
  ESP32-S3-GEEK/build.sh wireless_uart
  ESP32-S3-GEEK/flash.sh wireless_uart -p NEAR
  ESP32-S3-GEEK/flash.sh wireless_uart -p FAR
  ```
- [ ] `wuart status` on both shows `link=Ready`, `mode=espnow`, `baud=921600` and a `loop=` line (proof of the new firmware). Allow 30 s to reconnect.

### How to run each test

Call this "the standard test". It takes about 1.5 minutes, so allow a 5 minute timeout:
```bash
uv run utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --pings 200 --duration 10 \
  --blast-kilobytes 0 --inflight 1024 4096 16384 65536 --csv /tmp/wuart-tests/results.csv 2>&1 | tee /tmp/wuart-tests/NAME.txt
```
Save `wuart status` from **both** boards right before and right after. The counters are totals since boot, so compare the increases:

| Hop | Bytes lost |
|---|---|
| Near to far, over the radio | near `rx_bytes` - far `tx_bytes` |
| Far TX to far RX | far `tx_bytes` - far `rx_bytes` |
| Far to near, over the radio | far `rx_bytes` - near `tx_bytes` |
| Near TX to the PC | near `tx_bytes` - bytes the script received |

If a counter went down, that board restarted: say so and repeat the test.

## 1. Main question: pins or firmware?

- [ ] **1a. Jumper** (`NAME=1a-jumper`): run the standard test with `loop=OFF`. This should reproduce the problem. If it passes, run it twice more before believing it.
- [ ] **1b. Inside the chip** (`NAME=1b-loop`): run `wuart loop on` on FAR, check `loop=ON` in its status, and run the standard test. Afterwards check that it still says `loop=ON`; if not, the board restarted and the result does not count.
- [ ] **1c.** Repeat 1b once, then run `wuart loop off` on FAR.

**If 1b and 1c pass**, the firmware's data path works: do section 2, skip 3.
**If they fail**, the jumper is not the cause: skip 2, do section 3.

## 2. Pins, jumper or radio interference

- [ ] **2a. Distance [user]**: ask the user to move the boards 1–2 m apart. Check that `rssi` fell to about -30 or lower, then run the standard test (`2a-distance`).
- [ ] **2b. Jumper [user]**: ask for the shortest possible jumper, away from the antenna end. Run the standard test (`2b-short-jumper`).
- [ ] **2c. Lower baud**: run `wuart baud 115200` on both boards and the standard test with `--baud 115200` (`2c-115200`). Then set **both** boards back to 921600.
- [ ] **2d. No jumper [user], only if there is a second USB-UART adapter**: wire it to FAR in place of the jumper (TX to RX, RX to TX, GND to GND). Run the standard test with `--port2 /dev/ttyUSB1` added (`2d-two-port`). This is closest to real use.

## 3. Firmware

Keep `loop=ON` on FAR for these, and turn it on again after every restart.

- [ ] **3a. Lower baud**: as 2c, with loop on (`3a-loop-115200`).
- [ ] **3b. BLE**: run `wuart mode ble` on both boards (they restart), wait for `link=Ready`, turn loop on, and run the standard test (`3b-loop-ble`). If they are not bonded over BLE they will not connect: note that, and skip. Set both back with `wuart mode espnow`.
- [ ] **3c. Slower radio**: run `wuart rate 1m` on both boards, then the standard test (`3c-loop-1m`). Set both back to `wuart rate auto`.
- [ ] Turn loop off on FAR.

## 4. Update over the radio (only if the user says yes first)

Never tried on real boards. Both must stay reachable over USB, with no test running.

- [ ] `wuart ota status` on both boards (add `--timeout 5` before the port: it waits for the peer).
- [ ] `wuart ota push` on NEAR, then `wuart ota status` on NEAR every 10 s until it finishes. FAR restarts by itself.
- [ ] Within 5 minutes `wuart ota status` on FAR shows `(same firmware)` and no `(trial)`. Then run the standard test once more (`4-after-ota`).

If FAR does not come back, do not reflash it: save what its USB port prints and ask the user.

## Report

Before reporting, check both boards show `mode=espnow`, `baud=921600`, `rate=auto`, `loop=OFF` and `link=Ready`.

Give the user this, to paste back to the session that wrote the firmware:

1. The commit tested, and one sentence: pins and wiring, firmware, or still unclear.
2. This table, one row per test, using increases and not totals:

   | Test | Passed? | Script: sent / lost / corrupted | Radio out | Far TX to RX | Radio back | Near TX to PC | Far `rx_line_errs` | Far `rx_overruns` | `rssi` |
   |---|---|---|---|---|---|---|---|---|---|

3. The `[FAIL]` lines from 1a and 1b, including the line with positions below each.
4. Anything skipped, repeated or unexpected, and why. Report failures as they are.
