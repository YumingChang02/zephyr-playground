# Wireless UART hardware test list, round 2

For a Claude Code session on the machine the two ESP32-S3-GEEK boards are plugged into. Work through the tests in order and finish with the report at the end.

## What round 1 found (commit `60e9df5`)

- **Problem A, UART pins**: at 921600 baud, 0.05–0.08% of the bytes sent out of the echo board's TX (`GPIO 43`) through a jumper into its RX (`GPIO 44`) are lost, with `rx_line_errs` rising. Moving the boards apart or a shorter jumper did not fix it. Nothing is lost with `wuart loop on` (inside the chip), or at 115200 baud.
- **Problem B, radio**: with the boards 80 cm apart, throughput fell from 270–400 to 9–38 kbps and `retry_pct` rose to about 50, although `rssi` was a strong -30. No data was lost.

New in this firmware, both off or zero after a restart:

- `wuart filter <0..300>`: ignore pulses on UART0 RX shorter than this many nanoseconds. One bit at 921600 baud is 1085 ns.
- `radio_sent` / `radio_noack` in `wuart status`: ESP-NOW frames sent, and those never acknowledged by the other board's radio.

## Rules

- Run everything from `~/zephyr-playground` with `uv run`, as `agents.md` says.
- You cannot move boards or wires. Steps marked **[user]** need the user: ask, then wait.
- Only one program can use a serial port. If a port is busy, ask the user to close their monitor; do not kill it.
- Do not run `wuart pair`, except in section R once the user has agreed. Do not run `wuart unpair`, `wuart sec` or `wuart role`, do not erase flash, and do not edit the firmware. Undo every setting a test changes.
- Do not commit or push. Save output under `/tmp/wuart-tests/round2/`.

## 0. Set up

- [ ] `git pull`, `mkdir -p /tmp/wuart-tests/round2`, and note `git log --oneline -1`.
- [ ] Find the ports with `ls -l /dev/ttyACM* /dev/ttyUSB*` and the roles with `uv run utils/wireless_uart/wuart_cmd.py PORT wuart status`.
- [ ] Build, then flash both boards: `ESP32-S3-GEEK/build.sh wireless_uart`, then `ESP32-S3-GEEK/flash.sh wireless_uart -p PORT` for each.
- [ ] Both show `link=Ready`, `mode=espnow`, `baud=921600`, `loop=OFF` and `filter=0`. Allow 30 s to reconnect.
- [ ] **[user]** Put the boards close together again, as in test 1a, so that problem B does not disturb part A. Keep the jumper on the Peripheral and the adapter on the Central.

Below, **PC board** is the one wired to the adapter and **echo board** the one with the jumper. This is about the wiring, not the role: test A4 swaps them.

### The standard test

About 1.5 minutes; allow 5:
```bash
uv run utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --pings 200 --duration 10 \
  --blast-kilobytes 0 --inflight 1024 4096 16384 65536 --csv /tmp/wuart-tests/round2/results.csv 2>&1 | tee /tmp/wuart-tests/round2/NAME.txt
```
Save `wuart status` from both boards before and after, once the counters have stopped moving. Compare increases, not totals:

| Hop | Bytes lost |
|---|---|
| Radio out | PC board `rx_bytes` - echo board `tx_bytes` |
| Echo board TX to RX | echo board `tx_bytes` - echo board `rx_bytes` |
| Radio back | echo board `rx_bytes` - PC board `tx_bytes` |
| To the PC | PC board `tx_bytes` - bytes the script received |

If a counter went down, that board restarted: say so and repeat the test.

## A. Bytes lost at the pins

- [ ] **A1** (`A1-filter0`): standard test with `filter=0`. Should still fail.
- [ ] **A2** (`A2-filter100`, then `A2-filter300`): `wuart filter 100` on the echo board, standard test; then the same with 300.
- [ ] **A3** (`A3-filter0`): `wuart filter 0`, standard test. Going back must bring the errors back, or the filter was not what helped.
- [ ] Do section R now, while the wiring is unchanged. Then come back for A4.
- [ ] **A4 [user]** (`A4-swapped`): ask the user to swap the wiring: the same jumper on the Central, the adapter on the Peripheral. With `filter=0` on both, run the standard test. If the errors stay with the old echo board, look for them in the "To the PC" and "Radio out" hops and in its `rx_line_errs`.
- [ ] **A5** (`A5-swapped-filter`): only if A4 still loses bytes at the jumper and A2 helped. Repeat with the better filter value on the new echo board, then set it back to 0.

## R. BLE as a reference

The user reports that BLE worked before, so it shows whether the errors at the pins depend on the ESP-NOW radio. Same boards, jumper and distance as A1 to A3, `filter=0`, `loop=OFF`. BLE may be slower, so add `--timeout 15` to the standard test.

- [ ] Run `wuart mode ble` on both boards. They restart, which also turns `loop` and `filter` off. Wait up to 60 s for `link=Ready` and `encrypted=YES`.
- [ ] **[user]** If they do not connect, they have no BLE pairing yet. Ask the user before pairing. If they agree, run `wuart pair` on both boards within 60 s. With `sec_pin=ON` the Peripheral shows a PIN on its LCD: ask the user to read it, then run `wuart passkey <PIN>` on the Central. ESP-NOW pairing is stored separately and is not affected.
- [ ] **R1** (`R1-ble-jumper`): standard test through the jumper.
- [ ] **R2** (`R2-ble-loop`): `wuart loop on` on the echo board, standard test, then `wuart loop off`.
- [ ] **R3** (`R3-ble-old`), only if **R1 loses bytes at the jumper**: compare with commit `9887574`, the last BLE-only firmware (19 December). Ask the user first: it goes on both boards and temporarily replaces the bootloader. Settings and pairing are kept.
  ```bash
  mkdir -p /tmp/wuart-old
  git archive 9887574 ESP32-S3-GEEK/wireless_uart | tar x -C /tmp/wuart-old
  export ZEPHYR_BASE=$PWD/zephyrproject/zephyr ZEPHYR_SDK_INSTALL_DIR=$PWD/zephyr-sdk
  uv run west build --no-sysbuild -b esp32s3_geek/esp32s3/procpu -d /tmp/wuart-old/build /tmp/wuart-old/ESP32-S3-GEEK/wireless_uart/app
  uv run west flash -d /tmp/wuart-old/build --esp-device PORT     # both boards
  ```
  Run the standard test. This firmware has no `mode`, `loop`, `filter` or `rx_line_errs`, but its `rx_bytes` and `tx_bytes` work the same. Then flash the current firmware back on **both** boards with `ESP32-S3-GEEK/flash.sh wireless_uart -p PORT`, and check that `loop=` is back in the status.
- [ ] Run `wuart mode espnow` on both boards and wait for `link=Ready`.

How to read it:

| R1 (BLE, new) | R3 (BLE, old) | Meaning |
|---|---|---|
| No loss | not needed | The errors depend on the ESP-NOW radio: its bursts or power draw disturb the pins |
| Loss | No loss | A firmware change since 19 December broke it |
| Loss | Loss | Jumper, pins or board, whatever the radio or firmware |

## B. Slow radio at a distance

The jumper plays no part here.

- [ ] **[user]** Ask the user to put the boards back about 80 cm apart. Leave the wiring as it is.
- [ ] `wuart loop on` on the echo board. Check that it is still on after every test.

For each test below run this shorter version, and record from both boards: `rssi`, the rate in use, `pkt_size`, `fec_tier`, and the increases in `radio_sent` and `radio_noack`. Also record the kbps for each window.
```bash
uv run utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --pings 50 --duration 15 \
  --blast-kilobytes 0 --inflight 4096 --timeout 15 --csv /tmp/wuart-tests/round2/results.csv 2>&1 | tee /tmp/wuart-tests/round2/NAME.txt
```

- [ ] **B1** (`B1-ch1`): channel 1, as it was.
- [ ] **B2** (`B2-ch6`, `B2-ch11`): `wuart ch 6` on both boards, wait for `link=Ready`, test; then the same with 11.
- [ ] **B3** (`B3-1m`): on the best channel so far, `wuart rate 1m` on both boards, test, then `wuart rate auto` on both.
- [ ] **B4** (`B4-ch1-again`): back to channel 1, test. This shows how much the result varies by itself.
- [ ] **B5** (`B5-ble`): BLE at the same distance. `wuart mode ble` on both boards, wait for `link=Ready`, turn `loop` on again on the echo board, test, then `wuart mode espnow` on both. `radio_sent` and `radio_noack` are only counted for ESP-NOW.
- [ ] `wuart loop off` on the echo board.

## Report

Before reporting, check both boards show `mode=espnow`, `channel=1`, `baud=921600`, `rate=auto`, `loop=OFF`, `filter=0` and `link=Ready`.

Give the user this, to paste back to the session that wrote the firmware:

1. The commit tested, and one sentence each: did the filter fix problem A, did the errors follow the jumper or the board, does BLE lose bytes at the pins too, did the channel or rate fix problem B, and how BLE compares at a distance.
2. Parts A and R, one row per test, with the best kbps:

   | Test | Passed? | Sent / lost | Radio out | Echo TX to RX | Radio back | To the PC | `rx_line_errs` echo / PC board | kbps |
   |---|---|---|---|---|---|---|---|---|

3. Part B, one row per test, with both boards' values where they differ:

   | Test | Channel, rate | kbps | `rssi` | `retry_pct` | `radio_noack` of `radio_sent` | `pkt_size`, `fec_tier` |
   |---|---|---|---|---|---|---|

4. Anything skipped, repeated or unexpected, and why. Report failures as they are.
