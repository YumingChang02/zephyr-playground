# Wireless UART hardware test list, round 3

For a Claude Code session on the machine the two ESP32-S3-GEEK boards are plugged into. Work through the tests in order and finish with the report at the end. No boards or wires need to be moved.

## Conclusion so far (rounds 1 and 2)

With a jumper from TX (`GPIO 43`) to RX (`GPIO 44`) on one board, ESP-NOW at 921600 baud loses 0.04–0.44% of the bytes. BLE through the same jumper loses none.

- **Where**: on the jumper, between the echo board's TX and RX pins. Its `rx_line_errs` counter rises.
- **Not the retry code**: BLE and ESP-NOW share it, and it only covers the radio hop. Bytes damaged on the wire are already missing before the board puts them in a radio packet.
- **Not the firmware's data path**: nothing is lost with `wuart loop on`, which skips only the pins and the jumper.
- **Not one faulty board**: the loss followed the jumper to the other board.
- **Not fixed by** a shorter jumper, moving the boards apart, or `wuart filter`.
- **The main suspect is transmit power**: the build allows ESP-NOW 20 dBm (100 mW) and sets BLE to 0 dBm (1 mW). This is not proven. Wi-Fi also differs from BLE in its software and the timing of its bursts.

The slow radio seen in round 1 did not come back in round 2, so it is not tested here. If it appears, save `wuart status` from both boards before changing anything.

**Question for this round**: does the loss go away when ESP-NOW transmits with less power?

New in this firmware: `wuart power <2..20>` limits the ESP-NOW transmit power in dBm. It is not saved: a restart brings back the default. `power=` in `wuart status` shows the limit the radio reports. The chip only has certain steps, so it can be a little below the value asked for.

## Rules

- Run everything from `~/zephyr-playground` with `uv run`, as `agents.md` says.
- Only one program can use a serial port. If a port is busy, ask the user to close their monitor; do not kill it.
- Do not run `wuart pair`, `unpair`, `sec`, `role` or `mode`, do not erase flash, and do not edit the firmware. Undo every setting a test changes.
- Do not commit or push. Save output under `/tmp/wuart-tests/round3/`.

## 0. Set up

- [ ] `git pull`, `mkdir -p /tmp/wuart-tests/round3`, and note `git log --oneline -1`. If `git pull` stops because of local changes, show them to the user and ask; do not discard them.
- [ ] Find the ports with `ls -l /dev/ttyACM* /dev/ttyUSB*`, and check each board with `uv run utils/wireless_uart/wuart_cmd.py PORT wuart status`.
- [ ] Build, then flash both boards: `ESP32-S3-GEEK/build.sh wireless_uart`, then `ESP32-S3-GEEK/flash.sh wireless_uart -p PORT` for each.
- [ ] Both show `link=Ready`, `mode=espnow`, `baud=921600`, `loop=OFF`, `filter=0` and a `power=` line. Allow 30 s to reconnect. Note the default `power=`.
- [ ] Find out which board has the jumper. Run `wuart loop on` on one board, then this short test:
  ```bash
  uv run utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --pings 5 --duration 0 --blast-kilobytes 0
  ```
  If data comes back, that board is the **echo board** (jumper) and the other is the **PC board** (USB adapter). If nothing comes back, it is the other way round. Then run `wuart loop off`.

### The standard test

About 1.5 minutes; allow 5:
```bash
uv run utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 921600 --pings 200 --duration 10 \
  --blast-kilobytes 0 --inflight 1024 4096 16384 65536 --csv /tmp/wuart-tests/round3/results.csv 2>&1 | tee /tmp/wuart-tests/round3/NAME.txt
```
Save `wuart status` from both boards before and after, once the counters have stopped moving. Compare increases, not totals:

| Hop | Bytes lost |
|---|---|
| Radio out | PC board `rx_bytes` - echo board `tx_bytes` |
| Echo board TX to RX | echo board `tx_bytes` - echo board `rx_bytes` |
| Radio back | echo board `rx_bytes` - PC board `tx_bytes` |
| To the PC | PC board `tx_bytes` - bytes the script received |

If a counter went down, that board restarted, which also resets `power`: say so, set it again and repeat the test.

## P. Transmit power

Set the power on **both** boards, check `power=` on both, then run the standard test. The default is repeated in between because the loss varies from run to run.

- [ ] **P1** (`P1-20`): `wuart power 20`. Should lose bytes, as before. If it loses none, repeat it twice. If it is still clean, the fault is not present today: skip the rest of P, do S and report that.
- [ ] **P2** (`P2-2`): `wuart power 2`.
- [ ] **P3** (`P3-20`): `wuart power 20`. The loss must come back, or P2 proves nothing.
- [ ] **P4** (`P4-8`): `wuart power 8`.
- [ ] **P5** (`P5-14`): `wuart power 14`.
- [ ] **P6** (`P6-2-again`): `wuart power 2`.
- [ ] **P7** (`P7-echo2`): echo board 2, PC board 20.
- [ ] **P8** (`P8-pc2`): echo board 20, PC board 2. With P7 this shows whose transmitter does the damage.
- [ ] `wuart power 20` on both boards.

| Result | Meaning |
|---|---|
| Clean at 2, loss at 20 every time | Power is the cause. The highest clean value is a usable setting for boards close together |
| Less loss at lower power, but not zero | Power contributes, but is not all of it |
| Same loss at every power | Power is not the cause; look at Wi-Fi burst timing and software next |
| P7 clean, P8 loses bytes | The echo board's own transmitter disturbs its pins |
| P7 loses bytes, P8 clean | The PC board's signal does it, through the air |

## S. Slower baud rate

115200 was clean in round 1, but in one run only.

- [ ] **S1** (`S1-460800`) and **S2** (`S2-115200`): at power 20, run `wuart baud 460800` on both boards, then the standard test with `--baud 460800`; then the same with 115200, adding `--timeout 15` and allowing 10 minutes.
- [ ] `wuart baud 921600` on both boards. This setting is saved, so do not forget it.

## Report

Before reporting, run `wuart reboot` on both boards and check that both show the default `power=` from the set-up, `mode=espnow`, `baud=921600`, `loop=OFF`, `filter=0` and `link=Ready`.

Give the user this, to paste back to the session that wrote the firmware. Leave out MAC addresses.

1. The commit tested, the default `power=`, and one sentence each: does lower power stop the loss, whose transmitter does it, what is the highest clean power, and which baud rates are clean.
2. One row per test, with the best kbps:

   | Test | `power` echo / PC board | Passed? | Sent / lost | Radio out | Echo TX to RX | Radio back | To the PC | `rx_line_errs` echo / PC board | `rssi` | kbps |
   |---|---|---|---|---|---|---|---|---|---|---|

3. Anything skipped, repeated or unexpected, and why. Report failures as they are.
