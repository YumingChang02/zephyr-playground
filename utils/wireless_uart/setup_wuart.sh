#!/usr/bin/env bash
set -euo pipefail

# Interactive dialog TUI for configuring wireless_uart over USB-ACM (/dev/ttyACM*).
# Usage: ./setup_wuart.sh [/dev/ttyACM0]

if ! command -v dialog >/dev/null 2>&1; then
    echo "Error: 'dialog' is not installed."
    echo "Install it with:"
    echo "  Arch:   sudo pacman -S dialog"
    echo "  Debian: sudo apt install dialog"
    exit 1
fi

PORT="${1:-}"

wuart_exec() {
    local port="$1"
    local cmd="$2"
    local timeout_s="${3:-1.5}"

    python3 - "$port" "$cmd" "$timeout_s" <<'PY'
import os, re, select, sys, termios, time

port, cmd, timeout_s = sys.argv[1], sys.argv[2], float(sys.argv[3])
ansi_re = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")

fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
    attrs[3] = 0  # lflag (raw)
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)

    # Wake shell prompt and drain any stale output
    os.write(fd, b"\r\n")
    time.sleep(0.08)
    while select.select([fd], [], [], 0.05)[0]:
        try:
            if not os.read(fd, 4096):
                break
        except BlockingIOError:
            break

    os.write(fd, (cmd + "\r\n").encode("utf-8"))

    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        r, _, _ = select.select([fd], [], [], 0.05)
        if not r:
            if b"wuart> " in buf:
                break
            continue
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            continue
        if not chunk:
            break
        buf.extend(chunk)
        if b"wuart> " in buf:
            break

    text = ansi_re.sub("", buf.decode("utf-8", errors="replace"))
    lines = []
    for line in text.splitlines():
        s = line.strip()
        if not s or s == cmd or s.startswith("wuart>"):
            continue
        lines.append(s)
    print("\n".join(lines))
finally:
    os.close(fd)
PY
}

select_port() {
    local ports=()
    for dev in /dev/ttyACM*; do
        [[ -e "$dev" ]] && ports+=("$dev" "USB-ACM device")
    done

    if [[ ${#ports[@]} -eq 0 ]]; then
        dialog --title "Wireless UART Setup" --msgbox \
            "No /dev/ttyACM* device found.\n\nPlug in the ESP32-S3 or ESP32-C6 USB cable and try again." 9 58
        clear
        exit 1
    elif [[ ${#ports[@]} -eq 2 ]]; then
        PORT="${ports[0]}"
    else
        PORT=$(dialog --stdout --title "Select USB-ACM Port" \
            --menu "Choose device port:" 14 55 6 "${ports[@]}") || { clear; exit 0; }
    fi
}

if [[ -z "$PORT" ]]; then
    select_port
fi

if [[ ! -e "$PORT" ]]; then
    dialog --title "Wireless UART Setup" --msgbox "Port not found: $PORT" 7 45
    clear
    exit 1
fi

get_kv() {
    local status_out="$1"
    local key="$2"
    echo "$status_out" | awk -F= -v k="$key" '$1 == k {print $2; exit}'
}

while true; do
    STATUS_OUT="$(wuart_exec "$PORT" "wuart status" 1.5 || true)"
    ROLE="$(get_kv "$STATUS_OUT" "role")"
    BAUD="$(get_kv "$STATUS_OUT" "baud")"
    NAME="$(get_kv "$STATUS_OUT" "name")"
    BLE="$(get_kv "$STATUS_OUT" "ble")"
    TXWIN="$(get_kv "$STATUS_OUT" "tx_win")"
    RETRY="$(get_kv "$STATUS_OUT" "retry_pct")"
    RHI="$(get_kv "$STATUS_OUT" "retry_hi")"
    RLO="$(get_kv "$STATUS_OUT" "retry_lo")"
    EMASEC="$(get_kv "$STATUS_OUT" "ema_sec")"
    SOFTAP="$(get_kv "$STATUS_OUT" "softap")"
    TLOG="$(get_kv "$STATUS_OUT" "tlog")"

    SUMMARY="Port: $PORT | Role: ${ROLE:-?} | Baud: ${BAUD:-?} | Win: ${TXWIN:-4} | EMA: ${EMASEC:-60}s | BLE: ${BLE:-?}"

    CHOICE=$(dialog --stdout --title "Wireless UART USB-ACM Setup" \
        --menu "$SUMMARY" 21 76 12 \
        "1" "Show Full Status" \
        "2" "Set UART0 Baud Rate (now: ${BAUD:-?})" \
        "3" "Set BLE In-Flight Window (now: ${TXWIN:-4} pkts)" \
        "4" "Set Retry Tier Thresholds (now: ${RLO:-2}%..${RHI:-15}%)" \
        "5" "Set EMA Time Window (now: ${EMASEC:-60}s)" \
        "6" "Set BLE Role (now: ${ROLE:-?})" \
        "7" "Set BLE Device Name (now: ${NAME:-?})" \
        "8" "Open BLE Pairing Window (60s)" \
        "9" "Clear BLE Bonds" \
        "10" "Toggle Packet Logs (now: ${TLOG:-?})" \
        "11" "Toggle SoftAP Portal (now: ${SOFTAP:-?})" \
        "12" "Reboot Device") || break

    case "$CHOICE" in
        1)
            OUT="$(wuart_exec "$PORT" "wuart status" 1.5)"
            dialog --title "Device Status ($PORT)" --msgbox "${OUT:-No response from shell}" 18 65
            ;;
        2)
            BAUD_CHOICE=$(dialog --stdout --title "Set UART0 Baud Rate" \
                --menu "Current baud: ${BAUD:-?}" 16 48 9 \
                "9600" "9600 bps" \
                "19200" "19200 bps" \
                "38400" "38400 bps" \
                "57600" "57600 bps" \
                "115200" "115200 bps" \
                "230400" "230400 bps" \
                "460800" "460800 bps" \
                "921600" "921600 bps" \
                "custom" "Enter custom baud rate...") || continue
            if [[ "$BAUD_CHOICE" == "custom" ]]; then
                BAUD_CHOICE=$(dialog --stdout --title "Custom Baud Rate" \
                    --inputbox "Enter baud rate (1200..2000000):" 8 45 "${BAUD:-115200}") || continue
            fi
            OUT="$(wuart_exec "$PORT" "wuart baud $BAUD_CHOICE" 1.5)"
            dialog --title "Baud Rate" --msgbox "$OUT" 7 50
            ;;
        3)
            WIN_CHOICE=$(dialog --stdout --title "Set BLE In-Flight Window" \
                --menu "Current window: ${TXWIN:-4} packets (~234 B/pkt at 247 MTU)" 15 58 8 \
                "1" "1 packet  (stop-and-wait, lowest latency)" \
                "2" "2 packets" \
                "3" "3 packets" \
                "4" "4 packets (default)" \
                "5" "5 packets" \
                "6" "6 packets" \
                "7" "7 packets" \
                "8" "8 packets (max throughput)") || continue
            OUT="$(wuart_exec "$PORT" "wuart txwin $WIN_CHOICE" 1.5)"
            dialog --title "In-Flight Window" --msgbox "$OUT" 7 45
            ;;
        4)
            NEW_RHI=$(dialog --stdout --title "Relax Threshold (retry_hi %)" \
                --inputbox "Relax BLE interval when retry % >= (1..100):" 8 54 "${RHI:-15}") || continue
            NEW_RLO=$(dialog --stdout --title "Tighten Threshold (retry_lo %)" \
                --inputbox "Tighten BLE interval when retry % <= (0..$((NEW_RHI - 1))):" 8 54 "${RLO:-2}") || continue
            OUT="$(wuart_exec "$PORT" "wuart adapt $NEW_RHI $NEW_RLO" 1.5)"
            dialog --title "Retry Tier Thresholds" --msgbox "$OUT" 7 50
            ;;
        5)
            NEW_EMA=$(dialog --stdout --title "Set EMA Time Window" \
                --inputbox "EMA averaging window in seconds (5..3600):" 8 52 "${EMASEC:-60}") || continue
            OUT="$(wuart_exec "$PORT" "wuart window $NEW_EMA" 1.5)"
            dialog --title "EMA Time Window" --msgbox "$OUT" 7 48
            ;;
        6)
            NEW_ROLE=$(dialog --stdout --title "Set BLE Role" \
                --menu "Current role: ${ROLE:-?}" 10 48 2 \
                "peripheral" "Peripheral (Advertise NUS)" \
                "central" "Central (Scan & Connect)") || continue
            OUT="$(wuart_exec "$PORT" "wuart role $NEW_ROLE" 1.5)"
            if dialog --stdout --title "Role Saved" --yesno "$OUT\n\nReboot device now to apply?" 9 50; then
                wuart_exec "$PORT" "wuart reboot" 0.5 >/dev/null || true
                sleep 1
            fi
            ;;
        7)
            NEW_NAME=$(dialog --stdout --title "Set BLE Device Name" \
                --inputbox "Device name (max 31 chars):" 8 48 "${NAME:-}") || continue
            OUT="$(wuart_exec "$PORT" "wuart name $NEW_NAME" 1.5)"
            if dialog --stdout --title "Name Saved" --yesno "$OUT\n\nReboot device now to apply?" 9 50; then
                wuart_exec "$PORT" "wuart reboot" 0.5 >/dev/null || true
                sleep 1
            fi
            ;;
        8)
            OUT="$(wuart_exec "$PORT" "wuart pair" 1.5)"
            dialog --title "BLE Pairing" --msgbox "$OUT" 7 45
            ;;
        9)
            if dialog --stdout --title "Clear BLE Bonds" --yesno "Clear all stored BLE bonds?" 7 45; then
                OUT="$(wuart_exec "$PORT" "wuart unpair" 1.5)"
                dialog --title "Clear BLE Bonds" --msgbox "$OUT" 7 45
            fi
            ;;
        10)
            NEXT_TLOG="on"
            [[ "$TLOG" == "ON" ]] && NEXT_TLOG="off"
            OUT="$(wuart_exec "$PORT" "wuart tlog $NEXT_TLOG" 1.5)"
            dialog --title "Packet Logs" --msgbox "$OUT" 7 45
            ;;
        11)
            NEXT_AP="on"
            [[ "$SOFTAP" == "ON" ]] && NEXT_AP="off"
            OUT="$(wuart_exec "$PORT" "wuart softap $NEXT_AP" 2.0)"
            dialog --title "SoftAP Portal" --msgbox "$OUT" 7 45
            ;;
        12)
            if dialog --stdout --title "Reboot" --yesno "Reboot device on $PORT?" 7 45; then
                wuart_exec "$PORT" "wuart reboot" 0.5 >/dev/null || true
                sleep 1
            fi
            ;;
    esac
done

clear
