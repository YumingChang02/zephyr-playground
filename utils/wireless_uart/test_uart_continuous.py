#!/usr/bin/env python3
"""Continuous loopback stress & adaptation monitor for wireless_uart.

Usage:
  uv run python utils/wireless_uart/test_uart_continuous.py /dev/ttyUSB0 [/dev/ttyACM0]
  uv run python utils/wireless_uart/test_uart_continuous.py /dev/ttyUSB0 /dev/ttyACM0 --baud 921600
"""

from __future__ import annotations

import argparse
import collections
import csv
import re
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Deque, Optional, TextIO

import serial

RE_FEC = re.compile(r"BLE FEC\s+(?P<dir>\S+)\s*->\s*N=(?P<n>\d+)\s*\(loss=(?P<loss>\d+)%\)")
RE_PKT = re.compile(
    r"BLE pkt size\s+(?P<dir>\S+)\s*->\s*tier\s+(?P<tier>\d+)\s*\((?P<size>\d+)\s*B,\s*loss=(?P<loss>\d+)%\)"
)
RE_RETX = re.compile(r"ARQ resend\s+seq=\d+")
RE_MAX_RETX = re.compile(r"ARQ max retries reached")
RE_CONN = re.compile(r"(BLE connected:|BLE disconnected|BLE conn interval|MTU updated:)")


def _ts() -> str:
    return time.strftime("%H:%M:%S")


class ContinuousTester:
    def __init__(
        self,
        uart_port: str,
        esp_port: Optional[str],
        baud: int,
        esp_baud: int,
        inflight: int,
        chunk_size: int,
        interval_s: float,
        duration_s: float,
        csv_path: Optional[str] = None,
    ) -> None:
        self.uart_port = uart_port
        self.esp_port = esp_port
        self.baud = baud
        self.esp_baud = esp_baud
        self.inflight = inflight
        self.chunk_size = chunk_size
        self.interval_s = interval_s
        self.duration_s = duration_s
        self.csv_path = csv_path

        self.stop_event = threading.Event()
        self.lock = threading.Lock()

        self.expected_q: Deque[int] = collections.deque()
        self.tx_bytes = 0
        self.rx_bytes = 0
        self.matched_bytes = 0
        self.mismatch_bytes = 0

        self.fec_n: Optional[int] = None
        self.pkt_tier: Optional[int] = None
        self.pkt_size: Optional[int] = None
        self.esp_retx_total = 0
        self.esp_retx_interval = 0
        self.esp_max_retx_total = 0

    def _uart_rx_worker(self, ser: serial.Serial) -> None:
        while not self.stop_event.is_set():
            try:
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
            except serial.SerialException as exc:
                print(f"[{_ts()}] [UART ERR] {exc}", flush=True)
                self.stop_event.set()
                break
            if not data:
                continue

            with self.lock:
                self.rx_bytes += len(data)
                idx = 0
                n_data = len(data)
                while idx < n_data:
                    b = data[idx]
                    if not self.expected_q:
                        self.mismatch_bytes += 1
                        idx += 1
                        continue
                    exp = self.expected_q[0]
                    if b == exp:
                        self.expected_q.popleft()
                        self.matched_bytes += 1
                        idx += 1
                        continue

                    # Mismatch: try 4-byte resync against expected_q (e.g. after BLE drop)
                    resynced = False
                    if n_data - idx >= 4 and len(self.expected_q) >= 4:
                        needle = data[idx : idx + 4]
                        q_list = list(self.expected_q)
                        limit = min(len(q_list) - 3, 8192)
                        for skip in range(1, limit):
                            if (
                                q_list[skip] == needle[0]
                                and q_list[skip + 1] == needle[1]
                                and q_list[skip + 2] == needle[2]
                                and q_list[skip + 3] == needle[3]
                            ):
                                for _ in range(skip):
                                    self.expected_q.popleft()
                                self.mismatch_bytes += skip
                                resynced = True
                                break
                    if not resynced:
                        self.expected_q.popleft()
                        self.mismatch_bytes += 1
                        idx += 1

    def _esp_log_worker(self, ser: serial.Serial) -> None:
        buf = bytearray()
        while not self.stop_event.is_set():
            try:
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
            except serial.SerialException as exc:
                print(f"[{_ts()}] [ESP ERR] {exc}", flush=True)
                break
            if not data:
                continue

            buf.extend(data)
            while b"\n" in buf:
                line_bytes, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                line = line_bytes.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                self._handle_esp_line(line)

    def _handle_esp_line(self, line: str) -> None:
        m_fec = RE_FEC.search(line)
        if m_fec:
            n_val = int(m_fec.group("n"))
            with self.lock:
                self.fec_n = n_val
            fec_label = "OFF" if n_val == 0 else f"N={n_val}"
            print(
                f"[{_ts()}] [ESP FEC] {m_fec.group('dir')} -> {fec_label} "
                f"(loss={m_fec.group('loss')}%)",
                flush=True,
            )
            return

        m_pkt = RE_PKT.search(line)
        if m_pkt:
            tier = int(m_pkt.group("tier"))
            size = int(m_pkt.group("size"))
            with self.lock:
                self.pkt_tier = tier
                self.pkt_size = size
            print(
                f"[{_ts()}] [ESP PKT] {m_pkt.group('dir')} -> tier {tier} ({size} B, "
                f"loss={m_pkt.group('loss')}%)",
                flush=True,
            )
            return

        if RE_RETX.search(line):
            with self.lock:
                self.esp_retx_total += 1
                self.esp_retx_interval += 1
            return

        if RE_MAX_RETX.search(line):
            with self.lock:
                self.esp_max_retx_total += 1
            print(f"[{_ts()}] [ESP WARN] {line}", flush=True)
            return

        if RE_CONN.search(line):
            if "BLE connected:" in line or "BLE disconnected" in line:
                with self.lock:
                    self.fec_n = 0
                    self.pkt_tier = 0
                    self.pkt_size = 232
            print(f"[{_ts()}] [ESP LINK] {line}", flush=True)

    def run(self) -> int:
        print(f"Opening UART {self.uart_port} at {self.baud} baud...")
        if self.esp_port:
            print(f"Opening ESP32 log {self.esp_port} at {self.esp_baud} baud...")
        else:
            print("No ESP32 log port specified; running UART-only monitoring.")

        esp_ser: Optional[serial.Serial] = None
        esp_thread: Optional[threading.Thread] = None
        csv_file: Optional[TextIO] = None
        csv_writer: Optional[Any] = None

        if self.csv_path:
            p = Path(self.csv_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            write_header = not p.exists() or p.stat().st_size == 0
            csv_file = p.open("a", newline="", encoding="utf-8")
            csv_writer = csv.writer(csv_file)
            if write_header:
                csv_writer.writerow([
                    "timestamp", "elapsed_s", "rx_kbps", "tx_bytes", "rx_bytes",
                    "inflight_bytes", "gap_pct", "err_pct", "fec_n", "pkt_tier",
                    "pkt_size_bytes", "esp_retx_interval", "esp_retx_total",
                ])
                csv_file.flush()

        with serial.Serial(self.uart_port, baudrate=self.baud, timeout=0.1) as uart_ser:
            time.sleep(0.1)
            uart_ser.reset_input_buffer()
            uart_ser.reset_output_buffer()

            if self.esp_port:
                esp_ser = serial.Serial(self.esp_port, baudrate=self.esp_baud, timeout=0.1)
                esp_ser.reset_input_buffer()
                esp_thread = threading.Thread(
                    target=self._esp_log_worker, args=(esp_ser,), daemon=True
                )
                esp_thread.start()

            rx_thread = threading.Thread(
                target=self._uart_rx_worker, args=(uart_ser,), daemon=True
            )
            rx_thread.start()

            seq_byte = 0
            t_start = time.perf_counter()
            t_end = (t_start + self.duration_s) if self.duration_s > 0 else float("inf")
            last_report = t_start
            last_tx = 0
            last_rx = 0
            last_mismatch = 0

            try:
                while not self.stop_event.is_set() and time.perf_counter() < t_end:
                    if self.inflight > 0:
                        while not self.stop_event.is_set() and time.perf_counter() < t_end:
                            with self.lock:
                                cur_inflight = len(self.expected_q)
                            if cur_inflight < self.inflight:
                                break
                            time.sleep(0.001)
                        if self.stop_event.is_set() or time.perf_counter() >= t_end:
                            break

                    chunk = bytes(((seq_byte + i) & 0xFF) for i in range(self.chunk_size))
                    seq_byte = (seq_byte + self.chunk_size) & 0xFF

                    with self.lock:
                        self.expected_q.extend(chunk)
                        self.tx_bytes += len(chunk)

                    uart_ser.write(chunk)

                    now = time.perf_counter()
                    if now - last_report >= self.interval_s:
                        dt = now - last_report
                        with self.lock:
                            tx = self.tx_bytes
                            rx = self.rx_bytes
                            mismatch = self.mismatch_bytes
                            cur_inflight = len(self.expected_q)
                            fec_n = self.fec_n
                            pkt_size = self.pkt_size
                            pkt_tier = self.pkt_tier
                            retx_int = self.esp_retx_interval
                            retx_tot = self.esp_retx_total
                            self.esp_retx_interval = 0

                        d_tx = tx - last_tx
                        d_rx = rx - last_rx
                        d_mis = mismatch - last_mismatch
                        rx_kbps = (d_rx * 8.0) / dt / 1000.0
                        drop_pct = (
                            max(0.0, (d_tx - d_rx) * 100.0 / d_tx) if d_tx > 0 else 0.0
                        )
                        mis_pct = (d_mis * 100.0 / d_rx) if d_rx > 0 else 0.0

                        esp_info = ""
                        if self.esp_port:
                            fec_str = (
                                "unk"
                                if fec_n is None
                                else ("OFF" if fec_n == 0 else f"N={fec_n}")
                            )
                            pkt_str = (
                                "unk"
                                if pkt_size is None
                                else f"T{pkt_tier}({pkt_size}B)"
                            )
                            esp_info = f" | FEC={fec_str} PKT={pkt_str} retx={retx_int}"

                        print(
                            f"[{_ts()}] +{now - t_start:6.1f}s | "
                            f"{rx_kbps:6.2f} kbps | TX={tx} B RX={rx} B "
                            f"inflight={cur_inflight} B | "
                            f"gap={drop_pct:.2f}% err={mis_pct:.2f}%{esp_info}",
                            flush=True,
                        )
                        if csv_writer is not None and csv_file is not None:
                            csv_writer.writerow([
                                time.strftime("%Y-%m-%d %H:%M:%S"),
                                f"{now - t_start:.2f}",
                                f"{rx_kbps:.2f}",
                                tx,
                                rx,
                                cur_inflight,
                                f"{drop_pct:.3f}",
                                f"{mis_pct:.3f}",
                                "" if fec_n is None else fec_n,
                                "" if pkt_tier is None else pkt_tier,
                                "" if pkt_size is None else pkt_size,
                                retx_int,
                                retx_tot,
                            ])
                            csv_file.flush()

                        last_report = now
                        last_tx = tx
                        last_rx = rx
                        last_mismatch = mismatch
            finally:
                self.stop_event.set()
                rx_thread.join(timeout=1.0)
                if esp_thread is not None:
                    esp_thread.join(timeout=1.0)
                if esp_ser is not None:
                    esp_ser.close()
                if csv_file is not None:
                    csv_file.close()

        elapsed = max(0.001, time.perf_counter() - t_start)
        with self.lock:
            tx = self.tx_bytes
            rx = self.rx_bytes
            matched = self.matched_bytes
            mismatch = self.mismatch_bytes
            retx_tot = self.esp_retx_total
            max_retx_tot = self.esp_max_retx_total
            fec_n = self.fec_n
            pkt_size = self.pkt_size

        avg_kbps = (rx * 8.0) / elapsed / 1000.0
        unacked = max(0, tx - rx)
        drop_tot_pct = (unacked * 100.0 / tx) if tx > 0 else 0.0
        print(
            f"\nSummary ({elapsed:.2f} s): TX={tx} B, RX={rx} B, "
            f"avg={avg_kbps:.2f} kbps, matched={matched} B, mismatch={mismatch} B, "
            f"unreturned={unacked} B ({drop_tot_pct:.3f}%)"
        )
        if self.esp_port:
            fec_str = "unk" if fec_n is None else ("OFF" if fec_n == 0 else f"N={fec_n}")
            pkt_str = "unk" if pkt_size is None else f"{pkt_size} B"
            print(
                f"ESP32 stats: total_resends={retx_tot}, max_retry_drops={max_retx_tot}, "
                f"last_FEC={fec_str}, last_PKT={pkt_str}"
            )
        return 0 if mismatch == 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Continuous UART loopback sender + ESP32 FEC/packet-size monitor."
    )
    parser.add_argument("uart", help="Serial port wired to Central UART0 (e.g. /dev/ttyUSB0)")
    parser.add_argument(
        "esp32",
        nargs="?",
        default=None,
        help="Optional ESP32 USB-ACM log port (e.g. /dev/ttyACM0)",
    )
    parser.add_argument("--baud", type=int, default=921600, help="UART0 baud rate (default: 921600)")
    parser.add_argument("--esp-baud", type=int, default=115200, help="ESP32 console baud (default: 115200)")
    parser.add_argument(
        "--inflight",
        type=int,
        default=8192,
        help="Max unacknowledged bytes in flight (default: 8192, 0=unlimited)",
    )
    parser.add_argument("--chunk-size", type=int, default=240, help="Write chunk size in bytes (default: 240)")
    parser.add_argument("--interval", type=float, default=5.0, help="Stats print interval in seconds (default: 5.0)")
    parser.add_argument("--duration", type=float, default=0.0, help="Optional duration in seconds (default: 0 = forever)")
    parser.add_argument("--csv", default=None, help="Optional CSV output path to stream interval stats")
    args = parser.parse_args()

    tester = ContinuousTester(
        uart_port=args.uart,
        esp_port=args.esp32,
        baud=args.baud,
        esp_baud=args.esp_baud,
        inflight=args.inflight,
        chunk_size=args.chunk_size,
        interval_s=args.interval,
        duration_s=args.duration,
        csv_path=args.csv,
    )

    def _sig_handler(_signum: int, _frame: object) -> None:
        tester.stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)
    return tester.run()


if __name__ == "__main__":
    sys.exit(main())
