#!/usr/bin/env python3
"""End-to-end correctness & performance test for wireless_uart loopback.

Setup:
  - Peripheral side: jumper TXD <-> RXD (hardware loopback).
  - Central side: connect a USB-to-UART adapter to Central's UART0 (TXD/RXD).
  - Run with:
      uv run python utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 115200
"""

from __future__ import annotations

import argparse
import csv
import os
import statistics
import sys
import threading
import time
from pathlib import Path
from typing import Any, List, Optional, Tuple

import serial


def read_exact(ser: serial.Serial, expected_len: int, timeout_s: float) -> bytes:
    """Read up to expected_len bytes until timeout_s elapses."""
    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while len(buf) < expected_len:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        ser.timeout = min(0.1, remaining)
        chunk = ser.read(expected_len - len(buf))
        if chunk:
            buf.extend(chunk)
    return bytes(buf)


def run_correctness_case(
    ser: serial.Serial, name: str, payload: bytes, timeout_s: float
) -> Tuple[bool, float]:
    """Send payload, read back loopback, and verify exact match."""
    ser.reset_input_buffer()
    t0 = time.perf_counter()
    ser.write(payload)
    ser.flush()
    rx = read_exact(ser, len(payload), timeout_s)
    elapsed = time.perf_counter() - t0

    if rx == payload:
        print(f"  [PASS] {name}: {len(payload)} B echoed in {elapsed * 1000:.1f} ms")
        return True, elapsed

    print(
        f"  [FAIL] {name}: sent {len(payload)} B, got {len(rx)} B "
        f"(first mismatch at byte {_first_diff(payload, rx)})"
    )
    return False, elapsed


def _first_diff(a: bytes, b: bytes) -> int:
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return i
    return min(len(a), len(b))


def run_latency_test(ser: serial.Serial, pings: int, timeout_s: float) -> bool:
    """Measure round-trip latency with ASCII and UTF-8 24-byte pings."""
    rtts_ms = []
    for i in range(pings):
        if i % 2 == 0:
            payload = f"PING:{i:04d}:0123456789\n".encode("ascii")
        else:
            payload = f"測:{i:04d}:🚀αβγ\n".encode("utf-8")
        ser.reset_input_buffer()
        t0 = time.perf_counter()
        ser.write(payload)
        ser.flush()
        rx = read_exact(ser, len(payload), timeout_s)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if rx != payload:
            print(f"  [FAIL] Latency ping {i}: expected {len(payload)} B, got {len(rx)} B")
            return False
        rtts_ms.append(dt_ms)

    rtts_sorted = sorted(rtts_ms)
    p95_idx = min(len(rtts_sorted) - 1, int(0.95 * len(rtts_sorted)))
    print(
        f"  [PASS] RTT ({pings} pings, ASCII+UTF-8): "
        f"min={min(rtts_ms):.1f} ms, avg={statistics.mean(rtts_ms):.1f} ms, "
        f"p95={rtts_sorted[p95_idx]:.1f} ms, max={max(rtts_ms):.1f} ms"
    )
    return True


def run_sustained_duration_test(
    ser: serial.Serial,
    duration_s: float,
    baud: int,
    timeout_s: float,
    max_inflight: int = 0,
) -> Tuple[bool, float, int]:
    """Continuously stream bytes for duration_s seconds with optional sliding window."""
    if duration_s <= 0:
        return True, 0.0, 0

    ser.reset_input_buffer()
    ser.reset_output_buffer()

    tx_buf = bytearray()
    rx_buf = bytearray()
    stop_event = threading.Event()
    rx_lock = threading.Lock()

    def rx_worker() -> None:
        while not stop_event.is_set():
            waiting = ser.in_waiting
            data = ser.read(waiting if waiting > 0 else 1)
            if data:
                with rx_lock:
                    rx_buf.extend(data)

    reader = threading.Thread(target=rx_worker, daemon=True)
    reader.start()

    chunk_size = 240
    t_start = time.perf_counter()
    t_end = t_start + duration_s
    last_report = t_start
    last_rx_count = 0

    try:
        while time.perf_counter() < t_end:
            if max_inflight > 0:
                stall_deadline = time.monotonic() + timeout_s
                while time.perf_counter() < t_end:
                    with rx_lock:
                        inflight = len(tx_buf) - len(rx_buf)
                    if inflight < max_inflight:
                        break
                    if time.monotonic() >= stall_deadline:
                        break
                    time.sleep(0.001)
                if time.perf_counter() >= t_end:
                    break

            chunk = os.urandom(chunk_size)
            tx_buf.extend(chunk)
            ser.write(chunk)

            now = time.perf_counter()
            if now - last_report >= 10.0:
                with rx_lock:
                    cur_rx = len(rx_buf)
                delta_b = cur_rx - last_rx_count
                dt = now - last_report
                inst_kbps = (delta_b * 8.0) / dt / 1000.0
                print(
                    f"    [{now - t_start:5.1f}s] TX={len(tx_buf)} B, "
                    f"RX={cur_rx} B, inflight={len(tx_buf) - cur_rx} B, "
                    f"interval={inst_kbps:.2f} kbps"
                )
                last_report = now
                last_rx_count = cur_rx

        ser.flush()
        tx_elapsed = time.perf_counter() - t_start

        drain_deadline = time.monotonic() + timeout_s
        while time.monotonic() < drain_deadline:
            with rx_lock:
                if len(rx_buf) >= len(tx_buf):
                    break
            time.sleep(0.02)
    finally:
        stop_event.set()
        reader.join(timeout=1.0)

    total_elapsed = time.perf_counter() - t_start
    rx = bytes(rx_buf)
    tx = bytes(tx_buf)
    avg_kbps = (len(rx) * 8.0) / total_elapsed / 1000.0

    if rx != tx:
        print(
            f"  [FAIL] Window={max_inflight or 'unbounded'}: sent {len(tx)} B, got {len(rx)} B "
            f"(first mismatch at byte {_first_diff(tx, rx)})"
        )
        return False, avg_kbps, len(rx)

    wire_eff = ((avg_kbps * 1000.0) / baud) * 100.0
    print(
        f"  [PASS] Window={max_inflight or 'unbounded'} ({total_elapsed:.2f} s, TX {tx_elapsed:.2f} s): "
        f"{len(tx)} B -> {len(tx) / total_elapsed:.0f} B/s "
        f"({avg_kbps:.2f} kbps, {wire_eff:.1f}% of {baud} baud)"
    )
    return True, avg_kbps, len(tx)


def run_blast_test(
    ser: serial.Serial,
    blast_bytes: int,
    baud: int,
    timeout_s: float,
    max_inflight: int = 0,
) -> bool:
    """Blast blast_bytes using optional max_inflight window from the throughput sweep."""
    if blast_bytes <= 0:
        return True

    payload = os.urandom(blast_bytes)
    rx_buf = bytearray()
    stop_event = threading.Event()
    rx_lock = threading.Lock()

    def rx_worker() -> None:
        while not stop_event.is_set():
            waiting = ser.in_waiting
            data = ser.read(waiting if waiting > 0 else 1)
            if data:
                with rx_lock:
                    rx_buf.extend(data)

    ser.reset_input_buffer()
    ser.reset_output_buffer()

    reader = threading.Thread(target=rx_worker, daemon=True)
    reader.start()

    t0 = time.perf_counter()
    try:
        if max_inflight > 0:
            chunk_size = 240
            offset = 0
            while offset < blast_bytes:
                stall_deadline = time.monotonic() + timeout_s
                while True:
                    with rx_lock:
                        inflight = offset - len(rx_buf)
                    if inflight < max_inflight or time.monotonic() >= stall_deadline:
                        break
                    time.sleep(0.001)
                end = min(offset + chunk_size, blast_bytes)
                ser.write(payload[offset:end])
                offset = end
        else:
            ser.write(payload)
        ser.flush()
        tx_elapsed = time.perf_counter() - t0

        drain_deadline = time.monotonic() + timeout_s
        last_len = 0
        while time.monotonic() < drain_deadline:
            with rx_lock:
                cur_len = len(rx_buf)
            if cur_len >= blast_bytes:
                break
            if cur_len != last_len:
                last_len = cur_len
                drain_deadline = time.monotonic() + timeout_s
            time.sleep(0.02)
    finally:
        stop_event.set()
        reader.join(timeout=1.0)

    total_elapsed = time.perf_counter() - t0
    rx = bytes(rx_buf)
    bps = (len(rx) * 8.0) / total_elapsed

    if rx == payload:
        print(
            f"  [PASS] Blast {blast_bytes} B (TX {tx_elapsed:.2f} s, total {total_elapsed:.2f} s): "
            f"0 drops, {bps / 1000.0:.2f} kbps ({(bps / baud) * 100.0:.1f}% of {baud} baud)"
        )
        return True

    print(
        f"  [FAIL] Blast {blast_bytes} B: got {len(rx)} B "
        f"(dropped {blast_bytes - len(rx)} B, first mismatch at byte {_first_diff(payload, rx)})"
    )
    return False


def _build_unicode_corpus(stride: int = 1) -> str:
    """Build string covering Unicode scalar values U+0000..U+10FFFF (excluding surrogates)."""
    chars = []
    for cp in range(0x0000, 0xD800, stride):
        chars.append(chr(cp))
    for cp in range(0xE000, 0x110000, stride):
        chars.append(chr(cp))
    return "".join(chars)


def run_unicode_sweep(
    ser: serial.Serial,
    baud: int,
    timeout_s: float,
    max_inflight: int,
    stride: int = 1,
) -> bool:
    """Sweep all valid Unicode scalar values encoded as UTF-8, UTF-16LE, and UTF-32BE."""
    corpus = _build_unicode_corpus(stride=stride)
    print(f"  Generated {len(corpus)} Unicode scalar values (stride={stride})")

    all_ok = True
    for enc in ("utf-8", "utf-16-le", "utf-32-be"):
        payload = corpus.encode(enc)
        total = len(payload)
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        rx_buf = bytearray()
        stop_event = threading.Event()
        rx_lock = threading.Lock()

        def rx_worker() -> None:
            while not stop_event.is_set():
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
                if data:
                    with rx_lock:
                        rx_buf.extend(data)

        reader = threading.Thread(target=rx_worker, daemon=True)
        reader.start()

        chunk_size = 240
        offset = 0
        t0 = time.perf_counter()
        last_report = t0

        try:
            while offset < total:
                if max_inflight > 0:
                    stall_deadline = time.monotonic() + timeout_s
                    while True:
                        with rx_lock:
                            inflight = offset - len(rx_buf)
                        if inflight < max_inflight or time.monotonic() >= stall_deadline:
                            break
                        time.sleep(0.001)

                end = min(offset + chunk_size, total)
                ser.write(payload[offset:end])
                offset = end

                now = time.perf_counter()
                if now - last_report >= 10.0:
                    with rx_lock:
                        cur_rx = len(rx_buf)
                    pct = (cur_rx * 100.0) / total
                    print(f"    [{enc}] {cur_rx}/{total} B ({pct:.1f}%)")
                    last_report = now

            ser.flush()
            drain_deadline = time.monotonic() + timeout_s
            last_len = 0
            while time.monotonic() < drain_deadline:
                with rx_lock:
                    cur_len = len(rx_buf)
                if cur_len >= total:
                    break
                if cur_len != last_len:
                    last_len = cur_len
                    drain_deadline = time.monotonic() + timeout_s
                time.sleep(0.02)
        finally:
            stop_event.set()
            reader.join(timeout=1.0)

        elapsed = time.perf_counter() - t0
        rx = bytes(rx_buf)
        if rx != payload:
            print(
                f"  [FAIL] Full {enc} sweep ({total} B): got {len(rx)} B "
                f"(first mismatch at byte {_first_diff(payload, rx)})"
            )
            all_ok = False
        else:
            kbps = (total * 8.0) / elapsed / 1000.0
            print(
                f"  [PASS] Full {enc} sweep: {total} B verified in {elapsed:.2f} s "
                f"({kbps:.2f} kbps, {(kbps * 1000.0 / baud) * 100.0:.1f}% of {baud} baud)"
            )

    return all_ok


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Correctness & performance test for wireless_uart (Peripheral TX<->RX loopback)."
    )
    parser.add_argument("--port", required=True, help="Serial port wired to Central UART0")
    parser.add_argument("--baud", type=int, default=115200, help="UART0 baud rate (default: 115200)")
    parser.add_argument("--pings", type=int, default=50, help="Number of RTT pings (default: 50)")
    parser.add_argument("--duration", type=float, default=15.0, help="Seconds per sustained sweep step (default: 15, 0=skip)")
    parser.add_argument("--inflight", type=int, nargs="+", default=[1024, 2048, 4096, 8192, 16384], help="Max-inflight window sizes to sweep (default: 1024 2048 4096 8192)")
    parser.add_argument("--blast-kilobytes", type=int, default=1024, help="Kilobytes for zero-wait blast stress test (default: 1024, 0=skip)")
    parser.add_argument("--full-unicode", action="store_true", help="Sweep all valid Unicode scalar values (U+0000..U+10FFFF) in UTF-8/16LE/32BE")
    parser.add_argument("--unicode-stride", type=int, default=1, help="Code point stride for --full-unicode (default: 1 = every code point)")
    parser.add_argument("--timeout", type=float, default=5.0, help="Per-step read timeout in seconds (default: 5.0)")
    parser.add_argument("--csv", default=None, help="Optional CSV output path for test results")
    args = parser.parse_args()

    csv_rows: List[List[Any]] = []
    ts_str = time.strftime("%Y-%m-%d %H:%M:%S")

    print(f"Opening {args.port} at {args.baud} baud...")
    with serial.Serial(args.port, baudrate=args.baud, timeout=0.1) as ser:
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        unicode_sample = "你好世界 🚀 Café naïve 日本語 한국어 ∑∫√∞\r\n"
        utf8_block = (unicode_sample * 40).encode("utf-8")
        utf16_block = (unicode_sample * 15).encode("utf-16-le")
        utf32_block = (unicode_sample * 8).encode("utf-32-be")

        ok = True
        print("\n1. Correctness tests:")
        cases = [
            ("1-byte ping", b"A"),
            ("ASCII line", b"Hello Wireless UART!\r\n"),
            ("UTF-8 Unicode line", unicode_sample.encode("utf-8")),
            ("UTF-16LE Unicode block", utf16_block),
            ("UTF-32BE Unicode block", utf32_block),
            ("Long UTF-8 mixed-script block", utf8_block),
            ("All 256 byte values (0x00..0xFF)", bytes(range(256))),
            ("Long binary pattern (4096 B)", bytes(range(256)) * 16),
        ]
        for name, data in cases:
            passed, elapsed = run_correctness_case(ser, name, data, args.timeout)
            ok = ok and passed
            csv_rows.append([
                ts_str, args.baud, "correctness", name,
                "PASS" if passed else "FAIL", len(data), f"{elapsed:.4f}", "", "", "",
            ])

        print("\n2. Round-trip latency test:")
        t_lat0 = time.perf_counter()
        lat_ok = run_latency_test(ser, args.pings, args.timeout)
        ok = lat_ok and ok
        csv_rows.append([
            ts_str, args.baud, "latency", f"rtt_{args.pings}_pings",
            "PASS" if lat_ok else "FAIL", "", f"{time.perf_counter() - t_lat0:.4f}", "", "", "",
        ])

        best_inflight = 4096
        if args.duration > 0:
            print(f"\n3. Sustained throughput sweep ({args.duration:.0f}s per window: {args.inflight}):")
            sweep_results = []
            best_kbps = -1.0
            for win in args.inflight:
                passed, kbps, nbytes = run_sustained_duration_test(
                    ser, args.duration, args.baud, args.timeout, max_inflight=win
                )
                sweep_results.append((win, passed, kbps, nbytes))
                ok = ok and passed
                csv_rows.append([
                    ts_str, args.baud, "sustained_sweep", f"window_{win}",
                    "PASS" if passed else "FAIL", nbytes, f"{args.duration:.2f}",
                    f"{kbps:.2f}", win, "",
                ])
                if passed and kbps > best_kbps:
                    best_kbps = kbps
                    best_inflight = win
                time.sleep(0.2)

            print("\n   Sweep Summary:")
            for win, passed, kbps, nbytes in sweep_results:
                status = "PASS" if passed else "FAIL"
                print(f"     max-inflight={win:5d} B -> [{status}] {kbps:7.2f} kbps ({nbytes} B)")

        if args.blast_kilobytes > 0:
            print(f"\n4. Blast stress test ({args.blast_kilobytes} kB, max-inflight={best_inflight} B):")
            t_b0 = time.perf_counter()
            blast_ok = run_blast_test(
                ser, args.blast_kilobytes * 1024, args.baud, args.timeout, max_inflight=best_inflight
            )
            b_elapsed = time.perf_counter() - t_b0
            b_bytes = args.blast_kilobytes * 1024
            b_kbps = (b_bytes * 8.0) / b_elapsed / 1000.0 if blast_ok and b_elapsed > 0 else 0.0
            ok = blast_ok and ok
            csv_rows.append([
                ts_str, args.baud, "blast", f"blast_{args.blast_kilobytes}kB",
                "PASS" if blast_ok else "FAIL", b_bytes, f"{b_elapsed:.4f}",
                f"{b_kbps:.2f}" if blast_ok else "", best_inflight, "",
            ])

        if args.full_unicode:
            print(f"\n5. Full Unicode sweep (UTF-8 / UTF-16LE / UTF-32BE, max-inflight={best_inflight} B):")
            t_u0 = time.perf_counter()
            uni_ok = run_unicode_sweep(ser, args.baud, args.timeout, best_inflight, args.unicode_stride)
            ok = uni_ok and ok
            csv_rows.append([
                ts_str, args.baud, "full_unicode", f"stride_{args.unicode_stride}",
                "PASS" if uni_ok else "FAIL", "", f"{time.perf_counter() - t_u0:.4f}",
                "", best_inflight, "",
            ])

    if args.csv:
        csv_path = Path(args.csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        write_header = not csv_path.exists() or csv_path.stat().st_size == 0
        with csv_path.open("a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow([
                    "timestamp", "baud", "section", "test_name", "status",
                    "bytes", "duration_s", "kbps", "window_bytes", "details",
                ])
            writer.writerows(csv_rows)
        print(f"CSV results appended to {csv_path}")

    print(f"\nResult: {'ALL PASSED' if ok else 'FAILED'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
