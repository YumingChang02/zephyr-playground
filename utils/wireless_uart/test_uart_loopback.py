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
import os
import statistics
import sys
import time
from typing import Tuple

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
    """Measure round-trip latency with 16-byte pings."""
    rtts_ms = []
    for i in range(pings):
        payload = f"PING:{i:04d}:012345\n".encode("ascii")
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
        f"  [PASS] RTT ({pings} pings, 16 B): "
        f"min={min(rtts_ms):.1f} ms, avg={statistics.mean(rtts_ms):.1f} ms, "
        f"p95={rtts_sorted[p95_idx]:.1f} ms, max={max(rtts_ms):.1f} ms"
    )
    return True


def run_throughput_test(
    ser: serial.Serial, total_bytes: int, baud: int, timeout_s: float
) -> bool:
    """Stream pseudo-random binary payload and verify 100% integrity & throughput."""
    payload = os.urandom(total_bytes)
    ser.reset_input_buffer()

    # Write in 240-byte chunks while draining RX concurrently to avoid OS buffer stalls.
    chunk_size = 240
    rx_buf = bytearray()
    tx_offset = 0
    t0 = time.perf_counter()

    while tx_offset < total_bytes:
        end = min(tx_offset + chunk_size, total_bytes)
        ser.write(payload[tx_offset:end])
        tx_offset = end
        waiting = ser.in_waiting
        if waiting:
            rx_buf.extend(ser.read(waiting))
        # Pace slightly below wire baud rate so UART0 TX FIFO does not overrun
        time.sleep(chunk_size * 10.0 / baud * 0.5)

    ser.flush()
    remaining_needed = total_bytes - len(rx_buf)
    if remaining_needed > 0:
        rx_buf.extend(read_exact(ser, remaining_needed, timeout_s))

    elapsed = time.perf_counter() - t0
    rx = bytes(rx_buf)

    if rx != payload:
        print(
            f"  [FAIL] Throughput stream: sent {total_bytes} B, got {len(rx)} B "
            f"(first mismatch at byte {_first_diff(payload, rx)})"
        )
        return False

    bps = (total_bytes * 8.0) / elapsed
    wire_eff = (bps / baud) * 100.0
    print(
        f"  [PASS] Stream {total_bytes} B in {elapsed:.2f} s -> "
        f"{total_bytes / elapsed:.0f} B/s ({bps / 1000.0:.2f} kbps, "
        f"{wire_eff:.1f}% of {baud} baud)"
    )
    return True


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Correctness & performance test for wireless_uart (Peripheral TX<->RX loopback)."
    )
    parser.add_argument("--port", required=True, help="Serial port wired to Central UART0")
    parser.add_argument("--baud", type=int, default=115200, help="UART0 baud rate (default: 115200)")
    parser.add_argument("--pings", type=int, default=20, help="Number of RTT pings (default: 20)")
    parser.add_argument("--bytes", type=int, default=4096, help="Bytes for throughput test (default: 4096)")
    parser.add_argument("--timeout", type=float, default=3.0, help="Per-step read timeout in seconds")
    args = parser.parse_args()

    print(f"Opening {args.port} at {args.baud} baud...")
    with serial.Serial(args.port, baudrate=args.baud, timeout=0.1) as ser:
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        ok = True
        print("\n1. Correctness tests:")
        cases = [
            ("1-byte ping", b"A"),
            ("ASCII line", b"Hello Wireless UART!\r\n"),
            ("All 256 byte values (0x00..0xFF)", bytes(range(256))),
            ("Multi-MTU payload (600 B)", (b"0123456789ABCDEF" * 38)[:600]),
        ]
        for name, data in cases:
            passed, _ = run_correctness_case(ser, name, data, args.timeout)
            ok = ok and passed

        print("\n2. Round-trip latency test:")
        ok = run_latency_test(ser, args.pings, args.timeout) and ok

        print("\n3. Sustained throughput test:")
        ok = run_throughput_test(ser, args.bytes, args.baud, args.timeout) and ok

    print(f"\nResult: {'ALL PASSED' if ok else 'FAILED'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
