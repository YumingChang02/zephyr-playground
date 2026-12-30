#!/usr/bin/env python3
"""End-to-end correctness & performance test for wireless_uart.

Bridged mode (one adapter):
  - Far side: jumper TXD <-> RXD (hardware loopback).
  - Near side: connect a USB-to-UART adapter to its UART0 (TXD/RXD).
      uv run python utils/wireless_uart/test_uart_loopback.py --port /dev/ttyUSB0 --baud 115200

Two-port mode (one adapter per side, no jumper):
  - Every test runs A -> B and B -> A; throughput also runs both ways at once.
      uv run python utils/wireless_uart/test_uart_loopback.py \\
          --port /dev/ttyUSB0 --port2 /dev/ttyUSB1 --baud 115200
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
from typing import Any, Callable, List, Optional, Tuple

import serial


class Link:
    """One test direction: data written to `tx` is expected on `rx`.

    In bridged mode both are the same port and the far side echoes the data.
    """

    def __init__(self, tx: serial.Serial, rx: serial.Serial, label: str = "") -> None:
        self.tx = tx
        self.rx = rx
        self.label = label

    @property
    def two_port(self) -> bool:
        return self.tx is not self.rx

    @property
    def prefix(self) -> str:
        return f"{self.label} " if self.label else ""

    def reset(self) -> None:
        self.rx.reset_input_buffer()
        self.tx.reset_output_buffer()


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
    link: Link, name: str, payload: bytes, timeout_s: float
) -> Tuple[bool, float]:
    """Send payload and verify that exactly the same bytes arrive."""
    link.rx.reset_input_buffer()
    t0 = time.perf_counter()
    link.tx.write(payload)
    link.tx.flush()
    rx = read_exact(link.rx, len(payload), timeout_s)
    elapsed = time.perf_counter() - t0

    if rx == payload:
        print(f"  [PASS] {link.prefix}{name}: {len(payload)} B received in {elapsed * 1000:.1f} ms")
        return True, elapsed

    print(
        f"  [FAIL] {link.prefix}{name}: sent {len(payload)} B, got {len(rx)} B "
        f"(first mismatch at byte {_first_diff(payload, rx)})\n"
        f"         {_describe_diff(payload, rx)}"
    )
    return False, elapsed


def _first_diff(a: bytes, b: bytes) -> int:
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return i
    return min(len(a), len(b))


def _describe_diff(sent: bytes, got: bytes) -> str:
    """Say which bytes were lost, corrupted or extra, by realigning after each mismatch."""
    match_len = 8  # bytes that must agree again before the streams count as realigned
    max_shift = 2048
    lost = corrupted = extra = 0
    places: List[str] = []
    n_places = 0
    i = j = 0

    while i < len(sent) and j < len(got):
        if sent[i] == got[j]:
            # Skip equal stretches quickly
            step = 4096
            while step:
                if sent[i : i + step] == got[j : j + step]:
                    n = min(step, len(sent) - i, len(got) - j)
                    i += n
                    j += n
                    if i >= len(sent) or j >= len(got):
                        break
                else:
                    step //= 2
            continue

        # Smallest realignment: skip `a` sent bytes and `b` received bytes
        found = None
        for b in range(0, 65):
            probe = got[j + b : j + b + match_len]
            if len(probe) < min(match_len, len(got) - j):
                break
            pos = sent.find(probe, i, i + max_shift + match_len)
            if pos >= 0 and (found is None or max(pos - i, b) < max(found)):
                found = (pos - i, b)
        if found is None:
            # A longer extra piece, such as a packet that was delivered twice
            for a in range(0, 65):
                probe = sent[i + a : i + a + 16]
                if len(probe) < 16:
                    break
                pos = got.find(probe, j, j + 65536)
                if pos >= 0:
                    found = (a, pos - j)
                    break
        if found is None:
            break
        a, b = found
        n_places += 1
        if len(places) < 5:
            what = f"{a} lost" if b == 0 else f"{b} extra" if a == 0 else f"{a} sent/{b} received differ"
            places.append(f"@{i}: {what}")
        corrupted += min(a, b)
        lost += max(0, a - b)
        extra += max(0, b - a)
        i += a
        j += b

    text = f"{lost} lost, {corrupted} corrupted, {extra} extra in {n_places} places"
    if places:
        text += f" [{'; '.join(places)}{'; ...' if n_places > len(places) else ''}]"
    if i < len(sent) or j < len(got):
        text += f"; not matched after byte {i}: {len(sent) - i} sent, {len(got) - j} received"
    return text


def run_latency_test(link: Link, pings: int, timeout_s: float) -> bool:
    """Measure latency (round trip, or one way between two ports) with 24-byte pings."""
    kind = "One-way latency" if link.two_port else "RTT"
    rtts_ms = []
    for i in range(pings):
        if i % 2 == 0:
            payload = f"PING:{i:04d}:0123456789\n".encode("ascii")
        else:
            payload = f"測:{i:04d}:🚀αβγ\n".encode("utf-8")
        link.rx.reset_input_buffer()
        t0 = time.perf_counter()
        link.tx.write(payload)
        link.tx.flush()
        rx = read_exact(link.rx, len(payload), timeout_s)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if rx != payload:
            print(f"  [FAIL] {link.prefix}Latency ping {i}: expected {len(payload)} B, got {len(rx)} B")
            return False
        rtts_ms.append(dt_ms)

    rtts_sorted = sorted(rtts_ms)
    p95_idx = min(len(rtts_sorted) - 1, int(0.95 * len(rtts_sorted)))
    print(
        f"  [PASS] {link.prefix}{kind} ({pings} pings, ASCII+UTF-8): "
        f"min={min(rtts_ms):.1f} ms, avg={statistics.mean(rtts_ms):.1f} ms, "
        f"p95={rtts_sorted[p95_idx]:.1f} ms, max={max(rtts_ms):.1f} ms"
    )
    return True


def run_sustained_duration_test(
    link: Link,
    duration_s: float,
    baud: int,
    timeout_s: float,
    max_inflight: int = 0,
) -> Tuple[bool, float, int]:
    """Continuously stream bytes for duration_s seconds with optional sliding window."""
    if duration_s <= 0:
        return True, 0.0, 0

    link.reset()

    tx_buf = bytearray()
    rx_buf = bytearray()
    stop_event = threading.Event()
    rx_lock = threading.Lock()

    def rx_worker() -> None:
        while not stop_event.is_set():
            waiting = link.rx.in_waiting
            data = link.rx.read(waiting if waiting > 0 else 1)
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
            link.tx.write(chunk)

            now = time.perf_counter()
            if now - last_report >= 10.0:
                with rx_lock:
                    cur_rx = len(rx_buf)
                delta_b = cur_rx - last_rx_count
                dt = now - last_report
                inst_kbps = (delta_b * 8.0) / dt / 1000.0
                print(
                    f"    {link.prefix}[{now - t_start:5.1f}s] TX={len(tx_buf)} B, "
                    f"RX={cur_rx} B, inflight={len(tx_buf) - cur_rx} B, "
                    f"interval={inst_kbps:.2f} kbps"
                )
                last_report = now
                last_rx_count = cur_rx

        link.tx.flush()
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
            f"  [FAIL] {link.prefix}Window={max_inflight or 'unbounded'}: sent {len(tx)} B, got {len(rx)} B "
            f"(first mismatch at byte {_first_diff(tx, rx)})\n"
            f"         {_describe_diff(tx, rx)}"
        )
        return False, avg_kbps, len(rx)

    wire_eff = ((avg_kbps * 1000.0) / baud) * 100.0
    print(
        f"  [PASS] {link.prefix}Window={max_inflight or 'unbounded'} ({total_elapsed:.2f} s, TX {tx_elapsed:.2f} s): "
        f"{len(tx)} B -> {len(tx) / total_elapsed:.0f} B/s "
        f"({avg_kbps:.2f} kbps, {wire_eff:.1f}% of {baud} baud)"
    )
    return True, avg_kbps, len(tx)


def run_blast_test(
    link: Link,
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
            waiting = link.rx.in_waiting
            data = link.rx.read(waiting if waiting > 0 else 1)
            if data:
                with rx_lock:
                    rx_buf.extend(data)

    link.reset()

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
                link.tx.write(payload[offset:end])
                offset = end
        else:
            link.tx.write(payload)
        link.tx.flush()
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
            f"  [PASS] {link.prefix}Blast {blast_bytes} B (TX {tx_elapsed:.2f} s, total {total_elapsed:.2f} s): "
            f"0 drops, {bps / 1000.0:.2f} kbps ({(bps / baud) * 100.0:.1f}% of {baud} baud)"
        )
        return True

    print(
        f"  [FAIL] {link.prefix}Blast {blast_bytes} B: got {len(rx)} B "
        f"(dropped {blast_bytes - len(rx)} B, first mismatch at byte {_first_diff(payload, rx)})\n"
        f"         {_describe_diff(payload, rx)}"
    )
    return False


def run_both_directions(
    links: List[Link], test: Callable[[Link], Tuple[bool, float, int]]
) -> List[Tuple[bool, float, int]]:
    """Run a throughput test on every link at the same time (full duplex)."""
    results: List[Tuple[bool, float, int]] = [(False, 0.0, 0)] * len(links)

    def worker(idx: int) -> None:
        try:
            results[idx] = test(links[idx])
        except Exception as exc:  # a dead thread must count as a failure
            print(f"  [FAIL] {links[idx].prefix}{type(exc).__name__}: {exc}")

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(len(links))]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results


def _build_unicode_corpus(stride: int = 1) -> str:
    """Build string covering Unicode scalar values U+0000..U+10FFFF (excluding surrogates)."""
    chars = []
    for cp in range(0x0000, 0xD800, stride):
        chars.append(chr(cp))
    for cp in range(0xE000, 0x110000, stride):
        chars.append(chr(cp))
    return "".join(chars)


def run_unicode_sweep(
    link: Link,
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
        link.reset()

        rx_buf = bytearray()
        stop_event = threading.Event()
        rx_lock = threading.Lock()

        def rx_worker() -> None:
            while not stop_event.is_set():
                waiting = link.rx.in_waiting
                data = link.rx.read(waiting if waiting > 0 else 1)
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
                link.tx.write(payload[offset:end])
                offset = end

                now = time.perf_counter()
                if now - last_report >= 10.0:
                    with rx_lock:
                        cur_rx = len(rx_buf)
                    pct = (cur_rx * 100.0) / total
                    print(f"    {link.prefix}[{enc}] {cur_rx}/{total} B ({pct:.1f}%)")
                    last_report = now

            link.tx.flush()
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
                f"  [FAIL] {link.prefix}Full {enc} sweep ({total} B): got {len(rx)} B "
                f"(first mismatch at byte {_first_diff(payload, rx)})\n"
                f"         {_describe_diff(payload, rx)}"
            )
            all_ok = False
        else:
            kbps = (total * 8.0) / elapsed / 1000.0
            print(
                f"  [PASS] {link.prefix}Full {enc} sweep: {total} B verified in {elapsed:.2f} s "
                f"({kbps:.2f} kbps, {(kbps * 1000.0 / baud) * 100.0:.1f}% of {baud} baud)"
            )

    return all_ok


def run_all(args: argparse.Namespace, links: List[Link], record: Callable[..., None]) -> bool:
    """Run every selected test section on the given link(s)."""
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
    for link in links:
        for name, data in cases:
            passed, elapsed = run_correctness_case(link, name, data, args.timeout)
            ok = ok and passed
            record(link, "correctness", name, passed, len(data), f"{elapsed:.4f}")

    print("\n2. Latency test:")
    for link in links:
        t0 = time.perf_counter()
        passed = run_latency_test(link, args.pings, args.timeout)
        ok = ok and passed
        record(link, "latency", f"{'oneway' if link.two_port else 'rtt'}_{args.pings}_pings",
               passed, "", f"{time.perf_counter() - t0:.4f}")

    # Each entry is a set of links that run at the same time
    runs = [[link] for link in links]
    if len(links) > 1:
        runs.append(links)

    best_inflight = 4096
    if args.duration > 0:
        print(f"\n3. Sustained throughput sweep ({args.duration:.0f}s per window: {args.inflight}):")
        sweep_results = []
        best_kbps = -1.0
        for win in args.inflight:
            win_ok = True
            win_kbps = 0.0
            for run in runs:
                duplex = len(run) > 1
                results = run_both_directions(
                    run,
                    lambda link: run_sustained_duration_test(
                        link, args.duration, args.baud, args.timeout, max_inflight=win
                    ),
                )
                total = sum(kbps for _, kbps, _ in results)
                win_ok = win_ok and all(passed for passed, _, _ in results)
                win_kbps = max(win_kbps, total)
                for link, (passed, kbps, nbytes) in zip(run, results):
                    record(link, "sustained_duplex" if duplex else "sustained_sweep",
                           f"window_{win}", passed, nbytes, f"{args.duration:.2f}",
                           f"{kbps:.2f}", win)
                label = "both ways" if duplex else run[0].label
                sweep_results.append(
                    (win, label, all(p for p, _, _ in results), total, sum(n for _, _, n in results))
                )
                time.sleep(0.2)
            ok = ok and win_ok
            if win_ok and win_kbps > best_kbps:
                best_kbps = win_kbps
                best_inflight = win

        print("\n   Sweep Summary:")
        for win, label, passed, kbps, nbytes in sweep_results:
            status = "PASS" if passed else "FAIL"
            print(f"     max-inflight={win:6d} B {label:9s} -> [{status}] {kbps:7.2f} kbps ({nbytes} B)")

    if args.blast_kilobytes > 0:
        size = args.blast_kilobytes * 1024
        print(f"\n4. Blast stress test ({args.blast_kilobytes} kB, max-inflight={best_inflight} B):")

        def blast(link: Link) -> Tuple[bool, float, int]:
            t0 = time.perf_counter()
            passed = run_blast_test(link, size, args.baud, args.timeout, max_inflight=best_inflight)
            return passed, time.perf_counter() - t0, size

        for run in runs:
            for link, (passed, elapsed, _) in zip(run, run_both_directions(run, blast)):
                ok = ok and passed
                kbps = f"{size * 8.0 / elapsed / 1000.0:.2f}" if passed and elapsed > 0 else ""
                record(link, "blast_duplex" if len(run) > 1 else "blast",
                       f"blast_{args.blast_kilobytes}kB", passed, size, f"{elapsed:.4f}",
                       kbps, best_inflight)

    if args.full_unicode:
        print(f"\n5. Full Unicode sweep (UTF-8 / UTF-16LE / UTF-32BE, max-inflight={best_inflight} B):")
        for link in links:
            t0 = time.perf_counter()
            passed = run_unicode_sweep(link, args.baud, args.timeout, best_inflight, args.unicode_stride)
            ok = ok and passed
            record(link, "full_unicode", f"stride_{args.unicode_stride}", passed, "",
                   f"{time.perf_counter() - t0:.4f}", "", best_inflight)

    return ok


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Correctness & performance test for wireless_uart (far side jumpered, or on --port2)."
    )
    parser.add_argument("--port", required=True, help="Serial port wired to the first board's UART0")
    parser.add_argument("--port2", default=None, help="Serial port wired to the second board's UART0; tests both directions. Without it, the second board must have TXD jumpered to RXD")
    parser.add_argument("--baud", type=int, default=115200, help="UART0 baud rate (default: 115200)")
    parser.add_argument("--pings", type=int, default=50, help="Number of RTT pings (default: 50)")
    parser.add_argument("--duration", type=float, default=15.0, help="Seconds per sustained sweep step (default: 15, 0=skip)")
    parser.add_argument("--inflight", type=int, nargs="+", default=[2**(10+i) for i in range(10)], help="Max-inflight window sizes to sweep (default: 1024 2048 4096 8192)")
    parser.add_argument("--blast-kilobytes", type=int, default=1024, help="Kilobytes for zero-wait blast stress test (default: 1024, 0=skip)")
    parser.add_argument("--full-unicode", action="store_true", help="Sweep all valid Unicode scalar values (U+0000..U+10FFFF) in UTF-8/16LE/32BE")
    parser.add_argument("--unicode-stride", type=int, default=1, help="Code point stride for --full-unicode (default: 1 = every code point)")
    parser.add_argument("--timeout", type=float, default=5.0, help="Per-step read timeout in seconds (default: 5.0)")
    parser.add_argument("--csv", default=None, help="Optional CSV output path for test results")
    args = parser.parse_args()

    if args.port2 and os.path.realpath(args.port2) == os.path.realpath(args.port):
        parser.error("--port2 must be a different port than --port")

    csv_rows: List[List[Any]] = []
    ts_str = time.strftime("%Y-%m-%d %H:%M:%S")

    mode = "two-port" if args.port2 else "bridged"

    def record(link: Optional[Link], section: str, name: str, passed: bool, nbytes: Any = "",
               duration: str = "", kbps: str = "", window: Any = "") -> None:
        details = mode if link is None or not link.label else f"{mode} {link.label}"
        csv_rows.append([ts_str, args.baud, section, name, "PASS" if passed else "FAIL",
                         nbytes, duration, kbps, window, details])

    ports: List[serial.Serial] = []
    try:
        for path in filter(None, (args.port, args.port2)):
            print(f"Opening {path} at {args.baud} baud...")
            ports.append(serial.Serial(path, baudrate=args.baud, timeout=0.1))
        time.sleep(0.1)
        for port in ports:
            port.reset_input_buffer()
            port.reset_output_buffer()

        if args.port2:
            links = [Link(ports[0], ports[1], "A->B"), Link(ports[1], ports[0], "B->A")]
            print(f"Two-port mode: A={args.port}, B={args.port2}")
        else:
            links = [Link(ports[0], ports[0])]
            print("Bridged mode: the far side must have TXD jumpered to RXD")

        ok = run_all(args, links, record)
    finally:
        for port in ports:
            port.close()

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
