#!/usr/bin/env python3
"""Send one shell command to a wireless_uart board over USB and print the reply.

    uv run utils/wireless_uart/wuart_cmd.py /dev/ttyACM0 wuart status

Does not reset the board. Exits with 1 if the board gives no prompt back.
"""

from __future__ import annotations

import argparse
import os
import re
import select
import sys
import termios
import time

PROMPT = "wuart> "
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def read_until_quiet(fd: int, quiet_s: float, timeout_s: float, need_prompt: bool) -> str:
    """Collect output until it pauses for quiet_s (and ends in a prompt, if asked)."""
    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if select.select([fd], [], [], quiet_s)[0]:
            buf.extend(os.read(fd, 4096))
            continue
        text = ANSI.sub("", buf.decode("utf-8", errors="replace"))
        if not need_prompt or text.endswith(PROMPT):
            return text
    return ANSI.sub("", buf.decode("utf-8", errors="replace"))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="USB shell port, e.g. /dev/ttyACM0")
    parser.add_argument("command", nargs="+", help="Command, e.g. wuart status")
    parser.add_argument("--timeout", type=float, default=3.0, help="Seconds to wait (default: 3)")
    args = parser.parse_args()
    command = " ".join(args.command)

    try:
        fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as exc:
        print(f"Cannot open {args.port}: {exc.strerror}", file=sys.stderr)
        return 1
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0  # raw
        # No HUPCL: closing the port must not toggle DTR/RTS, which can reset the board
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

        os.write(fd, b"\r\n")
        read_until_quiet(fd, 0.2, 1.0, need_prompt=False)
        os.write(fd, command.encode() + b"\r\n")
        text = read_until_quiet(fd, 0.2, args.timeout, need_prompt=True)
    except OSError as exc:
        print(f"{args.port} went away (is the board restarting?): {exc.strerror}", file=sys.stderr)
        return 1
    finally:
        os.close(fd)

    for line in text.splitlines():
        line = line.strip().removeprefix(PROMPT).strip()
        if line and line not in (command, PROMPT.strip()):
            print(line)
    if not text.endswith(PROMPT):
        print(f"No prompt from {args.port} within {args.timeout:g} s", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
