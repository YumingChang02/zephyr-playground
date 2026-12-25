#!/usr/bin/env python3
"""
Test iCalendar (.ics) URLs for the ESP32-C5 E-Paper Calendar.

By default, reads CONFIG_APP_GOOGLE_ICS_URL and CONFIG_APP_EXCHANGE_ICS_URL
from ESP32-7.15-epaper/epaper-calender/app/credentials.conf, fetches each feed,
verifies HTTP 200 + VCALENDAR format, and lists events in the next 14 days.

Usage:
  uv run python utils/ical/test_ical.py
  uv run python utils/ical/test_ical.py --url "https://..."
  uv run python utils/ical/test_ical.py --tz-offset 480
"""

from __future__ import annotations

import argparse
import re
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from pathlib import Path

DEFAULT_CRED_PATH = (
    Path(__file__).resolve().parents[2]
    / "ESP32-7.15-epaper"
    / "epaper-calender"
    / "app"
    / "credentials.conf"
)


def mask_url(url: str) -> str:
    if len(url) <= 45:
        return url
    return f"{url[:38]}...{url[-10:]}"


def load_urls_from_credentials(cred_path: Path) -> list[tuple[str, str]]:
    urls: list[tuple[str, str]] = []
    if not cred_path.exists():
        return urls
    for raw_line in cred_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        for key, label in (
            ("CONFIG_APP_GOOGLE_ICS_URL", "Google"),
            ("CONFIG_APP_EXCHANGE_ICS_URL", "Exchange"),
        ):
            if line.startswith(f"{key}="):
                val = line.split("=", 1)[1].strip().strip('"')
                if val:
                    urls.append((label, val))
    return urls


def unfold_ics(text: str) -> list[str]:
    text = text.replace("\r\n", "\n")
    text = re.sub(r"\n[ \t]", "", text)
    return text.splitlines()


def parse_ics_dt(val: str, local_tz: timezone) -> tuple[datetime | None, bool]:
    m = re.match(r"^(\d{4})(\d{2})(\d{2})(?:T(\d{2})(\d{2})(\d{2})(Z)?)?", val.strip())
    if not m:
        return None, False
    yr, mo, dy = int(m.group(1)), int(m.group(2)), int(m.group(3))
    if m.group(4) is None:
        return datetime(yr, mo, dy, 0, 0, 0, tzinfo=local_tz), True
    hr, mn, sc = int(m.group(4)), int(m.group(5)), int(m.group(6))
    if m.group(7) == "Z":
        return datetime(yr, mo, dy, hr, mn, sc, tzinfo=timezone.utc).astimezone(local_tz), False
    return datetime(yr, mo, dy, hr, mn, sc, tzinfo=local_tz), False


def parse_upcoming_events(ics_text: str, tz_offset_min: int) -> tuple[int, list[tuple[datetime, bool, str]]]:
    local_tz = timezone(timedelta(minutes=tz_offset_min))
    now = datetime.now(local_tz)
    win_start = now.replace(hour=0, minute=0, second=0, microsecond=0)
    win_end = win_start + timedelta(days=14)

    total_vevents = 0
    upcoming: list[tuple[datetime, bool, str]] = []
    in_event = False
    dt_start: datetime | None = None
    all_day = False
    summary = "Event"

    for line in unfold_ics(ics_text):
        if line == "BEGIN:VEVENT":
            in_event = True
            total_vevents += 1
            dt_start = None
            all_day = False
            summary = "Event"
        elif line == "END:VEVENT" and in_event:
            in_event = False
            if dt_start is not None and win_start <= dt_start < win_end:
                upcoming.append((dt_start, all_day, summary))
        elif in_event:
            if line.startswith("DTSTART") and ":" in line:
                dt_start, all_day = parse_ics_dt(line.split(":", 1)[1], local_tz)
            elif line.startswith("SUMMARY") and ":" in line:
                summary = line.split(":", 1)[1].replace("\\n", " ").replace("\\,", ",")

    upcoming.sort(key=lambda item: item[0])
    return total_vevents, upcoming


def test_feed(label: str, url: str, tz_offset_min: int) -> bool:
    print(f"\n=== Testing {label}: {mask_url(url)} ===")
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "ESP32-EPaper-Cal/1.0"},
    )
    try:
        with urllib.request.urlopen(req, timeout=15) as resp:
            body = resp.read().decode("utf-8", errors="replace")
            print(f"HTTP {resp.status} OK ({len(body)} bytes)")
    except urllib.error.HTTPError as e:
        err_body = e.read().decode("utf-8", errors="replace")
        print(f"FAILED: HTTP {e.code} ({e.reason}), {len(err_body)} bytes")
        return False
    except Exception as e:
        print(f"FAILED: {e}")
        return False

    if "BEGIN:VCALENDAR" not in body:
        print("WARNING: Response does not contain BEGIN:VCALENDAR (not a valid .ics feed)")
        return False

    total, upcoming = parse_upcoming_events(body, tz_offset_min)
    print(f"Valid VCALENDAR: {total} total VEVENTs, {len(upcoming)} single-instance events in next 14 days:")
    for dt, all_day, title in upcoming[:15]:
        when = dt.strftime("%Y-%m-%d ALL-DAY") if all_day else dt.strftime("%Y-%m-%d %H:%M")
        print(f"  - {when}  {title}")
    if len(upcoming) > 15:
        print(f"  ... and {len(upcoming) - 15} more")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="Test Google/Exchange iCal (.ics) URLs.")
    parser.add_argument("--url", help="Single .ics URL to test instead of reading credentials.conf")
    parser.add_argument("--tz-offset", type=int, default=480, help="Local timezone offset in minutes (default: 480)")
    parser.add_argument("--credentials", type=Path, default=DEFAULT_CRED_PATH, help="Path to credentials.conf")
    args = parser.parse_args()

    targets = [("Custom", args.url)] if args.url else load_urls_from_credentials(args.credentials)
    if not targets:
        print(f"No non-empty ICS URLs found in {args.credentials}")
        return 1

    ok = True
    for label, url in targets:
        ok = test_feed(label, url, args.tz_offset) and ok
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
