#!/usr/bin/env python3
"""
Lightweight Google Calendar + Exchange (Microsoft Graph / ICS) Aggregator
Serves a compact 14-day merged JSON payload for the ESP32-C5 E-Paper Calendar.

Usage:
  pip install fastapi uvicorn google-api-python-client google-auth msal requests icalendar
  uvicorn calendar_proxy:app --host 0.0.0.0 --port 8080
"""

from datetime import datetime, timedelta, timezone
from typing import Any
import os

from fastapi import FastAPI

app = FastAPI(title="E-Paper Calendar Aggregator")

# Configure timezone offset in minutes (default UTC+8)
TZ_OFFSET_MIN = int(os.getenv("CAL_TZ_OFFSET_MIN", "480"))
LOCAL_TZ = timezone(timedelta(minutes=TZ_OFFSET_MIN))


def fetch_google_events(start_dt: datetime, end_dt: datetime) -> list[dict[str, Any]]:
    """
    Hook for Google Calendar API v3:
    Use google-auth service account or OAuth2 credentials to query:
      service.events().list(
          calendarId='primary',
          timeMin=start_dt.isoformat(),
          timeMax=end_dt.isoformat(),
          singleEvents=True,
          orderBy='startTime'
      )
    Return normalized dicts: {start: datetime, end: datetime, all_day: bool, src: 'google', title: str}
    """
    return []


def fetch_exchange_events(start_dt: datetime, end_dt: datetime) -> list[dict[str, Any]]:
    """
    Hook for Exchange / Microsoft 365 (Microsoft Graph API):
    GET https://graph.microsoft.com/v1.0/me/calendarView?startDateTime=...&endDateTime=...
    (or EWS / published Exchange ICS feed).
    Return normalized dicts: {start: datetime, end: datetime, all_day: bool, src: 'exchange', title: str}
    """
    return []


@app.get("/calendar.json")
def get_calendar() -> dict[str, Any]:
    now = datetime.now(LOCAL_TZ)
    today_start = now.replace(hour=0, minute=0, second=0, microsecond=0)
    window_end = today_start + timedelta(days=14)

    events = fetch_google_events(today_start, window_end) + fetch_exchange_events(
        today_start, window_end
    )
    events.sort(key=lambda ev: ev["start"])

    days: list[dict[str, Any]] = []
    for d in range(14):
        day_dt = today_start + timedelta(days=d)
        day_end = day_dt + timedelta(days=1)
        day_events = []

        for ev in events:
            if ev["end"] <= day_dt or ev["start"] >= day_end:
                continue
            s_clamped = max(ev["start"], day_dt)
            e_clamped = min(ev["end"], day_end)
            s_min = int((s_clamped - day_dt).total_seconds() // 60)
            e_min = int((e_clamped - day_dt).total_seconds() // 60)
            day_events.append(
                {
                    "s": s_min,
                    "e": e_min,
                    "src": ev["src"],
                    "title": ev["title"][:35],
                    "all_day": bool(ev.get("all_day", False)),
                }
            )

        days.append({"date": day_dt.strftime("%Y-%m-%d"), "events": day_events[:8]})

    return {"generated_at": now.isoformat(), "days": days}
