# ESP32-C5 7.5" (7.15") 4-Color E-Paper Calendar — Architecture & Implementation Plan

> **Project Folder**: `ESP32-7.15-epaper/epaper-calender`
> **Target Framework**: Zephyr RTOS (`esp32c5_devkitc/esp32c5/hpcore`, built via `uv run west`)
> **Hardware Sources**:
> - EPD Datasheet: `../55a17563335f5bb42ab34e7ceeaefcd2.pdf` (Jiangxi Xingtai / SEEKINK **HINK-E075A121**, 7.5" 800×480 B/W/R/Y, Driver IC **JD79665**)
> - Board Schematic: `../fbb8f448b43143c3fb0abf7a8f9c1fb3.pdf` (**ESP32-C5-WROOM-1U_N8R4** + TP4056H + ME6217C33 + 24-pin EPD FPC)

---

## 1. Hardware Specifications & Pin Mapping

### 1.1 Display Panel (`HINK-E075A121`)
| Parameter | Value | Notes |
|---|---|---|
| Driver IC | **JD79665** | 4-line SPI (`BS1` tied to GND via `R52`) |
| Resolution | **800 × 480** (Landscape) | 124 DPI, Active Area `163.2 × 97.92 mm` |
| Color Depth | **4-Color (B/W/R/Y)** | 2 bits per pixel → **96,000 bytes** framebuffer |
| Optical Rule | Note 8-5 | **Never** render white text on yellow or yellow text on white |
| Power | `Iupdate` ≈ 3 mA typ, ≤ 800 mAs/update; `Isleep` ≤ 3 µA | Always enter EPD deep sleep after refresh |

### 1.2 ESP32-C5-WROOM-1U_N8R4 Pinout (from Schematic)
| Function | Net Name | ESP32-C5 GPIO | Notes |
|---|---|---|---|
| EPD SPI SCK | `LCD_SCL` | **IO0** | 4-line SPI clock (`J3` pin 12) |
| EPD SPI MOSI | `LCD_SDA` | **IO3** | 4-line SPI data (`J3` pin 11) |
| EPD Chip Select | `LCD_CS` | **IO7** | Active-low (`J3` pin 13) |
| EPD Data/Cmd | `LCD_DC` | **IO8** | High = Data, Low = Command (`J3` pin 14) |
| EPD Reset | `LCD_RST` | **IO9** | Active-low (`J3` pin 15) |
| EPD Busy | `BUSY_N` | **IO10** | Active-low busy (`J3` pin 16) — wait until HIGH |
| Battery ADC | `VBAT_DET` | **IO2** | `R21`/`R22` = 1 MΩ / 1 MΩ divider (`VBAT+ / 2`), `C30` 100 nF |
| Charger Status | `CHARGING` | **IO6** | `TP4056H_28V` `CHRG` (active-low while charging) |
| Charge Full | `CHARG_FULL` | **IO24** | `TP4056H_28V` `STDBY` (active-low when full) |
| User Keys | `KEY1` / `KEY2` / `KEY3` | **IO5** / **IO1** / **IO4** | Tactile switches `S1`–`S3` (with 1 kΩ series + ESD) |
| RGB LED | `LED_R` / `LED_G` / `LED_B` | **IO26** / **IO25** / **IO23** | Common-anode 3.3V (`D13`), active-low |
| USB Native | `DM` / `DP` | **IO13** / **IO14** | USB D- / D+ |
| Debug UART | `DEBUG_TX` / `DEBUG_RX` | **TXD0** / **RXD0** | `CH340C` USB-UART bridge |

---

## 2. Screen Layout Design (800 × 480 Landscape)

### 2.1 Region Partitioning
1. **Top Status Bar (`y = 0..35`, 800 × 36 px)**
   - **Left**: Current Date (`Mon 2026-12-07`), Wi-Fi/sync status indicator, color legend (`■ Exchange` / `■ Google` in Red/Black/Yellow).
   - **Right**: Last update timestamp (`Updated 15:00`), next scheduled wake (`Next 16:00`), charging icon (from `IO6`/`IO7`), and battery percentage + voltage (`84% 4.02V` from `IO1` ADC).
   - **Separator**: 2 px solid black horizontal rule at `y = 35`.

2. **Main Body (`y = 36..479`, 800 × 444 px) — Horizontal 3:1 Split**
   - **Left 3/4 (`x = 0..599`, 600 × 444 px): Days 1–7 (Today + Next 6 Days) with 24-Hour Relative Timeline**
     - Divided into **7 equal day rows** (`~63 px` height each).
     - Each row contains:
       - **Day column (`x = 0..84`)**: Day of week + date (`MON 12/07`), highlighted in Red/Black for Today (`Day 0`).
       - **24-hour timeline bar (`x = 88..592`, 504 px wide = 21 px/hour)**:
         - Subtle tick marks at `00`, `06`, `12`, `18`, `24`.
         - Merged Google + Exchange events drawn as proportional horizontal bars (`x_start = hour * 21`, `width = duration * 21`).
         - **Color encoding** (respecting Note 8-5):
           - **Exchange (Work)**: Black fill with White text, or Red border/fill for overlapping/urgent meetings.
           - **Google (Personal)**: Yellow fill with **Black** text/border (never white-on-yellow).
           - **Conflict / Overlap**: Red fill with White text.
           - **Current time marker** on Today's row: vertical Red line at current hour.
         - Compact event summary line below/above the bar for the primary/next events (start time + truncated title).
   - **Vertical Divider**: 2 px solid black line at `x = 599`.
   - **Right 1/4 (`x = 600..799`, 200 × 444 px): Days 8–14 (Next Week) Without Time Scale**
     - Header (`NEXT WEEK (D8–D14)`) + **7 compact day blocks** (`~60 px` each).
     - Each day shows `MON 12/14` + bulleted list of merged Google + Exchange event titles (with tiny color dot: Black = Exchange, Red/Yellow = Google, no 24h bar). Overflow shows `+N more`.

---

## 3. Calendar Integration Architecture (Google + Exchange)

### 3.1 Recommended Approach: Thin Aggregator Proxy + Device HTTPS Client
Fetching and parsing raw Google Calendar REST v3 + Microsoft Graph `/me/calendarView` responses directly on an MCU is possible but costly in battery and RAM (OAuth2 token refresh, multi-KB JSON responses, TLS handshakes to two separate APIs).

**Recommended dual-mode design**:
- **Primary (Thin Cloud/LAN Proxy — e.g., Home Server / Cloudflare Worker / Python FastAPI)**:
  - Holds Google OAuth2 & Microsoft Graph (Exchange Online) / EWS credentials securely off-device.
  - Queries both calendars for `[now, now + 14 days]`, expands recurring events, converts to local timezone, merges & sorts chronologically, and tags each event with `source` (`"google"` | `"exchange"`), `start_min` (minutes from midnight), `end_min`, `all_day`, and `title`.
  - Exposes a single compact JSON endpoint (`< 8 KB` payload) over HTTPS/HTTP.
  - Minimizes ESP32-C5 Wi-Fi + TLS active time to **< 3–4 seconds** per wake cycle.
- **Fallback / Direct Mode (Optional)**:
  - Device stores OAuth2 refresh tokens in NVS and calls Google Calendar API (`fields=items(summary,start,end)`) and Microsoft Graph (`$select=subject,start,end`) directly over `mbedTLS` using the 4 MB PSRAM (`N8R4`).

### 3.2 Compact JSON Schema (Device Contract)
```json
{
  "generated_at": "2026-12-07T15:00:00+08:00",
  "days": [
    {
      "date": "2026-12-07",
      "events": [
        {"s": 540, "e": 600, "src": "exchange", "title": "Weekly Sync"},
        {"s": 780, "e": 840, "src": "google", "title": "Dentist"}
      ]
    }
  ]
}
```
- `s`, `e`: start/end in minutes from `00:00` (`0..1440`), or `all_day: true`.
- `days[0..6]` → rendered in the **3/4** 24-hour timeline panel; `days[7..13]` → rendered in the **1/4** next-week list panel.

---

## 4. Power Management & Adaptive Update Schedule

### 4.1 Wake & Sleep Schedule
- **Time Sync**: On boot (or once daily), sync RTC via **SNTP** (or HTTP `Date` / JSON `generated_at` header) with configured timezone offset.
- **Schedule Logic** (evaluated before entering deep sleep):
  - **Active Window (`08:00 ≤ hour < 19:00`)**: Sleep until the next top-of-hour (**1 hour** interval: 08:00, 09:00, ..., 19:00).
  - **Power-Save Window (`hour ≥ 19:00` or `hour < 08:00`)**: Sleep **4 hours** (e.g., 19:00 → 23:00 → 03:00 → 07:00 → 08:00, clamping the final overnight wake so it lands cleanly at `08:00`).
  - **Manual Wake**: `KEY1` (`IO0`) configured as deep-sleep GPIO wakeup for on-demand refresh.

### 4.2 Power Budget Estimate
- **Deep Sleep**: ESP32-C5 deep sleep (~20–30 µA) + `HINK-E075A121` deep sleep (≤ 3 µA) + `ME6217C33` quiescent (~40 µA) + `VBAT_DET` 2 MΩ divider (~2 µA) ≈ **~75 µA** total.
- **Active Wake (~15–20 s)**: Wi-Fi connect + HTTPS fetch (~3–5 s) + framebuffer render (~0.5 s) + JD79665 4-color EPD refresh (~10–15 s, ≤ 800 mAs).
- **Daily Duty**: 12 daytime wakes + 3–4 nighttime wakes = ~15–16 updates/day. With a 2000–3000 mAh Li-ion battery, expected runtime is **several weeks to >1 month** per charge.

---

## 5. Zephyr Firmware Module Structure (`epaper-calender/app/`)

```text
ESP32-7.15-epaper/epaper-calender/
├── PLAN.md                     # This architecture & implementation plan
└── app/                        # (To be created in Phase 1)
    ├── CMakeLists.txt
    ├── Kconfig                 # Wi-Fi, Proxy URL, TZ offset, schedule hours
    ├── prj.conf                # Zephyr Wi-Fi, HTTP/TLS, ADC, GPIO, SPI, PM
    ├── app.overlay             # ESP32-C5 SPI, GPIO, ADC (VBAT_DET) devicetree
    ├── credentials.conf.template
    └── src/
        ├── main.c              # Wake state machine, schedule, deep sleep
        ├── jd79665.c/.h        # HINK-E075A121 800x480 4-color SPI driver
        ├── gfx_canvas.c/.h     # 2-bpp framebuffer, primitives, bitmap font
        ├── ui_calendar.c/.h    # Status bar + 3:1 calendar layout renderer
        ├── net_calendar.c/.h   # Wi-Fi STA, SNTP, HTTPS client, JSON parser
        └── power_mgmt.c/.h     # VBAT ADC + Li-ion %, TP4056 status, RTC sleep
```

---

## 6. Phased Implementation Roadmap

1. **Phase 1 — Board Bring-Up & EPD Driver (`jd79665`)**
   - Create `app/` skeleton targeting `esp32c5_devkitc/esp32c5/hpcore`.
   - Implement `app.overlay` with SPI (`IO13`/`IO14`/`IO10`), `DC` (`IO23`), `RST` (`IO8`), `BUSY_N` (`IO9`), `VBAT_DET` (`IO1`), `CHARGING`/`CHARG_FULL` (`IO6`/`IO7`), `KEY1–3`, and RGB LED.
   - Implement `jd79665` init, 2-bpp 96 KB framebuffer upload, refresh, and deep-sleep sequence; verify 4-color test pattern (B/W/R/Y).
2. **Phase 2 — Battery Monitor & UI Layout (`gfx_canvas`, `ui_calendar`)**
   - Implement `VBAT_DET` ADC sampling (averaging + 2× divider scaling + Li-ion SoC lookup) and `TP4056H` charge state detection.
   - Build the 800×480 layout renderer (status bar + 3:1 split) with mock 14-day Google + Exchange data.
3. **Phase 3 — Calendar Sync & Network (`net_calendar` + Proxy)**
   - Stand up the Google + Exchange aggregator endpoint (or direct OAuth2 client) and implement Wi-Fi + HTTPS + JSON parsing on ESP32-C5.
4. **Phase 4 — Deep Sleep & Adaptive Schedule (`power_mgmt`)**
   - Implement SNTP/server time sync, 08:00–19:00 (1h) / 19:00–08:00 (4h) sleep calculation, `KEY1` wakeup, and EPD + ESP32-C5 deep-sleep power-down.
   - Measure actual sleep and active current to validate battery life.
