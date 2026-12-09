# ESP32-S3-GEEK USB HID Fake Barcode Scanner

A Zephyr RTOS application for the **Waveshare ESP32-S3-GEEK** (`esp32s3_geek/esp32s3/procpu`) that enumerates as a **USB HID Keyboard** + **USB CDC-ACM Serial** composite device and hosts a Wi-Fi web interface to emulate a real USB barcode & QR code scanner.

## How It Works

1. Plug the **ESP32-S3-GEEK** USB stick into your PC — the PC recognizes it as a standard **USB HID Keyboard** (and a CDC-ACM serial port for viewing the IP/logs).
2. Open `http://<ESP32-IP>/` in any browser on the same Wi-Fi network.
3. Upload, drag-and-drop, or paste (`Ctrl+V`) a barcode or QR code image.
4. The webpage decodes the barcode/QR code and sends `POST /api/scan` to the ESP32-S3-GEEK.
5. The ESP32-S3-GEEK **types the decoded payload + `Enter` directly into your PC** via USB HID Keyboard (just like a physical barcode scanner) and returns a JSON `ACK` so the webpage plays a scanner beep.

## Wi-Fi Configuration

1. Copy the template:
   ```bash
   cp app/credentials.conf.template app/credentials.conf
   ```
2. Edit `app/credentials.conf` with your Wi-Fi SSID and password:
   ```ini
   CONFIG_APP_WIFI_SSID="Your_WiFi_SSID"
   CONFIG_APP_WIFI_PSK="Your_WiFi_Password"
   ```

## Build, Flash & Monitor

From `ESP32-S3-GEEK/fake_barcode`:

```bash
# Initial pristine build
uv run west build -p always -b esp32s3_geek/esp32s3/procpu app

# Flash to ESP32-S3-GEEK
uv run west flash

# Monitor USB CDC-ACM serial output to see the assigned IP address
uv run west espressif monitor
```
