#!/usr/bin/env bash
#
# ota.sh - Build and OTA flash script for ESP32-C6-ePaper-1.54
#
# Usage:
#   ./ota.sh build            # Rebuild the firmware (generates zephyr.signed.bin)
#   ./ota.sh upload [IP]      # Upload firmware to device via HTTP OTA (default IP: 192.168.4.1)
#   ./ota.sh [IP]             # Build and upload in one step (default IP: 192.168.4.1)
#   ./ota.sh flash            # Fallback: USB serial flash using west flash
#

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
VERSION="${VERSION:-static_curve}"
APP_DIR="${SCRIPT_DIR}/${VERSION}/app"
BUILD_DIR="${SCRIPT_DIR}/${VERSION}/build"
TARGET_BIN="${BUILD_DIR}/app/zephyr/zephyr.signed.bin"
DEFAULT_IP="192.168.4.1"

do_build() {
    echo "============================================================"
    echo "==> Building ESP32-C6 firmware (${VERSION}) with sysbuild (MCUboot)..."
    echo "============================================================"
    cd "${SCRIPT_DIR}"
    uv run west build -b esp32c6_devkitc/esp32c6/hpcore "${APP_DIR}" -d "${BUILD_DIR}" --sysbuild
    if [ ! -f "${TARGET_BIN}" ]; then
        echo "Error: ${TARGET_BIN} was not found after build!" >&2
        exit 1
    fi
    echo "==> Build successful! Signed binary: ${TARGET_BIN} ($(du -h "${TARGET_BIN}" | cut -f1))"
}

do_upload() {
    local target_ip="${1:-$DEFAULT_IP}"
    if [ ! -f "${TARGET_BIN}" ]; then
        echo "Binary not found at ${TARGET_BIN}. Building first..."
        do_build
    fi

    echo "============================================================"
    echo "==> Uploading OTA firmware to http://${target_ip}/upload_ota..."
    echo "============================================================"
    
    # Check if target is reachable
    if ! ping -c 1 -W 2 "${target_ip}" >/dev/null 2>&1; then
        echo "Warning: Cannot ping ${target_ip}. Make sure you are connected to 'ESP32-ePaper-QR' Wi-Fi!"
    fi

    # Perform POST /upload_ota with application/octet-stream
    curl --fail \
         --progress-bar \
         --connect-timeout 5 \
         --max-time 120 \
         -X POST "http://${target_ip}/upload_ota" \
         -H "Content-Type: application/octet-stream" \
         --data-binary "@${TARGET_BIN}"

    echo ""
    echo "============================================================"
    echo "==> OTA upload complete! ESP32-C6 is rebooting into the new image."
    echo "============================================================"
}

do_flash_serial() {
    if [ ! -f "${TARGET_BIN}" ]; then
        echo "Binary not found at ${TARGET_BIN}. Building first..."
        do_build
    fi

    echo "============================================================"
    echo "==> Flashing via USB serial (west flash)..."
    echo "============================================================"
    cd "${SCRIPT_DIR}"
    local has_baud=0
    for arg in "$@"; do
        case "$arg" in
            --esp-baud-rate|--esp-baud-rate=*)
                has_baud=1
                ;;
        esac
    done
    if [ "${has_baud}" -eq 0 ]; then
        uv run west flash -d "${BUILD_DIR}" --domain mcuboot --esp-baud-rate 115200 "$@"
        uv run west flash -d "${BUILD_DIR}" --domain app --esp-baud-rate 115200 "$@"
    else
        uv run west flash -d "${BUILD_DIR}" --domain mcuboot "$@"
        uv run west flash -d "${BUILD_DIR}" --domain app "$@"
    fi
}

case "${1:-}" in
    build)
        do_build
        ;;
    upload)
        do_upload "${2:-}"
        ;;
    flash|serial)
        shift
        do_flash_serial "$@"
        ;;
    help|-h|--help)
        echo "Usage: $0 [build | upload [IP] | flash [west args...] | [IP]]"
        echo "  build         Build the project and produce zephyr.signed.bin"
        echo "  upload [IP]   Upload zephyr.signed.bin via HTTP OTA (default: 192.168.4.1)"
        echo "  flash         Build if needed and flash via USB serial using 'west flash'"
        echo "  [IP]          Build and upload in one go (default IP: 192.168.4.1)"
        ;;
    *)
        # Default behavior: build and upload
        do_build
        do_upload "${1:-}"
        ;;
esac
