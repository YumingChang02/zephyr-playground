#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VERSION="${1:-passive_reduce}"
ESP32_IP="${ESP32_IP:-192.168.18.198}"
BIN_PATH="${SCRIPT_DIR}/${VERSION}/build/app/zephyr/zephyr.signed.bin"

if [[ ! -f "${BIN_PATH}" ]]; then
	echo "Error: Signed binary not found at ${BIN_PATH}" >&2
	echo "Usage: $(basename "$0") [static_curve|passive_ramp|passive_reduce]" >&2
	exit 1
fi

curl -v -X POST --data-binary @"${BIN_PATH}" \
  -H "Content-Type: application/octet-stream" \
  "http://${ESP32_IP}/api/ota"
