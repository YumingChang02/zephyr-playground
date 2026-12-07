#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BOARD="esp32c6_lcd_1_47/esp32c6/hpcore"

if [[ -z "${ZEPHYR_BASE:-}" && -d "${REPO_ROOT}/zephyrproject/zephyr" ]]; then
	export ZEPHYR_BASE="${REPO_ROOT}/zephyrproject/zephyr"
fi

if [[ -z "${CCACHE_DIR:-}" ]]; then
	export CCACHE_DIR="${HOME}/.ccache"
fi

if [[ -d "${REPO_ROOT}/.venv/bin" ]]; then
	export PATH="${REPO_ROOT}/.venv/bin:${PATH}"
fi

if command -v west >/dev/null 2>&1; then
	WEST_CMD=(west)
elif [[ -x "${REPO_ROOT}/.venv/bin/west" ]]; then
	WEST_CMD=("${REPO_ROOT}/.venv/bin/west")
else
	echo "Error: 'west' not found in PATH or ${REPO_ROOT}/.venv/bin/west" >&2
	exit 1
fi

PRISTINE=0
VERSION=""
for arg in "$@"; do
	case "$arg" in
		-p|--pristine)
			PRISTINE=1
			;;
		-h|--help)
			echo "Usage: $(basename "$0") <version> [-p|--pristine]"
			echo "  Builds ESP32-C6-LCD-147/<version>/app (e.g., static_curve, passive_ramp, passive_reduce)."
			exit 0
			;;
		-*)
			echo "Unknown option: $arg" >&2
			exit 1
			;;
		*)
			if [[ -z "${VERSION}" ]]; then
				VERSION="$arg"
			else
				echo "Unexpected argument: $arg" >&2
				exit 1
			fi
			;;
	esac
done

if [[ -z "${VERSION}" ]]; then
	echo "Error: Please specify a version folder (e.g., static_curve, passive_ramp, passive_reduce)." >&2
	echo "Usage: $(basename "$0") <version> [-p|--pristine]" >&2
	exit 1
fi

APP_DIR="${SCRIPT_DIR}/${VERSION}/app"
BUILD_DIR="${SCRIPT_DIR}/${VERSION}/build"

if [[ ! -d "${APP_DIR}" ]]; then
	echo "Error: App directory not found: ${APP_DIR}" >&2
	exit 1
fi

if [[ -f "${APP_DIR}/sysbuild.conf" ]]; then
	if [[ "${PRISTINE}" -eq 1 || ! -f "${BUILD_DIR}/build.ninja" ]]; then
		"${WEST_CMD[@]}" build -p always --sysbuild -b "${BOARD}" -d "${BUILD_DIR}" "${APP_DIR}"
	else
		"${WEST_CMD[@]}" build -d "${BUILD_DIR}"
	fi

	SIGNED_BIN="${BUILD_DIR}/app/zephyr/zephyr.signed.bin"
	if [[ ! -f "${SIGNED_BIN}" ]]; then
		echo "Error: Expected signed binary not found at ${SIGNED_BIN}" >&2
		exit 1
	fi

	echo "OTA signed binary ready:"
	ls -lh "${SIGNED_BIN}"
else
	if [[ "${PRISTINE}" -eq 1 || ! -f "${BUILD_DIR}/build.ninja" ]]; then
		"${WEST_CMD[@]}" build -p always -b "${BOARD}" -d "${BUILD_DIR}" "${APP_DIR}"
	else
		"${WEST_CMD[@]}" build -d "${BUILD_DIR}"
	fi

	echo "Build ready:"
	ls -lh "${BUILD_DIR}/zephyr/zephyr.bin"
fi
