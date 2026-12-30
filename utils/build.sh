#!/usr/bin/env bash
# Build a project into <board>/<project>/build, ready for flash.sh.
set -euo pipefail

# Each board folder symlinks here: the link's folder limits which projects are offered.
BOARD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
SCOPE="${BOARD_DIR#"${REPO_ROOT}"}"
SCOPE="${SCOPE#/}"
# Run directly from utils/, it offers every board.
[[ "${SCOPE}" == "utils" ]] && SCOPE=""

# Zephyr board target for each board folder.
board_target() {
	case "$1" in
		ESP32-7.15-epaper)     echo esp32c5_devkitc/esp32c5/hpcore ;;
		ESP32-C5-LCD-147)      echo esp32c5_devkitc/esp32c5/hpcore ;;
		ESP32-C5-WROOM-1-N16R8) echo esp32c5_devkitc/esp32c5/hpcore ;;
		ESP32-C5-Zero)         echo esp32c5_devkitc/esp32c5/hpcore ;;
		ESP32-C6-LCD-147)      echo esp32c6_lcd_1_47/esp32c6/hpcore ;;
		ESP32-C6-ePaper-1.54)  echo esp32c6_devkitc/esp32c6/hpcore ;;
		ESP32-S3-GEEK)         echo esp32s3_geek/esp32s3/procpu ;;
		*) return 1 ;;
	esac
}

usage() {
	cat <<USAGE
Usage: $(basename "$0") [project] [-o] [-p] [-l] [-- CMAKE_ARGS...]

  project         Name filter or path, e.g. "static_curve" or "wireless".
                  Omit to pick from a menu (skipped if there is only one project).
  -o, --ota       Also check for the signed OTA image and print its path.
                  Fails if the project has no OTA support.
  -p, --pristine  Rebuild from scratch (default: only what changed)
  -l, --list      List projects
  -h, --help      Show this help

Projects that need MCUboot or an extra core are always built with --sysbuild.
USAGE
}

die() {
	echo "Error: $*" >&2
	exit 1
}

FILTER=""
PRISTINE=auto
LIST=0
OTA=0
CMAKE_ARGS=()
while [[ $# -gt 0 ]]; do
	case "$1" in
		-o|--ota) OTA=1 ;;
		-p|--pristine) PRISTINE=always ;;
		-l|--list) LIST=1 ;;
		-h|--help) usage; exit 0 ;;
		--)
			shift
			[[ $# -gt 0 ]] && CMAKE_ARGS=(-- "$@")
			break
			;;
		-*) die "unknown option: $1" ;;
		*)
			[[ -z "${FILTER}" ]] || die "unexpected argument: $1"
			FILTER="$1"
			;;
	esac
	shift
done

# Projects as <board>/<project>.
PROJECTS=()
for cmake in "${REPO_ROOT}"/${SCOPE:-*}/*/app/CMakeLists.txt; do
	[[ -f "${cmake}" ]] || continue
	project="${cmake#"${REPO_ROOT}/"}"
	project="${project%/app/CMakeLists.txt}"
	board_target "${project%%/*}" >/dev/null && PROJECTS+=("${project}")
done
[[ ${#PROJECTS[@]} -gt 0 ]] ||
	die "no projects under ${SCOPE:-the repo} (new board? add it to board_target in utils/build.sh)"

if [[ "${LIST}" -eq 1 ]]; then
	printf '%s\n' "${PROJECTS[@]}"
	exit 0
fi

# An existing path narrows to the projects under it; anything else is a name filter.
if [[ -n "${FILTER}" && -d "${FILTER}" ]]; then
	ABS="$(cd "${FILTER}" && pwd)"
	[[ "${ABS}" == "${REPO_ROOT}" ]] && FILTER="" || FILTER="${ABS#"${REPO_ROOT}/"}"
	FILTER="${FILTER%/app}"
fi

# An exact name wins, so "passive_reduce" doesn't also match "legacy_passive_reduce".
MATCHES=()
for project in "${PROJECTS[@]}"; do
	[[ "${project}" == "${FILTER}" || "${project##*/}" == "${FILTER}" ]] && MATCHES+=("${project}")
done
if [[ ${#MATCHES[@]} -eq 0 ]]; then
	for project in "${PROJECTS[@]}"; do
		[[ "${project,,}" == *"${FILTER,,}"* ]] && MATCHES+=("${project}")
	done
fi

case ${#MATCHES[@]} in
	0) die "no project matches '${FILTER}' (see --list)" ;;
	1) PROJECT="${MATCHES[0]}" ;;
	*)
		[[ -t 0 ]] || die "'${FILTER}' matches several projects: ${MATCHES[*]}"
		PS3="Select a project to build: "
		select PROJECT in "${MATCHES[@]}"; do
			[[ -n "${PROJECT}" ]] && break
		done
		[[ -n "${PROJECT}" ]] || die "nothing selected"
		;;
esac

BOARD="$(board_target "${PROJECT%%/*}")"
APP_DIR="${REPO_ROOT}/${PROJECT}/app"
BUILD_DIR="${REPO_ROOT}/${PROJECT}/build"

# Does the project ask for MCUboot, and so support OTA?
MCUBOOT=0
grep -qsE '^(SB_)?CONFIG_BOOTLOADER_MCUBOOT=y' "${APP_DIR}/sysbuild.conf" "${APP_DIR}/prj.conf" && MCUBOOT=1
[[ "${OTA}" -eq 0 || "${MCUBOOT}" -eq 1 ]] ||
	die "${PROJECT} has no OTA support (CONFIG_BOOTLOADER_MCUBOOT is not set); build it without --ota"

SYSBUILD=--no-sysbuild
[[ "${MCUBOOT}" -eq 1 ]] && SYSBUILD=--sysbuild
for file in sysbuild.conf sysbuild.cmake Kconfig.sysbuild; do
	[[ -f "${APP_DIR}/${file}" ]] && SYSBUILD=--sysbuild
done

# A build directory can't switch between sysbuild and plain, and one whose
# first configure failed can't be reused: start those over.
if [[ -f "${BUILD_DIR}/CMakeCache.txt" ]]; then
	WAS=--no-sysbuild
	[[ -f "${BUILD_DIR}/domains.yaml" ]] && WAS=--sysbuild
	if [[ "${WAS}" != "${SYSBUILD}" || ! -f "${BUILD_DIR}/build.ninja" ]]; then
		PRISTINE=always
	fi
fi

export ZEPHYR_BASE="${ZEPHYR_BASE:-${REPO_ROOT}/zephyrproject/zephyr}"
export ZEPHYR_SDK_INSTALL_DIR="${ZEPHYR_SDK_INSTALL_DIR:-${REPO_ROOT}/zephyr-sdk}"

cd "${REPO_ROOT}"
echo "Building ${PROJECT} for ${BOARD} (${SYSBUILD#--})"
uv run west build -p "${PRISTINE}" "${SYSBUILD}" -b "${BOARD}" -d "${BUILD_DIR}" \
	"${APP_DIR}" "${CMAKE_ARGS[@]}"

echo
if [[ "${OTA}" -eq 1 ]]; then
	SIGNED_BIN="${BUILD_DIR}/app/zephyr/zephyr.signed.bin"
	[[ -f "${SIGNED_BIN}" ]] || die "signed image not found at ${SIGNED_BIN}"
	echo "OTA image ready ($(du -h --apparent-size "${SIGNED_BIN}" | cut -f1)): ${SIGNED_BIN}"
fi
echo "Built ${PROJECT}. Flash over USB with: ${REPO_ROOT}/${PROJECT%%/*}/flash.sh ${PROJECT##*/}"
