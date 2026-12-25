#!/usr/bin/env bash
# Flash an already-configured Zephyr build, optionally followed by the Espressif monitor.
set -euo pipefail

# Each board folder symlinks here: the link's folder limits which builds are offered.
BOARD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
SCOPE="${BOARD_DIR#"${REPO_ROOT}"}"
SCOPE="${SCOPE#/}"
# Run directly from utils/, it offers every board.
[[ "${SCOPE}" == "utils" ]] && SCOPE=""

usage() {
	cat <<EOF
Usage: $(basename "$0") [project] [-m] [-p PORT] [-l]

  project       Name filter or path, e.g. "static_curve" or "wireless".
                Omit to pick from a menu (skipped if there is only one build).
  -m, --monitor Open 'west espressif monitor' after flashing (exit: Ctrl+])
  -p, --port    Serial port, e.g. /dev/ttyACM0 (default: \$ESPTOOL_PORT, else auto)
  -l, --list    List flashable build directories
  -h, --help    Show this help
EOF
}

die() {
	echo "Error: $*" >&2
	exit 1
}

FILTER=""
MONITOR=0
LIST=0
PORT="${ESPTOOL_PORT:-}"
while [[ $# -gt 0 ]]; do
	case "$1" in
		-m|--monitor) MONITOR=1 ;;
		-p|--port)
			[[ $# -ge 2 ]] || die "$1 needs a port"
			PORT="$2"
			shift
			;;
		-l|--list) LIST=1 ;;
		-h|--help) usage; exit 0 ;;
		-*) die "unknown option: $1" ;;
		*)
			[[ -z "${FILTER}" ]] || die "unexpected argument: $1"
			FILTER="$1"
			;;
	esac
	shift
done

# Build directories (relative to the repo root) that west has configured.
mapfile -t BUILDS < <(
	cd "${REPO_ROOT}" &&
		find . \( -name '.*' -o -name zephyrproject -o -name zephyr-sdk \) -not -path . -prune -o \
			-type d -name 'build*' -exec test -f '{}/build.ninja' \; -print -prune |
		sed 's|^\./||' | { grep "^${SCOPE:+${SCOPE}/}" || true; } | sort
)
[[ ${#BUILDS[@]} -gt 0 ]] || die "no build directories under ${SCOPE:-the repo}; run 'uv run west build' first"

if [[ "${LIST}" -eq 1 ]]; then
	printf '%s\n' "${BUILDS[@]}"
	exit 0
fi

# An existing path narrows to the builds under it; anything else is a name filter.
if [[ -n "${FILTER}" && -d "${FILTER}" ]]; then
	ABS="$(cd "${FILTER}" && pwd)"
	[[ "${ABS}" == "${REPO_ROOT}" ]] && FILTER="" || FILTER="${ABS#"${REPO_ROOT}/"}"
	FILTER="${FILTER%/app}"
fi

MATCHES=()
for build in "${BUILDS[@]}"; do
	[[ "${build,,}" == *"${FILTER,,}"* ]] && MATCHES+=("${build}")
done

case ${#MATCHES[@]} in
	0) die "no build matches '${FILTER}' (see --list; is it built yet?)" ;;
	1) BUILD="${MATCHES[0]}" ;;
	*)
		[[ -t 0 ]] || die "'${FILTER}' matches several builds: ${MATCHES[*]}"
		PS3="Select a build to flash: "
		select BUILD in "${MATCHES[@]}"; do
			[[ -n "${BUILD}" ]] && break
		done
		[[ -n "${BUILD}" ]] || die "nothing selected"
		;;
esac

export ZEPHYR_BASE="${ZEPHYR_BASE:-${REPO_ROOT}/zephyrproject/zephyr}"
export ZEPHYR_SDK_INSTALL_DIR="${ZEPHYR_SDK_INSTALL_DIR:-${REPO_ROOT}/zephyr-sdk}"

FLASH_ARGS=()
MONITOR_ARGS=()
if [[ -n "${PORT}" ]]; then
	FLASH_ARGS=(--esp-device "${PORT}")
	MONITOR_ARGS=(-p "${PORT}")
fi

cd "${REPO_ROOT}"
echo "Flashing ${BUILD}"
uv run west flash -d "${REPO_ROOT}/${BUILD}" "${FLASH_ARGS[@]}"

if [[ "${MONITOR}" -eq 1 ]]; then
	# The monitor has no build directory option (its -d is address decoding):
	# it uses the build it is started from.
	cd "${REPO_ROOT}/${BUILD}"
	# A USB port can vanish for a moment while the board restarts.
	for ((i = 0; i < 50; i++)); do
		[[ -z "${PORT}" || -e "${PORT}" ]] && break
		sleep 0.2
	done
	exec uv run west espressif monitor "${MONITOR_ARGS[@]}"
fi
