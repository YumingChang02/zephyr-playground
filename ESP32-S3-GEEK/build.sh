#!/usr/bin/env bash
# Build an ESP32-S3-GEEK project into <project>/build, ready for ./flash.sh.
set -euo pipefail

BOARD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${BOARD_DIR}/.." && pwd)"
BOARD="esp32s3_geek/esp32s3/procpu"

usage() {
	cat <<USAGE
Usage: $(basename "$0") [project] [-p] [-l]

  project         Name filter or path, e.g. "wireless" or "static_curve".
                  Omit to pick from a menu.
  -p, --pristine  Rebuild from scratch (default: only what changed)
  -l, --list      List projects
  -h, --help      Show this help

Projects with sysbuild files are built with --sysbuild (MCUboot, extra cores).
USAGE
}

die() {
	echo "Error: $*" >&2
	exit 1
}

FILTER=""
PRISTINE=auto
LIST=0
while [[ $# -gt 0 ]]; do
	case "$1" in
		-p|--pristine) PRISTINE=always ;;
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

PROJECTS=()
for cmake in "${BOARD_DIR}"/*/app/CMakeLists.txt; do
	[[ -f "${cmake}" ]] || continue
	project="${cmake%/app/CMakeLists.txt}"
	PROJECTS+=("${project##*/}")
done
[[ ${#PROJECTS[@]} -gt 0 ]] || die "no projects under ${BOARD_DIR}"

if [[ "${LIST}" -eq 1 ]]; then
	printf '%s\n' "${PROJECTS[@]}"
	exit 0
fi

# Accept a path (tab completion) as well as a name.
FILTER="${FILTER%/}"
FILTER="${FILTER%/app}"
FILTER="${FILTER##*/}"

MATCHES=()
for project in "${PROJECTS[@]}"; do
	if [[ "${project}" == "${FILTER}" ]]; then
		MATCHES=("${project}")
		break
	fi
	[[ "${project,,}" == *"${FILTER,,}"* ]] && MATCHES+=("${project}")
done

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

APP_DIR="${BOARD_DIR}/${PROJECT}/app"
BUILD_DIR="${BOARD_DIR}/${PROJECT}/build"

SYSBUILD=--no-sysbuild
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
echo "Building ${PROJECT} (${SYSBUILD#--})"
uv run west build -p "${PRISTINE}" "${SYSBUILD}" -b "${BOARD}" -d "${BUILD_DIR}" "${APP_DIR}"

echo
echo "Built ${PROJECT}. Flash it with: ${BOARD_DIR}/flash.sh ${PROJECT}"
