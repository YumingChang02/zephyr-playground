#!/usr/bin/env bash
# Kept for old habits: same as "./build.sh --ota".
exec "$(dirname "${BASH_SOURCE[0]}")/build.sh" --ota "$@"
