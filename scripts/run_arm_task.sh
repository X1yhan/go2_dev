#!/usr/bin/env bash
# Shared implementation for the parameter-free task entry points.
set -euo pipefail
scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    set -- "$@" --headless
fi
exec "$scripts_dir/start_arm_bench.sh" "$@"
