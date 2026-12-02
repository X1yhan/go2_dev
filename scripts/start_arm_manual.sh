#!/usr/bin/env bash
set -euo pipefail
scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    echo '请在 Ubuntu 桌面终端运行本脚本，以打开 MoveIt RViz。' >&2
    exit 2
fi
exec "$scripts_dir/start_arm_bench.sh" --interactive
