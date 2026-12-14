#!/usr/bin/env bash
# Source ROS once, then delegate lifecycle management to the process supervisor.
set -eo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
for arg in "$@"; do
    if [ "$arg" = --help ] || [ "$arg" = -h ]; then
        exec python3 "$ROOT_DIR/scripts/arm_bench_supervisor.py" --help
    fi
done
if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo 'ROS2 Humble is required. Offline preview: python3 ros2_ws/src/rm75_manipulation/scripts/arm_bench_task.py --instruction 把方块码垛成2层' >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
DO_BUILD=1
for arg in "$@"; do [ "$arg" = --no-build ] && DO_BUILD=0; done
if [ "$DO_BUILD" = 1 ]; then
    (cd "$ROOT_DIR/ros2_ws" && colcon build --packages-up-to rm75_manipulation --symlink-install)
fi
source "$ROOT_DIR/ros2_ws/install/setup.bash"
source "${RM_WS:-$HOME/rm_ws}/install/setup.bash"
exec python3 "$ROOT_DIR/scripts/arm_bench_supervisor.py" "$@"
