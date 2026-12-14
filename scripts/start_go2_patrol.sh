#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ros_setup=/opt/ros/humble/setup.bash
if [[ ! -r "$ros_setup" ]]; then
    echo "Go2 巡检需要 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。" >&2
    exit 1
fi

# Keep the patrol controller manager and Gazebo client separate from arm demos.
export ROS_DOMAIN_ID="${GO2_PATROL_ROS_DOMAIN_ID:-73}"
if [[ ! "$ROS_DOMAIN_ID" =~ ^(0|[1-9][0-9]?)$ ]]; then
    echo "GO2_PATROL_ROS_DOMAIN_ID 必须是 0 到 99 之间的整数。" >&2
    exit 1
fi
lock_dir="${XDG_RUNTIME_DIR:-$HOME/.ros}"
mkdir -p "$lock_dir"
exec 9>"$lock_dir/go2-lab-$ROS_DOMAIN_ID.lock"
if ! flock -n 9; then
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 已有一套 Go2 巡检正在运行。" >&2
    exit 1
fi

export IGN_PARTITION="go2-patrol-$UID-$$"
export GZ_PARTITION="$IGN_PARTITION"
printf 'Go2 巡检使用 ROS_DOMAIN_ID=%s，IGN_PARTITION=%s\n' "$ROS_DOMAIN_ID" "$IGN_PARTITION"

source "$ros_setup"
cd "$project_dir/ros2_ws"
colcon build --symlink-install --packages-up-to go2_navigation
source install/setup.bash

gui=false
show_map=false
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    gui=true
    show_map=true
fi
exec ros2 launch go2_navigation go2_patrol.launch.py use_gui:="$gui" show_map:="$show_map" "$@"
