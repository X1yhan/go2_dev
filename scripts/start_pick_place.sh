#!/usr/bin/env bash
scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$scripts_dir/run_arm_task.sh" --task pick_place
