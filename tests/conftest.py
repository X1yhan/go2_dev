"""Expose the ROS source packages to offline tests, including Ubuntu's pytest 6."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ros2_ws/src"
sys.path[:0] = [
    str(ROOT),
    str(SRC / "go2_navigation/scripts"),
    str(SRC / "rm75_manipulation/scripts"),
    *(str(SRC / pkg) for pkg in ("robot_sim_common", "go2_control", "rm75_control", "rm75_description", "rm75_manipulation")),
    str(SRC / "go2_vision/scripts"),
]
