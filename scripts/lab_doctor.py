"""Read-only diagnostics. No ROS nodes, daemons or controllers are launched."""

import importlib.util
import os
import shutil
import sys
from pathlib import Path


def checks(root):
    yield "离线", "Python ≥ 3.10", sys.version_info >= (3, 10)
    for module in ("yaml", "numpy", "cv2", "pytest"):
        yield "离线", module, importlib.util.find_spec(module) is not None
    for name in ("ros2", "colcon", "ign", "flock"):
        yield "仿真", name, shutil.which(name) is not None
    yield "仿真", "ROS 2 Humble", os.environ.get("ROS_DISTRO") == "humble"
    prefixes = [
        Path(p) for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if p
    ]
    for group, packages in (
        (
            "仿真",
            (
                "ament_cmake_python",
                "ros_gz_bridge",
                "ros_gz_sim",
                "gz_ros2_control",
                "ros_gz_interfaces",
                "position_controllers",
                "joint_state_broadcaster",
            ),
        ),
        (
            "臂台",
            (
                "realsense2_description",
                "moveit_ros_move_group",
                "moveit_configs_utils",
                "moveit_simple_controller_manager",
                "vision_msgs",
                "joint_trajectory_controller",
            ),
        ),
    ):
        for name in packages:
            yield (
                group,
                name,
                any((p / "share" / name / "package.xml").is_file() for p in prefixes),
            )
    arm_root = Path(
        os.environ.get("RM_ROBOT_ROOT", root / "third_party/ros2_rm_robot")
    ).expanduser()
    model = arm_root / "rm_description"
    yield "臂台", "RM75 URDF", (model / "urdf/rm_75.urdf").is_file()
    meshes = model / "meshes/rm_75_arm"
    yield (
        "臂台",
        "RM75 网格",
        all(
            (meshes / f"{part}.STL").is_file()
            for part in ["base_link", *(f"link{i}" for i in range(1, 8))]
        ),
    )
    rm_ws = Path(os.environ.get("RM_WS", Path.home() / "rm_ws")).expanduser()
    yield "臂台", "RealMan 工作区", (rm_ws / "install/setup.bash").is_file()
    yield (
        "臂台",
        "Gazebo 6 开发包",
        any(Path("/usr/lib").glob("*/cmake/ignition-gazebo6/*config.cmake")),
    )


def diagnose(root):
    missing = {}
    totals = {}
    for group, name, ok in checks(root):
        totals[group] = totals.get(group, 0) + 1
        if not ok:
            missing.setdefault(group, []).append(name)
    for group, total in totals.items():
        issues = missing.get(group, [])
        print(
            f"{group}  {total - len(issues)}/{total}  "
            + ("缺少 " + "、".join(issues) if issues else "通过")
        )
    print("巡检只需要仿真环境。机械臂还需要臂台依赖。详细步骤见 docs/setup.md。")
    return int(bool(missing))
