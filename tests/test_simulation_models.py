"""Verify the exact Gazebo interfaces against the deployed controller files."""

import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path

import pytest
import yaml
from go2_control import go2
from rm75_manipulation import bench
from rm75_control.joints import ARM_JOINTS, GRIPPER_JOINTS

SRC = Path(__file__).resolve().parents[1] / "ros2_ws/src"
SHARE = SRC / "go2_description"


def controller_path(filename):
    owner = {"go2_controllers.yaml": "go2_control", "arm_controllers.yaml": "rm75_control",
             "go2_arm_controllers.yaml": "mobile_manipulation"}
    return SRC / owner[filename] / "config" / filename


def check_control(root, filename, controllers):
    config = controller_path(filename)
    plugin, = root.findall("gazebo/plugin[@filename='libgz_ros2_control-system.so']")
    assert plugin.findtext("parameters") == str(config)
    assert plugin.findtext("controller_manager_name") == "controller_manager"
    data = yaml.safe_load(config.read_text())
    expected = [joint for name in controllers for joint in data[name]["ros__parameters"]["joints"]]
    control, = root.findall("ros2_control")
    joints = control.findall("joint")
    assert [j.get("name") for j in joints] == expected
    for joint in joints:
        assert [c.get("name") for c in joint.findall("command_interface")] == ["position"]
        assert [s.get("name") for s in joint.findall("state_interface")] == ["position", "velocity"]


@pytest.mark.parametrize("arm,gripper", [(False, False), (True, False), (True, True)])
@pytest.mark.parametrize("sensors,patrol", list(product((False, True), repeat=2)))
def test_go2_model(arm, gripper, sensors, patrol):
    urdf = (SHARE / "urdf/go2_description.urdf").read_text()
    config = controller_path("go2_arm_controllers.yaml" if arm else "go2_controllers.yaml")
    joints = (ARM_JOINTS if arm else []) + (GRIPPER_JOINTS if gripper else [])
    xml = go2.robot_description(urdf, str(SHARE), str(config), sensors=sensors,
                                extra_joints=joints,
                                patrol_lidar=patrol)
    root = ET.fromstring(xml)
    controllers = ["joint_group_position_controller"]
    if arm:
        controllers.append("rm_group_controller")
    if gripper:
        controllers.append("gripper_controller")
    check_control(root, "go2_arm_controllers.yaml" if arm else "go2_controllers.yaml", controllers)
    topics = {s.findtext("topic") for s in root.findall("gazebo/sensor")}
    assert ("/go2/patrol/scan" in topics) == patrol
    assert ("/go2/camera/image" in topics) == sensors
    assert ("/go2/lidar" in topics) == sensors
    assert "package://go2_description/" not in xml


@pytest.mark.parametrize("camera,gripper", list(product(("none", "d435i"), ("none", "ag95", "rm75_parallel_85"))))
def test_bench_model(camera, gripper):
    models = ["blue_cube", "yellow_box"]
    xml = bench.robot_description('<robot name="bench"><link name="Link7"/></robot>',
                                  str(SRC / "rm75_control"), gripper, camera, 640, 480, 30, 1.2, 0.1,
                                  10, "false", models)
    root = ET.fromstring(xml)
    controllers = ["rm_group_controller"]
    if gripper != "none":
        controllers.append("gripper_controller")
    check_control(root, "arm_controllers.yaml", controllers)
    assert [m.text for m in root.findall("gazebo/plugin/child_model")] == (
        models if gripper != "none" else []
    )
    assert (root.find("gazebo/sensor") is not None) == (camera != "none")
    assert root.findtext("gazebo[@reference='Link7']/gravity") == "false"


def test_moveit_model_excludes_only_the_world_anchor():
    xml = '<robot><link name="world"/><joint name="world_joint"/><link name="base_link"/></robot>'
    assert [child.get("name") for child in ET.fromstring(bench.strip_world(xml))] == ["base_link"]
