from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

PACKAGE = Path(__file__).resolve().parents[1] / "ros2_ws/src/rm75_description"


@pytest.mark.parametrize("model", [
    "cad/RM75-6F", "cad/RM75-6FB", "ros2/rm_75_6f", "ros2/rm_75_6fb",
])
def test_arm_model_is_self_contained(model):
    robot = ET.parse(PACKAGE / "urdf" / (model + ".urdf"))
    joints = robot.findall("joint[@type='revolute']")
    assert len({joint.attrib["name"] for joint in joints}) == 7
    meshes = {mesh.attrib["filename"] for mesh in robot.iter("mesh")}
    assert len(meshes) == 8
    prefix = "package://rm75_description/"
    for uri in meshes:
        assert uri.startswith(prefix)
        assert (PACKAGE / uri[len(prefix):]).stat().st_size > 84
