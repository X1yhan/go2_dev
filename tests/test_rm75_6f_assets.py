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


@pytest.mark.parametrize("variant", ["6f", "6fb"])
def test_wrist_assembly(variant):
    import numpy as np
    from scripts.assemble_rm75_6f import assemble

    path = PACKAGE / f"urdf/rm75_{variant}_eg2_astra_s.urdf"
    assert path.read_text() == assemble(variant)
    root = ET.parse(path)
    links = {link.get("name") for link in root.findall("link")}
    children = {j.find("child").get("link"): j for j in root.findall("joint")}
    assert len(links) == len(root.findall("link")) == len(root.findall("joint")) + 1
    assert links - children.keys() == {"base_link"}
    for name in links:
        seen = set()
        while name != "base_link":
            assert name not in seen
            seen.add(name)
            name = children[name].find("parent").get("link")
    for mesh in root.iter("mesh"):
        assert (PACKAGE / mesh.get("filename").removeprefix("package://rm75_description/")).is_file()
    assert root.find("link[@name='astra_s_body']/collision/geometry/box").get("size") == "0.171 0.036 0.046"

    # Measure the actual finger meshes in the gripper base frame.
    upper = float(children["4C2_Link1"].find("limit").get("upper"))
    for angle, gap in [(0, 0), (upper, 71)]:
        parts = []
        for i in range(1, 7):
            name = f"4C2_Link{i}"
            mesh = PACKAGE / f"meshes/eg2_4c2/{name}.STL"
            points = np.fromfile(mesh, dtype="3f,(3,3)f,u2", offset=84)["f1"].reshape(-1, 3)
            while name != "4C2_baselink":
                j = children[name]
                mimic = j.find("mimic")
                q = angle if mimic is None else angle * float(mimic.get("multiplier", "1"))
                assert float(j.find("limit").get("lower")) <= q <= float(j.find("limit").get("upper"))
                theta = float(j.find("axis").get("xyz").split()[1]) * q
                c, s = np.cos(theta), np.sin(theta)
                points = points @ [[c, 0, -s], [0, 1, 0], [s, 0, c]]
                points += np.fromstring(j.find("origin").get("xyz"), sep=" ")
                name = j.find("parent").get("link")
            parts.append(points * 1000)
        assert parts[5][:, 0].min() - parts[4][:, 0].max() == pytest.approx(gap, abs=0.1)
        if angle:
            vertices = np.vstack(parts)
            assert np.ptp(vertices[:, 0]) == pytest.approx(114, abs=0.5)
            assert vertices[:, 2].max() == pytest.approx(147.5, abs=0.5)
