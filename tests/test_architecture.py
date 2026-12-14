"""Check imports even inside functions and branches not exercised by offline tests."""

import ast
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "ros2_ws/src"
SCRIPTS = SRC / "rm75_manipulation/scripts"
ARM_CORE = {"__init__", "constants", "objects", "language", "geometry", "scene",
            "tasks", "execution", "grippers", "palette"}


def imports(path):
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name, node.lineno
        elif isinstance(node, ast.ImportFrom):
            prefix = "." * node.level + (node.module or "")
            for alias in node.names:
                yield prefix + ("." if node.module else "") + alias.name, node.lineno


@pytest.mark.parametrize("path", sorted((SRC / "go2_navigation/scripts/go2_navigation").glob("*.py")),
                         ids=lambda path: path.name)
def test_navigation_dependencies(path):
    for name, line in imports(path):
        if name.startswith(".") and not name.startswith(".."):
            name = "go2_navigation" + name
        root, _, rest = name.partition(".")
        if root in sys.stdlib_module_names:
            continue
        if path.stem == "config" and root == "yaml":
            continue
        assert root == "go2_navigation", f"{path.name}:{line} imports {name}"
        if path.stem != "config":
            assert rest.split(".")[0] != "config", f"{path.name}:{line} imports YAML loader"


@pytest.mark.parametrize("module", sorted(ARM_CORE))
def test_arm_core_dependencies(module):
    path = SCRIPTS / "arm_bench" / (module + ".py")
    for name, line in imports(path):
        if name.startswith(".") and not name.startswith(".."):
            name = "arm_bench" + name
        root, _, rest = name.partition(".")
        if root in sys.stdlib_module_names:
            continue
        if module == "grippers" and name in {"rm75_description.grippers.PROFILES", "rm75_description.grippers.GripperProfile"}:
            continue
        assert root == "arm_bench" and rest.split(".")[0] in ARM_CORE, (
            f"{path.name}:{line} imports {name}"
        )


@pytest.mark.parametrize("package,allowed", [
    (SRC / "robot_sim_common/robot_sim_common", set()),
    (SRC / "rm75_description/rm75_description", set()),
    (SRC / "go2_control/go2_control", {"robot_sim_common"}),
    (SRC / "rm75_control/rm75_control", set()),
    (SRC / "rm75_manipulation/rm75_manipulation", {"robot_sim_common", "rm75_control"}),
    (SRC / "go2_vision/scripts/go2_perception", {"numpy", "cv2"}),
], ids=["common", "tools", "go2", "rm75", "bench", "perception"])
def test_offline_model_and_perception_dependencies(package, allowed):
    files = sorted(package.glob("*.py"))
    assert files, f"Missing package {package}"
    for path in files:
        if path.name in {"launch_helpers.py", "simulator.py", "assets.py"}:
            continue
        for name, line in imports(path):
            if name.startswith(".") and not name.startswith(".."):
                name = package.name + name
            root, _, rest = name.partition(".")
            if root in sys.stdlib_module_names or root in allowed:
                continue
            assert root == package.name and rest.split(".")[0] != "launch_helpers", (
                f"{path.name}:{line} imports {name}"
            )
