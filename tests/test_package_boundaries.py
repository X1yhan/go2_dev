"""Keep independent ROS installations possible without sourcing a full workspace."""
import ast
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from scripts.lab import argument_parser

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'ros2_ws/src'
PACKAGES = {path.parent.name: ET.parse(path).getroot() for path in SRC.glob('*/package.xml')}
GO2 = {'go2_description', 'go2_control', 'go2_navigation'}
ARM = {'rm75_description', 'rm75_control', 'rm75_manipulation'}
COMMON = {'robot_sim_common'}
MOBILE = {'mobile_manipulation'}


def dependencies(name):
    return {tag.text for tag in PACKAGES[name] if tag.tag == 'depend' or tag.tag.endswith('_depend')}


@pytest.mark.parametrize('target,expected', [
    ('go2_navigation', GO2 | COMMON),
    ('rm75_manipulation', ARM | COMMON),
    ('mobile_manipulation', MOBILE | COMMON | {'go2_control', 'go2_description',
                                               'rm75_control', 'rm75_description'}),
])
def test_independent_builds(target, expected):
    visited = set()

    def visit(name, ancestors):
        assert name not in ancestors, f'Cyclic dependency through {name}'
        if name in visited:
            return
        visited.add(name)
        for dep in dependencies(name) & PACKAGES.keys():
            visit(dep, ancestors | {name})

    visit(target, set())
    assert visited == expected
    if target == 'go2_navigation':
        assert not any(dep.startswith(('moveit', 'rm_')) for pkg in visited for dep in dependencies(pkg))


@pytest.mark.parametrize('package', sorted(GO2 | ARM | COMMON | MOBILE))
def test_cross_package_references_are_declared(package):
    """Catch missing manifest dependencies hidden by the offline test import path."""
    assert PACKAGES[package].findtext('name') == package
    declared = dependencies(package) | {package}
    for path in (SRC / package).rglob('*.py'):
        for node in ast.walk(ast.parse(path.read_text())):
            refs = set()
            if isinstance(node, ast.Import):
                refs.update(alias.name.split('.')[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and not node.level:
                refs.add(node.module.split('.')[0])
            elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
                if node.func.id in {'get_package_share_directory', 'get_package_prefix'}:
                    if node.args and isinstance(node.args[0], ast.Constant):
                        refs.add(node.args[0].value)
                if node.func.id == 'Node':
                    refs.update(k.value.value for k in node.keywords
                                if k.arg == 'package' and isinstance(k.value, ast.Constant))
            assert not ((refs & PACKAGES.keys()) - declared), (path, node.lineno, refs)


@pytest.mark.parametrize('group,task', [('go2', 'patrol'), ('rm75', 'pick-place'),
                                        ('rm75', 'sort'), ('rm75', 'palletize')])
def test_grouped_cli_preserves_original_task(group, task):
    parser = argument_parser()
    options = ['--runs', 'custom', '--timeout', '123', '--gui']
    assert parser.parse_args([group, task, *options]) == parser.parse_args([task, *options])


@pytest.mark.parametrize('group,task', [('go2', 'sort'), ('rm75', 'patrol')])
def test_wrong_robot_rejected_before_launch(group, task):
    with pytest.raises(SystemExit) as exc:
        argument_parser().parse_args([group, task])
    assert exc.value.code == 2
