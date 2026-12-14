#!/usr/bin/env bash
# Offline checks only: never starts Gazebo or moves a robot.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"
PYTHON_BIN="${PYTHON_BIN:-python3}"
export PYTHONPATH="$ROOT_DIR/ros2_ws/src/rm75_description${PYTHONPATH:+:$PYTHONPATH}"
"$PYTHON_BIN" -m pytest -q
"$PYTHON_BIN" -B ros2_ws/src/rm75_manipulation/scripts/test_arm_bench_pure.py
bash scripts/check_layers.sh
for script in lab scripts/*.sh; do bash -n "$script"; done
"$PYTHON_BIN" - <<'PY'
import ast
from pathlib import Path
import xml.etree.ElementTree as ET
for path in Path('ros2_ws/src').rglob('*.py'):
    ast.parse(path.read_text(), filename=str(path))
for path in Path('scripts').glob('*.py'):
    ast.parse(path.read_text(), filename=str(path))
for path in Path('ros2_ws/src').rglob('*'):
    if path.suffix in ('.sdf','.urdf') or path.name=='package.xml':
        ET.parse(path)
print('Python, shell and XML checks passed')
PY
"$PYTHON_BIN" ros2_ws/src/rm75_manipulation/scripts/arm_bench_task.py --instruction 把方块码垛成2层 >/dev/null
