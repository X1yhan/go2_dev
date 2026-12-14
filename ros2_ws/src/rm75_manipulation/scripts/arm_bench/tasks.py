"""Language-conditioned task plans. No ROS, model weights or motion at import time."""
from dataclasses import asdict, dataclass, field
import math
import re
from typing import Optional, Tuple

from arm_bench.language import parse_command, validate_actions
from arm_bench.objects import DEFAULT_PLACE_XY, OBJECTS

PALLET_OBJECTS = ('blue_cube', 'red_cube', 'cyan_cube', 'purple_cube')


def finite_point(point, length=3):
    if len(point) != length or not all(isinstance(v, (int, float)) and
                                         not isinstance(v, bool) and math.isfinite(v) for v in point):
        raise ValueError('coordinates must be finite numbers')
    return tuple(float(v) for v in point)


def validate_center(point, cfg):
    x, y, z = finite_point(point)
    hx, hy, hz = (v / 2 for v in cfg['dims'])
    if not (.10 <= x - hx and x + hx <= .40 and abs(y) + hy <= .32
            and hz - .005 <= z <= .245):
        raise ValueError('object footprint or height outside task workspace')


@dataclass(frozen=True)
class TaskAction:
    target: str
    mode: str = 'pick'
    support: str = ''
    center: Optional[Tuple[float, float, float]] = None

    def __post_init__(self):
        if self.target not in OBJECTS or self.mode not in ('pick', 'on_table', 'on_top', 'beside'):
            raise ValueError('unknown target or placement mode')
        if self.mode in ('on_top', 'beside'):
            if self.support not in OBJECTS or self.support == self.target:
                raise ValueError('placement requires a different known support')
            if self.mode == 'on_top':
                target, support = OBJECTS[self.target], OBJECTS[self.support]
                if support['shape'] != 'box' or any(target['dims'][i] > support['dims'][i] + 1e-6 for i in (0, 1)):
                    raise ValueError('support footprint smaller than held object')
        elif self.support:
            raise ValueError('pick/table placement cannot take a support')
        if self.mode in ('pick', 'beside') and self.center is not None:
            raise ValueError('explicit center is only supported for table/stack placement')
        if self.center is not None:
            object.__setattr__(self, 'center', finite_point(self.center))
            validate_center(self.center, OBJECTS[self.target])
        if self.mode == 'on_table' and (self.center is None or abs(self.center[2] - OBJECTS[self.target]['half_height']) > .001):
            raise ValueError('table placement requires a surface-level center')


@dataclass(frozen=True)
class TaskPlan:
    instruction: str
    actions: tuple
    schema_version: int = 1

    def __post_init__(self):
        object.__setattr__(self, 'actions', tuple(self.actions))
        if type(self.schema_version) is not int or self.schema_version != 1 or not isinstance(self.instruction, str) or not self.actions or len(self.actions) > 32:
            raise ValueError('invalid task plan')
        if not all(isinstance(a, TaskAction) for a in self.actions):
            raise ValueError('actions must be TaskAction instances')
        if any(a.mode == 'pick' for a in self.actions[:-1]):
            raise ValueError('an unfinished pick can only be the final step')
        placed = {}
        for action in self.actions:
            if action.center is None:
                continue
            for label, point in placed.items():
                if label in (action.target, action.support):
                    continue
                a, b = OBJECTS[action.target], OBJECTS[label]
                if all(abs(action.center[i] - point[i]) < (a['dims'][i]+b['dims'][i])/2-.001 for i in range(3)):
                    raise ValueError('planned placements overlap')
            placed[action.target] = action.center


    def to_dict(self):
        data = asdict(self)
        data['actions'] = [asdict(a) for a in self.actions]
        return data

    @classmethod
    def from_dict(cls, value):
        if not isinstance(value, dict) or set(value) != {'instruction', 'actions', 'schema_version'}:
            raise ValueError('unexpected task plan fields')
        try:
            actions = tuple(TaskAction(**a) for a in value['actions'])
            return cls(value['instruction'], actions, value['schema_version'])
        except (TypeError, KeyError) as exc:
            raise ValueError('invalid action fields') from exc


def pallet_plan(labels=PALLET_OBJECTS, columns=2, rows=1, origin=(.17, .18), spacing=.11, layers=None):
    labels = tuple(labels)
    if not labels or len(labels) != len(set(labels)) or any(label not in OBJECTS for label in labels):
        raise ValueError('pallet needs distinct known objects')
    if any(type(n) is not int or n < 1 or n > 4 for n in (columns, rows)):
        raise ValueError('rows/columns must be integers in 1..4')
    x, y = finite_point(origin, 2)
    if not isinstance(spacing, (float, int)) or not math.isfinite(spacing) or spacing < .09:
        raise ValueError('slot spacing must be >= 0.09 m')
    needed_layers = math.ceil(len(labels) / (columns * rows))
    if layers is not None and (type(layers) is not int or layers < needed_layers or layers > 3):
        raise ValueError('invalid layer count (maximum 3)')
    if needed_layers > 3:
        raise ValueError('stack exceeds three layers')
    actions, slots = [], {}
    for i, label in enumerate(labels):
        cfg = OBJECTS[label]
        if cfg['shape'] != 'box':
            raise ValueError('palletizing requires boxes')
        layer, cell = divmod(i, columns * rows)
        row, col = divmod(cell, columns)
        support, top = slots.get(cell, ('', 0.0))
        center = (x + col * spacing, y + row * spacing, top + cfg['half_height'])
        actions.append(TaskAction(label, 'on_top' if layer else 'on_table', support, center))
        slots[cell] = (label, center[2] + cfg['half_height'])
    return TaskPlan('palletize %d objects' % len(labels), tuple(actions))


def plan_command(text):
    if not isinstance(text, str) or not text.strip():
        raise ValueError('empty instruction')
    if '码垛' in text or 'palletize' in text.lower():
        # A constrained grammar prevents quietly discarding requested geometry.
        match = re.fullmatch(r'(?:把)?(?:所有)?方块码垛(?:成([1-3一二三])层)?[。.!！]?', text.strip())
        if text.strip().lower() != 'palletize' and not match:
            raise ValueError('码垛语法：把方块码垛成2层（固定四个方块）')
        n = match.group(1) if match else None
        layer_count = {'一': 1, '二': 2, '三': 3}.get(n, int(n) if n and n.isdigit() else 2)
        if layer_count not in (1, 2):
            raise ValueError('四方块演示支持一层或两层')
        p = pallet_plan(columns=2, rows=2 if layer_count == 1 else 1,
                        origin=(.17, .13) if layer_count == 1 else (.17, .18), layers=layer_count)
        return TaskPlan(text, p.actions)
    if text.strip() in ('把方块分类摆放', '分类摆放', 'sort'):
        p = pallet_plan(columns=2, rows=2, origin=(.17, .13))
        return TaskPlan(text, p.actions)
    kind, actions = parse_command(text)
    if kind != 'actions':
        raise ValueError('instruction must describe a manipulation task')
    reason = validate_actions(actions)
    if reason:
        raise ValueError(reason)
    result = []
    for action in actions:
        mode = action.get('mode', 'pick')
        center = (*DEFAULT_PLACE_XY, OBJECTS[action['pick']]['half_height']) if mode == 'on_table' else None
        result.append(TaskAction(action['pick'], mode,
                                 '' if mode in ('pick', 'on_table') else action['place'], center))
    return TaskPlan(text, tuple(result))


@dataclass
class StepResult:
    ok: bool
    code: str
    reason: str
    observations: dict = field(default_factory=dict)
    held_object: str = ''
    placement_goal: Optional[Tuple[float, float, float]] = None


@dataclass
class TaskReport:
    instruction: str
    ok: bool
    steps: list

    def to_dict(self):
        return asdict(self)


def execute_plan(plan, backend):
    steps = []
    for action in plan.actions:
        try:
            result = backend.execute(action)
            if not isinstance(result, StepResult):
                raise TypeError('backend must return StepResult')
        except KeyboardInterrupt:
            result = StepResult(False, 'cancelled', 'execution interrupted; inspect held object before restarting')
        except Exception as exc:
            result = StepResult(False, 'execution_error', str(exc))
        steps.append(result)
        if not result.ok:
            break
    return TaskReport(plan.instruction, len(steps) == len(plan.actions) and all(s.ok for s in steps), steps)


def initial_scene_obstacles(world_file):
    """Use a fresh simulation world's placement only for collision avoidance."""
    import xml.etree.ElementTree as ET

    root = ET.parse(world_file).getroot()
    obstacles = {}
    for model in root.findall('./world/model'):
        name = model.get('name')
        if name not in OBJECTS:
            continue
        pose = model.findtext('pose', '').split()
        if len(pose) == 6:
            x, y, z = finite_point(tuple(float(value) for value in pose[:3]))
            obstacles[name] = (x, y, z - .6)
    return obstacles
