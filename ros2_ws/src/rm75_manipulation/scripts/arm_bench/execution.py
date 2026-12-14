"""Failure propagation and placement checks shared by task adapters."""
import math
from arm_bench.objects import OBJECTS
from arm_bench.tasks import validate_center

class StageFailure(RuntimeError):
    def __init__(self, code, reason):
        super().__init__(reason)
        self.code = code


def checked(ok, code, reason):
    if not ok:
        raise StageFailure(code, reason)


def validate_drop(center, target, support, seen):
    cfg = OBJECTS[target]
    validate_center(center, cfg)
    if support:
        if support not in seen:
            raise ValueError('support not observed')
        base, under = seen[support], OBJECTS[support]
        if any(abs(center[i] - base[i]) + cfg['dims'][i]/2 > under['dims'][i]/2 + .002 for i in (0,1)):
            raise ValueError('placement not fully supported')
        expected = base[2] + under['half_height'] + cfg['half_height']
        if abs(center[2] - expected) > .015:
            raise ValueError('support height mismatch')
    for label, point in seen.items():
        if label == support:
            continue
        other = OBJECTS.get(label)
        if not other:
            continue
        if all(abs(center[i] - point[i]) < (cfg['dims'][i] + other['dims'][i])/2 + .012 for i in (0,1)):
            if abs(center[2] - point[2]) < cfg['half_height'] + other['half_height'] - .005:
                raise ValueError('placement overlaps source or another object: %s' % label)


def carry_height(release_z, centers, grip_offset):
    highest = max((p[2] for p in centers), default=0.)
    # Reserve object half height and 5 cm below the held object.
    height = max(.38, release_z + .06, highest + grip_offset + .10)
    if not math.isfinite(height) or height > .60:
        raise ValueError('required carry height outside configured workspace')
    return height


def validate_tool_target(target, profile):
    from arm_bench.grippers import PROFILES
    from arm_bench.objects import held_width
    if held_width(OBJECTS[target]) + .008 > PROFILES[profile].maximum_gap:
        raise ValueError('target is wider than selected gripper aperture: ' + target)


def trajectory_times(positions, original_seconds, speed=.15, scaling=.05):
    """Retiming for Humble Cartesian trajectories: cap joint speed and slow time."""
    if len(positions) != len(original_seconds) or not positions or speed <= 0 or not 0 < scaling <= 1:
        raise ValueError('invalid trajectory retiming inputs')
    times=[]
    for i, point in enumerate(positions):
        if not all(math.isfinite(v) for v in point): raise ValueError('nonfinite trajectory point')
        if i == 0:
            times.append(max(.1, original_seconds[i]/scaling))
            continue
        delta=max(abs(a-b) for a,b in zip(point,positions[i-1]))
        dt=max(.05,delta/speed,(original_seconds[i]-original_seconds[i-1])/scaling)
        times.append(times[-1]+dt)
    return times
