"""The object table: one source of truth for names, shapes and sizes.

Geometry is in metres and matches worlds/arm_bench.sdf.  This module is
plain data plus two size helpers, so the language layer and the planning
scene node can both use it without importing MoveIt or OpenCV.
"""

# The fingers reach about +/-0.075 m from the TCP.  Keep the whole gripper,
# not just the held object, clear of other objects when choosing a spot.
GRIPPER_SAFETY_R = 0.08

# Table surface half extents, used when looking for a free place spot.
TABLE_X_MIN = 0.10
TABLE_X_MAX = 0.34
TABLE_Y_LIMIT = 0.32

OBJECTS = {
    'blue_cube': {
        'model': 'blue_cube', 'shape': 'box',
        'dims': [0.07, 0.07, 0.07], 'half_height': 0.035, 'radius': 0.0,
        'grip_offset': 0.17, 'close': 0.0, 'open': 0.05,
        'default': (0.210, 0.0, 0.035),
    },
    # The place target.  A box, so it can carry the on_top mode; a bit
    # larger than the cube so the released cube lands fully on its top face.
    'yellow_box': {
        'model': 'yellow_box', 'shape': 'box',
        'dims': [0.10, 0.10, 0.08], 'half_height': 0.04, 'radius': 0.0,
        'grip_offset': 0.21, 'close': 0.0, 'open': 0.06,
        'default': (0.215, 0.160, 0.04),
    },
}

# Additional uniquely coloured cubes only appear in arm_pallet.sdf.
for _label, _xy in {'red_cube': (.29, -.11), 'cyan_cube': (.19, .02),
                    'purple_cube': (.30, .02)}.items():
    OBJECTS[_label] = dict(OBJECTS['blue_cube'], model=_label,
                           default=(*_xy, .035))

LABEL_CN = {
    'blue_cube': '蓝方块',
    'yellow_box': '黄盒子',
    'red_cube': '红方块', 'cyan_cube': '青方块', 'purple_cube': '紫方块',
}

# Where place_mode=on_table puts the object, in base_link, on the table
# surface (z = 0 in the base frame).  Right of and behind the pick point, so
# the carry is visible while staying inside the reachable band.
DEFAULT_PLACE_XY = (0.255, -0.145)

SHAPE_SPHERE = 'sphere'
SHAPE_BOX = 'box'
SHAPE_CYLINDER = 'cylinder'


def footprint_radius(cfg):
    """Radius of the circle the object sweeps on the table."""
    if cfg['shape'] == SHAPE_SPHERE:
        return cfg['radius']
    if cfg['shape'] == SHAPE_CYLINDER:
        return cfg['dims'][1]
    return max(cfg['dims']) / 2.0


def held_width(cfg):
    """Width of the object across the gripper fingers."""
    if cfg['shape'] == SHAPE_SPHERE:
        return 2.0 * cfg['radius']
    if cfg['shape'] == SHAPE_CYLINDER:
        return 2.0 * cfg['dims'][1]
    return max(cfg['dims'][0], cfg['dims'][1])


def with_radius(cfg, radius):
    """Copy of `cfg` with the sphere radius overridden."""
    out = dict(cfg)
    out['radius'] = float(radius)
    return out
