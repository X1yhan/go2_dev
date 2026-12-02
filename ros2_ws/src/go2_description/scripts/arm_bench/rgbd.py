"""RGB-D contracts shared by ROS adapters and offline dataset validation."""
import math
import numpy as np


def depth_metres(array, encoding):
    if encoding not in ('16UC1', '32FC1'):
        raise ValueError('supported depth encodings: 16UC1 millimetres, 32FC1 metres')
    if array.ndim != 2:
        raise ValueError('depth image must be HxW')
    out = array.astype(np.float32, copy=True)
    if encoding == '16UC1':
        out *= .001
    out[~np.isfinite(out) | (out <= .05) | (out >= 3.)] = np.nan
    return out


def valid_frame_set(color_shape, depth_shape, k, stamps, now, max_skew=.08, max_age=.5):
    if tuple(color_shape[:2]) != tuple(depth_shape[:2]) or len(k) != 9:
        return False
    if not all(math.isfinite(float(v)) for v in k) or k[0] <= 0 or k[4] <= 0:
        return False
    if not stamps or not all(math.isfinite(float(v)) for v in (*stamps, now)):
        return False
    return (max(stamps) - min(stamps) <= max_skew and
            all(-.02 <= now - stamp <= max_age for stamp in stamps))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9
