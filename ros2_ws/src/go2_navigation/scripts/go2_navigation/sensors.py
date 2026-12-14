"""Time-align patrol scans with odometry and project returns into the world frame."""

import math
from collections import deque
from dataclasses import dataclass

from .odometry import OdometrySample


@dataclass(frozen=True)
class ScanResult:
    nearby: bool
    front_blocked: bool
    valid_returns: int
    nearest_return_m: float | None
    # None skips map updates. An empty tuple is a valid scan with no map hits.
    mapping_hits: tuple[tuple[float, float], ...] | None

    @property
    def summary(self):
        return {"valid_returns": self.valid_returns, "nearest_return_m": self.nearest_return_m}


def project_scan(sample: OdometrySample, ranges, angle_min, angle_increment, range_max):
    x, y, z, q = sample.x, sample.y, sample.z, sample.orientation
    valid_returns = 0
    mapping_hits = []
    close = False
    front_blocked = False
    nearest = math.inf
    # The lidar is centred over the base. Reject floor returns when the body pitches.
    rxx = 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)
    rxy = 2.0 * (q.x * q.y - q.w * q.z)
    ryx = 2.0 * (q.x * q.y + q.w * q.z)
    ryy = 1.0 - 2.0 * (q.x ** 2 + q.z ** 2)
    slope_x = 2.0 * (q.x * q.z - q.w * q.y)
    slope_y = 2.0 * (q.y * q.z + q.w * q.x)
    x += 0.20 * 2.0 * (q.x * q.z + q.w * q.y)
    y += 0.20 * 2.0 * (q.y * q.z - q.w * q.x)
    height = z + 0.20 * (1.0 - 2.0 * (q.x ** 2 + q.y ** 2))
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or not 0.18 <= distance <= min(4.5, range_max):
            continue
        angle = angle_min + angle_increment * index
        along, across = distance * math.cos(angle), distance * math.sin(angle)
        if height + slope_x * along + slope_y * across < 0.14:
            continue
        nearest = min(nearest, distance)
        close |= distance < 0.34
        front_blocked |= 0.0 < along < 0.46 and abs(across) < 0.23
        hit = (x + rxx * along + rxy * across, y + ryx * along + ryy * across)
        valid_returns += 1
        if distance <= 2.5:
            mapping_hits.append(hit)
    # Tilted scans still contribute to stopping, but never to persistent obstacles.
    level = math.hypot(q.x, q.y) <= 0.045 and 0.24 <= z <= 0.36
    return ScanResult(close, front_blocked, valid_returns,
                      round(nearest, 3) if math.isfinite(nearest) else None,
                      tuple(mapping_hits) if level else None)


class PatrolSensors:
    MAX_SKEW_NS = 70_000_000
    SENSOR_TIMEOUT = 0.75
    SETTLE_TIME = 2.0
    LOSS_TIMEOUT = 20.0

    def __init__(self, started_at):
        self.started_at = started_at
        self.history = deque(maxlen=20)
        self.scan_stamp = None
        self.last_scan = None
        self.ready_since = None
        self.scan = None

    def add_odometry(self, sample: OdometrySample):
        if self.history and sample.stamp_ns <= self.history[-1].stamp_ns:
            return
        if sample.orientation.is_finite and all(math.isfinite(v) for v in (sample.x, sample.y, sample.z)):
            self.history.append(sample)

    def add_scan(self, stamp_ns, now, ranges, angle_min, angle_increment, range_max):
        if not self.history or len(ranges) < 100 or not math.isfinite(angle_increment):
            return None
        if stamp_ns == 0 or (self.scan_stamp is not None and stamp_ns <= self.scan_stamp):
            return None
        closest = min(self.history, key=lambda sample: abs(stamp_ns - sample.stamp_ns))
        if abs(stamp_ns - closest.stamp_ns) > self.MAX_SKEW_NS:
            return None
        self.scan = project_scan(closest, ranges, angle_min, angle_increment, range_max)
        self.scan_stamp = stamp_ns
        self.last_scan = now
        return self.scan

    def ready_pose(self, now):
        if (not self.history or self.last_scan is None
                or now - min(self.history[-1].received, self.last_scan) > self.SENSOR_TIMEOUT):
            self.ready_since = None
            return None
        if self.ready_since is None:
            self.ready_since = now
        if now - self.ready_since >= self.SETTLE_TIME:
            return self.history[-1].pose
        return None

    def failure_reason(self, now):
        last_odom = self.history[-1].received if self.history else self.started_at
        if now - last_odom > self.LOSS_TIMEOUT:
            return "odometry_timeout"
        last_scan = self.last_scan if self.last_scan is not None else self.started_at
        if now - last_scan > self.LOSS_TIMEOUT:
            return "scan_timeout"
        return None
