"""Read ROS message fields at the navigation boundary."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Quaternion:
    x: float
    y: float
    z: float
    w: float

    @property
    def is_finite(self):
        return all(math.isfinite(v) for v in (self.x, self.y, self.z, self.w))

    @property
    def yaw(self):
        return math.atan2(2 * (self.w * self.z + self.x * self.y),
                          1 - 2 * (self.y ** 2 + self.z ** 2))


@dataclass(frozen=True)
class OdometrySample:
    received: float  # monotonic seconds, for freshness
    stamp_ns: int    # simulation time, for matching
    x: float
    y: float
    z: float
    orientation: Quaternion

    @property
    def pose(self):
        return self.x, self.y, self.orientation.yaw


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_odometry(msg, now):
    pose = msg.pose.pose
    p, q = pose.position, pose.orientation
    return OdometrySample(now, stamp_ns(msg.header.stamp), p.x, p.y, p.z,
                          Quaternion(q.x, q.y, q.z, q.w))
