import math
from types import SimpleNamespace as NS

import pytest

from go2_navigation.odometry import OdometrySample, Quaternion, read_odometry
from go2_navigation.sensors import PatrolSensors, project_scan


LEVEL = Quaternion(0, 0, 0, 1)
RANGES = [0.3] + [math.inf] * 99


def sample(stamp, now=0, x=0, orientation=LEVEL):
    return OdometrySample(now, stamp, x, 0, 0.3, orientation)


def test_message_conversion_and_world_projection():
    half = math.sqrt(0.5)
    pose = NS(position=NS(x=1, y=2, z=0.3), orientation=NS(x=0, y=0, z=half, w=half))
    msg = NS(pose=NS(pose=pose), header=NS(stamp=NS(sec=2, nanosec=42)))
    odom = read_odometry(msg, 10)
    assert odom.stamp_ns == 2_000_000_042
    assert odom.pose == pytest.approx((1, 2, math.pi / 2))
    scan = project_scan(odom, [0.3, math.nan, 0.1, 3.1, 4.6], 0, 0.1, 6)
    assert scan.nearby and scan.front_blocked
    assert scan.summary == {"nearest_return_m": 0.3, "valid_returns": 2}
    assert len(scan.mapping_hits) == 1
    assert scan.mapping_hits[0] == pytest.approx((1, 2.3))


def test_pitch_rejects_floor_and_disables_mapping_but_keeps_stop_signal():
    tilted = sample(1, orientation=Quaternion(0, math.sin(0.2), 0, math.cos(0.2)))
    scan = project_scan(tilted, [0.3, 1.5], 0, 0.01, 5)
    assert scan.valid_returns == 1
    assert scan.nearby and scan.front_blocked
    assert scan.mapping_hits is None
    clear = project_scan(sample(2), [math.inf], 0, 0.01, 5)
    assert clear.mapping_hits == ()
    assert clear.nearest_return_m is None


def test_closest_pose_and_rejected_messages_do_not_refresh_sensors():
    sensors = PatrolSensors(0)
    sensors.add_odometry(sample(100_000_000, x=1))
    sensors.add_odometry(sample(200_000_000, x=2))
    scan = sensors.add_scan(110_000_000, 1, RANGES, 0, 0.01, 5)
    assert scan.mapping_hits == ((1.3, 0),)
    sensors.add_odometry(sample(200_000_000, now=20))
    sensors.add_odometry(sample(300_000_000, now=20, x=math.nan))
    for stamp in (0, 110_000_000, 270_000_001):
        assert sensors.add_scan(stamp, 20, RANGES, 0, 0.01, 5) is None
    assert sensors.failure_reason(20.1) == "odometry_timeout"
    sensors.add_odometry(sample(400_000_000, now=21))
    assert sensors.failure_reason(21.1) == "scan_timeout"


def test_sensor_loss_restarts_settling_period():
    sensors = PatrolSensors(0)

    def update(now):
        stamp = round(now * 1e9) + 1
        sensors.add_odometry(sample(stamp, now))
        sensors.add_scan(stamp, now, RANGES, 0, 0.01, 5)
        return sensors.ready_pose(now)

    for t in (0, 0.5, 1, 1.5):
        assert update(t) is None
    assert update(2) == (0, 0, 0)
    assert sensors.ready_pose(2.76) is None
    for t in (3, 3.5, 4, 4.5):
        assert update(t) is None
    assert update(5) == (0, 0, 0)
