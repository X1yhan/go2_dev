import math
from pathlib import Path

import pytest

from go2_waypoints import WaypointFollower, load_waypoints


def test_example_route_has_enough_waypoints_to_turn():
    config = (
        Path(__file__).resolve().parents[1]
        / "ros2_ws/src/go2_navigation/config/go2_route.yaml"
    )
    assert load_waypoints(config) == ((1.2, 0.0), (1.2, 1.2), (0.0, 1.2), (0.0, 0.0))


@pytest.mark.parametrize("contents", [
    "waypoints: []",
    "waypoints: [[1]]",
    "waypoints: [[true, 0]]",
    "waypoints: [['1', 0]]",
    "waypoints: [[.nan, 0]]",
    "waypoints: [[1, .inf]]",
    "waypoints: [[1, 0]",
    "targets: [[1, 0]]",
])
def test_invalid_routes_are_rejected_before_motion(tmp_path, contents):
    route = tmp_path / "route.yaml"
    route.write_text(contents)
    with pytest.raises(ValueError):
        load_waypoints(route)


def test_follower_stands_without_fresh_odometry_and_resettles_after_dropout():
    follower = WaypointFollower(((1.2, 0.0),))
    assert follower.command(now=0.0) == (0.0, 0.0)
    follower.update_pose(0.0, 0.0, 0.0, now=0.1, stamp=1)
    assert follower.command(now=0.1) == (0.0, 0.0)
    for tick in range(2, 24):
        now = tick / 10
        follower.update_pose(0.0, 0.0, 0.0, now=now, stamp=tick)
    assert follower.command(now=2.3)[0] > 0.0
    assert follower.command(now=3.0) == (0.0, 0.0)
    follower.update_pose(0.0, 0.0, 0.0, now=3.1, stamp=31)
    assert follower.command(now=3.1) == (0.0, 0.0)
    assert follower.index == 0


def test_follower_turns_in_place_for_a_target_behind_it():
    follower = WaypointFollower(((-1.0, -0.1),))
    for tick in range(24):
        follower.update_pose(0.0, 0.0, 0.0, now=tick / 10, stamp=tick)
    forward, turn = follower.command(now=2.3)
    assert forward == 0.0
    assert turn < 0.0


def test_walks_through_route_in_order_and_holds_at_finish():
    follower = WaypointFollower(((1.0, 0.0), (1.0, 1.0), (0.0, 1.0)))
    x, y, yaw = 0.0, 0.0, 0.0
    reached = []
    dt = 0.05
    for tick in range(2400):
        now = tick * dt
        previous = follower.index
        follower.update_pose(x, y, yaw, now=now, stamp=tick)
        forward, turn = follower.command(now)
        if follower.index > previous:
            reached.append((x, y))
        if follower.complete:
            break
        x += math.cos(yaw) * forward * dt
        y += math.sin(yaw) * forward * dt
        yaw += turn * dt
    assert len(reached) == 3
    for pose, point in zip(reached, ((1.0, 0.0), (1.0, 1.0), (0.0, 1.0))):
        assert math.dist(pose, point) <= 0.12
    assert (forward, turn) == (0.0, 0.0)
    follower.update_pose(4.0, 4.0, 0.0, now=now + dt, stamp=tick + 1)
    assert follower.command(now + dt) == (0.0, 0.0)


def test_final_waypoint_requires_standing_inside_the_arrival_radius():
    follower = WaypointFollower(((1.0, 0.0),))
    for tick in range(24):
        follower.update_pose(0.0, 0.0, 0.0, now=tick / 10, stamp=tick)
    follower.update_pose(0.89, 0.0, 0.0, now=2.4, stamp=24)
    assert follower.command(now=2.4) == (0.0, 0.0)
    assert not follower.complete

    follower.update_pose(0.875, 0.0, 0.0, now=2.5, stamp=25)
    assert follower.command(now=2.5)[0] > 0.0

    for tick in range(26, 32):
        now = tick / 10
        follower.update_pose(0.92, 0.0, 0.0, now=now, stamp=tick)
        assert follower.command(now=now) == (0.0, 0.0)
    assert follower.complete


def test_duplicate_odometry_stamps_do_not_keep_motion_enabled():
    follower = WaypointFollower(((1.0, 0.0),))
    for tick in range(24):
        follower.update_pose(0.0, 0.0, 0.0, now=tick / 10, stamp=tick)
    assert follower.command(now=2.3)[0] > 0.0
    for tick in range(24, 31):
        follower.update_pose(0.0, 0.0, 0.0, now=tick / 10, stamp=23)
    assert follower.command(now=3.0) == (0.0, 0.0)
