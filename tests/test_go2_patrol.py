import math

import pytest

from go2_patrol import Box, GridPlanner, Mission, Patrol, Station


def mission(*stations, boxes=()):
    return Mission((-1.5, -2.0, 4.5, 3.0), tuple(boxes), tuple(stations))


def test_static_plan_goes_around_wall_and_respects_clearance():
    wall = Box(1.0, -0.55, 1.3, 0.75)
    planner = GridPlanner(mission(Station("goal", (2.5, 0.0)), boxes=(wall,)))
    path = planner.plan((0.0, 0.0), (2.5, 0.0))
    assert path[-1] == (2.5, 0.0)
    assert len(path) > 1
    for start, end in zip([(0.0, 0.0)] + path, path):
        for k in range(21):
            x, y = (a + (b - a) * k / 20 for a, b in zip(start, end))
            gap = math.hypot(max(1.0 - x, 0.0, x - 1.3),
                             max(-0.55 - y, 0.0, y - 0.75))
            assert gap >= 0.35


def test_observed_box_invalidates_straight_route_and_causes_detour():
    planner = GridPlanner(mission(Station("goal", (2.5, 0.0))))
    obstacle_hits = [(0.9, -0.2), (0.9, 0.0), (0.9, 0.2)]
    assert planner.plan((0.0, 0.0), (2.5, 0.0)) == [(2.5, 0.0)]
    planner.observe(obstacle_hits, 1.0)
    assert planner.clear_segment((0.0, 0.0), (2.5, 0.0))
    planner.observe(obstacle_hits, 1.1)
    assert not planner.clear_segment((0.0, 0.0), (2.5, 0.0))
    path = planner.plan((0.0, 0.0), (2.5, 0.0))
    assert path is not None and len(path) > 1
    assert all(planner.clear_segment(a, b) for a, b in zip([(0.0, 0.0)] + path, path))
    planner.expire(20.0)
    assert planner.plan((0.0, 0.0), (2.5, 0.0)) == [(2.5, 0.0)]


def test_occupied_goal_and_disconnected_map_fail_closed():
    wall = Box(0.9, -2.0, 1.25, 3.0)
    planner = GridPlanner(mission(Station("goal", (2.5, 0.0)), boxes=(wall,)))
    assert planner.plan((0.0, 0.0), (1.1, 0.0)) is None
    assert planner.plan((0.0, 0.0), (2.5, 0.0)) is None


def test_patrol_dwells_at_stations_and_stops_after_last():
    patrol = Patrol(mission(Station("A", (1.4, 0.0)), Station("Home", (0.0, 0.0))))
    x, y, yaw = 0.0, 0.0, 0.0
    for tick in range(1800):
        now = tick * 0.05
        vx, wz = patrol.step((x, y, yaw), now)
        if patrol.state == "complete":
            break
        x += 0.05 * vx * math.cos(yaw)
        y += 0.05 * vx * math.sin(yaw)
        yaw += 0.05 * wz
    assert [visit["station"] for visit in patrol.visits] == ["A", "Home"]
    assert all(visit["goal_error_m"] <= 0.15 for visit in patrol.visits)
    assert (vx, wz) == (0.0, 0.0)
    assert patrol.step((3.0, 1.0, 0.0), now + 2) == (0.0, 0.0)


def test_patrol_replans_when_scan_blocks_active_route():
    patrol = Patrol(mission(Station("A", (2.2, 0.0))))
    assert patrol.step((0.0, 0.0, 0.0), 0.0)[0] > 0
    hits = [(1.0, 0.0), (1.0, 0.15), (1.0, -0.15)]
    patrol.planner.observe(hits, 0.9)
    patrol.planner.observe(hits, 1.0)
    patrol.step((0.0, 0.0, 0.0), 1.0)
    assert patrol.replans == 1
    patrol.step((0.0, 0.0, 0.0), 1.5)
    assert len(patrol.path) > 1


def test_close_return_and_missing_pose_stop_without_advancing():
    patrol = Patrol(mission(Station("A", (2.2, 0.0))))
    assert patrol.step((0, 0, 0), 0.0, nearby=True) == (0.0, 0.0)
    assert patrol.step(None, 1.0) == (0.0, 0.0)
    assert patrol.visits == []


def test_tracking_drift_inside_padding_can_rejoin_from_safe_position():
    wall = Box(1.0, -0.5, 1.5, 0.5)
    planner = GridPlanner(mission(Station("goal", (2.5, 0.0)), boxes=(wall,)))
    start = (0.60, 0.0)
    path = planner.plan(start, (2.5, 0.0))
    assert path is not None
    assert planner.departure_clear(start, path[0])
    assert planner.plan((0.8, 0.0), (2.5, 0.0)) is None


def test_persistent_physical_blockage_fails_closed():
    patrol = Patrol(mission(Station("A", (2.2, 0.0))))
    assert patrol.step((0.0, 0.0, 0.0), 0.0, nearby=True) == (0.0, 0.0)
    assert patrol.step((0.0, 0.0, 0.0), 26.0, nearby=True) == (0.0, 0.0)
    assert patrol.state == "failed"
    assert patrol.reason == "route_blocked"
    assert patrol.step((0.0, 0.0, 0.0), 27.0) == (0.0, 0.0)


def test_default_map_matches_gazebo_collisions_and_requires_a_detour():
    from pathlib import Path
    import xml.etree.ElementTree as ET

    from go2_patrol import load_mission

    package = Path(__file__).resolve().parents[1] / "ros2_ws/src/go2_navigation"
    configured = load_mission(package / "config/go2_patrol.yaml")
    world = ET.parse(package / "worlds/go2_patrol.sdf")
    for name, box in zip(("equipment_wall", "equipment_cabinet"), configured.boxes, strict=True):
        model = world.find(f".//model[@name='{name}']")
        x, y, *_ = map(float, model.findtext("pose").split())
        width, depth, _ = map(float, model.findtext("link/collision/geometry/box/size").split())
        assert (box.x_min, box.y_min, box.x_max, box.y_max) == pytest.approx(
            (x - width / 2, y - depth / 2, x + width / 2, y + depth / 2)
        )

    plan = GridPlanner(configured)
    a, b, _ = [station.point for station in configured.stations]
    assert not plan.clear_segment(a, b)
    detour = plan.plan(a, b)
    assert detour[-1] == b and len(detour) > 1


def test_route_tracking_can_absorb_minor_drift_without_replanning():
    config = mission(Station("A", (0.60, 0.75)), boxes=(Box(1.0, -0.5, 1.5, 0.5),))
    planner = GridPlanner(config)
    start, end = (0.55, 0.0), (0.57, 0.75)
    assert not planner.clear_segment(start, end)
    assert planner.tracking_clear(start, end)
    assert not planner.tracking_clear((0.70, 0.0), end)


def test_turn_target_advances_when_remaining_segment_has_tracking_clearance():
    config = mission(Station("A", (0.57, 0.75)), boxes=(Box(1.0, -0.5, 1.5, 0.5),))
    patrol = Patrol(config)
    patrol.path = [(0.42, 0.0), (0.57, 0.75)]
    patrol.step((0.55, 0.0, 1.57), 1.0)
    assert patrol.path == [(0.57, 0.75)]


def test_obstacle_on_edge_of_mapped_wall_padding_still_blocks_the_route():
    wall = Box(1.0, -1.0, 1.30, 1.0)
    planner = GridPlanner(mission(Station("A", (0.4, 1.5)), boxes=(wall,)))
    start, end = (0.4, -0.8), (0.4, 1.5)
    assert planner.plan(start, end) == [end]
    hits = [(0.48, -0.04), (0.48, 0.0), (0.48, 0.04)]
    planner.observe(hits, 1.0)
    planner.observe(hits, 1.1)
    assert not planner.tracking_clear(start, end)
    assert len(planner.plan(start, end)) > 1
