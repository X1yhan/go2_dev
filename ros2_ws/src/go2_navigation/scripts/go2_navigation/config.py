"""YAML input and validation for both navigation modes."""

import math
from pathlib import Path

import yaml

from .mission import Box, Mission, Station
from .planner import GridPlanner


def load_mission(path):
    def coordinates(value, count):
        if (not isinstance(value, list) or len(value) != count
                or not all(type(v) in (float, int) and -100 <= v <= 100 for v in value)):
            raise ValueError(f"Expected {count} finite coordinates in metres")
        return tuple(float(v) for v in value)

    def rectangle(value):
        x_min, y_min, x_max, y_max = coordinates(value, 4)
        if x_min >= x_max or y_min >= y_max:
            raise ValueError("Rectangle bounds must increase on both axes")
        return x_min, y_min, x_max, y_max

    try:
        data = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
        if not isinstance(data, dict) or data.keys() != {"bounds", "obstacles", "stations"}:
            raise ValueError("Mission requires bounds, obstacles and stations")
        bounds = rectangle(data["bounds"])
        if max(bounds[2] - bounds[0], bounds[3] - bounds[1]) > 30:
            raise ValueError("The patrol map may span at most 30 metres per axis")
        if not isinstance(data["obstacles"], list) or not isinstance(data["stations"], list):
            raise TypeError("Obstacles and stations must be lists")
        boxes = tuple(Box(*rectangle(value)) for value in data["obstacles"])
        stations = []
        for entry in data["stations"]:
            if not isinstance(entry, dict) or entry.keys() != {"name", "xy"}:
                raise ValueError("Each station needs a name and xy")
            name = entry["name"]
            if not isinstance(name, str) or not name.strip() or name in {s.name for s in stations}:
                raise ValueError("Each station needs a unique nonempty name")
            stations.append(Station(name, coordinates(entry["xy"], 2)))
        if not stations:
            raise ValueError("Add at least one station")
        mission = Mission(bounds, boxes, tuple(stations))
        planner = GridPlanner(mission)
        for station in stations:
            if not planner.clear_segment(station.point, station.point):
                raise ValueError(f"Station {station.name!r} is inside a wall or too close to a boundary")
        return mission
    except (OSError, UnicodeError, ValueError, TypeError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load mission {path}: {error}") from error


def load_waypoints(path):
    """Read a nonempty sequence of finite [x, y] coordinates in metres."""
    try:
        route = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot read route {path}: {error}") from error

    if not isinstance(route, dict) or set(route) != {"waypoints"}:
        raise ValueError("Route must contain a single 'waypoints' list.")
    points = route["waypoints"]
    if not isinstance(points, list) or not points:
        raise ValueError("'waypoints' must be a nonempty list.")
    for index, point in enumerate(points, start=1):
        if (
            not isinstance(point, list) or len(point) != 2
            or not all(
                type(value) in (int, float) and -math.inf < value < math.inf
                for value in point
            )
        ):
            raise ValueError(f"Waypoint {index} must be a finite [x, y] pair.")
    return tuple((float(x), float(y)) for x, y in points)
