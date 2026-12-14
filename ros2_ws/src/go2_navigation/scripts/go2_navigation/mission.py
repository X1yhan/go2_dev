"""Patrol map and ordered inspection stations, in metres."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Box:
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def distance(self, point):
        x, y = point
        return math.hypot(max(self.x_min - x, 0.0, x - self.x_max),
                          max(self.y_min - y, 0.0, y - self.y_max))


@dataclass(frozen=True)
class Station:
    name: str
    point: tuple[float, float]


@dataclass(frozen=True)
class Mission:
    bounds: tuple[float, float, float, float]
    boxes: tuple[Box, ...]
    stations: tuple[Station, ...]
