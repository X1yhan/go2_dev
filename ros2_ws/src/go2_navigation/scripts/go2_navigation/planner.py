"""Static and observed occupancy, clearance checks and A* search."""

import heapq
import math

from .mission import Mission


class GridPlanner:
    RESOLUTION = 0.10
    CLEARANCE = 0.55
    BODY_CLEARANCE = 0.35
    TRACKING_CLEARANCE = 0.42
    OBSERVATION_TTL = 8.0
    DYNAMIC_CLEARANCE = 0.55
    STEPS = ((1, 0), (0, 1), (-1, 0), (0, -1),
             (1, 1), (-1, 1), (-1, -1), (1, -1))

    def __init__(self, mission: Mission):
        self.mission = mission
        x0, y0, x1, y1 = mission.bounds
        self.free = set()
        for ix in range(math.floor((x1 - x0) / self.RESOLUTION + 1e-6) + 1):
            for iy in range(math.floor((y1 - y0) / self.RESOLUTION + 1e-6) + 1):
                cell = (ix, iy)
                x, y = self.point(cell)
                if (min(x - x0, x1 - x, y - y0, y1 - y) >= self.CLEARANCE
                        and all(box.distance((x, y)) >= self.CLEARANCE for box in mission.boxes)):
                    self.free.add(cell)
        radius = math.ceil(self.DYNAMIC_CLEARANCE / self.RESOLUTION)
        self.inflation = tuple(
            (dx, dy)
            for dx in range(-radius, radius + 1) for dy in range(-radius, radius + 1)
            if math.hypot(dx, dy) * self.RESOLUTION <= self.DYNAMIC_CLEARANCE
        )
        self.observations = {}
        self.previous_hits = set()
        self.dynamic = set()

    def point(self, cell):
        x0, y0, _, _ = self.mission.bounds
        return (x0 + cell[0] * self.RESOLUTION, y0 + cell[1] * self.RESOLUTION)

    def cell(self, point):
        x0, y0, _, _ = self.mission.bounds
        return (round((point[0] - x0) / self.RESOLUTION),
                round((point[1] - y0) / self.RESOLUTION))

    def observe(self, points, now):
        x_min, y_min, x_max, y_max = self.mission.bounds
        hits = {
            self.cell(point) for point in points
            if x_min <= point[0] <= x_max and y_min <= point[1] <= y_max
            and all(box.distance(point) > 0.20 for box in self.mission.boxes)
        }
        confirmed = (hits & self.previous_hits) | (hits & self.observations.keys())
        self.previous_hits = hits
        changed = any(hit not in self.observations for hit in confirmed)
        for hit in confirmed:
            self.observations[hit] = now + self.OBSERVATION_TTL
        if changed:
            self._inflate_observations()

    def expire(self, now):
        expired = [cell for cell, deadline in self.observations.items() if now >= deadline]
        if expired:
            for cell in expired:
                del self.observations[cell]
            self._inflate_observations()

    def _inflate_observations(self):
        self.dynamic = {(x + dx, y + dy) for x, y in self.observations
                        for dx, dy in self.inflation}

    def _free(self, cell):
        return cell in self.free and cell not in self.dynamic

    def _samples(self, start, end):
        count = max(1, math.ceil(math.dist(start, end) / (self.RESOLUTION / 4)))
        for i in range(count + 1):
            yield tuple(a + (b - a) * i / count for a, b in zip(start, end))

    def physically_clear(self, point, radius=BODY_CLEARANCE):
        x, y = point
        x0, y0, x1, y1 = self.mission.bounds
        return (
            min(x - x0, x1 - x, y - y0, y1 - y) >= radius
            and all(box.distance(point) >= radius for box in self.mission.boxes)
            and all(math.dist(point, self.point(cell)) >= radius for cell in self.observations)
        )

    def clear_segment(self, start, end):
        return all(self._free(self.cell(point)) for point in self._samples(start, end))

    def tracking_clear(self, start, end):
        return all(self.physically_clear(point, self.TRACKING_CLEARANCE)
                   for point in self._samples(start, end))

    def departure_clear(self, start, end):
        if self.clear_segment(start, end):
            return True
        return (not self._free(self.cell(start)) and self._free(self.cell(end))
                and math.dist(start, end) <= 0.45
                and all(self.physically_clear(point) for point in self._samples(start, end)))

    def plan(self, start, goal):
        if self.clear_segment(start, goal):
            return [goal]
        first, last = self.cell(start), self.cell(goal)
        if not self._free(last) or not self.physically_clear(start):
            return None
        if not self._free(first):
            candidates = (
                (first[0] + dx, first[1] + dy)
                for dx in range(-4, 5) for dy in range(-4, 5)
            )
            first = min(
                (cell for cell in candidates if self.departure_clear(start, self.point(cell))),
                key=lambda cell: math.dist(start, self.point(cell)),
                default=None,
            )
            if first is None:
                return None

        queue = [(0.0, 0.0, first)]
        distance = {first: 0.0}
        parent = {}
        while queue:
            _, cost, cell = heapq.heappop(queue)
            if cell == last:
                break
            if cost > distance[cell]:
                continue
            for dx, dy in self.STEPS:
                x, y = cell
                dest = (x + dx, y + dy)
                if not self._free(dest):
                    continue
                if dx and dy and not (self._free((x + dx, y)) and self._free((x, y + dy))):
                    continue
                new_cost = cost + math.hypot(dx, dy)
                if new_cost < distance.get(dest, math.inf):
                    distance[dest] = new_cost
                    parent[dest] = cell
                    heapq.heappush(queue, (new_cost + math.dist(dest, last), new_cost, dest))
        else:
            return None

        cells = [last]
        while cells[-1] != first:
            cells.append(parent[cells[-1]])
        points = [start, *map(self.point, reversed(cells)), goal]
        simplified = []
        index = 0
        while index < len(points) - 1:
            for end in range(len(points) - 1, index, -1):
                if self.departure_clear(points[index], points[end]):
                    simplified.append(points[end])
                    index = end
                    break
            else:
                return None
        return simplified
