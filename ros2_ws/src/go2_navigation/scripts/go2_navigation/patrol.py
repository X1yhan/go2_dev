"""Station visits, replanning and progress monitoring."""

import math

from .planner import GridPlanner


class Patrol:
    """Visit stations in order, pausing for each inspection and replanning on new obstacles."""

    GOAL_RADIUS = 0.15
    INSPECT_SECONDS = 1.5
    BLOCKED_TIMEOUT = 25.0
    STALL_TIMEOUT = 25.0
    STOP = (0.0, 0.0)

    def __init__(self, mission):
        self.mission = mission
        self.planner = GridPlanner(mission)
        self.state = "waiting"
        self.visits = []
        self.index = 0
        self.path = []
        self.path_revision = 0
        self.replans = 0
        self.inspection_start = None
        self.blocked_since = None
        self.next_plan = 0.0
        self.reason = None
        self.progress_distance = math.inf
        self.last_progress = None

    def fail(self, reason):
        self.state = "failed"
        self.reason = reason
        self.path = []
        self.path_revision += 1
        return self.STOP

    def step(self, pose, now, nearby=False, front_blocked=False):
        if self.state in ("complete", "failed"):
            return self.STOP
        if pose is None:
            self.state = "waiting"
            self.inspection_start = None
            return self.STOP

        x, y, yaw = pose
        position = (x, y)
        station = self.mission.stations[self.index]
        self.planner.expire(now)
        if self.path and not self._path_clear(position):
            self.path = []
            self.path_revision += 1
            self.replans += 1
            self.next_plan = now + 0.45

        if nearby or not self.planner.physically_clear(position):
            return self._blocked(now)

        self.blocked_since = None if self.path else self.blocked_since
        error = math.dist(position, station.point)
        if error <= self.GOAL_RADIUS:
            self.state = "inspecting"
            if self.inspection_start is None:
                self.inspection_start = now
            elif now - self.inspection_start >= self.INSPECT_SECONDS:
                self.visits.append({"station": station.name, "target_xy": station.point,
                                    "actual_xy": position, "goal_error_m": error})
                self.index += 1
                self.path = []
                self.path_revision += 1
                self.inspection_start = None
                self.progress_distance = math.inf
                self.blocked_since = None
                self.next_plan = now
                if self.index == len(self.mission.stations):
                    self.state = "complete"
            return self.STOP
        self.inspection_start = None

        if not self.path:
            if now < self.next_plan:
                return self._blocked(now)
            self.next_plan = now + 0.5
            path = self.planner.plan(position, station.point)
            if path is None:
                return self._blocked(now)
            self.path = path
            self.path_revision += 1
            self.blocked_since = None
            self.progress_distance = math.inf

        if (len(self.path) > 1 and math.dist(position, self.path[0]) <= 0.20
                and self.planner.tracking_clear(position, self.path[1])):
            self.path.pop(0)
            self.path_revision += 1
            self.progress_distance = math.inf

        target_x, target_y = self.path[0]
        dx, dy = target_x - x, target_y - y
        distance = math.hypot(dx, dy)
        if distance < self.progress_distance - 0.05:
            self.progress_distance = distance
            self.last_progress = now
        elif now - self.last_progress > self.STALL_TIMEOUT:
            return self.fail("no_progress")

        self.state = "walking"
        error = math.atan2(dy, dx) - yaw
        heading = math.atan2(math.sin(error), math.cos(error))
        turn = max(-0.60, min(0.60, 1.6 * heading))
        if front_blocked or abs(heading) > math.pi / 5:
            return 0.0, turn
        return min(0.20, max(0.09, 0.75 * distance)) * math.cos(heading), turn

    def _path_clear(self, position):
        target = self.path[0]
        if not (self.planner.tracking_clear(position, target)
                or self.planner.departure_clear(position, target)):
            return False
        position = self.path[0]
        for target in self.path[1:]:
            if not self.planner.tracking_clear(position, target):
                return False
            position = target
        return True

    def _blocked(self, now):
        self.state = "blocked"
        self.inspection_start = None
        if self.blocked_since is None:
            self.blocked_since = now
        elif now - self.blocked_since > self.BLOCKED_TIMEOUT:
            return self.fail("route_blocked")
        return self.STOP
