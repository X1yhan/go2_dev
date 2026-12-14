"""Planar route tracking without obstacle avoidance."""

import math


class WaypointFollower:
    """Drive toward one waypoint at a time and latch at the final waypoint."""

    POSITION_TOLERANCE = 0.12
    ODOM_TIMEOUT = 0.5
    SETTLE_TIME = 2.0
    FINISH_HOLD_TIME = 0.4
    MAX_FORWARD = 0.20
    MAX_TURN = 0.55

    def __init__(self, waypoints):
        self.waypoints = waypoints
        self.index = 0
        self.pose = None
        self.last_pose_time = None
        self.first_pose_time = None
        self.last_stamp = None
        self.standing_since = None

    @property
    def complete(self):
        return self.index == len(self.waypoints)

    def update_pose(self, x, y, yaw, now, stamp):
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return
        restarting = (
            self.last_pose_time is None or now - self.last_pose_time >= self.ODOM_TIMEOUT
        )
        if self.last_stamp is not None and (
            stamp == self.last_stamp or (stamp < self.last_stamp and not restarting)
        ):
            return
        if restarting:
            self.first_pose_time = now
            self.standing_since = None
        self.last_stamp = stamp
        self.last_pose_time = now
        self.pose = (x, y, yaw)

    def command(self, now):
        if (
            self.complete or self.pose is None
            or now - self.last_pose_time >= self.ODOM_TIMEOUT
            or now - self.first_pose_time < self.SETTLE_TIME
        ):
            return 0.0, 0.0

        x, y, yaw = self.pose
        goal_x, goal_y = self.waypoints[self.index]
        dx, dy = goal_x - x, goal_y - y
        distance = math.hypot(dx, dy)
        if distance <= self.POSITION_TOLERANCE:
            if self.index < len(self.waypoints) - 1:
                self.index += 1
            elif self.standing_since is None:
                self.standing_since = self.last_pose_time
            elif self.last_pose_time - self.standing_since >= self.FINISH_HOLD_TIME:
                self.index += 1
            return 0.0, 0.0
        self.standing_since = None

        error = math.atan2(dy, dx) - yaw
        heading = math.atan2(math.sin(error), math.cos(error))
        turn = max(-self.MAX_TURN, min(self.MAX_TURN, 1.5 * heading))
        if abs(heading) > math.pi / 4:
            return 0.0, turn

        forward = min(self.MAX_FORWARD, max(0.09, 0.65 * distance))
        return forward * math.cos(heading), turn
