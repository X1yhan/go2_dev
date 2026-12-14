"""Compatibility imports for the original waypoint API."""

from go2_navigation.config import load_waypoints
from go2_navigation.waypoints import WaypointFollower

__all__ = ["WaypointFollower", "load_waypoints"]
