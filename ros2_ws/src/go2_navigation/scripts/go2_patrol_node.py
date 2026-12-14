#!/usr/bin/env python3
"""ROS 2 integration for the simulated Go2 patrol."""

import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from go2_navigation.config import load_mission
from go2_navigation.odometry import read_odometry, stamp_ns
from go2_navigation.patrol import Patrol
from go2_navigation.sensors import PatrolSensors


class Go2PatrolNode(Node):
    MISSION_TIMEOUT = 280.0

    def __init__(self):
        super().__init__("go2_patrol")
        self.started_at = time.monotonic()
        self.patrol = Patrol(load_mission(self.declare_parameter("mission_file", "").value))
        self.report_path = Path(self.declare_parameter("report_file", "").value).expanduser()
        self.report_path.parent.mkdir(parents=True, exist_ok=True)
        self.exit_on_finish = self.declare_parameter("exit_on_finish", False).value
        self.inject_demo = self.declare_parameter("demo_obstacle", True).value
        self.sensors = PatrolSensors(self.started_at)
        self.injection = None
        self.injection_started_at = None
        self.obstacle_placed = False
        self.trail = []
        self.plan_events = []
        self.last_snapshot = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.velocity = self.create_publisher(Twist, "/go2/patrol/cmd_vel", 10)
        self.path_pub = self.create_publisher(RosPath, "/go2/patrol/path", latched)
        self.trail_pub = self.create_publisher(RosPath, "/go2/patrol/trail", latched)
        self.status_pub = self.create_publisher(String, "/go2/patrol/status", latched)
        self.stations_pub = self.create_publisher(MarkerArray, "/go2/patrol/markers", latched)
        self.create_subscription(Odometry, "/model/go2/odometry", self.on_odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/go2/patrol/scan", self.on_scan,
                                 qos_profile_sensor_data)
        self.obstacle_service = self.create_client(SetEntityPose, "/world/go2_patrol/set_pose")
        self.publish_markers()
        self.write_status("waiting")
        self.create_timer(0.05, self.tick)

    def on_odometry(self, msg):
        self.sensors.add_odometry(read_odometry(msg, time.monotonic()))

    def on_scan(self, msg):
        now = time.monotonic()
        result = self.sensors.add_scan(stamp_ns(msg.header.stamp), now, msg.ranges,
                                       msg.angle_min, msg.angle_increment, msg.range_max)
        if result is not None and result.mapping_hits is not None:
            self.patrol.planner.observe(result.mapping_hits, now)

    def tick(self):
        now = time.monotonic()
        pose = self.sensors.ready_pose(now)
        scan = self.sensors.scan
        previous_replans = self.patrol.replans
        previous_revision = self.patrol.path_revision
        live = self.patrol.state not in ("complete", "failed")
        failure = self.sensors.failure_reason(now)
        if live and now - self.started_at > self.MISSION_TIMEOUT:
            forward, turn = self.patrol.fail("mission_timeout")
        elif live and failure:
            forward, turn = self.patrol.fail(failure)
        else:
            forward, turn = self.patrol.step(
                pose, now, nearby=scan.nearby if scan else False,
                front_blocked=scan.front_blocked if scan else False,
            )

        if self.inject_demo and live:
            injection_status = self.inject_obstacle(forward, now)
            if injection_status == "failed":
                forward, turn = self.patrol.fail("demo_obstacle_unavailable")
            elif injection_status == "wait":
                forward, turn = self.patrol.STOP

        command = Twist()
        command.linear.x, command.angular.z = forward, turn
        self.velocity.publish(command)

        if pose:
            position = pose[:2]
            if not self.trail or math.dist(position, self.trail[-1]) >= 0.07:
                self.trail.append(position)
                self.trail_pub.publish(self.path_message(self.trail))
        if self.patrol.path_revision != previous_revision:
            points = ([pose[:2]] if pose and self.patrol.path else []) + self.patrol.path
            self.path_pub.publish(self.path_message(points))
        if self.patrol.replans > previous_replans:
            self.plan_events.append({"type": "path_invalidated", "pose_xy": pose[:2] if pose else None,
                                     "elapsed_sec": round(now - self.started_at, 2)})
            self.get_logger().info("Replanning: the current path no longer has clearance.")

        snapshot = (self.patrol.state, self.patrol.index, self.patrol.replans, self.obstacle_placed)
        if snapshot != self.last_snapshot:
            visited = self.last_snapshot[1] if self.last_snapshot else 0
            for visit in self.patrol.visits[visited:]:
                visit["laser"] = scan.summary if scan else None
                if not self.trail or math.dist(visit["actual_xy"], self.trail[-1]) > 0.001:
                    self.trail.append(visit["actual_xy"])
                    self.trail_pub.publish(self.path_message(self.trail))
                self.get_logger().info(f"Inspected {visit['station']} at {visit['actual_xy']}")
            self.last_snapshot = snapshot
            self.get_logger().info(f"Patrol {self.patrol.state} ({self.patrol.index}/{len(self.patrol.mission.stations)})")
            self.write_status(self.patrol.state)

    def inject_obstacle(self, forward, now):
        if self.obstacle_placed:
            return "done"
        if self.injection_started_at is None:
            if forward <= 0.0:
                return "idle"
            self.injection_started_at = now
        if now - self.injection_started_at > 6.0:
            return "failed"
        if self.injection is not None:
            if not self.injection.done():
                return "wait"
            try:
                result = self.injection.result()
            except Exception as error:
                self.get_logger().error(f"Demonstration crate service failed: {error}")
                return "failed"
            if not result or not result.success:
                return "failed"
            self.obstacle_placed = True
            self.get_logger().info("Temporary crate placed on the original route.")
            return "done"
        if not self.obstacle_service.service_is_ready():
            return "wait"
        request = SetEntityPose.Request()
        request.entity.name = "temporary_crate"
        request.entity.type = Entity.MODEL
        request.pose.position = Point(x=1.24, y=0.0, z=0.35)
        request.pose.orientation.w = 1.0
        self.injection = self.obstacle_service.call_async(request)
        return "wait"

    def path_message(self, points):
        message = RosPath()
        message.header.frame_id = "world"
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position = Point(x=x, y=y, z=0.04)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        return message

    def publish_markers(self):
        markers = MarkerArray()
        for index, box in enumerate(self.patrol.mission.boxes):
            marker = Marker()
            marker.header.frame_id = "world"
            marker.ns = "equipment"
            marker.id = index
            marker.type = Marker.CUBE
            marker.pose.position = Point(x=(box.x_min + box.x_max) / 2,
                                         y=(box.y_min + box.y_max) / 2, z=0.02)
            marker.pose.orientation.w = 1.0
            marker.scale.x, marker.scale.y = box.x_max - box.x_min, box.y_max - box.y_min
            marker.scale.z = 0.04
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.3, 0.4, 0.55, 0.95
            markers.markers.append(marker)
        for index, station in enumerate(self.patrol.mission.stations, 1):
            marker = Marker()
            marker.header.frame_id = "world"
            marker.ns = "stations"
            marker.id = index
            marker.type = Marker.TEXT_VIEW_FACING
            marker.pose.position = Point(x=station.point[0], y=station.point[1], z=0.25)
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.18
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.4, 0.9, 1.0, 1.0
            marker.text = f"{index}  {station.name}"
            markers.markers.append(marker)
        self.stations_pub.publish(markers)

    def write_status(self, state):
        data = {
            "status": state,
            "reason": self.patrol.reason,
            "stations_total": len(self.patrol.mission.stations),
            "visited": self.patrol.visits,
            "replans": self.patrol.replans,
            "demo_obstacle_placed": self.obstacle_placed,
            "plan_events": self.plan_events,
            "trail_xy": self.trail,
            "occupied_cells": sorted(self.patrol.planner.point(cell)
                                     for cell in self.patrol.planner.observations),
            "elapsed_sec": round(time.monotonic() - self.started_at, 2),
        }
        payload = json.dumps(data, ensure_ascii=False, indent=2)
        staging = self.report_path.with_suffix(self.report_path.suffix + ".tmp")
        staging.write_text(payload + "\n", encoding="utf-8")
        staging.replace(self.report_path)
        if rclpy.ok():
            self.status_pub.publish(String(data=payload))


def main():
    rclpy.init()
    node = None
    try:
        node = Go2PatrolNode()
        # Leave the executor before shutting down. Calling try_shutdown from
        # tick can block while the executor waits for that same callback.
        while rclpy.ok():
            rclpy.spin_once(node)
            if node.exit_on_finish and node.patrol.state in ("complete", "failed"):
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        if node is not None and node.patrol.state not in ("complete", "failed"):
            node.write_status("cancelled")
    except (ValueError, OSError) as error:
        rclpy.logging.get_logger("go2_patrol").error(str(error))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
