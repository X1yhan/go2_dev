#!/usr/bin/env python3
"""Connect the waypoint follower to Gazebo odometry and the Go2 gait."""

import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from go2_navigation.config import load_waypoints
from go2_navigation.odometry import read_odometry
from go2_navigation.waypoints import WaypointFollower


class Go2FollowRoute(Node):
    def __init__(self):
        super().__init__("go2_follow_route")

    def start(self):
        route_file = self.declare_parameter("route_file", "").value
        self.follower = WaypointFollower(load_waypoints(route_file))
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            Odometry, "/model/go2/odometry", self.on_odometry, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f"Loaded {len(self.follower.waypoints)} waypoints. Waiting for Gazebo odometry."
        )

    def on_odometry(self, msg):
        sample = read_odometry(msg, time.monotonic())
        if not sample.orientation.is_finite:
            return
        self.follower.update_pose(*sample.pose, now=sample.received, stamp=sample.stamp_ns)

    def tick(self):
        previous = self.follower.index
        forward, turn = self.follower.command(time.monotonic())
        command = Twist()
        command.linear.x = forward
        command.angular.z = turn
        self.publisher.publish(command)

        if self.follower.index > previous:
            x, y, _ = self.follower.pose
            total = len(self.follower.waypoints)
            self.get_logger().info(
                f"Reached waypoint {self.follower.index}/{total} at ({x:.3f}, {y:.3f}) m."
            )
            if self.follower.complete:
                self.get_logger().info("Route complete. Go2 is holding position.")


def main():
    rclpy.init()
    node = Go2FollowRoute()
    try:
        node.start()
        rclpy.spin(node)
    except ValueError as error:
        node.get_logger().error(str(error))
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
