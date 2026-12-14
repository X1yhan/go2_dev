#!/usr/bin/env python3
"""相机 + 雷达融合定位:检测框 + 点云 + 地面平面 -> 目标 3D.

方法优先级:
  1. bbox 内雷达点(球面圆内)取中位数
  2. bbox 底边射线 x 雷达地面平面,再按目标半径补到球心(默认优先,红球场景)
  3. 单目尺寸测距兜底
输出 alpha-beta 滤波后的 base/world 系位置(go2_vision/TargetObservation).
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from go2_perception.geometry import fit_plane, rotation_matrix, tf_matrix
from go2_perception.localization import BallLocalizer
from go2_vision.msg import TargetDetection, TargetObservation
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


class TargetLocalizer(Node):
    def __init__(self):
        super().__init__('target_localizer')
        self.detections_topic = self.declare_parameter(
            'detections_topic', '/target/detections').value
        self.info_topic = self.declare_parameter(
            'camera_info_topic', '/go2/camera/camera_info').value
        self.cloud_topic = self.declare_parameter(
            'cloud_topic', '/go2/lidar/points').value
        self.odom_topic = self.declare_parameter(
            'odom_topic', '/model/go2/odometry').value
        self.base_frame = self.declare_parameter('base_frame', 'base').value
        self.camera_frame = self.declare_parameter(
            'camera_frame', 'go2/base/front_camera').value
        self.lidar_frame = self.declare_parameter(
            'lidar_frame', 'go2/base/utlidar_lidar').value
        self.target_radius = self.declare_parameter(
            'target_radius', 0.15).value
        self.prefer_ground = self.declare_parameter(
            'prefer_ground', True).value
        self.allow_clipped = self.declare_parameter(
            'allow_clipped', False).value
        self.min_points = int(self.declare_parameter('min_points', 4).value)
        self.min_depth = self.declare_parameter('min_depth', 0.3).value
        self.max_depth = self.declare_parameter('max_depth', 20.0).value
        self.max_match_dt = self.declare_parameter(
            'max_match_dt', 0.3).value
        self.alpha = self.declare_parameter('filter_alpha', 0.55).value
        self.beta = self.declare_parameter('filter_beta', 0.12).value
        self.plane_period = self.declare_parameter('plane_period', 1.0).value

        self.localizer = BallLocalizer(self.target_radius, self.min_depth, self.max_depth,
                                       self.min_points, self.prefer_ground)
        self.info = None
        self.cloud_stamp = None
        self.cloud_lidar = None
        self.odom = None
        self.odom_stamp = None
        self.plane = None
        self.plane_stamp = None
        self.t_base_cam = None
        self.t_base_lidar = None
        self.filter_pos = None
        self.filter_vel = np.zeros(3)
        self.filter_stamp = None

        self.create_subscription(CameraInfo, self.info_topic, self._on_info, 10)
        self.create_subscription(PointCloud2, self.cloud_topic,
                                 self._on_cloud, 10)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.create_subscription(TargetDetection, self.detections_topic,
                                 self._on_detection, 10)
        self.pub_base = self.create_publisher(
            TargetObservation, '/target/position', 10)
        self.pub_world = self.create_publisher(
            TargetObservation, '/target/position_world', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(1.0 / self.plane_period, self._update_plane)
        self.get_logger().info('target_localizer up')

    def _on_info(self, msg):
        self.info = msg

    def _on_odom(self, msg):
        self.odom = msg
        self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_cloud(self, msg):
        pts = point_cloud2.read_points(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        arr = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32)
        arr = arr[np.isfinite(arr).all(axis=1)]
        self.cloud_lidar = arr
        self.cloud_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _lookup(self, parent, child):
        for _ in range(50):
            try:
                return tf_matrix(self.buffer.lookup_transform(
                    parent, child, rclpy.time.Time()))
            except TransformException:
                time.sleep(0.1)
        raise RuntimeError(f'no TF {parent} -> {child}')

    def _transforms(self):
        if self.t_base_cam is None:
            self.t_base_cam = self._lookup(self.base_frame, self.camera_frame)
        if self.t_base_lidar is None:
            self.t_base_lidar = self._lookup(self.base_frame, self.lidar_frame)
        return self.t_base_cam, self.t_base_lidar

    def _update_plane(self):
        if self.cloud_lidar is None:
            return
        try:
            _, t_base_lidar = self._transforms()
        except RuntimeError:
            return
        pts = (t_base_lidar[:3, :3] @ self.cloud_lidar.T).T + t_base_lidar[:3, 3]
        pts = pts[np.abs(pts[:, 2]) < 1.0]
        if len(pts) > 4000:
            pts = pts[np.linspace(0, len(pts) - 1, 4000).astype(int)]
        plane = fit_plane(pts)
        if plane is not None and plane[2] > 200:
            self.plane = (plane[0], plane[1])
            self.plane_stamp = time.time()

    def _filter(self, meas, stamp):
        if self.filter_pos is None or self.filter_stamp is None \
                or not (0.0 < stamp - self.filter_stamp < 0.5):
            self.filter_pos = meas.copy()
            self.filter_vel = np.zeros(3)
        else:
            dt = stamp - self.filter_stamp
            pred = self.filter_pos + self.filter_vel * dt
            residual = meas - pred
            self.filter_pos = pred + self.alpha * residual
            self.filter_vel = self.filter_vel + (self.beta / dt) * residual
        self.filter_stamp = stamp

    def _publish(self, det, method, quality, stamp):
        obs = TargetObservation()
        obs.header.stamp = det.header.stamp
        obs.header.frame_id = self.base_frame
        obs.position = Point(x=float(self.filter_pos[0]),
                             y=float(self.filter_pos[1]),
                             z=float(self.filter_pos[2]))
        obs.velocity = Vector3(x=float(self.filter_vel[0]),
                               y=float(self.filter_vel[1]),
                               z=float(self.filter_vel[2]))
        obs.method = method
        obs.quality = float(quality)
        self.pub_base.publish(obs)

        if self.odom is None:
            return
        rot = rotation_matrix(self.odom.pose.pose.orientation)
        t = self.odom.pose.pose.position
        world = rot @ self.filter_pos + np.array([t.x, t.y, t.z])
        obs_w = TargetObservation(header=obs.header,
                                  position=Point(x=float(world[0]),
                                                 y=float(world[1]),
                                                 z=float(world[2])),
                                  velocity=obs.velocity,
                                  method=method,
                                  quality=float(quality))
        obs_w.header.frame_id = 'world'
        self.pub_world.publish(obs_w)

    def _on_detection(self, det):
        if self.info is None or self.cloud_lidar is None:
            return
        try:
            t_base_cam, t_base_lidar = self._transforms()
        except RuntimeError:
            return
        cloud_base = (t_base_lidar[:3, :3] @ self.cloud_lidar.T).T + t_base_lidar[:3, 3]
        plane = self.plane
        if plane is not None and time.time() - self.plane_stamp > 5.0:
            plane = None
        result = self.localizer.estimate(det, self.info, t_base_cam, cloud_base, plane)
        if result is None:
            return
        position, quality, source = result
        method = {
            "ground": TargetObservation.METHOD_LIDAR_GROUND,
            "points": TargetObservation.METHOD_LIDAR_POINTS,
            "monocular": TargetObservation.METHOD_MONOCULAR,
        }[source]
        stamp = det.header.stamp.sec + det.header.stamp.nanosec * 1e-9
        self._filter(position, stamp)
        self._publish(det, method, quality, stamp)


def main():
    rclpy.init()
    node = TargetLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
