"""The arm_bench_visual_grasp node: parameters, scan, pick, place.

This is the composition root.  It declares the ROS interface (topics,
actions, parameters) and runs the task as a linear script; the work itself
lives in the layered modules:

    vision.py   camera + TF       -> base_link points
    scene.py    fused observations
    world.py    collision scene
    skills.py   motion verbs

The node name, every topic name and every parameter name are unchanged
from the single-file version, so `start_arm_bench.sh`, the language shell
and Robot Studio keep working untouched.
"""
import math
import sys
import time

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker

from arm_bench import geometry, world
from arm_bench.execution import StageFailure, checked, validate_drop, carry_height
from arm_bench.grippers import PROFILES
from arm_bench.constants import GRIPPER_JOINTS
from arm_bench.objects import DEFAULT_PLACE_XY, OBJECTS, held_width
from arm_bench.scene import SCAN_RANK, SceneModel
from arm_bench.skills import ArmSkills
from arm_bench.vision import VisionFrontend
from arm_bench.palette import HSV_RANGES

COLOR_TOPIC = '/arm/camera/image'
DEPTH_TOPIC = '/arm/camera/depth_image'
INFO_TOPIC = '/arm/camera/camera_info'
JOINT_STATE_TOPIC = '/joint_states'
DEBUG_IMAGE_TOPIC = '/arm/visual_grasp/debug_image'
MARKER_TOPIC = '/arm/visual_grasp/marker'

DEFAULT_OBSERVE = (0.20, 0.0, 0.44)
ABOVE_Z = 0.38
PLACE_AREA_LOOK = (0.24, 0.20, 0.34)
# Scan viewpoints tried in order when an object is missing from the
# default observation pose.
LOOK_POSES = [
    (0.34, 0.16, 0.33),
    (0.34, -0.16, 0.33),
    (0.24, 0.20, 0.34),
    (0.24, -0.20, 0.34),
    (0.16, 0.00, 0.36),
]
LOOK_POSES_2 = [
    (0.30, 0.08, 0.32),
    (0.30, -0.08, 0.32),
    (0.20, 0.12, 0.35),
    (0.20, -0.12, 0.35),
]

# Tolerances on the post-place visual check.
PLACE_TOL_Z = 0.025
PLACE_TOL_XY = 0.035




class VisualGrasp(Node):

    def __init__(self, parameter_overrides=None):
        super().__init__(
            'arm_bench_visual_grasp',
            parameter_overrides=[Parameter('use_sim_time', value=True)] + list(parameter_overrides or []))
        self.declare_parameter('target_class', 'blue_cube')
        self.declare_parameter('gripper_profile', 'parallel_85')
        self.declare_parameter('use_table_prior', True)
        self.declare_parameter('simulation_attach', True)
        self.declare_parameter('detections_topic', '/arm/vision/detections')
        self.declare_parameter('ball_radius', 0.035)
        self.declare_parameter('grip_offset', -1.0)
        self.declare_parameter('pre_offset', 0.06)
        self.declare_parameter('lift_offset', 0.18)
        self.declare_parameter('open', 0.06)
        # Open the gripper as soon as the node starts, so the
        # bench is never left looking shut before the first move.
        self.declare_parameter('open_on_start', True)
        self.declare_parameter('close', -1.0)
        self.declare_parameter('detect_only', False)
        self.declare_parameter('place_class', '')
        self.declare_parameter('place_mode', 'on_top')
        self.declare_parameter('place_offset', 0.05)
        self.declare_parameter('place_clearance', 0.0)
        # "x y" in base_link, on the table surface (z = 0 in base frame).
        # Used by place_mode=on_table; empty means DEFAULT_PLACE_XY.
        self.declare_parameter('place_xy', '')
        self.declare_parameter('scan_only', False)

        self.target_class = str(self.get_parameter('target_class').value)
        if self.target_class not in OBJECTS:
            raise RuntimeError(
                'unknown target_class "%s", choose one of %s' %
                (self.target_class, ', '.join(OBJECTS)))
        # Copy, so a -p ball_radius does not leak into the shared table.
        self.cfg = dict(OBJECTS[self.target_class])
        if self.cfg['shape'] == 'sphere':
            self.cfg['radius'] = float(
                self.get_parameter('ball_radius').value)

        grip_param = float(self.get_parameter('grip_offset').value)
        self.grip_offset = grip_param if grip_param >= 0.0 \
            else self.cfg['grip_offset']
        self.pre_offset = float(self.get_parameter('pre_offset').value)
        self.lift_offset = float(self.get_parameter('lift_offset').value)
        open_param = float(self.get_parameter('open').value)
        self.open_q = open_param if open_param >= 0.0 \
            else self.cfg['open']
        close_param = float(self.get_parameter('close').value)
        self.close_q = close_param if close_param >= 0.0 \
            else self.cfg['close']
        self.detect_only = bool(self.get_parameter('detect_only').value)
        self.scan_only = bool(self.get_parameter('scan_only').value)
        self.place_class = str(self.get_parameter('place_class').value)
        self.place_mode = str(self.get_parameter('place_mode').value)
        self.place_offset = float(self.get_parameter('place_offset').value)
        self.place_clearance = float(
            self.get_parameter('place_clearance').value)
        xy_text = str(self.get_parameter('place_xy').value).replace(',', ' ')
        if xy_text.strip():
            parts = xy_text.split()
            if len(parts) != 2:
                raise RuntimeError('place_xy needs "x y", got "%s"' % xy_text)
            self.place_xy = (float(parts[0]), float(parts[1]))
        else:
            self.place_xy = DEFAULT_PLACE_XY
        if self.place_mode not in ('on_top', 'beside', 'on_table'):
            raise RuntimeError(
                'place_mode must be on_top, beside or on_table')
        self.place_cfg = None
        if self.place_class:
            if self.place_class not in OBJECTS:
                raise RuntimeError(
                    'unknown place_class "%s"' % self.place_class)
            if self.place_class == self.target_class:
                raise RuntimeError('place_class must differ from target_class')
            if self.place_mode == 'on_table':
                raise RuntimeError(
                    'place_mode=on_table does not take a place_class')
            self.place_cfg = dict(OBJECTS[self.place_class])

        self.tool = PROFILES[str(self.get_parameter('gripper_profile').value)]
        self.open_q = min(self.open_q, self.tool.travel)
        self.close_q = min(self.close_q, self.tool.travel)
        self.failure = ''
        self.failure_code = 'execution_failed'
        self.held_object = ''
        self.verified_point = None
        self.placement_goal = None
        self.external_obstacles = {}
        self.requested_center = None
        self.joint_positions = {}
        self._trace_fingers = False
        self._finger_trace = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.debug_pub = self.create_publisher(Image, DEBUG_IMAGE_TOPIC, 10)
        self.marker_pub = self.create_publisher(Marker, MARKER_TOPIC, 10)
        self.vision = VisionFrontend(
            self, self.tf_buffer, HSV_RANGES,
            debug_publisher=self.debug_pub, marker_publisher=self.marker_pub)
        self.scene = SceneModel()
        self.skills = ArmSkills(self, self.tf_buffer, self.joint_positions,
                                open_q=self.open_q)
        self.scene_client = world.SceneClient(self)

        # Gazebo publishes reliable RGB-D. Keep best-effort compatibility for
        # independent sensors, and bound the queue to avoid stale captures.
        reliable = self.declare_parameter('reliable_rgbd', False).value
        image_qos = 2 if reliable else qos_profile_sensor_data
        self.create_subscription(
            Image, COLOR_TOPIC, self.vision.on_color, image_qos)
        self.create_subscription(
            Image, DEPTH_TOPIC, self.vision.on_depth, image_qos)
        self.create_subscription(
            CameraInfo, INFO_TOPIC, self.vision.on_info,
            qos_profile_sensor_data)
        self.create_subscription(
            Detection2DArray, self.get_parameter('detections_topic').value,
            self.vision.on_detections, 10)
        self.create_subscription(
            JointState, JOINT_STATE_TOPIC, self.on_joint_state, 10)

        self.get_logger().info(
            'target_class=%s (model %s, %s)' %
            (self.target_class, self.cfg['model'], self.cfg['shape']))

    # -- plumbing --------------------------------------------------------
    def on_joint_state(self, msg):
        self.joint_positions.update(dict(zip(msg.name, msg.position)))
        if self._trace_fingers:
            self._finger_trace.append((
                time.time(),
                *[self.joint_positions.get(joint, -1.0)
                  for joint in GRIPPER_JOINTS]))

    def _step(self, message):
        self.get_logger().info('[STEP] %s' % message)

    def _settle(self, seconds):
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    # -- collision scene -------------------------------------------------
    def set_scene(self):
        """Table plus every object the scan has located."""
        objects = [world.table_object()]
        for label, cfg in OBJECTS.items():
            center = self.scene.seen.get(label)
            if center is None:
                continue
            objects.append(world.collision_object(
                cfg['model'], cfg['shape'], cfg['dims'], world.pose(center)))
        for label, center in self.external_obstacles.items():
            if label in OBJECTS and label not in self.scene.seen:
                cfg = OBJECTS[label]
                objects.append(world.collision_object(label, cfg['shape'], cfg['dims'], world.pose(center)))
        return self.scene_client.apply(world.diff_scene(objects),
                                       timeout=5.0, wait=10.0)

    def clear_scene(self):
        existing = self.scene_client.world_ids()
        if existing is None:
            return False
        managed = {cfg['model'] for cfg in OBJECTS.values()} | {world.TABLE_ID}
        removals = [world.removal(name) for name in sorted(managed & existing)]
        return not removals or self.scene_client.apply(
            world.diff_scene(removals), timeout=3.0, wait=5.0)

    # -- scanning --------------------------------------------------------
    def _scan_pass(self, poses, first_pass=False, required=None):
        for index, pose in enumerate(poses):
            if not self.skills.move_to(pose):
                self.get_logger().warn('scan pose %s unreachable' % (pose,))
                continue
            if not self.vision.fresh():
                self.get_logger().warn('no fresh camera frame at %s'
                                       % (pose,))
                continue
            found = self.vision.detect_all(table_prior=bool(self.get_parameter('use_table_prior').value))
            rank = index if first_pass else SCAN_RANK
            for label, result in found.items():
                point = result[0]
                self.scene.add(label, point, result[2], rank)
                if pose == DEFAULT_OBSERVE:
                    self.scene.set_reference(label, point)
            self.scene.fuse()
            if found:
                checked(self.set_scene(), 'scene_failed', 'could not update collision scene')
            self.get_logger().info(
                'scan pose %s: %s' %
                (pose, ','.join(sorted(found)) if found else 'none'))
            enough = self.scene.known(required) if required is not None else bool(found)
            if enough:
                break

    def _capture_current(self):
        if not self.vision.fresh():
            return {}
        found = self.vision.detect_all(table_prior=bool(self.get_parameter('use_table_prior').value))
        for label, result in found.items():
            point = result[0]
            self.scene.add(label, point, result[2], 0)
            self.scene.set_reference(label, point)
        self.scene.fuse()
        if found:
            checked(self.set_scene(), 'scene_failed', 'could not update collision scene')
        return found

    def scan_scene(self, required=None):
        # Lazy scan: look at the default observation first.  Only move to
        # the other viewpoints when a required object is missing.
        self.get_logger().info('looking at default observation ...')
        if self.skills.move_to(DEFAULT_OBSERVE):
            found = self._capture_current()
            if not found:
                found = self._capture_current()
            self.get_logger().info(
                'default view: %s' %
                (','.join(sorted(found)) if found else 'none'))
            if required is None:
                if found:
                    return True
            elif self.scene.known(required):
                if (not (self.scan_only or self.detect_only) and
                        self.place_mode == 'beside'):
                    self.get_logger().info(
                        'checking place area for nearby obstacles ...')
                    self._scan_pass([PLACE_AREA_LOOK], first_pass=True)
                return True
        else:
            self.get_logger().warn(
                'default observation unreachable; looking around')
        self.get_logger().info(
            'required object(s) missing at default, looking around ...')
        self._scan_pass(LOOK_POSES, first_pass=True, required=required)
        missing = [label for label in (required or [])
                   if label not in self.scene.seen]
        if missing:
            self.get_logger().warn(
                'not found yet: %s; looking again' % ','.join(missing))
            self._scan_pass(LOOK_POSES_2, required=required)
        missing = [label for label in (required or [])
                   if label not in self.scene.seen]
        if missing:
            self.get_logger().error(
                'objects not in view after scanning: %s' %
                ','.join(missing))
            return False
        return True

    # -- placing ---------------------------------------------------------
    def placement_geometry(self):
        """Validate a destination before the gripper touches the source."""
        if self.place_mode == 'on_table':
            x, y = self.place_xy
            release_z, expected_z = geometry.place_beside(self.cfg, self.grip_offset, self.place_clearance)
            desc = 'table spot'
        else:
            center = self.scene.best(self.place_class)
            checked(center is not None, 'support_missing', 'place target not in vision scan')
            if self.place_mode == 'on_top':
                checked(self.place_cfg['shape'] == 'box', 'invalid_support', 'on_top needs a box target')
                checked(all(self.cfg['dims'][i] <= self.place_cfg['dims'][i] for i in (0,1)),
                        'invalid_support', 'held object does not fit on support')
                x, y = center[:2]
                release_z, expected_z = geometry.place_on_top(center, self.cfg, self.place_cfg,
                                                              self.grip_offset, self.place_clearance)
                desc = self.place_class + ' top'
            else:
                spot = geometry.free_beside_spot(center, self.scene.seen, self.cfg, self.place_cfg,
                                                self.place_class, self.target_class, self.place_offset)
                checked(spot is not None, 'no_free_space', 'no free space beside target')
                (x,y), _, _ = spot
                release_z, expected_z = geometry.place_beside(self.cfg, self.grip_offset, self.place_clearance)
                desc = self.place_class + ' beside'
        if self.requested_center is not None:
            checked(math.hypot(x-self.requested_center[0], y-self.requested_center[1]) <= .025
                    and abs(expected_z-self.requested_center[2]) <= .025,
                    'destination_changed', 'observed support differs from planned center by more than 2.5 cm')
        validate_drop((x,y,expected_z), self.target_class,
                      self.place_class if self.place_mode == 'on_top' else '',
                      {**self.external_obstacles, **self.scene.seen})
        carry_height(release_z, list(self.scene.seen.values()) + list(self.external_obstacles.values()), self.grip_offset)
        return x, y, release_z, expected_z, desc

    def place_object(self):
        return self._carry_and_release(*self.placement_geometry())

    def _carry_and_release(self, x, y, release_z, expected_z, desc):
        validate_drop((x, y, expected_z), self.target_class,
                      self.place_class if self.place_mode == 'on_top' else '',
                      {**self.external_obstacles, **self.scene.seen})
        release = (x, y, release_z)
        safe_z = carry_height(release_z, list(self.scene.seen.values()) + list(self.external_obstacles.values()), self.grip_offset)
        above = (x, y, safe_z)
        self._step('搬运到放置点上方 %s' % (above,))
        self.get_logger().info('moving above place %s' % (above,))
        self._finger_trace.clear()
        self._trace_fingers = True
        try:
            above_ok = self.skills.move_to(above)
        finally:
            self._trace_fingers = False
        if self._finger_trace:
            f1 = [sample[1] for sample in self._finger_trace]
            f2 = [sample[2] for sample in self._finger_trace]
            self._step('搬运中手指: f1=%.4f..%.4f, f2=%.4f..%.4f' %
                       (min(f1), max(f1), min(f2), max(f2)))
        if not above_ok:
            self.get_logger().error('above-place move failed')
            return False, 'above-place move failed'
        checked(self.skills.wait_tcp(above, timeout=8.0, tol=0.02), 'settle_failed', 'above-place pose not reached')
        self._step('已到达放置点上方')
        self.get_logger().info(
            'placing %s -> %s at base (%.3f, %.3f, %.3f)' %
            (self.target_class, desc, x, y, release_z))
        ok, fraction = self.skills.cartesian([release])
        if not ok:
            self.get_logger().warn(
                'release Cartesian %.2f, trying collision-checked MoveIt plan' % fraction)
            ok = self.skills.move_to(release)
        if not ok or not self.skills.wait_tcp(release, timeout=10.0,
                                              tol=0.015):
            self.get_logger().error(
                'arm did not reach place pose; object still held')
            return False, 'arm did not reach place pose'

        width = held_width(self.cfg)
        open_q = self.tool.joint_position(min(self.tool.maximum_gap, width + .012))
        self._step('夹爪释放 (q=%.3f, 宽度 %.3f)' % (open_q, width))
        self.get_logger().info(
            'opening gripper to release (q=%.3f, width %.3f)'
            % (open_q, width))
        checked(self.skills.grip_to(open_q), 'gripper_failed', 'failed to open gripper for release')
        if bool(self.get_parameter('simulation_attach').value):
            checked(self.skills.detach('detach', self.cfg['model']), 'detach_failed', 'simulation detach command failed')
        checked(self.scene_client.apply(world.attachment(self.cfg, self.grip_offset, remove=True)), 'scene_failed', 'failed to remove held collision object')
        self.held_object = ''
        if bool(self.get_parameter('simulation_attach').value):
            self._step('%s detach' % self.cfg['model'])
        time.sleep(0.8)

        lift = (x, y, safe_z)
        # Clear the workpiece without yawing the fingers against it. A
        # collision-checked free-space plan is only safe above this height.
        clearance = (x, y, min(safe_z, release_z + .06))
        lifted, fraction = self.skills.cartesian([clearance], keep_orientation=True)
        checked(lifted and self.skills.wait_tcp(clearance, timeout=5.0, tol=.015),
                'retreat_failed', 'vertical clearance after release failed (%.2f)' % fraction)
        if clearance != lift:
            lifted, fraction = self.skills.cartesian([lift], keep_orientation=True)
            if not lifted:
                checked(self.skills.move_to(lift), 'retreat_failed', 'failed to retreat above the workpiece')
        checked(self.skills.wait_tcp(lift, timeout=8.0, tol=0.02), 'settle_failed', 'retreat pose not reached')
        time.sleep(1.0)

        self.placement_goal = (x, y, expected_z)
        placed = None
        if self.vision.fresh():
            placed = self.vision.detect_label(self.target_class, table_prior=False, publish_debug=True)
        if placed is None:
            self.get_logger().warn(
                'placed object not visible here, moving to verify pose')
            if self.skills.move_to(DEFAULT_OBSERVE) and self.vision.fresh():
                placed = self.vision.detect_label(self.target_class,
                                                 table_prior=False)
        if placed is None:
            self.get_logger().error(
                'PLACE unverified: %s not visible after release'
                % self.target_class)
            return False, 'not visible after release'
        point = placed[0]
        error_z = abs(point[2] - expected_z)
        error_xy = math.hypot(point[0] - x, point[1] - y)
        success = error_z < PLACE_TOL_Z and error_xy < PLACE_TOL_XY
        self._step('放置视觉复检: %s, base=(%.3f, %.3f, %.3f), '
                   'expected_z=%.3f' % (self.target_class, point[0],
                                        point[1], point[2], expected_z))
        self.get_logger().info(
            'PLACE %s %s -> %s: visual base (%.3f, %.3f, %.3f), '
            'expected z=%.3f, err_xy=%.3f' %
            ('SUCCESS' if success else 'FAILED', self.target_class,
             self.place_class or 'table', point[0], point[1], point[2],
             expected_z, error_xy))
        if success:
            self.verified_point = point
        return success, 'ok' if success else 'visual check failed'

    # -- the task --------------------------------------------------------
    def run(self):
        try:
            return self._run()
        except (StageFailure, ValueError) as exc:
            self.failure = str(exc)
            self.failure_code = getattr(exc, 'code', 'invalid_geometry')
            self.get_logger().error(self.failure)
            return 1

    def _run(self):
        if not self.skills.move.wait_for_server(timeout_sec=30):
            self.get_logger().error('/move_action not available, start '
                                    'arm_moveit.launch.py first')
            return 1
        if not self.skills.grip.wait_for_server(timeout_sec=10):
            self.get_logger().error('gripper action not available')
            return 1

        # The DetachableJoint in the SDF welds the target to the flange as
        # soon as the model is created, keeping whatever offset it had at
        # t=0 (the target is still sitting on the table).  Release it now,
        # before the arm moves, so it stays put instead of being dragged.
        if bool(self.get_parameter('simulation_attach').value):
            for cfg in OBJECTS.values():
                checked(self.skills.detach('detach', cfg['model']), 'detach_failed', 'could not initialize simulation detach')

        if bool(self.get_parameter('open_on_start').value):
            self.get_logger().info('opening gripper (q=%.3f)' % self.open_q)
            checked(self.skills.grip_to(self.open_q), 'gripper_failed', 'initial open failed')

        checked(self.clear_scene(), 'scene_failed', 'could not clear old collision scene')
        checked(self.set_scene(), 'scene_failed', 'could not load table collision box')

        required = [self.target_class]
        if self.place_class and self.place_mode != 'on_table':
            required.append(self.place_class)
        scan_required = None if (self.scan_only or self.detect_only) \
            else required
        checked(self.scan_scene(scan_required), 'scan_failed',
                'required objects not located: %s; visible: %s' %
                (','.join(required), ','.join(self.scene.labels()) or 'none'))

        if self.scan_only or self.detect_only:
            for name in self.scene.labels():
                point = self.scene.best(name)
                self.get_logger().info(
                    'VISIBLE %s base=(%.3f, %.3f, %.3f)' %
                    (name, point[0], point[1], point[2]))
            return 0

        target = self.scene.best(self.target_class)
        if target is None:
            self.get_logger().error(
                'target %s vanished from the scene model'
                % self.target_class)
            return 1
        self._step('观察位扫描完成, 可见物体: %s' % ','.join(self.scene.labels()))
        self.get_logger().info(
            'TARGET %s (camera) base=(%.3f, %.3f, %.3f)' %
            (self.target_class, target[0], target[1], target[2]))
        if self.place_class:
            drop = self.scene.best(self.place_class)
            if drop is None:
                self.get_logger().error(
                    'place target %s is not in the vision scan'
                    % self.place_class)
                return 1
            self.get_logger().info(
                'PLACE TARGET %s (camera) base=(%.3f, %.3f, %.3f)' %
                (self.place_class, drop[0], drop[1], drop[2]))

        if self.place_class or self.place_mode == 'on_table':
            self.placement_geometry()
        self._step('夹爪打开 (q=%.3f)' % self.open_q)
        self.get_logger().info('opening gripper')
        checked(self.skills.grip_to(self.open_q), 'gripper_failed', 'pre-grasp open failed')
        pre, grasp = geometry.grasp_pose(target, self.cfg, self.grip_offset,
                                         self.pre_offset)
        lift = (target[0], target[1], carry_height(target[2] + self.grip_offset, list(self.scene.seen.values()) + list(self.external_obstacles.values()), self.grip_offset))

        # From the observation pose go straight down to the pre-grasp with
        # one Cartesian move (the target is already removed), then pause and
        # do the short vertical descent.  Avoid a long free-space MoveIt plan
        # that circles around the target.
        checked(self.scene_client.apply(world.diff_scene([world.removal(self.cfg['model'])])),
                'scene_failed', 'could not remove observed grasp target from collision scene')
        self.get_logger().info('moving to pre-grasp %s' % (pre,))
        ok, fraction = self.skills.cartesian([pre])
        if not ok:
            self.get_logger().warn(
                'Cartesian pre-grasp %.2f, fallback MoveIt' % fraction)
            if not self.skills.move_to(pre):
                self.get_logger().error('pre-grasp move failed')
                return 1
        if not self.skills.wait_tcp(pre, timeout=3.0, tol=0.02):
            checked(self.skills.move_to(pre) and self.skills.wait_tcp(pre, timeout=5.0, tol=0.02),
                    'settle_failed', 'pre-grasp pose not reached')
        self._step('到达 pre-grasp (%.3f, %.3f, %.3f)' % pre)

        self.get_logger().info('descending to %s' % (grasp,))
        ok, fraction = self.skills.cartesian([grasp])
        if not ok or not self.skills.wait_tcp(grasp, timeout=5.0, tol=0.015):
            self.get_logger().warn(
                'Cartesian grasp did not settle (fraction %.2f). Replanning from pre-grasp.' % fraction)
            checked(self.skills.move_to(pre) and self.skills.wait_tcp(pre, timeout=5.0, tol=.02),
                    'settle_failed', 'failed to return to pre-grasp before retry')
            checked(self.skills.move_to(grasp) and self.skills.wait_tcp(grasp, timeout=5.0, tol=.015),
                    'settle_failed', 'grasp pose not reached after collision-checked retry')
        self._step('到达抓取位 (%.3f, %.3f, %.3f)' % grasp)

        self.skills.log_geometry('at grasp')
        self._step('夹爪闭合 (q=%.3f)' % self.close_q)
        self.get_logger().info('closing gripper')
        checked(self.skills.grip_to(self.close_q), 'gripper_failed', 'gripper close failed')
        self._settle(0.5)
        self.skills.log_geometry('after close')
        fingers = [round(self.joint_positions.get(joint, -1.0), 4)
                   for joint in GRIPPER_JOINTS]
        self._step('抓取校验: 手指=%s (物体应夹在指间)' % fingers)
        if bool(self.get_parameter('simulation_attach').value):
            checked(self.skills.detach('attach', self.cfg['model']), 'attach_failed', 'simulation attach command failed')
            self._step('%s attach' % self.cfg['model'])
        self.held_object = self.target_class
        checked(self.scene_client.apply(world.attachment(self.cfg, self.grip_offset)), 'scene_failed', 'could not attach held collision object')

        self.get_logger().info('lifting to %s' % (lift,))
        ok, fraction = self.skills.cartesian([lift])
        if not ok:
            self.get_logger().warn('Cartesian lift %.2f, fallback MoveIt'
                                   % fraction)
            ok = self.skills.move_to(lift)
        if not ok:
            self.get_logger().error('lift failed')
            return 1
        checked(self.skills.wait_tcp(lift, timeout=10.0, tol=0.02), 'settle_failed', 'lift pose not reached')
        self._settle(0.5)
        fingers = [round(self.joint_positions.get(joint, -1.0), 4)
                   for joint in GRIPPER_JOINTS]
        self._step('已抬起 (%.3f, %.3f, %.3f), 手指=%s'
                   % (lift + (fingers,)))
        if not self.place_class and self.place_mode != 'on_table':
            return 0
        placed, reason = self.place_object()
        self.failure = '' if placed else reason
        self.failure_code = 'ok' if placed else 'place_failed'
        return 0 if placed else 1


def main():
    rclpy.init()
    node = VisualGrasp()
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
