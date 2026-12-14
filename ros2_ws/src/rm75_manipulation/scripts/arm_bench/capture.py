"""Live RGB-D + robot state cache for recording and learned policies."""
import time
import numpy as np
from arm_bench.constants import ARM_JOINTS, GRIPPER_JOINTS
from arm_bench.grippers import PROFILES
from arm_bench.rgbd import depth_metres, stamp_seconds, valid_frame_set

class ObservationCache:
    def __init__(self, node, gripper_profile='parallel_85'):
        from cv_bridge import CvBridge
        from control_msgs.msg import JointTrajectoryControllerState
        from sensor_msgs.msg import Image, CameraInfo, JointState
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.tool = node, PROFILES[gripper_profile]
        self.bridge = CvBridge()
        self.color = self.depth = self.info = self.joints = None
        self.arm = self.gripper = None
        self.subscriptions = []
        for msg_type, topic, attr in [
            (Image,'/arm/camera/image','color'),
            (Image,'/arm/camera/depth_image','depth'),
            (CameraInfo,'/arm/camera/camera_info','info'),
            (JointState,'/joint_states','joints'),
            (JointTrajectoryControllerState,'/rm_group_controller/controller_state','arm'),
            (JointTrajectoryControllerState,'/gripper_controller/controller_state','gripper')]:
            self.subscriptions.append(node.create_subscription(
                msg_type, topic, lambda msg, name=attr: setattr(self, name, msg), qos_profile_sensor_data))

    def sample(self, commands=False):
        messages = [self.color,self.depth,self.info,self.joints]
        if commands: messages += [self.arm,self.gripper]
        if any(m is None for m in messages): return None
        if (self.info.height != self.color.height or self.info.width != self.color.width): return None
        stamps = [stamp_seconds(m.header.stamp) for m in messages]
        now = self.node.get_clock().now().nanoseconds*1e-9
        if not valid_frame_set((self.color.height,self.color.width),
                               (self.depth.height,self.depth.width),self.info.k,stamps,now,max_skew=.15):
            return None
        positions = dict(zip(self.joints.name,self.joints.position))
        if any(j not in positions for j in ARM_JOINTS+GRIPPER_JOINTS): return None
        try:
            q=(positions[GRIPPER_JOINTS[0]]+positions[GRIPPER_JOINTS[1]])/2
            state=[positions[j] for j in ARM_JOINTS]+[self.tool.aperture(q)]
            depth=depth_metres(self.bridge.imgmsg_to_cv2(self.depth,'passthrough'),self.depth.encoding)
            rgb=self.bridge.imgmsg_to_cv2(self.color,'rgb8')
            action=None
            if commands:
                arm=dict(zip(self.arm.joint_names,self.arm.desired.positions))
                grip=dict(zip(self.gripper.joint_names,self.gripper.desired.positions))
                action=[arm[j] for j in ARM_JOINTS]+[self.tool.aperture(sum(grip[j] for j in GRIPPER_JOINTS)/2)]
            if not np.isfinite(state).all() or (commands and not np.isfinite(action).all()): return None
        except (ValueError,KeyError): return None
        return stamp_seconds(self.color.header.stamp), rgb, depth, state, action

    def wait(self, timeout=5., commands=False):
        import rclpy
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=.05)
            sample=self.sample(commands)
            if sample is not None: return sample
        raise TimeoutError('synchronized RGB-D, joint states or controller commands unavailable')
