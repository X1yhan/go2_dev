"""Mount the RM75 on Go2 and chain the additional controller spawners."""
import os
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression

from go2_control.simulator import gazebo_launch
from rm75_control.joints import ARM_JOINTS, GRIPPER_JOINTS
from rm75_description.assets import arm_root_default, gripper_share_default, realsense_share_default
from robot_sim_common.launch_helpers import arg, spawner, truthy

ARM_DEFAULT_VARIANT = 'rm_75'
DEFAULT_CAMERA = 'd435i'
DEFAULT_GRIPPER = 'ag95'


def _mount(context, pkg_share, urdf, config):
    gripper_joints = []
    if not truthy(context, 'arm'):
        return urdf, [], config

    arm_root = arg(context, 'arm_root')
    variant = arg(context, 'arm_variant')
    builder = os.path.join(
        get_package_prefix('rm75_description'), 'lib',
        'rm75_description', 'build_arm_model.py')
    command = [
        sys.executable, builder,
        '--go2-urdf', os.path.join(pkg_share, 'urdf',
                                   'go2_description.urdf'),
        '--arm-urdf', os.path.join(arm_root, 'rm_description', 'urdf',
                                   variant + '.urdf'),
        '--go2-share', pkg_share,
        '--arm-share', os.path.join(arm_root, 'rm_description'),
        '--plate-xyz', arg(context, 'plate_xyz'),
        '--arm-xyz', arg(context, 'arm_xyz'),
        '--arm-rpy', arg(context, 'arm_rpy'),
        '--tool-xyz', arg(context, 'tool_xyz'),
        '--tool-rpy', arg(context, 'tool_rpy'),
        '--camera', arg(context, 'camera'),
        '--camera-xyz', arg(context, 'camera_xyz'),
        '--camera-rpy', arg(context, 'camera_rpy'),
        '--gripper', arg(context, 'gripper'),
        '--gripper-xyz', arg(context, 'gripper_xyz'),
        '--gripper-rpy', arg(context, 'gripper_rpy'),
    ]
    realsense_share = arg(context, 'realsense_share')
    if realsense_share:
        command += ['--realsense-share', realsense_share]
    gripper_share = arg(context, 'gripper_share')
    if gripper_share:
        command += ['--gripper-share', gripper_share]
    if arg(context, 'gripper') != 'none':
        command += ['--gripper-simple']
        gripper_joints = GRIPPER_JOINTS
    result = subprocess.run(command, capture_output=True, text=True,
                            check=True)
    urdf = result.stdout
    config = os.path.join(get_package_share_directory('mobile_manipulation'),
                          'config', 'go2_arm_controllers.yaml')
    return urdf, ARM_JOINTS + gripper_joints, config


def _controllers(spawner_jgpc):
    arm = LaunchConfiguration('arm')
    spawner_arm = spawner('rm_group_controller', IfCondition(arm))
    spawner_gripper = spawner(
        'gripper_controller',
        condition=IfCondition(PythonExpression([
            "'", arm, "'.lower() in ('1','true','yes','on') and '",
            LaunchConfiguration('gripper'), "' != 'none'"])),
    )

    return [
        RegisterEventHandler(
            OnProcessExit(target_action=spawner_jgpc,
                          on_exit=[spawner_arm]),
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawner_arm,
                          on_exit=[spawner_gripper]),
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile_manipulation')
    arguments = [
        DeclareLaunchArgument('arm', default_value='true',
                              description='Mount the RM75 arm on the back'),
        DeclareLaunchArgument(
            'arm_root',
            default_value=arm_root_default(pkg_share),
            description='ros2_rm_robot repo path'),
        DeclareLaunchArgument('arm_variant', default_value=ARM_DEFAULT_VARIANT,
                              description='rm_75 | rm_75_6f | rm_75_6fb'),
        DeclareLaunchArgument('plate_xyz', default_value='0 0 0.065',
                              description='Payload plate position in base'),
        DeclareLaunchArgument('arm_xyz', default_value='0 0 0'),
        DeclareLaunchArgument('arm_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('tool_xyz', default_value='0 0 0',
                              description='gripper flange frame tool0'),
        DeclareLaunchArgument('tool_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('camera', default_value=DEFAULT_CAMERA,
                              description='none | d435i | d435 | d415 ...'),
        DeclareLaunchArgument('camera_xyz', default_value='0 0.06 -0.02',
                              description='camera bracket in Link7 frame'),
        DeclareLaunchArgument('camera_rpy', default_value='0 -1.5708 0'),
        DeclareLaunchArgument('realsense_share',
                              default_value=realsense_share_default()),
        DeclareLaunchArgument('gripper', default_value=DEFAULT_GRIPPER,
                              description='none | ag95 | ag145'),
        DeclareLaunchArgument('gripper_xyz', default_value='0 0 0'),
        DeclareLaunchArgument('gripper_rpy', default_value='0 -1.5708 0'),
        DeclareLaunchArgument('gripper_share',
                              default_value=gripper_share_default(pkg_share)),
    ]
    return gazebo_launch(mount=_mount, arguments=arguments, controller_actions=_controllers)
