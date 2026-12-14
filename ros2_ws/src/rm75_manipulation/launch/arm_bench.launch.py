"""Standalone RM75 arm bench.

Spawns an RM75 arm on a cube table, with a D435i RGB-D camera and a
two-finger gripper mounted on the end effector.

Usage:
    ros2 launch rm75_manipulation arm_bench.launch.py
    ros2 launch rm75_manipulation arm_bench.launch.py use_gui:=false
    ros2 launch rm75_manipulation arm_bench.launch.py camera:=none gripper:=none
"""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rm75_manipulation import bench
from rm75_description.assets import arm_root_default, gripper_share_default, realsense_share_default
from robot_sim_common.launch_helpers import arg, spawner, truthy
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

DEFAULT_ARM_VARIANT = 'rm_75'
DEFAULT_CAMERA = 'd435i'
DEFAULT_GRIPPER = 'rm75_parallel_85'
DEFAULT_WORLD_NAME = 'arm_bench'
MODEL_NAME = 'arm_bench'


def generate_launch_description():
    pkg_share = get_package_share_directory('rm75_manipulation')
    prefix = get_package_prefix('rm75_manipulation')
    builder = os.path.join(get_package_prefix('rm75_description'), 'lib', 'rm75_description',
                           'build_arm_model.py')
    default_arm_root = arm_root_default(pkg_share)

    gz_plugin_path = os.path.join(get_package_prefix('gz_ros2_control'), 'lib')
    bench_plugin_path = os.path.join(prefix, 'lib')
    plugin_paths = os.pathsep.join((bench_plugin_path, gz_plugin_path))
    gz_env = {
        name: os.pathsep.join(filter(None, (plugin_paths, os.environ.get(name))))
        for name in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', 'GZ_SIM_SYSTEM_PLUGIN_PATH')
    }

    def _robot_nodes(context):
        arm_root = arg(context, 'arm_root')
        variant = arg(context, 'arm_variant')
        camera = arg(context, 'camera')
        gripper = arg(context, 'gripper')
        profile = arg(context, 'gripper_profile')
        if gripper == DEFAULT_GRIPPER and profile == 'legacy':
            gripper = 'ag95'
        arm_share = os.path.join(arm_root, 'rm_description')
        arm_urdf = os.path.join(arm_share, 'urdf', variant + '.urdf')
        if not os.path.exists(arm_urdf):
            raise RuntimeError(f'arm urdf not found: {arm_urdf}')

        command = [
            sys.executable, builder,
            '--standalone',
            '--arm-urdf', arm_urdf,
            '--arm-share', arm_share,
            '--tool-xyz', arg(context, 'tool_xyz'),
            '--tool-rpy', arg(context, 'tool_rpy'),
            '--camera', camera,
            '--camera-xyz', arg(context, 'camera_xyz'),
            '--camera-rpy', arg(context, 'camera_rpy'),
            '--gripper', gripper,
            '--gripper-profile', profile,
            '--gripper-xyz', arg(context, 'gripper_xyz'),
            '--gripper-rpy', arg(context, 'gripper_rpy'),
        ]
        realsense_share = arg(context, 'realsense_share')
        if realsense_share:
            command += ['--realsense-share', realsense_share]
        gripper_share = arg(context, 'gripper_share')
        if gripper_share:
            command += ['--gripper-share', gripper_share]
        if gripper != 'none' and truthy(context, 'gripper_simple'):
            command += ['--gripper-simple']

        world_root = ET.parse(arg(context, 'world')).getroot()
        grasp_models = [model.get('name') for model in world_root.findall('world/model')
                        if model.get('name', '').endswith(('_cube', '_box'))]
        if gripper != 'none' and grasp_models and not os.path.isfile(
                os.path.join(bench_plugin_path, 'libarm_bench_grasp_system.so')):
            raise RuntimeError('missing bench grasp system: install libignition-gazebo6-dev and rebuild rm75_manipulation')
        result = subprocess.run(command, capture_output=True, text=True,
                                check=True)
        moveit_urdf_path = arg(context, 'moveit_urdf')
        if moveit_urdf_path:
            with open(os.path.expanduser(moveit_urdf_path), 'w') as fh:
                fh.write(bench.strip_world(result.stdout))
        urdf = bench.robot_description(
            result.stdout,
            get_package_share_directory('rm75_control'), gripper, camera,
            arg(context, 'camera_width'), arg(context, 'camera_height'),
            arg(context, 'camera_fps'), arg(context, 'camera_hfov'),
            arg(context, 'camera_clip_near'),
            arg(context, 'camera_clip_far'),
            arg(context, 'camera_visualize'), grasp_models)

        nodes = [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': urdf,
                             'use_sim_time': True}],
                output='screen',
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-world', arg(context, 'gz_world_name'),
                           '-topic', 'robot_description',
                           '-name', MODEL_NAME,
                           '-x', arg(context, 'spawn_x'),
                           '-y', arg(context, 'spawn_y'),
                           '-z', arg(context, 'spawn_z'),
                           '-Y', arg(context, 'spawn_yaw')],
                output='screen',
            ),
        ]

        if camera != 'none':
            bridge_args = [
                (f'{bench.CAMERA_TOPIC}/image@sensor_msgs/msg/Image'
                '[ignition.msgs.Image'),
                (f'{bench.CAMERA_TOPIC}/depth_image@sensor_msgs/msg/Image'
                '[ignition.msgs.Image'),
                (f'{bench.CAMERA_TOPIC}/camera_info@sensor_msgs/msg/CameraInfo'
                '[ignition.msgs.CameraInfo'),
                (f'{bench.CAMERA_TOPIC}/points@sensor_msgs/msg/PointCloud2'
                '[ignition.msgs.PointCloudPacked'),
            ]
            bridge_args += [f'/model/{model}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry'
                            for model in grasp_models]
            bridge_args += [f'/{model}/state@std_msgs/msg/String[ignition.msgs.StringMsg'
                            for model in grasp_models]
            nodes.append(TimerAction(period=2.0, actions=[
                Node(
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    arguments=bridge_args,
                    output='screen',
                ),
            ]))
            # Gazebo scopes the sensor frame by model/link/sensor.  The RGB-D
            # image uses the D435i optical convention, so attach that scoped
            # frame to the URDF depth optical frame.
            nodes.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                arguments=['--x', '0', '--y', '0', '--z', '0',
                           '--frame-id', 'camera_depth_optical_frame',
                           '--child-frame-id',
                           f'{MODEL_NAME}/Link7/arm_rgbd_camera'],
                output='screen',
            ))
        return nodes

    spawner_jsb = spawner('joint_state_broadcaster')
    spawner_arm = spawner('rm_group_controller')
    spawner_gripper = spawner(
        'gripper_controller',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('gripper'), "' != 'none'"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='Start the Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the arm/camera view'),
        DeclareLaunchArgument('view', default_value='false',
                              description='Start rqt_image_view on the wrist '
                                          'camera feed'),
        DeclareLaunchArgument('view_topic',
                              default_value=bench.CAMERA_TOPIC + '/image',
                              description='Topic shown by rqt_image_view'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_share, 'worlds', 'arm_bench.sdf'),
            description='Gazebo world with the cube table'),
        DeclareLaunchArgument('gz_world_name', default_value=DEFAULT_WORLD_NAME,
                              description='World name inside the SDF'),
        DeclareLaunchArgument(
            'moveit_urdf', default_value='/tmp/arm_bench_moveit.urdf',
            description='Assembled URDF (without world link) written for '
                        'arm_moveit.launch.py'),
        DeclareLaunchArgument('spawn_x', default_value='0'),
        DeclareLaunchArgument('spawn_y', default_value='0'),
        DeclareLaunchArgument('spawn_z', default_value='0.6',
                              description='Arm base height (table top)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0'),
        DeclareLaunchArgument('arm_root', default_value=default_arm_root,
                              description='ros2_rm_robot repo path'),
        DeclareLaunchArgument('arm_variant', default_value=DEFAULT_ARM_VARIANT,
                              description='rm_75 | rm_75_6f | rm_75_6fb'),
        DeclareLaunchArgument('tool_xyz', default_value='0 0 0'),
        DeclareLaunchArgument('tool_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('camera', default_value=DEFAULT_CAMERA,
                              description='none | d435i | d435 | d415 ...'),
        DeclareLaunchArgument('camera_xyz', default_value='-0.12 0 0',
                              description='Camera bracket in Link7 frame'),
        DeclareLaunchArgument('camera_rpy', default_value='0 -1.5708 0'),
        DeclareLaunchArgument('realsense_share',
                              default_value=realsense_share_default()),
        DeclareLaunchArgument('camera_width', default_value='640'),
        DeclareLaunchArgument('camera_height', default_value='360'),
        DeclareLaunchArgument('camera_fps', default_value='30'),
        DeclareLaunchArgument('camera_hfov', default_value='1.518',
                              description='D435i depth horizontal FOV (87 deg)'),
        DeclareLaunchArgument('camera_clip_near', default_value='0.05',
                              description='Camera near clip (tabletop use)'),
        DeclareLaunchArgument('camera_clip_far', default_value='10.0'),
        DeclareLaunchArgument('camera_visualize', default_value='false',
                              description='Show camera image in Gazebo GUI'),
        DeclareLaunchArgument('gripper_profile', default_value='parallel_85',
                              description='legacy | parallel_85 (simulation approximation)'),
        DeclareLaunchArgument('gripper', default_value=DEFAULT_GRIPPER,
                              description='rm75_parallel_85 | none | ag95 | ag145'),
        DeclareLaunchArgument('gripper_xyz', default_value='0 0 0'),
        DeclareLaunchArgument('gripper_rpy', default_value='0 -1.5708 0'),
        DeclareLaunchArgument('gripper_share',
                              default_value=gripper_share_default(pkg_share)),
        DeclareLaunchArgument('gripper_simple', default_value='true',
                              description='Use simplified parallel gripper '
                                          'for physics'),
        DeclareLaunchArgument('start_forward', default_value='false',
                              description='Move the arm to the forward ready '
                                          'pose on startup (default: stay at '
                                          'the natural upright zero pose)'),

        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', '-v', '3',
                 LaunchConfiguration('world')],
            output='screen',
            additional_env=gz_env,
            condition=IfCondition(LaunchConfiguration('use_gui')),
        ),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-s', '-r', '--headless-rendering', '-v', '3',
                 LaunchConfiguration('world')],
            output='screen',
            additional_env=gz_env,
            condition=UnlessCondition(LaunchConfiguration('use_gui')),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                       ['/world/', LaunchConfiguration('gz_world_name'),
                        '/set_pose@ros_gz_interfaces/srv/SetEntityPose']],
            output='screen',
        ),
        OpaqueFunction(function=_robot_nodes),
        spawner_jsb,
        RegisterEventHandler(
            OnProcessExit(target_action=spawner_jsb,
                          on_exit=[spawner_arm]),
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawner_arm,
                          on_exit=[spawner_gripper]),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'rviz',
                                          'arm_bench.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
        Node(
            package='rm75_control',
            executable='arm_bench_home.py',
            condition=IfCondition(LaunchConfiguration('start_forward')),
            output='screen',
        ),
        Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            arguments=[LaunchConfiguration('view_topic')],
            condition=IfCondition(LaunchConfiguration('view')),
            output='screen',
        ),
    ])
