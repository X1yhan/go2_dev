import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from . import go2
from robot_sim_common.launch_helpers import (
    arg,
    spawner,
    truthy,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def gazebo_launch(*, mount=None, arguments=(), controller_actions=None):
    """The integration package supplies optional payload assembly and controllers."""
    control_share = get_package_share_directory('go2_control')
    pkg_share = get_package_share_directory('go2_description')

    use_gui = LaunchConfiguration('use_gui')
    world = LaunchConfiguration('world')
    spawn_z = LaunchConfiguration('spawn_z')
    walk = LaunchConfiguration('walk')
    sensors = LaunchConfiguration('sensors')
    rviz = LaunchConfiguration('rviz')
    gz_world_name = LaunchConfiguration('gz_world_name')
    gz_plugin_path = os.path.join(get_package_prefix('gz_ros2_control'), 'lib')
    gz_env = {
        'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': gz_plugin_path,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': gz_plugin_path,
    }

    def _headless_server(context):
        command = ['ign', 'gazebo', '-s', '-r', '-v', '3']
        if truthy(context, 'patrol_lidar'):
            command += ['--headless-rendering']
        return [ExecuteProcess(cmd=[*command, world], output='screen', additional_env=gz_env)]

    def _robot_nodes(context):
        enabled = truthy(context, 'sensors')
        lidar_xyz = ' '.join(
            arg(context, axis)
            for axis in ('lidar_x', 'lidar_y', 'lidar_z'))
        with open(os.path.join(pkg_share, 'urdf',
                               'go2_description.urdf')) as handle:
            urdf = handle.read()
        config = os.path.join(control_share, 'config', 'go2_controllers.yaml')
        joints = []
        if mount:
            urdf, joints, config = mount(context, pkg_share, urdf, config)
        robot_description = go2.robot_description(
            urdf, pkg_share, config, sensors=enabled,
            lidar_xyz=lidar_xyz, extra_joints=joints,
            patrol_lidar=truthy(context, 'patrol_lidar'))
        return [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': robot_description}],
                output='screen',
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-world', gz_world_name,
                           '-param', 'robot_description', '-name', 'go2',
                           '-z', spawn_z],
                parameters=[{'robot_description': robot_description}],
                output='screen',
            ),
        ]

    spawner_jsb = spawner('joint_state_broadcaster')
    spawner_jgpc = spawner('joint_group_position_controller')
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            f'{go2.CAMERA_TOPIC}@sensor_msgs/msg/Image[ignition.msgs.Image',
            (f'{go2.CAMERA_INFO_TOPIC}@sensor_msgs/msg/CameraInfo'
            '[ignition.msgs.CameraInfo'),
            (f'{go2.LIDAR_POINTS_TOPIC}@sensor_msgs/msg/PointCloud2'
            '[ignition.msgs.PointCloudPacked'),
        ],
        condition=IfCondition(sensors),
        output='screen',
    )

    # gz message frame_ids are model-prefixed (go2/base/...), add the matching
    # static TF so RViz can transform them into the robot tree.
    sensor_tf = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0.32715', '--y', '-0.00003', '--z', '0.04297',
                       '--frame-id', 'base',
                       '--child-frame-id', 'go2/base/front_camera'],
            condition=IfCondition(sensors),
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', LaunchConfiguration('lidar_x'),
                       '--y', LaunchConfiguration('lidar_y'),
                       '--z', LaunchConfiguration('lidar_z'),
                       '--frame-id', 'base',
                       '--child-frame-id', f'go2/base/{go2.LIDAR_LINK}'],
            condition=IfCondition(sensors),
            output='screen',
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true',
                              description='Start the Gazebo GUI client'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(control_share, 'worlds', 'go2_sim.sdf'),
            description='Gazebo world to load (ships with the Sensors system)'),
        DeclareLaunchArgument('gz_world_name', default_value='go2_sim',
                              description='World name inside the world SDF'),
        DeclareLaunchArgument('spawn_z', default_value='0.45',
                              description='Spawn height of the Go2'),
        DeclareLaunchArgument('walk', default_value='false',
                              description='Start the open-loop trot gait node'),
        DeclareLaunchArgument('auto_forward', default_value='true',
                              description='Trot forward before the first '
                                          '/cmd_vel (walk mode only)'),
        DeclareLaunchArgument('sensors', default_value='false',
                              description='Add the built-in front camera and '
                                          'LiDAR to the simulated Go2'),
        DeclareLaunchArgument('patrol_lidar', default_value='false',
                              description='Add a planar patrol laser scanner'),
        DeclareLaunchArgument('gait_cmd_vel', default_value='/cmd_vel',
                              description='Velocity topic consumed by the gait node'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the sensor view '
                                          '(needs sensors:=true)'),
        DeclareLaunchArgument('lidar_x', default_value='0.28945',
                              description='LiDAR mount x in base frame'),
        DeclareLaunchArgument('lidar_y', default_value='0',
                              description='LiDAR mount y in base frame'),
        DeclareLaunchArgument('lidar_z', default_value='0.10',
                              description='LiDAR mount z in base frame'),
        *arguments,
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', '-v', '3', world],
            output='screen',
            additional_env=gz_env,
            condition=IfCondition(use_gui),
        ),
        OpaqueFunction(function=_headless_server, condition=UnlessCondition(use_gui)),
        OpaqueFunction(function=_robot_nodes),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                       ('/model/go2/odometry@nav_msgs/msg/Odometry'
                       '[ignition.msgs.Odometry'),
                       ('/model/red_ball/odometry@nav_msgs/msg/Odometry'
                       '[ignition.msgs.Odometry'),
                       ('/model/grasp_ball/odometry@nav_msgs/msg/Odometry'
                       '[ignition.msgs.Odometry'),
                       ['/world/', gz_world_name,
                        '/set_pose@ros_gz_interfaces/srv/SetEntityPose']],
            output='screen',
        ),
        sensor_bridge,
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[f'{go2.PATROL_SCAN_TOPIC}@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'],
            condition=IfCondition(LaunchConfiguration('patrol_lidar')),
            output='screen',
        ),
        *sensor_tf,
        spawner_jsb,
        RegisterEventHandler(
            OnProcessExit(target_action=spawner_jsb,
                          on_exit=[spawner_jgpc]),
        ),
        *(controller_actions(spawner_jgpc) if controller_actions else []),
        Node(
            package='go2_control',
            executable='go2_trot.py',
            remappings=[('/cmd_vel', LaunchConfiguration('gait_cmd_vel'))],
            parameters=[{'auto_forward': ParameterValue(
                LaunchConfiguration('auto_forward'), value_type=bool)}],
            condition=IfCondition(walk),
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(control_share, 'rviz', 'sensors.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])
