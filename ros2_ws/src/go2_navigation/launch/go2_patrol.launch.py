"""Run the Go2 inspection scenario and optional RViz route display."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    RegisterEventHandler, SetLaunchConfiguration, Shutdown, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("go2_navigation"))
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("go2_control")) / "launch" / "gazebo.launch.py")),
        launch_arguments={
            "world": str(share / "worlds" / "go2_patrol.sdf"),
            "gz_world_name": "go2_patrol",
            "use_gui": "false",
            "walk": "true",
            "auto_forward": "false",
            "sensors": "false",
            "patrol_lidar": "true",
            "gait_cmd_vel": "/go2/patrol/cmd_vel",
        }.items(),
    )
    patrol = Node(
        package="go2_navigation", executable="go2_patrol_node.py",
        parameters=[{
            "mission_file": ParameterValue(LaunchConfiguration("mission_file"), value_type=str),
            "report_file": ParameterValue(LaunchConfiguration("report_file"), value_type=str),
            "exit_on_finish": ParameterValue(LaunchConfiguration("exit_on_finish"), value_type=bool),
            "demo_obstacle": ParameterValue(LaunchConfiguration("demo_obstacle"), value_type=bool),
        }],
        output="screen",
    )
    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", str(share / "rviz" / "go2_patrol.rviz")],
        condition=IfCondition(LaunchConfiguration("show_map")),
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("mission_file", default_value=str(share / "config/go2_patrol.yaml")),
        DeclareLaunchArgument("report_file", default_value=str(Path.home() / ".local/state/go2-patrol/latest.json")),
        DeclareLaunchArgument("use_gui", default_value="true"),
        DeclareLaunchArgument("show_map", default_value="false"),
        DeclareLaunchArgument("exit_on_finish", default_value="false"),
        DeclareLaunchArgument("demo_obstacle", default_value="true"),
        SetLaunchConfiguration('patrol_gui', LaunchConfiguration('use_gui')),
        simulator,
        TimerAction(period=3.0, actions=[ExecuteProcess(
            cmd=["ign", "gazebo", "-g", "-v", "2"], output="screen",
            condition=IfCondition(LaunchConfiguration("patrol_gui")),
        )]),
        RegisterEventHandler(OnProcessExit(target_action=patrol, on_exit=[Shutdown(reason="Patrol node exited")])),
        patrol,
        rviz,
    ])
