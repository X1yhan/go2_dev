"""Start the standalone Go2 on flat ground and follow a YAML route."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("go2_navigation"))
    use_gui = LaunchConfiguration("use_gui")
    route_file = LaunchConfiguration("route_file")
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("go2_control")) / "launch" / "gazebo.launch.py")),
        launch_arguments={
            "world": str(share / "worlds" / "go2_flat.sdf"),
            "gz_world_name": "go2_flat",
            "use_gui": use_gui,
            "walk": "true",
            "auto_forward": "false",
            "sensors": "false",
            "rviz": "false",
        }.items(),
    )
    follower = Node(
        package="go2_navigation",
        executable="go2_follow_route.py",
        parameters=[{"route_file": ParameterValue(route_file, value_type=str)}],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "route_file",
            default_value=str(share / "config" / "go2_route.yaml"),
            description="YAML file containing ordered [x, y] waypoints in metres",
        ),
        DeclareLaunchArgument("use_gui", default_value="true"),
        simulator,
        RegisterEventHandler(OnProcessExit(
            target_action=follower,
            on_exit=[Shutdown(reason="Go2 route follower exited")],
        )),
        follower,
    ])
