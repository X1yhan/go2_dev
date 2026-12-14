"""Launch arguments and controller spawners shared by the two robots."""
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def arg(context, name):
    return context.perform_substitution(LaunchConfiguration(name))


def truthy(context, name):
    return arg(context, name).lower() in ('1', 'true', 'yes', 'on')


def spawner(controller, condition=None):
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[controller, '--controller-manager-timeout', '60'],
        condition=condition,
        output='screen',
    )
