"""Common joint order and Gazebo position-control interfaces."""

from xml.sax.saxutils import escape

def control_xml(system_name, joints, controller_yaml):
    ros2_control = [
        f'<ros2_control name="{system_name}" type="system">',
        '<hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>',
    ]
    for joint in joints:
        ros2_control.append(
            f'<joint name="{joint}">'
            '<command_interface name="position"/>'
            '<state_interface name="position"/>'
            '<state_interface name="velocity"/>'
            '</joint>')
    ros2_control.append('</ros2_control>')

    plugin = (
        '<gazebo><plugin filename="libgz_ros2_control-system.so" '
        'name="gz_ros2_control::GazeboSimROS2ControlPlugin">'
        '<parameters>' + escape(controller_yaml) + '</parameters>'
        '<controller_manager_name>controller_manager</controller_manager_name>'
        '</plugin></gazebo>')

    return ''.join(ros2_control) + plugin
