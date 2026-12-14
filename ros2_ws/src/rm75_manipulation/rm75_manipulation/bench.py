"""Standalone RM75 model, RGB-D camera and object attachment plugins."""

import os
import xml.etree.ElementTree as ET

from robot_sim_common.control import control_xml
from rm75_control.joints import ARM_JOINTS, GRIPPER_JOINTS

CAMERA_TOPIC = '/arm/camera'


def strip_world(urdf_text):
    """Return the assembled URDF with the Gazebo world link/joint removed."""
    root = ET.fromstring(urdf_text)
    for child in list(root):
        if (child.tag, child.get('name')) in {('link', 'world'), ('joint', 'world_joint')}:
            root.remove(child)
    return ET.tostring(root, encoding='unicode')


def _sensor_xml(width, height, fps, hfov, near, far, visualize):
    return (
        '<gazebo reference="camera_link">'
        '<sensor name="arm_rgbd_camera" type="rgbd_camera">'
        '<camera>'
        f'<horizontal_fov>{hfov}</horizontal_fov>'
        f'<image><width>{width}</width><height>{height}</height></image>'
        f'<clip><near>{near}</near><far>{far}</far></clip>'
        '</camera>'
        '<always_on>1</always_on>'
        f'<update_rate>{fps}</update_rate>'
        f'<visualize>{visualize}</visualize>'
        f'<topic>{CAMERA_TOPIC}</topic>'
        '</sensor>'
        '</gazebo>')


def robot_description(urdf, pkg_share, gripper, camera, width, height,
                      fps, hfov, near, far, visualize, grasp_models=("blue_cube",)):
    joints = ARM_JOINTS + (GRIPPER_JOINTS if gripper != 'none' else [])
    controller_yaml = os.path.join(pkg_share, 'config', 'arm_controllers.yaml')

    control = control_xml('ArmBenchSystem', joints, controller_yaml)

    # The arm base is fixed to the world, but keep the official Gazebo demo
    # convention to avoid gravity acting on the camera/gripper attachments.
    gravity_off = ''.join(
        f'<gazebo reference="{link}"><gravity>false</gravity></gazebo>'
        for link in ('base_link', 'Link1', 'Link2', 'Link3', 'Link4',
                     'Link5', 'Link6', 'Link7', 'tool0',
                     'camera_mount_link', 'camera_link',
                     'gripper_base_link', 'gripper_finger1_link',
                     'gripper_finger2_link')
        if f'name="{link}"' in urdf)

    extra = control + gravity_off
    if gripper != 'none':
        for model in grasp_models:
            extra += (
                '<gazebo><plugin filename="libarm_bench_grasp_system.so" '
                'name="rm75_manipulation::ArmBenchGraspSystem">'
                '<parent_link>Link7</parent_link>'
                f'<child_model>{model}</child_model><child_link>link</child_link>'
                f'<detach_topic>/{model}/detach</detach_topic>'
                f'<attach_topic>/{model}/attach</attach_topic>'
                f'<output_topic>/{model}/state</output_topic>'
                '</plugin></gazebo>')
    if camera != 'none':
        extra += _sensor_xml(width, height, fps, hfov, near, far, visualize)
    return urdf.replace('</robot>', extra + '</robot>')
