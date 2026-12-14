"""Locate the external RM75, camera and gripper descriptions."""
import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)


def repo_root(pkg_share):
    return os.path.abspath(os.path.join(
        pkg_share, '..', '..', '..', '..', '..'))


def realsense_share_default():
    try:
        return get_package_share_directory('realsense2_description')
    except PackageNotFoundError:
        return ''


def gripper_share_default(pkg_share):
    return os.environ.get(
        'DH_GRIPPER_SHARE',
        os.path.join(repo_root(pkg_share), 'third_party', 'dh_gripper_ros',
                     'dh_robotics_ag95_gripper',
                     'dh_robotics_ag95_description'))


def arm_root_default(pkg_share):
    return os.environ.get(
        'RM_ROBOT_ROOT', os.path.join(repo_root(pkg_share), 'third_party', 'ros2_rm_robot'))
