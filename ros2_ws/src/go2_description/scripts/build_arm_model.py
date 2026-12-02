#!/usr/bin/env python3
"""拼接 RM75 机械臂 / 生成独立机械臂模型.

- 默认: 把 RM75 URDF 合并到 Go2 URDF 背上(固定挂载)
- --standalone: 只输出 RM75 模型, 基座通过 world 固定关节锁在世界系,
  供独立机械臂仿真使用(可继续加深度相机/夹爪)

用法:
    build_arm_model.py --go2-urdf ... --arm-urdf ... --out /tmp/go2_rm75.urdf
    build_arm_model.py --standalone --arm-urdf ... --camera d435i --gripper ag95
    build_arm_model.py ...             # 不写 --out 则打印到 stdout
"""
import argparse
import os
import sys
import tempfile
import xml.etree.ElementTree as ET

from arm_bench.grippers import PROFILES

NATIVE_GRIPPER = "rm75_parallel_85"

DEFAULT_PLATE_XYZ = '0 0 0.065'
DEFAULT_CAMERA_XYZ = '0 0.06 -0.02'
DEFAULT_CAMERA_RPY = '0 -1.5708 0'


def _add_fixed(root, joint_name, parent, child, xyz, rpy, add_link=False):
    if add_link:
        ET.SubElement(root, 'link', {'name': child})
    joint = ET.SubElement(root, 'joint',
                          {'name': joint_name, 'type': 'fixed'})
    ET.SubElement(joint, 'parent', {'link': parent})
    ET.SubElement(joint, 'child', {'link': child})
    ET.SubElement(joint, 'origin', {'xyz': xyz, 'rpy': rpy})


def _gripper_children(urdf_path, share, package, fix_passive=False):
    root = ET.parse(urdf_path).getroot()
    drop_links = {'world', 'gripper_root_link'}
    drop_joints = {'world_fixed', 'ee_fixed_joint'}
    drop_tags = {'transmission', 'gazebo'}
    children = []
    for child in list(root):
        if child.tag in drop_tags:
            continue
        if child.tag == 'link' and child.get('name') in drop_links:
            continue
        if child.tag == 'joint' and child.get('name') in drop_joints:
            continue
        if fix_passive and child.tag == 'joint' \
                and child.get('type') == 'continuous':
            child.set('type', 'fixed')
            for tag in ('axis', 'limit'):
                sub = child.find(tag)
                if sub is not None:
                    child.remove(sub)
        children.append(child)
    return children


def _simple_gripper_children(base_len=0.10, finger_travel=0.10, profile="legacy"):
    """简化二指平行爪(仿真物理用):两个 prismatic 指,接口与 AG95 一致."""
    tool = PROFILES[profile]
    finger_travel = tool.travel
    closed_offset = tool.minimum_gap / 2 + .006
    model = ET.fromstring((
        '<robot>'
        '  <link name="gripper_base_link">'
        '    <inertial><origin xyz="0 0 0.015" rpy="0 0 0"/>'
        '      <mass value="0.15"/>'
        '      <inertia ixx="0.0002" ixy="0" ixz="0" iyy="0.0002" iyz="0" izz="0.0003"/>'
        '    </inertial>'
        '    <visual><origin xyz="0 0 0.015" rpy="0 0 0"/>'
        '      <geometry><box size="0.09 0.09 0.03"/></geometry>'
        '      <material name="grey"><color rgba="0.3 0.3 0.3 1"/></material>'
        '    </visual>'
        '    <collision><origin xyz="0 0 0.015" rpy="0 0 0"/>'
        '      <geometry><box size="0.09 0.09 0.03"/></geometry>'
        '    </collision>'
        '  </link>'
        f'  <joint name="gripper_finger1_joint" type="prismatic">'
        f'    <parent link="gripper_base_link"/>'
        f'    <child link="gripper_finger1_link"/>'
        f'    <origin xyz="0 {closed_offset:.3f} 0.06" rpy="0 0 0"/>'
        '    <axis xyz="0 1 0"/>'
        f'    <limit lower="0" upper="{finger_travel}" effort="100" velocity="0.2"/>'
        '  </joint>'
        f'  <joint name="gripper_finger2_joint" type="prismatic">'
        f'    <parent link="gripper_base_link"/>'
        f'    <child link="gripper_finger2_link"/>'
        f'    <origin xyz="0 {-closed_offset:.3f} 0.06" rpy="0 0 0"/>'
        '    <axis xyz="0 -1 0"/>'
        f'    <limit lower="0" upper="{finger_travel}" effort="100" velocity="0.2"/>'
        '  </joint>'
        '  <link name="gripper_finger1_link">'
        '    <inertial><mass value="0.05"/>'
        '      <inertia ixx="2e-05" ixy="0" ixz="0" iyy="2e-05" iyz="0" izz="1e-05"/>'
        '    </inertial>'
        '    <visual><origin xyz="0 0 0.06" rpy="0 0 0"/>'
        '      <geometry><box size="0.05 0.012 0.12"/></geometry>'
        '      <material name="dark"><color rgba="0.1 0.1 0.1 1"/></material>'
        '    </visual>'
        '    <collision><origin xyz="0 0 0.06" rpy="0 0 0"/>'
        '      <geometry><box size="0.05 0.012 0.12"/></geometry>'
        '    </collision>'
        '  </link>'
        '  <link name="gripper_finger2_link">'
        '    <inertial><mass value="0.05"/>'
        '      <inertia ixx="2e-05" ixy="0" ixz="0" iyy="2e-05" iyz="0" izz="1e-05"/>'
        '    </inertial>'
        '    <visual><origin xyz="0 0 0.06" rpy="0 0 0"/>'
        '      <geometry><box size="0.05 0.012 0.12"/></geometry>'
        '      <material name="dark"><color rgba="0.1 0.1 0.1 1"/></material>'
        '    </visual>'
        '    <collision><origin xyz="0 0 0.06" rpy="0 0 0"/>'
        '      <geometry><box size="0.05 0.012 0.12"/></geometry>'
        '    </collision>'
        '  </link>'
        '</robot>'))
    model.find("link[@name='gripper_base_link']/inertial/mass").set('value', str(tool.body_mass))
    _add_fixed(model, 'gripper_tcp_joint', 'gripper_base_link', 'gripper_tcp',
               '0 0 %.4f' % (tool.tcp_offset - .02), '0 0 0', add_link=True)
    return model


def _realsense_children(model, parent, share):
    import xacro
    xacro_file = os.path.join(share, 'urdf', '_%s.urdf.xacro' % model)
    content = (
        '<?xml version="1.0"?>\n'
        '<robot name="camera_attach" '
        'xmlns:xacro="http://www.ros.org/wiki/xacro">\n'
        '  <xacro:include filename="%s"/>\n'
        '  <xacro:sensor_%s parent="%s" name="camera" '
        'use_nominal_extrinsics="true" use_mesh="true">\n'
        '    <origin xyz="0 0 0" rpy="0 0 0"/>\n'
        '  </xacro:sensor_%s>\n'
        '</robot>\n' % (xacro_file, model, parent, model))
    with tempfile.NamedTemporaryFile('w', suffix='.urdf.xacro',
                                     delete=False) as handle:
        handle.write(content)
        path = handle.name
    try:
        document = xacro.process_file(path)
    finally:
        os.unlink(path)
    return ET.fromstring(document.toxml())


def _rewrite_meshes(root, package, share):
    prefix = 'package://%s/' % package
    for mesh in root.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(prefix):
            mesh.set('filename', 'file://' + share + '/' +
                     filename[len(prefix):])


def _drop_links_joints(root, links, joints):
    for child in list(root):
        if child.tag == 'link' and child.get('name') in links:
            root.remove(child)
        elif child.tag == 'joint' and child.get('name') in joints:
            root.remove(child)


def build(go2_urdf, arm_urdf, go2_share, arm_share,
          plate_xyz=DEFAULT_PLATE_XYZ, arm_xyz='0 0 0', arm_rpy='0 0 0',
          tool_xyz='0 0 0', tool_rpy='0 0 0',
          camera='none', camera_xyz=DEFAULT_CAMERA_XYZ,
          camera_rpy=DEFAULT_CAMERA_RPY, realsense_share='',
          gripper='none', gripper_xyz='0 0 0',
          gripper_rpy='0 -1.5708 0', gripper_share='',
          gripper_fix_passive=False, gripper_simple=False,
          standalone=False, gripper_profile="legacy"):
    if standalone:
        root = ET.parse(arm_urdf).getroot()
        _drop_links_joints(root, {'world'}, {'world_joint', 'fixed'})
        ET.SubElement(root, 'link', {'name': 'world'})
        _add_fixed(root, 'world_joint', 'world', 'base_link',
                   '0 0 0', '0 0 0')
    else:
        root = ET.parse(go2_urdf).getroot()
        arm = ET.parse(arm_urdf).getroot()
        _add_fixed(root, 'load_joint', 'base', 'load_link', plate_xyz,
                   '0 0 0', add_link=True)
        for child in list(arm):
            root.append(child)
        _add_fixed(root, 'arm_mount_joint', 'load_link', 'base_link',
                   arm_xyz, arm_rpy)

    # flange frame reserved for the gripper
    _add_fixed(root, 'tool0_joint', 'Link7', 'tool0', tool_xyz, tool_rpy,
               add_link=True)

    # camera on a side bracket, flange stays free
    if camera != 'none':
        if not realsense_share:
            raise RuntimeError('camera=%s needs --realsense-share' % camera)
        _add_fixed(root, 'camera_mount_joint', 'Link7', 'camera_mount_link',
                   camera_xyz, camera_rpy, add_link=True)
        camera_root = _realsense_children(camera, 'camera_mount_link',
                                          realsense_share)
        for child in list(camera_root):
            root.append(child)

    # two-finger gripper on the flange
    if gripper == NATIVE_GRIPPER or (gripper_simple and gripper != 'none' and gripper_profile == 'parallel_85'):
        share = go2_share or os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        urdf_path = os.path.join(share, 'urdf', NATIVE_GRIPPER + '.urdf')
        if not os.path.isfile(urdf_path) and not go2_share:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('go2_description')
            urdf_path = os.path.join(share, 'urdf', NATIVE_GRIPPER + '.urdf')
        tool = ET.parse(urdf_path).getroot()
        _add_fixed(root, 'tool0_gripper_joint', 'tool0', 'gripper_base_link',
                   '0 0 0.02', '0 0 0')
        root.extend(tool)
    elif gripper != 'none' and gripper_simple:
        _add_fixed(root, 'tool0_gripper_joint', 'tool0', 'gripper_base_link',
                   '0 0 0.02', '0 0 0')
        for child in list(_simple_gripper_children(profile=gripper_profile)):
            root.append(child)
        for link in ('gripper_finger1_link', 'gripper_finger2_link'):
            gz = ET.SubElement(root, 'gazebo', {'reference': link})
            ET.SubElement(gz, 'mu1').text = '8.0'
            ET.SubElement(gz, 'mu2').text = '8.0'
    elif gripper != 'none':
        if not gripper_share:
            raise RuntimeError('gripper=%s needs --gripper-share' % gripper)
        package = 'dh_robotics_%s_description' % gripper
        urdf_path = os.path.join(gripper_share, 'urdf',
                                 'dh_robotics_%s.urdf' % gripper)
        _add_fixed(root, 'tool0_gripper_joint', 'tool0', 'ee_link',
                   gripper_xyz, gripper_rpy)
        for child in _gripper_children(urdf_path, gripper_share, package,
                                       gripper_fix_passive):
            root.append(child)

    if not standalone:
        _rewrite_meshes(root, 'go2_description', go2_share)
    _rewrite_meshes(root, 'rm_description', arm_share)
    if camera != 'none':
        _rewrite_meshes(root, 'realsense2_description', realsense_share)
    if gripper != 'none':
        _rewrite_meshes(root, 'dh_robotics_%s_description' % gripper,
                        gripper_share)
    return ('<?xml version="1.0" encoding="utf-8"?>\n'
            + ET.tostring(root, encoding='unicode') + '\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gripper-profile', choices=tuple(PROFILES), default='legacy')
    parser.add_argument('--standalone', action='store_true',
                        help='只输出 RM75 模型(基座固定到 world),不拼接 Go2')
    parser.add_argument('--go2-urdf', default='')
    parser.add_argument('--arm-urdf', required=True)
    parser.add_argument('--go2-share', default='')
    parser.add_argument('--arm-share', default='')
    parser.add_argument('--plate-xyz', default=DEFAULT_PLATE_XYZ)
    parser.add_argument('--arm-xyz', default='0 0 0')
    parser.add_argument('--arm-rpy', default='0 0 0')
    parser.add_argument('--tool-xyz', default='0 0 0')
    parser.add_argument('--tool-rpy', default='0 0 0')
    parser.add_argument('--camera', default='none',
                        help='none | d435i | d435 | d415 ...')
    parser.add_argument('--camera-xyz', default=DEFAULT_CAMERA_XYZ)
    parser.add_argument('--camera-rpy', default=DEFAULT_CAMERA_RPY)
    parser.add_argument('--realsense-share', default='')
    parser.add_argument('--gripper', default='none',
                        help='none | ag95 | ag145')
    parser.add_argument('--gripper-xyz', default='0 0 0')
    parser.add_argument('--gripper-rpy', default='0 -1.5708 0')
    parser.add_argument('--gripper-share', default='')
    parser.add_argument('--gripper-fix-passive', action='store_true',
                        help='把夹爪随动连杆关节固定(仿真用)')
    parser.add_argument('--gripper-simple', action='store_true',
                        help='用简化平行爪替代真实机构(仿真物理用)')
    parser.add_argument('--out')
    args = parser.parse_args()

    if not args.standalone:
        if not args.go2_urdf:
            parser.error('--go2-urdf is required unless --standalone is set')
        if not args.go2_share:
            parser.error('--go2-share is required unless --standalone is set')

    urdf = build(args.go2_urdf, args.arm_urdf, args.go2_share,
                 args.arm_share, args.plate_xyz, args.arm_xyz, args.arm_rpy,
                 args.tool_xyz, args.tool_rpy, args.camera, args.camera_xyz,
                 args.camera_rpy, args.realsense_share, args.gripper,
                 args.gripper_xyz, args.gripper_rpy, args.gripper_share,
                 args.gripper_fix_passive, args.gripper_simple,
                 standalone=args.standalone, gripper_profile=args.gripper_profile)
    if args.out:
        with open(args.out, 'w') as handle:
            handle.write(urdf)
    else:
        sys.stdout.write(urdf)


if __name__ == '__main__':
    main()
