"""Go2 URDF extensions for locomotion, odometry and optional sensors."""

from robot_sim_common.control import control_xml

JOINTS = [
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
]


# Go2 built-in sensors (simulated).
# Camera: specs derived from the community front_camera_720 calibration
#         (fx=864.399, fy=863.738, 1280x720 -> HFOV 73.03 deg), see
#         docs/reference/front_camera_720.yaml
# LiDAR: Unitree L1 placeholder (360 deg x 90 deg, 30 m, 10 Hz); exact specs
#        still to be confirmed. The official URDF "radar" link sits inside the
#        head mesh (rays never escape), so the sim mount defaults to the head
#        top (x/y from the radar link, z=0.10) and is overridable via args.
CAMERA_TOPIC = '/go2/camera/image'
CAMERA_INFO_TOPIC = '/go2/camera/camera_info'
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
CAMERA_FPS = 30
CAMERA_HFOV = 1.274656

LIDAR_TOPIC = '/go2/lidar'          # gz prefix: scan on <topic>, cloud on <topic>/points
PATROL_SCAN_TOPIC = '/go2/patrol/scan'
LIDAR_POINTS_TOPIC = '/go2/lidar/points'
LIDAR_LINK = 'utlidar_lidar'
LIDAR_MOUNT_XYZ = '0.28945 0 0.10'
LIDAR_RATE = 10.0
LIDAR_RANGE = 30.0
LIDAR_HSAMPLES = 720
LIDAR_VSAMPLES = 16
LIDAR_VFOV = 1.570796


def _sensor_xml(lidar_xyz):
    half_v = LIDAR_VFOV / 2.0
    return (
        f'<link name="{LIDAR_LINK}"/>'
        f'<joint name="{LIDAR_LINK}_joint" type="fixed">'
        f'<parent link="base"/>'
        f'<child link="{LIDAR_LINK}"/>'
        f'<origin xyz="{lidar_xyz}" rpy="0 0 0"/>'
        f'</joint>'
        '<gazebo reference="front_camera">'
        '<sensor name="front_camera" type="camera">'
        '<camera>'
        f'<horizontal_fov>{CAMERA_HFOV}</horizontal_fov>'
        f'<image><width>{CAMERA_WIDTH}</width>'
        f'<height>{CAMERA_HEIGHT}</height></image>'
        '<clip><near>0.05</near><far>50.0</far></clip>'
        '</camera>'
        '<always_on>1</always_on>'
        f'<update_rate>{CAMERA_FPS}</update_rate>'
        '<visualize>true</visualize>'
        f'<topic>{CAMERA_TOPIC}</topic>'
        '</sensor>'
        '</gazebo>'
        f'<gazebo reference="{LIDAR_LINK}">'
        f'<sensor name="{LIDAR_LINK}" type="gpu_lidar">'
        f'<topic>{LIDAR_TOPIC}</topic>'
        '<always_on>1</always_on>'
        f'<update_rate>{LIDAR_RATE}</update_rate>'
        '<visualize>true</visualize>'
        '<lidar>'
        '<scan>'
        '<horizontal>'
        f'<samples>{LIDAR_HSAMPLES}</samples><resolution>1</resolution>'
        '<min_angle>-3.141593</min_angle><max_angle>3.141593</max_angle>'
        '</horizontal>'
        '<vertical>'
        f'<samples>{LIDAR_VSAMPLES}</samples><resolution>1</resolution>'
        f'<min_angle>{-half_v:.6f}</min_angle>'
        f'<max_angle>{half_v:.6f}</max_angle>'
        '</vertical>'
        '</scan>'
        f'<range><min>0.05</min><max>{LIDAR_RANGE}</max>'
        '<resolution>0.01</resolution></range>'
        '</lidar>'
        '</sensor>'
        '</gazebo>')


def _patrol_lidar_xml():
    return (
        '<gazebo reference="base">'
        '<sensor name="patrol_lidar" type="gpu_lidar">'
        '<pose>0 0 0.20 0 0 0</pose>'
        f'<topic>{PATROL_SCAN_TOPIC}</topic>'
        '<always_on>1</always_on><update_rate>12</update_rate>'
        '<lidar><scan><horizontal><samples>361</samples><resolution>1</resolution>'
        '<min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle>'
        '</horizontal></scan>'
        '<range><min>0.16</min><max>8.0</max><resolution>0.01</resolution></range>'
        '</lidar></sensor></gazebo>')


def robot_description(urdf, pkg_share, controller_yaml, sensors=False,
                      lidar_xyz=LIDAR_MOUNT_XYZ, extra_joints=(),
                      patrol_lidar=False):
    urdf = urdf.replace('package://go2_description/', 'file://' + pkg_share + '/')

    control = control_xml('Go2GazeboSystem', JOINTS + list(extra_joints), controller_yaml)

    feet = ''.join(
        f'<gazebo reference="{link}">'
        '<mu1>1.5</mu1><mu2>1.5</mu2><kp>100000</kp><kd>100</kd>'
        '</gazebo>'
        for link in ('FL_foot', 'FR_foot', 'RL_foot', 'RR_foot'))

    odom_plugin = (
        '<gazebo><plugin filename="ignition-gazebo-odometry-publisher-system" '
        'name="ignition::gazebo::systems::OdometryPublisher">'
        '<odom_frame>world</odom_frame>'
        '<robot_base_frame>base</robot_base_frame>'
        '<dimensions>3</dimensions>'
        '<odom_publish_frequency>30</odom_publish_frequency>'
        '</plugin></gazebo>')

    extra = control + feet + odom_plugin
    if sensors:
        extra += _sensor_xml(lidar_xyz)
    if patrol_lidar:
        extra += _patrol_lidar_xml()

    return urdf.replace('</robot>', extra + '</robot>')
