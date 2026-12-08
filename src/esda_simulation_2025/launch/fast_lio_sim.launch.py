import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert URDF roll-pitch-yaw (extrinsic XYZ) to a 3x3 rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _rot_to_rpy(r: np.ndarray) -> tuple:
    """Convert a 3x3 rotation matrix to URDF roll-pitch-yaw (radians)."""
    sy = -r[2, 0]
    sy_clamped = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy_clamped)
    if abs(abs(sy_clamped) - 1.0) < 1e-9:
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    else:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    return (roll, pitch, yaw)


def _compute_mount_transforms(xacro_path: str, camera_mount: str, lidar_mount: str) -> tuple:
    """Evaluate the URDF for the given mounts and return (base->imu, imu->laser)."""
    doc = xacro.process_file(
        xacro_path,
        mappings={
            'camera_mount': camera_mount,
            'lidar_mount': lidar_mount,
            'use_lidar': 'true',
        },
    )
    root = ET.fromstring(doc.toxml())

    joints = {}
    for joint in root.findall('joint'):
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        origin = joint.find('origin')
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            if 'xyz' in origin.attrib:
                xyz = [float(v) for v in origin.attrib['xyz'].split()]
            if 'rpy' in origin.attrib:
                rpy = [float(v) for v in origin.attrib['rpy'].split()]
        tf = np.eye(4, dtype=np.float64)
        tf[:3, :3] = _rpy_to_rot(*rpy)
        tf[:3, 3] = xyz
        joints[child] = (parent, tf)

    def tf_from_base(link: str) -> np.ndarray:
        tf = np.eye(4, dtype=np.float64)
        cur = link
        while cur != 'base_link':
            parent, step = joints[cur]
            tf = step @ tf
            cur = parent
        return tf

    t_base_imu = tf_from_base('imu_link')
    t_base_laser = tf_from_base('laser_frame')
    t_imu_laser = np.linalg.inv(t_base_imu) @ t_base_laser
    return t_base_imu, t_imu_laser


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('esda_simulation_2025')
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_file = LaunchConfiguration('config_file')
    robot_model = LaunchConfiguration('robot_model').perform(context)
    camera_mount = LaunchConfiguration('camera_mount').perform(context)
    lidar_mount = LaunchConfiguration('lidar_mount').perform(context)

    xacro_path = os.path.join(pkg_share, 'description', robot_model)
    t_base_imu, t_imu_laser = _compute_mount_transforms(xacro_path, camera_mount, lidar_mount)

    tx, ty, tz = (float(v) for v in t_base_imu[:3, 3])
    roll, pitch, yaw = _rot_to_rpy(t_base_imu[:3, :3])
    extrinsic_t = [float(v) for v in t_imu_laser[:3, 3]]
    extrinsic_r = [float(v) for v in t_imu_laser[:3, :3].reshape(-1)]

    # Align FAST-LIO's camera_init with odom at the IMU's initial pose relative to base_link
    camera_init_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_camera_init_tf',
        arguments=[
            '--x', f'{tx:.6f}',
            '--y', f'{ty:.6f}',
            '--z', f'{tz:.6f}',
            '--roll', f'{roll:.6f}',
            '--pitch', f'{pitch:.6f}',
            '--yaw', f'{yaw:.6f}',
            '--frame-id', 'odom',
            '--child-frame-id', 'camera_init',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    sanitizer_node = Node(
        package='esda_simulation_2025',
        executable='sim_pointcloud_sanitizer.py',
        name='sim_pointcloud_sanitizer',
        output='screen',
    )

    odom_relay_node = Node(
        package='esda_simulation_2025',
        executable='fast_lio_odom_relay.py',
        name='fast_lio_odom_relay',
        output='screen',
    )

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='laserMapping',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'mapping.extrinsic_T': extrinsic_t,
                'mapping.extrinsic_R': extrinsic_r,
            },
        ],
        output='screen',
    )

    return [
        sanitizer_node,
        odom_relay_node,
        camera_init_tf,
        fast_lio_node,
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('esda_simulation_2025')
    default_config = os.path.join(pkg_share, 'config', 'fast_lio_sim.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Path to FAST-LIO YAML config',
        ),
        DeclareLaunchArgument(
            'robot_model',
            default_value='robot.urdf.xacro',
            description='xacro filename under description/ to load',
        ),
        DeclareLaunchArgument(
            'camera_mount',
            default_value='front',
            description='ZED mount point: "front", "pole_top", or "top_front"',
        ),
        DeclareLaunchArgument(
            'lidar_mount',
            default_value='pole_top',
            description='LiDAR mount point: "pole_top" or "low"',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
