from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import numpy as np


def euler_matrix(roll, pitch, yaw):
    """Static-axis XYZ (sxyz) rotation, same convention as tf_transformations.euler_matrix."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    matrix = np.eye(4)
    matrix[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                      [-sp, cp * sr, cp * cr]]
    return matrix


def quaternion_from_matrix(matrix):
    """Return (x, y, z, w) for the rotation part of a 4x4 or 3x3 matrix."""
    r = np.asarray(matrix, dtype=float)[:3, :3]
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = np.copysign(np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0, r[1, 0] - r[0, 1])
    return (x, y, z, w)
import yaml


def static_transform(name, parent, child, translation, quaternion):
    arguments = ['--frame-id', parent, '--child-frame-id', child]
    for flag, value in zip(
        ('--x', '--y', '--z', '--qx', '--qy', '--qz', '--qw'),
        (*translation, *quaternion),
    ):
        arguments.extend((flag, str(value)))
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=name, arguments=arguments)


def mount_nodes(context):
    mount = yaml.safe_load(Path(LaunchConfiguration('mount_config').perform(context)).read_text())
    base_frame = LaunchConfiguration('base_frame').perform(context)
    imu_frame = LaunchConfiguration('imu_frame').perform(context)
    if not mount['enabled'] or imu_frame == base_frame:
        return []
    lidar_frame = mount['lidar_frame']
    if lidar_frame in (base_frame, imu_frame):
        raise ValueError('Mount TF requires distinct base, LiDAR and IMU frame names')
    lidar_from_base = euler_matrix(*mount['base_rpy_in_lidar'])
    lidar_from_base[:3, 3] = mount['base_in_lidar']
    base_from_lidar = np.linalg.inv(lidar_from_base)
    config = Path(LaunchConfiguration('fastlio_config').perform(context))
    parameters = yaml.safe_load(config.read_text())
    mapping = {}
    for scope in ('/**', 'laser_mapping', '/laser_mapping'):
        mapping.update(parameters.get(scope, {}).get('ros__parameters', {}).get('mapping', {}))

    if mapping.get('extrinsic_est_en', True):
        raise ValueError('mid360_mount requires fixed FAST-LIO extrinsics (mapping.extrinsic_est_en: false)')

    # FAST-LIO extrinsics map lidar points into the IMU frame: p_imu = R p_lidar + t.
    imu_from_lidar = np.asarray(mapping['extrinsic_R'], dtype=float).reshape(3, 3)
    lidar_in_imu = np.asarray(mapping['extrinsic_T'], dtype=float).reshape(3)
    if not (np.isfinite(base_from_lidar).all() and np.isfinite(lidar_in_imu).all() and
            np.allclose(imu_from_lidar.T @ imu_from_lidar, np.eye(3), atol=1e-4) and
            np.isclose(np.linalg.det(imu_from_lidar), 1.0)):
        raise ValueError('Expected finite mounting offsets and a valid FAST-LIO extrinsic rotation')

    # TF stores the child pose in the parent frame, so invert both input transforms.
    lidar_from_imu = np.eye(4)
    lidar_from_imu[:3, :3] = imu_from_lidar.T
    imu_in_lidar = -imu_from_lidar.T @ lidar_in_imu
    return [
        static_transform('base_to_mid360', base_frame, lidar_frame,
                         base_from_lidar[:3, 3], quaternion_from_matrix(base_from_lidar)),
        static_transform('mid360_to_imu', lidar_frame, imu_frame,
                         imu_in_lidar, quaternion_from_matrix(lidar_from_imu)),
    ]


def generate_launch_description():
    fast_lio = Path(get_package_share_directory('fast_lio'))
    share = Path(get_package_share_directory('rs_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('mount_config', default_value=str(share / 'config' / 'mount.yaml')),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        DeclareLaunchArgument('fastlio_config', default_value=str(fast_lio / 'config' / 'mid360_real.yaml')),
        OpaqueFunction(function=mount_nodes),
    ])
