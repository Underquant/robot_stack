from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def common_arguments(pcd_path=None):
    fast_lio = Path(get_package_share_directory('fast_lio'))
    share = Path(get_package_share_directory('rs_bringup'))
    pcd = DeclareLaunchArgument('pcd_path') if pcd_path is None else DeclareLaunchArgument(
        'pcd_path', default_value=pcd_path)
    return [
        pcd,
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('fastlio_config', default_value=str(fast_lio / 'config' / 'mid360_real.yaml')),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('mount_config', default_value=str(share / 'config' / 'mount.yaml')),
        DeclareLaunchArgument('start_lidar', default_value='true', choices=['true', 'false'],
                              description='false: 回放 rosbag 时不启动 Livox 驱动'),
        DeclareLaunchArgument('livox_config', default_value=str(share / 'config' / 'mid360s_config.json')),
        DeclareLaunchArgument('odom_at_imu', default_value='false', choices=['true', 'false'],
                              description='true: 旧版行为，odom 原点在首帧 IMU；false: 原点在首帧 base_frame'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lio_backend', default_value='fast_lio', choices=['fast_lio', 'sim'],
                              description='sim: Gazebo 真值+漂移，接口与 FAST-LIO 相同'),
    ]


def lio_nodes(mapping):
    share = Path(get_package_share_directory('rs_bringup'))
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    bridge_parameters = {
        'mapping': mapping, 'use_sim_time': use_sim_time,
        'imu_frame': LaunchConfiguration('imu_frame'),
        'base_frame': LaunchConfiguration('base_frame'),
        'odom_at_imu': ParameterValue(LaunchConfiguration('odom_at_imu'), value_type=bool),
    }
    if mapping:
        bridge_parameters['pcd_path'] = ParameterValue(LaunchConfiguration('pcd_path'), value_type=str)
        bridge_parameters['map_voxel_size'] = ParameterValue(
            LaunchConfiguration('map_voxel_size'), value_type=float)
    bridge_configs = [LaunchConfiguration('map_export_config')] if mapping else []
    return [
        Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('start_lidar'), "' == 'true' and '",
                LaunchConfiguration('lio_backend'), "' == 'fast_lio'"])),
            parameters=[{
                'xfer_format': 1,        # 1 = Livox CustomMsg（FAST-LIO lidar_type: 1）
                'multi_topic': 0, 'data_src': 0, 'publish_freq': 10.0, 'output_data_type': 0,
                'frame_id': 'livox_frame',
                'user_config_path': LaunchConfiguration('livox_config'),
            }]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch' / 'mid360_mount.launch.py')),
            launch_arguments={key: LaunchConfiguration(key)
                              for key in ('fastlio_config', 'mount_config', 'base_frame', 'imu_frame')}.items()),
        Node(
            package='rs_simulation', executable='sim_lio', output='screen',
            condition=LaunchConfigurationEquals('lio_backend', 'sim'),
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            package='fast_lio', executable='fastlio_mapping', name='laser_mapping', output='screen',
            condition=LaunchConfigurationEquals('lio_backend', 'fast_lio'),
            parameters=[LaunchConfiguration('fastlio_config'), {
                'use_sim_time': use_sim_time, 'publish.tf_en': False,
                'publish.scan_publish_en': True, 'publish.map_en': False,
                'pcd_save.pcd_save_en': False,
            }]),
        Node(
            package='rs_localization', executable='lio_bridge', output='screen',
            parameters=[*bridge_configs, bridge_parameters]),
        Node(
            package='rviz2', executable='rviz2', output='log',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(share / 'rviz' / 'slam.rviz')],
            parameters=[{'use_sim_time': use_sim_time}]),
    ]
