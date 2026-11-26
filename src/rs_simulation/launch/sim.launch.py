"""Gazebo Fortress：20x20 m 厂房 + 差速机器人（Mid-360 近似 + IMU）+ ros_gz_bridge。
ROS 侧话题与实车一致：/livox/lidar(PointCloud2) /livox/imu /wheel/odom /cmd_vel_out /clock，真值 /ground_truth/odom 仅供评估。
需先由 rs_description 发布 /robot_description（sim:=true）。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('rs_simulation'))
    gz_sim = Path(get_package_share_directory('ros_gz_sim'))
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds' / 'factory.sdf')),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='true: 只跑服务端（-s），适合 CI / 无显卡'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(share / 'worlds')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_sim / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [world, ' -r', PythonExpression(["' -s' if '", headless, "' == 'true' else ''"])],
                              'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'robot', '-allow_renaming', 'false',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.003',
                        '-Y', LaunchConfiguration('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             parameters=[{'config_file': str(share / 'config' / 'gz_bridge.yaml'), 'use_sim_time': True,
                          'qos_overrides./livox/lidar.publisher.reliability': 'best_effort'}]),
    ])
