"""整机启动：FAST-LIO + 重定位 + Nav2 + 底盘/安全/任务（仿真与实车同一套，仅 LIO 输入格式与底盘不同）。

速度链：Nav2 controller → velocity_smoother → collision_monitor → cmd_vel_localized → relocalization 门控(ready) → cmd_vel_gated
        cmd_vel_joy / cmd_vel_gated → twist_mux → cmd_vel_mux → safety_guard → cmd_vel_out → 底盘 | Gazebo
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(pkg):
    return Path(get_package_share_directory(pkg))


def setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    sim = get('mode') == 'sim'
    sim_time = 'true' if sim else 'false'
    st = {'use_sim_time': sim}
    bringup = share('rs_bringup')
    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('rs_description') / 'launch' / 'description.launch.py')),
            launch_arguments={'model': get('model'), 'sim': sim_time}.items()),
    ]
    if sim:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('rs_simulation') / 'launch' / 'sim.launch.py')),
            launch_arguments={'x': get('x'), 'y': get('y'), 'yaw': get('yaw')}.items()))
    elif get('chassis_backend') != 'none':
        actions.append(Node(
            package='rs_drivers', executable='chassis_node', name='chassis', output='screen',
            parameters=[str(share('rs_drivers') / 'config' / 'chassis.yaml'), {'backend': get('chassis_backend')}]))

    nav_args = {
        'pcd_path': get('pcd_path'), 'map_yaml': get('map_yaml'), 'use_sim_time': sim_time,
        'start_nav2': get('start_nav2'), 'rviz': get('rviz'), 'controller': get('controller'), 'gated_cmd_topic': 'cmd_vel_gated',
        'fastlio_config': str(share('fast_lio') / 'config' / ('mid360_sim.yaml' if sim else 'mid360_real.yaml')),
        'start_lidar': 'false' if sim else 'true',
        'mount_config': str(bringup / 'config' / ('mount_sim.yaml' if sim else 'mount.yaml')),
        # 仿真：出生点已知，且真值地图坐标 = Gazebo 世界坐标 → 直接作为定位初值
        'use_initial_pose': 'true' if (sim and get('global_init') == 'false') else 'false',
        'initial_x': get('x'), 'initial_y': get('y'), 'initial_yaw': get('yaw'),
    }
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(bringup / 'launch' / 'navigation.launch.py')), launch_arguments=nav_args.items()))

    actions += [
        Node(package='twist_mux', executable='twist_mux', output='screen',
             parameters=[str(share('rs_safety') / 'config' / 'twist_mux.yaml'), st],
             remappings=[('cmd_vel_out', 'cmd_vel_mux')]),
        Node(package='rs_safety', executable='goal_hold', output='screen', parameters=[st]),
        Node(package='rs_safety', executable='safety_guard', output='screen',
             parameters=[str(share('rs_safety') / 'config' / 'safety.yaml'), st]),
        Node(package='rs_mission', executable='mission_manager', output='screen', parameters=[st]),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='real', choices=['real', 'sim']),
        DeclareLaunchArgument('model', default_value='diff_mid360'),
        DeclareLaunchArgument('pcd_path', description='先验地图 PCD（同名 .yaml/.pgm 自动加载）'),
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('start_nav2', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi']),
        DeclareLaunchArgument('chassis_backend', default_value='serial_v1', description='serial_v1 | mock | none'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('global_init', default_value='false', choices=['true', 'false'],
                              description='仿真中 true = 不给初值，测试 KISS-Matcher 全局重定位'),
        DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=setup),
    ])
