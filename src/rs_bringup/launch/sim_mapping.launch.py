"""仿真建图：Gazebo Fortress → 等待车落地静止 → FAST-LIO（mid360_sim.yaml）+ lio_bridge(mapping) + RViz。
键盘遥控：ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_out
保存：ros2 service call /save_map std_srvs/srv/Trigger"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    s = lambda p: Path(get_package_share_directory(p))  # noqa: E731
    wait = ExecuteProcess(cmd=['python3', str(s('rs_simulation') / 'scripts' / 'wait_for_sim_ready.py'),
                               '--ros-args', '-p', 'use_sim_time:=true'], name='wait_for_sim_ready', output='screen')
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(s('rs_bringup') / 'launch' / 'mapping.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'start_lidar': 'false',
                          'fastlio_config': str(s('fast_lio') / 'config' / 'mid360_sim.yaml'),
                          'mount_config': str(s('rs_bringup') / 'config' / 'mount_sim.yaml'),
                          'map_export_config': LaunchConfiguration('map_export_config'),
                          'rviz': LaunchConfiguration('rviz')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('map_export_config', default_value=str(s('rs_bringup') / 'config' / 'map_export.yaml')),
        DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(s('rs_description') / 'launch' / 'description.launch.py')),
                                 launch_arguments={'sim': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(s('rs_simulation') / 'launch' / 'sim.launch.py')),
                                 launch_arguments={'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                                                   'yaw': LaunchConfiguration('yaw'),
                                                   'headless': LaunchConfiguration('headless')}.items()),
        wait,
        RegisterEventHandler(OnProcessExit(target_action=wait,
                                           on_exit=lambda e, c: [mapping] if e.returncode == 0 and not c.is_shutdown else [])),
    ])
