"""仿真建图：Gazebo + sim_lio + lio_bridge(mapping)。键盘遥控后 ros2 service call /save_map std_srvs/srv/Trigger"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    s = lambda p: Path(get_package_share_directory(p))  # noqa: E731
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(s('rs_description') / 'launch' / 'description.launch.py')),
                                 launch_arguments={'sim': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(s('rs_simulation') / 'launch' / 'sim.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(s('rs_bringup') / 'launch' / 'mapping.launch.py')),
                                 launch_arguments={'use_sim_time': 'true', 'lio_backend': 'sim', 'start_lidar': 'false',
                                                   'mount_config': str(s('rs_bringup') / 'config' / 'mount_sim.yaml'),
                                                   'rviz': 'true'}.items()),
    ])
