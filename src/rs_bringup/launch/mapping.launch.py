from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bringup_common import common_arguments, lio_nodes


def generate_launch_description():
    config = Path(get_package_share_directory('rs_bringup')) / 'config'
    return LaunchDescription([
        *common_arguments('map.pcd'),
        DeclareLaunchArgument('map_voxel_size', default_value='0.10'),
        DeclareLaunchArgument('map_export_config', default_value=str(config / 'map_export.yaml')),
        *lio_nodes(mapping=True),
    ])
