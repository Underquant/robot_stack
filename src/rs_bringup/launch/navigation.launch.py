from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bringup_common import common_arguments, lio_nodes


def navigation_nodes(context):
    start_nav2 = LaunchConfiguration('start_nav2').perform(context) == 'true'
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    inferred = Path(LaunchConfiguration('pcd_path').perform(context)).with_suffix('.yaml')
    if not map_yaml and (start_nav2 or inferred.is_file()):
        map_yaml = str(inferred)
    if map_yaml and not Path(map_yaml).is_file():
        raise RuntimeError('Set map_yaml to the Nav2 occupancy map YAML')
    use_sim_time = LaunchConfiguration('use_sim_time')
    ros_time = ParameterValue(use_sim_time, value_type=bool)
    navigator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('rs_navigation')) / 'launch' / 'nav2.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': LaunchConfiguration('nav2_config'),
            'controller': LaunchConfiguration('controller'),
            'enable_collision_monitor': LaunchConfiguration('enable_collision_monitor'),
        }.items())
    # 用 python3 直接执行（不依赖文件可执行权限 / symlink-install）
    wait = ExecuteProcess(
        cmd=['python3', str(Path(get_package_share_directory('rs_bringup')) / 'scripts' / 'wait_for_localization.py'),
             '--ros-args', '-p', ['use_sim_time:=', use_sim_time]],
        name='wait_for_localization', output='screen')
    gated_navigation = navigator   # 定位 ready 后再拉起 Nav2

    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'use_sim_time': ros_time, 'yaml_filename': map_yaml}]),
        # 命名为 lifecycle_manager_localization：RViz Nav2 面板按此名称查询 "Localization" 状态。
        # 本系统定位由 relocalization 完成（无 AMCL），这里只管理 map_server。
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': ros_time, 'autostart': True, 'node_names': ['map_server']}]),
    ] if map_yaml else []
    if not start_nav2:
        return actions
    actions.extend([
        RegisterEventHandler(OnProcessExit(
            target_action=wait,
            on_exit=lambda event, ctx: [gated_navigation]
            if event.returncode == 0 and not ctx.is_shutdown else [])),
        wait,
    ])
    if LaunchConfiguration('project_scan').perform(context).lower() == 'true':
        actions.append(Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node', output='screen',
            parameters=[{'use_sim_time': ros_time, 'target_frame': LaunchConfiguration('base_frame'),
                         'transform_tolerance': 0.15, 'min_height': 0.15, 'max_height': 1.5,
                         'range_min': 0.35, 'range_max': 20.0}],
            remappings=[('cloud_in', '/registered_scan'), ('scan', '/scan')]))
    return actions


def localization_nodes(context):
    """正常路径：FAST-LIO + lio_bridge + relocalization。仿真直通模式（
    ground_truth_localization:=true，只在 use_sim_time:=true 时生效）跳过这三个节点，
    改用 rs_simulation/ground_truth_localizer 直接把 Gazebo 真值当作 /global_pose，
    理由见《系统运行逻辑复盘.md》第四节——仿真里 KISS-Matcher 全局初始化经常收不到足够
    内点，与 App 联调阶段的目标无关，没必要被它拖住。"""
    use_sim_time = LaunchConfiguration('use_sim_time')
    ground_truth = (LaunchConfiguration('ground_truth_localization').perform(context) == 'true'
                    and use_sim_time.perform(context) == 'true')
    if ground_truth:
        return [Node(
            package='rs_simulation', executable='ground_truth_localizer', output='screen',
            parameters=[{'use_sim_time': True, 'base_frame': LaunchConfiguration('base_frame'),
                         'pos_noise_std': LaunchConfiguration('gt_pos_noise_std'),
                         'yaw_noise_std': LaunchConfiguration('gt_yaw_noise_std'),
                         'confidence': LaunchConfiguration('gt_confidence')}])]
    localizer = Node(
        package='rs_localization', executable='relocalization', output='screen',
        parameters=[LaunchConfiguration('localization_config'), {
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'base_frame': LaunchConfiguration('base_frame'),
            'pcd_path': ParameterValue(LaunchConfiguration('pcd_path'), value_type=str),
            'gate_navigation_commands': ParameterValue(
                LaunchConfiguration('start_nav2'), value_type=bool),
            'initial_pose.enabled': ParameterValue(LaunchConfiguration('use_initial_pose'), value_type=bool),
            'initial_pose.x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
            'initial_pose.y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
            'initial_pose.yaw': ParameterValue(LaunchConfiguration('initial_yaw'), value_type=float),
        }],
        remappings=[('cmd_vel', LaunchConfiguration('gated_cmd_topic'))])
    return [*lio_nodes(mapping=False), localizer]


def generate_launch_description():
    config = Path(get_package_share_directory('rs_bringup')) / 'config'
    return LaunchDescription([
        *common_arguments(),
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('use_initial_pose', default_value='false', choices=['true', 'false'],
                              description='true: 以 initial_x/y/yaw 为初值配准（跳过 KISS-Matcher）'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('gated_cmd_topic', default_value='cmd_vel',
                              description='定位门控后的导航速度输出话题；system.launch.py 设为 cmd_vel_gated 接入 twist_mux'),
        DeclareLaunchArgument('start_nav2', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('project_scan', default_value='false', choices=['true', 'false'],
                              description='额外输出 /scan（2D 激光，调试/兼容用；代价地图直接用 /registered_scan）'),
        DeclareLaunchArgument('nav2_config', default_value=str(
            Path(get_package_share_directory('rs_navigation')) / 'config' / 'nav2_lowspeed.yaml')),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi']),
        DeclareLaunchArgument('enable_collision_monitor', default_value='false', choices=['true', 'false'],
                              description='2026-11-28 临时默认关闭：collision_monitor 报的点云延迟(1~2s)尚未查清，'
                                          '上车清扫前必须显式设 true 重新打开。'),
        DeclareLaunchArgument('localization_config', default_value=str(config / 'localization.yaml')),
        DeclareLaunchArgument('ground_truth_localization', default_value='false', choices=['true', 'false'],
                              description='仅 use_sim_time:=true 时生效：跳过 FAST-LIO/KISS-Matcher/'
                                          'small_gicp，改用 Gazebo 真值直接当 /global_pose。'
                                          '用于与 App 的接口联调，不用于验证定位算法本身。'),
        DeclareLaunchArgument('gt_pos_noise_std', default_value='0.0',
                              description='仿真直通定位：x/y 高斯噪声标准差(m)，默认 0 = 纯真值'),
        DeclareLaunchArgument('gt_yaw_noise_std', default_value='0.0',
                              description='仿真直通定位：yaw 高斯噪声标准差(rad)，默认 0 = 纯真值'),
        DeclareLaunchArgument('gt_confidence', default_value='97.0',
                              description='仿真直通定位：固定发布的置信度（90~100 区间）'),
        OpaqueFunction(function=navigation_nodes),
        OpaqueFunction(function=localization_nodes),
    ])
