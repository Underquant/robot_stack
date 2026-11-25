"""Nav2 规划/控制/安全（不含定位与 map_server）。仿真与实车共用，仅 use_sim_time 与叠加参数不同。

速度链：
  controller_server / behavior_server ─cmd_vel_nav→ velocity_smoother ─cmd_vel_smoothed→
  collision_monitor ─cmd_vel_localized→ relocalization（ready 门控）→ cmd_vel | cmd_vel_gated
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

NODES = [
    ('controller_server', 'nav2_controller', [('cmd_vel', 'cmd_vel_nav')]),
    ('planner_server', 'nav2_planner', []),
    ('behavior_server', 'nav2_behaviors', [('cmd_vel', 'cmd_vel_nav')]),
    ('bt_navigator', 'nav2_bt_navigator', []),
    ('waypoint_follower', 'nav2_waypoint_follower', []),
    ('velocity_smoother', 'nav2_velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('collision_monitor', 'nav2_collision_monitor', []),
]


def setup(context):
    share = Path(get_package_share_directory('rs_navigation'))
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    sim = get('use_sim_time') == 'true'
    params = [get('params_file')]
    if get('controller') == 'mppi':
        params.append(str(share / 'config' / 'controller_mppi.yaml'))
    if sim:
        params.append(str(share / 'config' / 'sim_overrides.yaml'))
    rewritten = [RewrittenYaml(source_file=p, convert_types=True, param_rewrites={
        'use_sim_time': get('use_sim_time'),
        'default_nav_to_pose_bt_xml': str(share / 'behavior_trees' / 'navigate_lowspeed.xml'),
    }) for p in params]
    actions = []
    for name, pkg, remaps in NODES:
        # use_sim_time 必须显式传入：RewrittenYaml 只改写 YAML 里已有的键，nav2_lowspeed.yaml 没写这个键，
        # 不显式传入时 Nav2 节点会用墙钟，与仿真时钟（/clock）对不上
        actions.append(Node(package=pkg, executable=name, name=name, output='screen',
                            parameters=[*rewritten, {'use_sim_time': sim}], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), *remaps]))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
        output='screen', parameters=[{'use_sim_time': sim, 'autostart': True, 'bond_timeout': 4.0,
                                      'node_names': [n for n, _, _ in NODES]}]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('rs_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2_lowspeed.yaml')),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi'],
                              description='rpp: Regulated Pure Pursuit（默认）；mppi: 模型预测路径积分'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
