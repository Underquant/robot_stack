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

NODES_BASE = [
    ('controller_server', 'nav2_controller', [('cmd_vel', 'cmd_vel_nav')]),
    ('planner_server', 'nav2_planner', []),
    ('behavior_server', 'nav2_behaviors', [('cmd_vel', 'cmd_vel_nav')]),
    ('bt_navigator', 'nav2_bt_navigator', []),
    ('waypoint_follower', 'nav2_waypoint_follower', []),
    ('velocity_smoother', 'nav2_velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
]
COLLISION_MONITOR = ('collision_monitor', 'nav2_collision_monitor', [])


def setup(context):
    share = Path(get_package_share_directory('rs_navigation'))
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    sim = get('use_sim_time') == 'true'
    enable_collision = get('enable_collision_monitor') == 'true'
    nodes = [*NODES_BASE, *([COLLISION_MONITOR] if enable_collision else [])]
    params = [get('params_file')]
    if get('controller') == 'mppi':
        params.append(str(share / 'config' / 'controller_mppi.yaml'))
    if sim:
        params.append(str(share / 'config' / 'sim_overrides.yaml'))
    rewritten = [RewrittenYaml(source_file=p, convert_types=True, param_rewrites={
        'use_sim_time': get('use_sim_time'),
    }) for p in params]
    actions = []
    for name, pkg, remaps in nodes:
        node_params = [*rewritten, {'use_sim_time': sim}]
        if name == 'bt_navigator':
            # RewrittenYaml 只能替换已存在的叶节点；行为树路径不在 YAML 中时必须显式传入，
            # 否则会静默使用 Nav2 默认树，丢失本工程的 goal_checker_id 和恢复策略。
            node_params.append({'default_nav_to_pose_bt_xml': str(
                share / 'behavior_trees' / 'navigate_lowspeed.xml')})
        # use_sim_time 必须显式传入：RewrittenYaml 只改写 YAML 里已有的键，nav2_lowspeed.yaml 没写这个键，
        # 不显式传入时 Nav2 节点会用墙钟，与仿真时钟（/clock）对不上
        actions.append(Node(package=pkg, executable=name, name=name, output='screen',
                            parameters=node_params, remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), *remaps]))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
        output='screen', parameters=[{'use_sim_time': sim, 'autostart': True, 'bond_timeout': 4.0,
                                      'node_names': [n for n, _, _ in nodes]}]))
    if not enable_collision:
        # collision_monitor 未启动时它原来的中间环节(cmd_vel_smoothed → cmd_vel_localized)
        # 必须有人接上，否则速度链在这里断掉、车完全不会动。topic_tools relay 原样转发。
        # 2026-11-28：collision_monitor 报的点云延迟(1~2s)尚未查清根因，用户要求先关闭
        # 碰撞检测只看 Nav2/控制效果——这是临时绕过，不是碰撞检测本身没问题的结论；
        # 重新打开前必须恢复，不能让这个开关在没人注意的情况下一直关着上车。
        # 自带的最小转发节点，不依赖 ros-humble-topic-tools（2026-11-28 实测该包在
        # RK3588 上未安装，用 topic_tools/relay 会导致整个 launch 直接报
        # "package 'topic_tools' not found" 失败退出，连同一 launch 里其余本该
        # 正常启动的 Nav2 节点也一起没起来——这正是当时 /cmd_vel_mux 及以下全部
        # 没有发布者的原因，不是定位或 coverage 的问题。）
        actions.append(Node(package='rs_navigation', executable='twist_relay', name='collision_monitor_bypass',
                            output='screen',
                            parameters=[{'use_sim_time': sim, 'in_topic': 'cmd_vel_smoothed',
                                        'out_topic': 'cmd_vel_localized'}]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('rs_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2_lowspeed.yaml')),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi'],
                              description='rpp: Regulated Pure Pursuit（默认）；mppi: 模型预测路径积分'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_collision_monitor', default_value='false', choices=['true', 'false'],
                              description='2026-11-28 临时默认关闭：collision_monitor 报的点云延迟(1~2s)'
                                          '尚未查清根因，用户要求先关闭碰撞检测只看 Nav2 效果。'
                                          '关闭时 cmd_vel_smoothed 直接 relay 到 cmd_vel_localized，'
                                          '不做任何点云避障，上车清扫前必须显式设 true 重新打开。'),
        OpaqueFunction(function=setup),
    ])
