"""整机启动：FAST-LIO + 重定位 + Nav2 + 底盘/安全/任务（仿真与实车同一套，仅 LIO 输入格式与底盘不同）。

速度链：Nav2 controller → velocity_smoother → collision_monitor → cmd_vel_localized → relocalization 门控(ready) → cmd_vel_gated
        cmd_vel_joy / cmd_vel_gated → twist_mux → cmd_vel_mux → safety_guard → cmd_vel_out → 底盘 | Gazebo
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(pkg):
    return Path(get_package_share_directory(pkg))


def speed_params(speed, sim):
    # auto：仿真 0.8 m/s 快速验证，实车 normal(0.35 m/s)
    if speed == 'auto':
        speed = '0.2' if sim else 'normal'
    p = {'hard_limit_linear': 0.5 if sim else 0.6, 'hard_limit_angular': 1.0 if sim else 0.6}
    if speed in ('slow', 'normal', 'fast'):
        p['level'] = speed
    else:
        p['max_linear'] = float(speed)
    return p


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
            launch_arguments={'x': get('x'), 'y': get('y'), 'yaw': get('yaw'), 'headless': get('gui') != 'true' and 'true' or 'false'}.items()))
    elif get('chassis_backend') == 'grinder_remote':
        actions.append(Node(
            package='grinder_remote', executable='grinder_remote', name='grinder_remote', output='screen',
            parameters=[str(share('grinder_remote') / 'config' / 'grinder_remote.yaml'),
                        {'port': get('grinder_port'),
                         'baud': int(get('grinder_baud')),
                         'slave_id': int(get('grinder_slave_id'))}]))
    elif get('chassis_backend') != 'none':
        actions.append(Node(
            package='rs_drivers', executable='chassis_node', name='chassis', output='screen',
            parameters=[str(share('rs_drivers') / 'config' / 'chassis.yaml'), {'backend': get('chassis_backend')}]))

    nav_args = {
        'pcd_path': get('pcd_path'), 'map_yaml': get('map_yaml'), 'use_sim_time': sim_time,
        'start_nav2': get('start_nav2'), 'rviz': get('rviz'), 'controller': get('controller'), 'gated_cmd_topic': 'cmd_vel_gated',
        'enable_collision_monitor': get('enable_collision_monitor'),
        'ground_truth_localization': get('ground_truth_localization'),
        'gt_pos_noise_std': get('gt_pos_noise_std'), 'gt_yaw_noise_std': get('gt_yaw_noise_std'),
        'gt_confidence': get('gt_confidence'),
        'fastlio_config': str(share('fast_lio') / 'config' /
                              ('mid360_sim.yaml' if sim else ('mid360_rk3588.yaml' if get('platform') == 'rk3588'
                                                             else 'mid360_real.yaml'))),
        'start_lidar': 'false' if sim else 'true',
        'mount_config': str(bringup / 'config' / ('mount_sim.yaml' if sim else 'mount.yaml')),
        # 仿真：出生点已知，且真值地图坐标 = Gazebo 世界坐标 → 直接作为定位初值
        'use_initial_pose': 'true' if (sim and get('global_init') == 'false') else 'false',
        'initial_x': get('x'), 'initial_y': get('y'), 'initial_yaw': get('yaw'),
    }
    navigation = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(bringup / 'launch' / 'navigation.launch.py')), launch_arguments=nav_args.items())
    if sim:
        # 仿真：等 Gazebo 时钟在走、雷达出数、车落地静止后，再启动 FAST-LIO / 定位 / Nav2 / RViz
        wait = ExecuteProcess(
            cmd=['python3', str(share('rs_simulation') / 'scripts' / 'wait_for_sim_ready.py'),
                 '--stable-time', get('sim_settle_time'), '--ros-args', '-p', 'use_sim_time:=true'],
            name='wait_for_sim_ready', output='screen')
        actions += [wait, RegisterEventHandler(OnProcessExit(
            target_action=wait,
            on_exit=lambda event, ctx: [navigation] if event.returncode == 0 and not ctx.is_shutdown
            else [LogInfo(msg='Gazebo not ready (timeout), navigation NOT started')]))]
    else:
        actions.append(navigation)
    enable_safety = get('enable_safety') == 'true'
    if enable_safety:
        actions += [
            Node(package='twist_mux', executable='twist_mux', output='screen',
                 parameters=[str(share('rs_safety') / 'config' / 'twist_mux.yaml'), st],
                 remappings=[('cmd_vel_out', 'cmd_vel_mux')]),
            Node(package='rs_safety', executable='goal_hold', output='screen', parameters=[st]),
            Node(package='rs_safety', executable='speed_manager', output='screen',
                 parameters=[st, speed_params(get('speed'), sim)]),
            Node(package='rs_safety', executable='safety_guard', output='screen',
                 parameters=[str(share('rs_safety') / 'config' / 'safety.yaml'), st]),
        ]
    else:
        # 2026-11-29 临时架构调整：完全跳过安全层（twist_mux/goal_hold/speed_manager/
        # safety_guard 均不启动），只看控制器输出本身，先调参数。coverage_node 的
        # cmd_topic 在 coverage.yaml 里已改为直接发 cmd_vel_out（跳过整条安全链路）。
        # 没有急停/限速/定位门控/碰撞停车，任何保护都不剩。重新上车清扫作业前必须
        # 显式传 enable_safety:=true，并把 coverage.yaml 的 cmd_topic 改回
        # cmd_vel_smoothed，恢复经 collision_monitor→定位门控→twist_mux→safety_guard
        # 的完整链路——不能让这个临时配置被当作正式运行状态。
        actions.append(LogInfo(msg='[enable_safety:=false] 安全层未启动（用户显式传了 false）：无急停/限速/避障保护，仅用于参数调试'))
    actions.append(Node(package='rs_mission', executable='mission_manager', output='screen', parameters=[st]))
    if get('start_coverage') == 'true':
        actions.append(Node(package='rs_navigation', executable='coverage_node', name='coverage', output='screen',
             parameters=[str(share('rs_navigation') / 'config' / 'coverage.yaml'), st,
                         *([{'plan.sweep_angle': float(get('sweep_angle'))}] if get('sweep_angle') != 'auto' else []),
                         *([{'plan.clean_width': float(get('clean_width'))}] if get('clean_width') != '' else [])]))
    actions.append(ExecuteProcess(
        cmd=['ros2', 'run', 'rs_app_bridge', 'app_bridge', '--host', '192.168.1.219', '--port', get('app_bridge_port')],
        name='app_bridge', output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='real', choices=['real', 'sim']),
        DeclareLaunchArgument('model', default_value='diff_mid360'),
        DeclareLaunchArgument('pcd_path', description='先验地图 PCD（同名 .yaml/.pgm 自动加载）'),
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('start_coverage', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_nav2', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi']),
        DeclareLaunchArgument('enable_collision_monitor', default_value='false', choices=['true', 'false'],
                              description='2026-11-28 临时默认关闭：collision_monitor 报的点云延迟(1~2s)尚未查清，'
                                          '只看 Nav2/控制效果时关闭；上车清扫前必须显式设 true 重新打开。'),
        DeclareLaunchArgument('chassis_backend', default_value='grinder_remote',
                              description='grinder_remote（Modbus）| serial_v1 | mock | none'),
        DeclareLaunchArgument('grinder_port', default_value='/dev/ttyS3'),
        DeclareLaunchArgument('grinder_baud', default_value='19200'),
        DeclareLaunchArgument('grinder_slave_id', default_value='1'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('global_init', default_value='false', choices=['true', 'false'],
                              description='仿真中 true = 不给初值，测试 KISS-Matcher 全局重定位'),
        DeclareLaunchArgument('platform', default_value='pc', choices=['pc', 'rk3588'],
                              description='rk3588：FAST-LIO 用 mid360_rk3588.yaml（低占用）'),
        DeclareLaunchArgument('enable_safety', default_value='true', choices=['true', 'false'],
                              description='2026-12-01 默认打开：twist_mux/goal_hold/speed_manager/'
                                          'safety_guard 生效，急停/限速/定位门控默认'
                                          '保护。coverage.yaml 的 cmd_topic 已同步改回 '
                                          'cmd_vel_smoothed。避障（enable_collision_monitor）仍默认'
                                          '关闭，待调试。'),
        DeclareLaunchArgument('ground_truth_localization', default_value='false', choices=['true', 'false'],
                              description='仅 mode:=sim 时生效：跳过 FAST-LIO/KISS-Matcher/small_gicp，'
                                          '直接用 Gazebo 真值当 /global_pose，仅用于 App 接口联调。'),
        DeclareLaunchArgument('gt_pos_noise_std', default_value='0.0'),
        DeclareLaunchArgument('gt_yaw_noise_std', default_value='0.0'),
        DeclareLaunchArgument('gt_confidence', default_value='97.0'),
        DeclareLaunchArgument('speed', default_value='auto',
                              description='auto（仿真 0.8 / 实车 normal）| slow | normal | fast | 线速度 m/s'),
        DeclareLaunchArgument('sweep_angle', default_value='auto', description='清扫方向（度）或 auto'),
        DeclareLaunchArgument('clean_width', default_value='', description='清扫宽度 m，空=用 coverage.yaml'),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false'],
                              description='仿真是否显示 Gazebo 窗口（false 只跑服务端，省资源）'),
        DeclareLaunchArgument('sim_settle_time', default_value='3.0',
                              description='仿真：IMU 静止持续多少秒后才启动定位导航'),
        DeclareLaunchArgument('app_bridge_port', default_value='8000',
                              description='App 接口桥接 FastAPI 监听端口'),
        DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=setup),
    ])
