#!/usr/bin/env bash
set -Ee

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace_root="$(cd -- "$script_dir/../../.." && pwd)"
if [[ -f "$workspace_root/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$workspace_root/install/setup.bash"
fi
set -u

declare -A args=(
  [mode]=real [model]=diff_mid360 [pcd_path]='' [map_yaml]=''
  [start_nav2]=true [controller]=rpp [chassis_backend]=grinder_remote
  [grinder_port]=/dev/ttyS3 [grinder_baud]=19200 [grinder_slave_id]=1
  [rviz]=false [global_init]=false [platform]=pc [speed]=auto
  [sweep_angle]=auto [clean_width]='' [gui]=false [sim_settle_time]=3.0
  [enable_safety]=true
  [enable_collision_monitor]=false
  [ground_truth_localization]=false [gt_pos_noise_std]=0.0 [gt_yaw_noise_std]=0.0 [gt_confidence]=97.0
  [app_bridge_port]=8000
  [x]=0.0 [y]=0.0 [yaw]=0.0
)

if [[ "${1:-}" == -h || "${1:-}" == --help ]]; then
  cat <<'HELP'
Start the robot stack as individual ROS processes without ros2 launch.

Usage: system.sh name:=value ...

Required argument:
  pcd_path:=/path/to/map.pcd

Common arguments:
  mode:=real|sim  model:=diff_mid360  platform:=pc|rk3588
  start_nav2:=true|false  controller:=rpp|mppi  rviz:=true|false
  chassis_backend:=serial_v1|mock|none|grinder_remote  speed:=auto|slow|normal|fast|MPS
  enable_safety:=true|false (默认 true，2026-12-01 起默认开启安全层)
  enable_collision_monitor:=true|false (默认 false，2026-11-28 临时关闭，点云避障，上车前必须开)
  ground_truth_localization:=true|false (仅 mode:=sim 生效，默认 false：跳过真实定位链路，用 Gazebo 真值当 /global_pose，仅用于 App 接口联调)
  map_yaml:=/path/to/map.yaml  gui:=true|false  x:=0.0 y:=0.0 yaw:=0.0
  app_bridge_port:=8000 (App 接口桥接 FastAPI 监听端口)

Press Ctrl-C to stop all started processes.
HELP
  exit 0
fi

for argument in "$@"; do
  [[ "$argument" == *:=* ]] || { echo "Expected launch-style argument name:=value, got: $argument" >&2; exit 2; }
  key="${argument%%:=*}"
  value="${argument#*:=}"
  [[ -v "args[$key]" ]] || { echo "Unknown argument: $key" >&2; exit 2; }
  args["$key"]="$value"
done

for choice in 'mode:real:sim' 'controller:rpp:mppi' 'platform:pc:rk3588' \
              'start_nav2:true:false' 'rviz:true:false' 'global_init:true:false' \
              'enable_collision_monitor:true:false' \
              'enable_safety:true:false' \
              'ground_truth_localization:true:false' \
              'gui:true:false'; do
  IFS=: read -r key first second <<< "$choice"
  [[ "${args[$key]}" == "$first" || "${args[$key]}" == "$second" ]] || {
    echo "$key must be $first or $second" >&2
    exit 2
  }
done

if [[ -z "${args[pcd_path]}" ]]; then
  echo 'pcd_path:=/path/to/map.pcd is required' >&2
  exit 2
fi

share() { ros2 pkg prefix --share "$1"; }
bringup_share="$(share rs_bringup)"
navigation_share="$(share rs_navigation)"
simulation_share="$(share rs_simulation)"
description_share="$(share rs_description)"
fast_lio_share="$(share fast_lio)"
sim=false
[[ "${args[mode]}" == sim ]] && sim=true
use_sim_time=false
$sim && use_sim_time=true

fastlio_config="$fast_lio_share/config/mid360_real.yaml"
mount_config="$bringup_share/config/mount.yaml"
if $sim; then
  fastlio_config="$fast_lio_share/config/mid360_sim.yaml"
  mount_config="$bringup_share/config/mount_sim.yaml"
elif [[ "${args[platform]}" == rk3588 ]]; then
  fastlio_config="$fast_lio_share/config/mid360_rk3588.yaml"
fi

map_yaml="${args[map_yaml]}"
inferred_map="${args[pcd_path]%.*}.yaml"
if [[ -z "$map_yaml" && ( "${args[start_nav2]}" == true || -f "$inferred_map" ) ]]; then
  map_yaml="$inferred_map"
fi
if [[ -n "$map_yaml" && ! -f "$map_yaml" ]]; then
  echo "Map YAML does not exist: $map_yaml" >&2
  exit 2
fi
if [[ "${args[start_nav2]}" == true && -z "$map_yaml" ]]; then
  echo 'Nav2 requires map_yaml:=... or a matching YAML beside pcd_path' >&2
  exit 2
fi

declare -a pids=()
shutdown() {
  trap - INT TERM EXIT
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap shutdown INT TERM EXIT

start_process() {
  local label="$1"
  shift
  echo "Starting $label"
  "$@" &
  pids+=("$!")
}

start_node() {
  local package="$1" executable="$2" label="$3"
  shift 3
  start_process "$label" ros2 run "$package" "$executable" "$@"
}

# Description and simulation infrastructure
robot_description="$(xacro "$description_share/urdf/${args[model]}.urdf.xacro" sim:="$use_sim_time")"
start_node robot_state_publisher robot_state_publisher robot_state_publisher \
  --ros-args -p "robot_description:=$robot_description" -p "use_sim_time:=$use_sim_time"

if $sim; then
  export IGN_GAZEBO_RESOURCE_PATH="$simulation_share/worlds${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
  world="$simulation_share/worlds/factory.sdf"
  if [[ "${args[gui]}" == true ]]; then
    start_process gazebo gz sim -r "$world"
  else
    start_process gazebo gz sim -r -s "$world"
  fi
  start_node ros_gz_sim create gazebo_create \
    -topic robot_description -name robot -allow_renaming false \
    -x "${args[x]}" -y "${args[y]}" -z 0.003 -Y "${args[yaw]}" \
    --ros-args -p use_sim_time:=true
  start_node ros_gz_bridge parameter_bridge gz_bridge \
    --ros-args -p "config_file:=$simulation_share/config/gz_bridge.yaml" \
    -p use_sim_time:=true -p qos_overrides./livox/lidar.publisher.reliability:=best_effort \
    -r __node:=gz_bridge
elif [[ "${args[chassis_backend]}" == grinder_remote ]]; then
  start_node grinder_remote grinder_remote grinder_remote \
    --ros-args --params-file "$(share grinder_remote)/config/grinder_remote.yaml" -p "port:=${args[grinder_port]}" -p "baud:=${args[grinder_baud]}" \
    -p "slave_id:=${args[grinder_slave_id]}"
elif [[ "${args[chassis_backend]}" != none ]]; then
  start_node rs_drivers chassis_node chassis \
    --ros-args --params-file "$(share rs_drivers)/config/chassis.yaml" \
    -p "backend:=${args[chassis_backend]}"
fi

if $sim; then
  python3 "$(share rs_simulation)/scripts/wait_for_sim_ready.py" \
    --stable-time "${args[sim_settle_time]}" --ros-args -p use_sim_time:=true
fi

# LiDAR, FAST-LIO, transforms, and localization
if ! $sim; then
  livox_config="$bringup_share/config/mid360s_config.json"
  start_node livox_ros_driver2 livox_ros_driver2_node livox_lidar_publisher \
    --ros-args -r __node:=livox_lidar_publisher \
    -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
    -p output_data_type:=0 -p frame_id:=livox_frame -p "user_config_path:=$livox_config"

  if [[ "$(python3 -c 'import yaml,sys; print(str(yaml.safe_load(open(sys.argv[1])).get("enabled", False)).lower())' "$mount_config")" == true ]]; then
    transform_output="$(python3 - "$mount_config" "$fastlio_config" <<'PY'
import sys
import numpy as np
import yaml

mount = yaml.safe_load(open(sys.argv[1]))
with open(sys.argv[2]) as stream:
    config = yaml.safe_load(stream)
mapping = {}
for scope in ('/**', 'laser_mapping', '/laser_mapping'):
    mapping.update(config.get(scope, {}).get('ros__parameters', {}).get('mapping', {}))
if mapping.get('extrinsic_est_en', True):
    raise SystemExit('mid360 mount requires mapping.extrinsic_est_en: false')
rotation = np.asarray(mapping['extrinsic_R'], dtype=float).reshape(3, 3)
translation = np.asarray(mapping['extrinsic_T'], dtype=float).reshape(3)
roll, pitch, yaw = mount['base_rpy_in_lidar']
cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
lidar_from_base = np.eye(4)
lidar_from_base[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                           [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                           [-sp, cp*sr, cp*cr]]
lidar_from_base[:3, 3] = mount['base_in_lidar']
base_from_lidar = np.linalg.inv(lidar_from_base)

def quaternion(matrix):
    r = matrix[:3, :3]
    w = np.sqrt(max(0.0, 1.0 + np.trace(r))) / 2.0
    x = np.copysign(np.sqrt(max(0.0, 1.0+r[0,0]-r[1,1]-r[2,2]))/2.0, r[2,1]-r[1,2])
    y = np.copysign(np.sqrt(max(0.0, 1.0-r[0,0]+r[1,1]-r[2,2]))/2.0, r[0,2]-r[2,0])
    z = np.copysign(np.sqrt(max(0.0, 1.0-r[0,0]-r[1,1]+r[2,2]))/2.0, r[1,0]-r[0,1])
    return x, y, z, w

lidar_from_imu = np.eye(4)
lidar_from_imu[:3, :3] = rotation.T
imu_in_lidar = -rotation.T @ translation
for name, parent, child, xyz, matrix in (
    ('base_to_mid360', 'base_footprint', mount['lidar_frame'], base_from_lidar[:3, 3], base_from_lidar),
    ('mid360_to_imu', mount['lidar_frame'], 'imu_link', imu_in_lidar, lidar_from_imu),
):
    print(' '.join(map(str, (name, parent, child, *xyz, *quaternion(matrix)))))
PY
    )"
    mapfile -t transforms <<< "$transform_output"
    for transform in "${transforms[@]}"; do
      read -r name parent child x y z qx qy qz qw <<< "$transform"
      start_node tf2_ros static_transform_publisher "$name" \
        --frame-id "$parent" --child-frame-id "$child" \
        --x "$x" --y "$y" --z "$z" --qx "$qx" --qy "$qy" --qz "$qz" --qw "$qw" \
        --ros-args -r "__node:=$name"
    done
  fi
fi

# 仿真直通真值定位（仅 mode:=sim 且 ground_truth_localization:=true 时启用）：跳过
# FAST-LIO/KISS-Matcher/small_gicp 整条链路，直接用 Gazebo 真值当 /global_pose。
# 理由见《系统运行逻辑复盘.md》第四节——这是为了跑通 App 接口联调，不是测试定位算法。
if $sim && [[ "${args[ground_truth_localization]:-false}" == true ]]; then
  start_node rs_simulation ground_truth_localizer ground_truth_localizer \
    --ros-args -p use_sim_time:=true -p base_frame:=base_footprint \
    -p "pos_noise_std:=${args[gt_pos_noise_std]:-0.0}" \
    -p "yaw_noise_std:=${args[gt_yaw_noise_std]:-0.0}" \
    -p "confidence:=${args[gt_confidence]:-97.0}"
else
  start_node fast_lio fastlio_mapping laser_mapping \
    --ros-args -r __node:=laser_mapping --params-file "$fastlio_config" -p "use_sim_time:=$use_sim_time" \
    -p publish.tf_en:=false -p publish.scan_publish_en:=true \
    -p publish.map_en:=false -p pcd_save.pcd_save_en:=false
  start_node rs_localization lio_bridge lio_bridge \
    --ros-args -p "mapping:=false" -p "use_sim_time:=$use_sim_time" \
    -p imu_frame:=imu_link -p base_frame:=base_footprint -p odom_at_imu:=false

  initial_pose=false
  if $sim && [[ "${args[global_init]}" == false ]]; then initial_pose=true; fi
  start_node rs_localization relocalization relocalization \
    --ros-args --params-file "$bringup_share/config/localization.yaml" \
    -p "use_sim_time:=$use_sim_time" -p base_frame:=base_footprint \
    -p "pcd_path:=${args[pcd_path]}" -p "gate_navigation_commands:=${args[start_nav2]}" \
    -p "initial_pose.enabled:=$initial_pose" -p "initial_pose.x:=${args[x]}" \
    -p "initial_pose.y:=${args[y]}" -p "initial_pose.yaw:=${args[yaw]}" \
    -r cmd_vel:=cmd_vel_gated
fi

if [[ -n "$map_yaml" ]]; then
  start_node nav2_map_server map_server map_server \
    --ros-args -p "use_sim_time:=$use_sim_time" -p "yaml_filename:=$map_yaml"
  start_node nav2_lifecycle_manager lifecycle_manager lifecycle_manager_localization \
    --ros-args -r __node:=lifecycle_manager_localization \
    -p "use_sim_time:=$use_sim_time" -p autostart:=true -p 'node_names:=[map_server]'
fi

if [[ "${args[rviz]}" == true ]]; then
  start_node rviz2 rviz2 rviz2 -d "$bringup_share/rviz/slam.rviz" \
    --ros-args -p "use_sim_time:=$use_sim_time"
fi

# System safety, mission, and coverage nodes
# 2026-12-01：进入交付/App联调阶段，enable_safety 默认改为 true，急停/看门狗/硬限速
# 默认生效。coverage.yaml 的 cmd_topic 已同步改回 cmd_vel_smoothed，重新走
# collision_monitor(旁路)→定位门控→twist_mux→safety_guard 的完整链路。避障
# （enable_collision_monitor）仍保持关闭，待点云延迟根因排查清楚再开。
if [[ "${args[enable_safety]}" == true ]]; then
  start_node twist_mux twist_mux twist_mux \
    --ros-args --params-file "$(share rs_safety)/config/twist_mux.yaml" \
    -p "use_sim_time:=$use_sim_time" -r cmd_vel_out:=cmd_vel_mux
  start_node rs_safety goal_hold goal_hold --ros-args -p "use_sim_time:=$use_sim_time"
  if $sim; then
    hard_limit_linear=0.5
    hard_limit_angular=1
  else
    hard_limit_linear=0.6
    hard_limit_angular=0.6
  fi
  speed_args=(--ros-args -p "use_sim_time:=$use_sim_time" \
    -p "hard_limit_linear:=$hard_limit_linear" -p "hard_limit_angular:=$hard_limit_angular")
  speed="${args[speed]}"
  if [[ "$speed" == auto ]]; then
    if $sim; then speed=0.2; else speed=normal; fi
  fi
  if [[ "$speed" == slow || "$speed" == normal || "$speed" == fast ]]; then
    speed_args+=(-p "level:=$speed")
  else
    speed_args+=(-p "max_linear:=$speed")
  fi
  start_node rs_safety speed_manager speed_manager "${speed_args[@]}"
  start_node rs_safety safety_guard safety_guard \
    --ros-args --params-file "$(share rs_safety)/config/safety.yaml" -p "use_sim_time:=$use_sim_time"
else
  echo '[enable_safety:=false] 安全层未启动：无急停/限速/避障保护，仅用于参数调试'
fi
start_node rs_mission mission_manager mission_manager --ros-args -p "use_sim_time:=$use_sim_time"
coverage_args=(--ros-args --params-file "$(share rs_navigation)/config/coverage.yaml" -p "use_sim_time:=$use_sim_time")
[[ "${args[sweep_angle]}" == auto ]] || coverage_args+=(-p "plan.sweep_angle:=${args[sweep_angle]}")
[[ -z "${args[clean_width]}" ]] || coverage_args+=(-p "plan.clean_width:=${args[clean_width]}")
start_node rs_navigation coverage_node coverage -r __node:=coverage "${coverage_args[@]}"
start_node rs_app_bridge app_bridge app_bridge \
  --host 192.168.1.219 --port "${args[app_bridge_port]:-8000}"

if [[ "${args[start_nav2]}" == true ]]; then
  python3 "$bringup_share/scripts/wait_for_localization.py" --ros-args -p "use_sim_time:=$use_sim_time"

  nav_params=(--ros-args --params-file "$navigation_share/config/nav2_lowspeed.yaml")
  if [[ "${args[controller]}" == mppi ]]; then
    nav_params+=(--params-file "$navigation_share/config/controller_mppi.yaml")
  fi
  if $sim; then nav_params+=(--params-file "$navigation_share/config/sim_overrides.yaml"); fi
  bt_xml="$navigation_share/behavior_trees/navigate_lowspeed.xml"
  remap_args=(-r /tf:=tf -r /tf_static:=tf_static)
  nav_nodes=(
    'nav2_controller controller_server cmd_vel:=cmd_vel_nav'
    'nav2_planner planner_server'
    'nav2_behaviors behavior_server cmd_vel:=cmd_vel_nav'
    'nav2_bt_navigator bt_navigator'
    'nav2_waypoint_follower waypoint_follower'
    'nav2_velocity_smoother velocity_smoother cmd_vel:=cmd_vel_nav'
  )
  # 2026-11-28 临时默认关闭：collision_monitor 报的点云延迟(1~2s)尚未查清根因，
  # enable_collision_monitor:=true 才启动；默认改用 topic_tools relay 原样转发
  # cmd_vel_smoothed → cmd_vel_localized，不做任何点云避障。上车清扫前必须显式
  # 传 enable_collision_monitor:=true 重新打开，不能让这个开关被忽略带上车。
  node_names='[controller_server, planner_server, behavior_server, bt_navigator, waypoint_follower, velocity_smoother]'
  if [[ "${args[enable_collision_monitor]}" == true ]]; then
    nav_nodes+=('nav2_collision_monitor collision_monitor')
    node_names='[controller_server, planner_server, behavior_server, bt_navigator, waypoint_follower, velocity_smoother, collision_monitor]'
  fi
  for entry in "${nav_nodes[@]}"; do
    read -r package executable remapping <<< "$entry"
    node_args=("${nav_params[@]}" -p "use_sim_time:=$use_sim_time" \
      -p "default_nav_to_pose_bt_xml:=$bt_xml" "${remap_args[@]}")
    [[ -z "${remapping:-}" ]] || node_args+=(-r "$remapping")
    start_node "$package" "$executable" "$executable" "${node_args[@]}"
  done
  if [[ "${args[enable_collision_monitor]}" != true ]]; then
    # 自带转发节点，不依赖 ros-humble-topic-tools（2026-11-28 实测该包未安装会导致
    # launch/脚本整体失败，详见 nav2.launch.py 同一处的注释）
    start_node rs_navigation twist_relay collision_monitor_bypass \
      --ros-args -p "use_sim_time:=$use_sim_time" -p in_topic:=cmd_vel_smoothed -p out_topic:=cmd_vel_localized
  fi
  start_node nav2_lifecycle_manager lifecycle_manager lifecycle_manager_navigation \
    --ros-args -r __node:=lifecycle_manager_navigation \
    -p "use_sim_time:=$use_sim_time" -p autostart:=true -p bond_timeout:=4.0 \
    -p "node_names:=$node_names"
fi

echo 'All configured processes are running. Press Ctrl-C to stop them.'
wait
