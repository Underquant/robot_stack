#!/usr/bin/env bash
# robot_stack 分模块启动脚本：每个模块独立进程组、独立日志，可单独启停 / 重启 / 看日志。
#
#   scripts/robot.sh start [模块...]     不带模块 = 导航全栈（顺序启动，带就绪等待）
#   scripts/robot.sh stop  [模块...]     不带模块 = 全部（逆序）
#   scripts/robot.sh restart 模块...
#   scripts/robot.sh status
#   scripts/robot.sh log 模块            tail -f 该模块日志
#   scripts/robot.sh net                 检查雷达网络（IP / 端口 / 连通性 / 残留进程）
#   scripts/robot.sh system              开机常驻模块 + coverage + App Bridge
#   scripts/robot.sh mapping             建图（tf + chassis + lidar + lio_map + safety）
#
# 模块：tf sim chassis lidar lio lio_map loc nav safety app(mission+coverage) bridge(App接口服务) rviz
# 配置：scripts/robot.env（可用环境变量覆盖，例如 PCD=... scripts/robot.sh start）
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(dirname "$HERE")}"
[ -f "$HERE/robot.env" ] && source "$HERE/robot.env"
MACHINE_ARCH=$(uname -m)
case "${RS_SIMULATION:-auto}" in
  true|1|yes) SIMULATION=true ;;
  false|0|no) SIMULATION=false ;;
  *) case "$MACHINE_ARCH" in x86_64|amd64|i386|i486|i586|i686) SIMULATION=true ;; *) SIMULATION=false ;; esac ;;
esac
if [ "$SIMULATION" = true ]; then
  : "${PLATFORM:=pc}" "${CHASSIS:=none}"
else
  : "${PLATFORM:=rk3588}" "${CHASSIS:=serial_v1}"
fi
: "${SPEED:=normal}" "${CONTROLLER:=rpp}" "${PCD:=}" "${MAP_YAML:=}"
: "${LOG_ROOT:=$HOME/robot_logs}" "${LIDAR_IFACE:=eth0}" "${RS_MAPS_DIR:=$WS/maps}"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

share() { ros2 pkg prefix "$1" 2>/dev/null | sed "s|\$|/share/$1|"; }
configure_modules() {
  S_BRINGUP=$(share rs_bringup); S_NAV=$(share rs_navigation); S_SAFETY=$(share rs_safety)
  S_DRIVERS=$(share rs_drivers); S_FASTLIO=$(share fast_lio)
  : "${LIVOX_CFG:=$S_BRINGUP/config/mid360s_config.json}"
  if [ "$SIMULATION" = true ]; then FASTLIO_CFG="$S_FASTLIO/config/mid360_sim.yaml"
  elif [ "$PLATFORM" = "rk3588" ]; then FASTLIO_CFG="$S_FASTLIO/config/mid360_rk3588.yaml"
  else FASTLIO_CFG="$S_FASTLIO/config/mid360_real.yaml"; fi
  if [ -z "$MAP_YAML" ] && [ -n "$PCD" ]; then MAP_YAML="${PCD%.*}.yaml"; fi
}

RUN_DIR="$LOG_ROOT/current"            # pid 与日志（每次 start 全栈时轮换）
mkdir -p "$RUN_DIR" || exit 1

c_ok()   { printf '\033[32m%s\033[0m\n' "$*"; }
c_warn() { printf '\033[33m%s\033[0m\n' "$*"; }
c_err()  { printf '\033[31m%s\033[0m\n' "$*"; }

# ------------------------------------------------------------------ 模块定义
# 每个模块 = 一个或多个命令；同一模块的命令放在同一进程组里
mod_cmds() {
  case "$1" in
    tf)
      if [ "$SIMULATION" = true ]; then
        cat <<EOF
ros2 launch rs_description description.launch.py sim:=true
EOF
        return 0
      fi
      cat <<EOF
ros2 launch rs_description description.launch.py sim:=false
ros2 launch rs_bringup mid360_mount.launch.py fastlio_config:=$FASTLIO_CFG
EOF
;;
    sim) [ "$SIMULATION" != true ] && return 0
      cat <<EOF
ros2 launch rs_simulation sim.launch.py headless:=${RS_GAZEBO_HEADLESS:-true}
EOF
;;
    chassis) { [ "$SIMULATION" = true ] || [ "$CHASSIS" = "none" ]; } && return 0
      if [ "$CHASSIS" = "grinder_remote" ]; then cat <<EOF
ros2 run grinder_remote grinder_remote --ros-args --params-file $(share grinder_remote)/config/grinder_remote.yaml -p port:=${GRINDER_PORT:-/dev/ttyS3}
EOF
        return 0; fi
      cat <<EOF
ros2 run rs_drivers chassis_node --ros-args -r __node:=chassis --params-file $S_DRIVERS/config/chassis.yaml -p backend:=$CHASSIS
EOF
;;
    lidar) [ "$SIMULATION" = true ] && return 0
      cat <<EOF
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -r __node:=livox_lidar_publisher -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame -p user_config_path:=$LIVOX_CFG
EOF
;;
    lio) cat <<EOF
ros2 run fast_lio fastlio_mapping --ros-args -r __node:=laser_mapping --params-file $FASTLIO_CFG -p use_sim_time:=$SIMULATION -p publish.tf_en:=false -p publish.scan_publish_en:=true -p publish.map_en:=false -p pcd_save.pcd_save_en:=false
ros2 run rs_localization lio_bridge --ros-args -p mapping:=false -p use_sim_time:=$SIMULATION -p imu_frame:=imu_link -p base_frame:=base_footprint
EOF
;;
    lio_map) cat <<EOF
ros2 run fast_lio fastlio_mapping --ros-args -r __node:=laser_mapping --params-file $FASTLIO_CFG -p use_sim_time:=$SIMULATION -p publish.tf_en:=false -p publish.scan_publish_en:=true -p publish.map_en:=false -p pcd_save.pcd_save_en:=false
ros2 run rs_localization lio_bridge --ros-args --params-file $S_BRINGUP/config/map_export.yaml -p mapping:=true -p use_sim_time:=$SIMULATION -p imu_frame:=imu_link -p base_frame:=base_footprint -p pcd_path:=$(printf '%q' "$RS_MAPS_DIR/map.pcd") -p export.directory:=$(printf '%q' "$RS_MAPS_DIR")
EOF
;;
    loc)
      if [ ! -f "$PCD" ] || [ ! -f "$MAP_YAML" ]; then
        c_err "loc: PCD 或 MAP_YAML 不存在（scripts/robot.env 或环境变量）" >&2
        return 1
      fi
      cat <<EOF
ros2 run rs_localization relocalization --ros-args --params-file $S_BRINGUP/config/localization.yaml -p pcd_path:=$(printf '%q' "$PCD") -p base_frame:=base_footprint -p gate_navigation_commands:=true -r cmd_vel:=cmd_vel_gated
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$(printf '%q' "$MAP_YAML")
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_localization -p autostart:=true -p node_names:=[map_server]
EOF
;;
    nav) cat <<EOF
ros2 launch rs_navigation nav2.launch.py params_file:=$S_NAV/config/nav2_lowspeed.yaml controller:=$CONTROLLER use_sim_time:=false enable_collision_monitor:=${ENABLE_COLLISION_MONITOR:-false}
EOF
;;
    safety)
      # 2026-11-29 临时架构调整：ENABLE_SAFETY=false（默认）时完全跳过安全层，
      # 只看控制器输出调参数，无急停/限速/避障保护。coverage.yaml 的 cmd_topic
      # 已改为直接发 cmd_vel_out。上车清扫前必须改回 true，并把 coverage.yaml
      # 的 cmd_topic 改回 cmd_vel_smoothed，恢复完整安全链路。
      #
      # 注意：这个函数的标准输出会被 start_mod 整段当作"要执行的命令列表"
      # （cmds=$(mod_cmds "$m")），这里不能用 c_warn/echo 打印提示——那样打印的文字
      # 会被当成命令去执行，报 "command not found"。跳过时必须直接返回空字符串，
      # 由 start_mod 已有的空字符串分支统一打印"跳过（未启用）"。
      [ "${ENABLE_SAFETY:-false}" != "true" ] && return 0
      if [[ "$SPEED" =~ ^(slow|normal|fast)$ ]]; then SP="-p level:=$SPEED"; else SP="-p max_linear:=$SPEED"; fi
      cat <<EOF
ros2 run twist_mux twist_mux --ros-args --params-file $S_SAFETY/config/twist_mux.yaml -r cmd_vel_out:=cmd_vel_mux
ros2 run rs_safety goal_hold
ros2 run rs_safety speed_manager --ros-args $SP -p hard_limit_linear:=0.6 -p hard_limit_angular:=0.6
ros2 run rs_safety safety_guard --ros-args --params-file $S_SAFETY/config/safety.yaml
EOF
;;
    app) cat <<EOF
ros2 run rs_mission mission_manager --ros-args -p use_sim_time:=$SIMULATION
ros2 run rs_navigation coverage_node --ros-args -r __node:=coverage --params-file $S_NAV/config/coverage.yaml -p use_sim_time:=$SIMULATION
EOF
;;
    bridge) cat <<EOF
env WS=$(printf '%q' "$WS") RS_MAPS_DIR=$(printf '%q' "$RS_MAPS_DIR") RS_ROBOT_SH=$(printf '%q' "$WS/scripts/robot.sh") RS_LOG_ROOT=$(printf '%q' "$LOG_ROOT") ros2 run rs_app_bridge app_bridge --host 192.168.1.219 --port ${APP_BRIDGE_PORT:-8000}
EOF
;;
    rviz) cat <<EOF
rviz2 -d $S_BRINGUP/rviz/slam.rviz
EOF
;;
    *) c_err "未知模块: $1"; return 1 ;;
  esac
}

ALL_NAV=(bridge tf sim chassis lidar lio loc safety nav app)
ALL_MAP=(tf sim chassis lidar lio_map safety)
SYSTEM_MODULES=(tf sim chassis lidar app bridge)
KNOWN=(bridge tf sim chassis lidar lio lio_map loc nav safety app rviz)
SYSTEM_STARTUP=false

pidfile() { echo "$RUN_DIR/$1.pid"; }
logfile() { echo "$RUN_DIR/$1.log"; }

is_running() {
  local pf; pf=$(pidfile "$1")
  [ -f "$pf" ] || return 1
  local pg; pg=$(cat "$pf")
  [[ "$pg" =~ ^[1-9][0-9]*$ ]] || return 1
  # A session with only zombies can still answer kill -0.
  ps -eo pgid=,sid=,stat= | awk -v pg="$pg" '$1 == pg && $2 == pg && $3 !~ /^Z/ { live = 1 } END { exit !live }'
}

module_running_in_nodes() {
  local module=$1 nodes=$2 node found
  if [ "$module" = sim ]; then
    [ "$SIMULATION" = true ] || return 1
    printf '%s\n' "$nodes" | grep -Eq '^/(gz_bridge|gazebo_create)$'
    return $?
  fi
  if [ "$module" = tf ]; then
    if [ "$SIMULATION" = true ]; then
      printf '%s\n' "$nodes" | grep -qx '/robot_state_publisher'
      return $?
    fi
    for node in robot_state_publisher base_to_mid360 mid360_to_imu; do
      printf '%s\n' "$nodes" | grep -qx "/$node" || return 1
    done
    return 0
  fi
  if [ "$SIMULATION" = true ] && [[ "$module" =~ ^(chassis|lidar)$ ]]; then
    printf '%s\n' "$nodes" | grep -qx '/gz_bridge'
    return $?
  fi
  found=$(printf '%s\n' "$nodes" | grep -E '^/(grinder_remote|chassis)$' || true)
  [ -n "$found" ]
}

external_module_running() {
  local nodes
  nodes=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null) || return 1
  module_running_in_nodes "$1" "$nodes"
}

# pid 文件显示"活着"，但实际不是本模块该有的 ROS 节点时判定为残留（例如整机异常重启后
# pid 文件未清理，系统里又恰好有别的进程复用了同一个 pgid 号）。
# 保守原则：pattern 为空（没有节点名可核验的模块）或 ros2 node list 本身调不通时，
# 一律当作"不确定"——不判定为残留，维持原来的"已在运行"行为，避免误杀真正在跑的进程。
_is_stale_pid() {
  local m=$1 pattern=$2
  [ -z "$pattern" ] && return 1              # 无法核验：保守地不认为是残留
  local nodes
  nodes=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null) || return 1
  if printf '%s\n' "$nodes" | grep -qE "^/($pattern)$"; then
    return 1                                 # 节点确实存在：真的在运行，不是残留
  fi
  return 0                                   # ROS 节点列表查得到、但没有这个模块的节点：残留
}

start_mod() {
  local m=$1
  local nodes pattern
  case "$m" in
    tf) pattern='robot_state_publisher|base_to_mid360|mid360_to_imu' ;;
    sim) pattern='gz_bridge|gazebo_create' ;;
    chassis) pattern='grinder_remote|chassis' ;;
    lidar) pattern='livox_lidar_publisher' ;;
    lio|lio_map) pattern='laser_mapping|lio_bridge' ;;
    loc) pattern='relocalization|map_server|lifecycle_manager_localization' ;;
    nav) pattern='controller_server|planner_server|bt_navigator|lifecycle_manager_navigation' ;;
    safety) pattern='twist_mux|safety_guard|goal_hold|speed_manager' ;;
    app) pattern='mission_manager|coverage' ;;
    bridge) pattern='app_bridge' ;;
    *) pattern='' ;;
  esac
  if is_running "$m"; then
    if _is_stale_pid "$m" "$pattern"; then
      c_warn "[$m] pid 文件指向的进程组存在，但未观察到对应 ROS 节点，按残留 pid 处理：清理后重试启动"
      local stale_pg; stale_pg=$(cat "$(pidfile "$m")" 2>/dev/null)
      kill -TERM -- "-$stale_pg" 2>/dev/null
      rm -f "$(pidfile "$m")"
    else
      c_warn "[$m] 已在运行"; return 0
    fi
  fi
  if [[ "$m" =~ ^(tf|sim|chassis|lidar)$ ]] && external_module_running "$m"; then
    c_warn "[$m] 常驻 ROS 节点已运行，跳过启动"
    return 0
  fi
  if { [ "$m" = lio_map ] && { is_running lio || is_running loc || is_running nav; }; } ||
     { [[ "$m" =~ ^(lio|loc|nav)$ ]] && is_running lio_map; }; then
    c_err "[$m] 建图与导航互斥，请先停止运行中的模式"
    return 1
  fi
  local cmds; cmds=$(mod_cmds "$m") || return 1
  [ -z "$cmds" ] && { c_warn "[$m] 跳过（未启用）"; return 0; }
  if [ -n "$pattern" ]; then
    nodes=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null) || {
      c_err "[$m] 无法检查 ROS 节点"
      return 1
    }
    nodes=$(printf '%s\n' "$nodes" | grep -E "^/($pattern)$" || true)
    if [ -n "$nodes" ]; then
      c_err "[$m] 已有由其它进程启动的节点: $nodes"
      return 3
    fi
  fi
  local log; log=$(logfile "$m")
  echo "===== $(date '+%F %T') start $m =====" >> "$log"
  # 新会话 = 新进程组：stop 时整组发信号，不留子进程
  setsid bash -c '
    trap "exit 0" TERM INT
    while IFS= read -r c; do
      [ -z "$c" ] && continue
      echo "+ $c"
      bash -c "$c" &
    done <<< "$1"
    # A module with multiple nodes is healthy only while all commands are alive.
    wait -n
    trap "" TERM
    kill -TERM 0
    wait
  ' _ "$cmds" >> "$log" 2>&1 < /dev/null 9>&- &
  echo $! > "$(pidfile "$m")"
  sleep 1
  if is_running "$m"; then c_ok "[$m] 已启动  日志: $log"; else c_err "[$m] 启动失败，看日志: $log"; tail -n 20 "$log"; return 1; fi
}

stop_mod() {
  local m=$1 pf; pf=$(pidfile "$m")
  if ! is_running "$m"; then rm -f "$pf"; return 0; fi
  local pg; pg=$(cat "$pf")
  kill -TERM -- "-$pg" 2>/dev/null
  for _ in $(seq 1 30); do is_running "$m" || break; sleep 0.3; done
  if is_running "$m"; then kill -KILL -- "-$pg" 2>/dev/null; fi
  rm -f "$pf"
  c_ok "[$m] 已停止"
}

# ------------------------------------------------------------------ 就绪等待
wait_topic() {   # wait_topic <topic> <超时秒> <说明>
  local t=$1 to=$2 what=$3
  printf '  等待 %s (%s) ...' "$what" "$t"
  if timeout "$to" ros2 topic echo --once --qos-reliability best_effort "$t" > /dev/null 2>&1; then c_ok " OK"; return 0; fi
  c_err " 超时 ${to}s"; return 1
}

after_start() {   # 关键模块启动后的就绪检查
  case "$1" in
    lidar)
      [ "$SYSTEM_STARTUP" = true ] && return 0
      wait_topic /livox/imu 15 "雷达 IMU" || { c_err "雷达无数据，先运行: $0 net"; return 1; } ;;
    lio|lio_map) wait_topic /odom 30 "LIO 里程计" || return $? ;;
    # 定位节点启动与定位收敛是两件事。App 通过状态接口观察 TRACKING，
    # 运动与作业接口会在定位未就绪时拒绝执行。
    loc) return 0 ;;
  esac
  return 0
}

# ------------------------------------------------------------------ 网络检查
net_check() {
  local host lidar
  host=$(python3 -c "import json,sys;d=json.load(open(sys.argv[1]));k=[k for k in d if k not in('lidar_summary_info','lidar_configs')][0];print(d[k]['host_net_info'][0]['host_ip'] if isinstance(d[k]['host_net_info'],list) else d[k]['host_net_info']['cmd_data_ip'])" "$LIVOX_CFG" 2>/dev/null)
  lidar=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['lidar_configs'][0]['ip'])" "$LIVOX_CFG" 2>/dev/null)
  echo "配置文件 : $LIVOX_CFG"
  echo "host_ip  : $host    lidar ip: $lidar    网口: $LIDAR_IFACE"
  if ip -4 addr show | grep -q "inet $host/"; then c_ok "✔ 本机有 $host"
  else c_err "✘ 本机没有 $host —— SDK 会 bind failed，且会把雷达的数据目的地址改成一个不存在的 IP"
       ip -4 -brief addr; fi
  if ping -c 2 -W 1 "$lidar" > /dev/null 2>&1; then c_ok "✔ 能 ping 通雷达 $lidar"; else c_err "✘ ping 不通雷达 $lidar"; fi
  local busy; busy=$(ss -ulpn 2>/dev/null | grep -E ':(56101|56201|56301|56401|56501)\b')
  if [ -n "$busy" ]; then c_warn "! Livox 端口已被占用（另一个驱动没退出？）"; echo "$busy"; else c_ok "✔ Livox 端口空闲"; fi
  local procs; procs=$(pgrep -af 'livox_ros_driver2_node|fastlio_mapping|lio_bridge|relocalization' || true)
  [ -n "$procs" ] && { c_warn "! 残留进程："; echo "$procs"; }
  echo "DDS: RMW=${RMW_IMPLEMENTATION:-default} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}"
}

status() {
  local ros_nodes=''
  ros_nodes=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null || true)
  if [ "${1:-}" = --plain ]; then
    for m in "${KNOWN[@]}"; do
      if is_running "$m" || { [[ "$m" =~ ^(tf|sim|chassis|lidar)$ ]] && module_running_in_nodes "$m" "$ros_nodes"; }; then
        printf '%s\n' "$m"
      fi
    done
    return 0
  fi
  printf '%-9s %-8s %s\n' 模块 状态 日志
  for m in "${KNOWN[@]}"; do
    if is_running "$m" || { [[ "$m" =~ ^(tf|sim|chassis|lidar)$ ]] && module_running_in_nodes "$m" "$ros_nodes"; }; then
      if is_running "$m"; then
        printf '%-9s \033[32m%-8s\033[0m %s\n' "$m" running "$(logfile "$m")"
      else
        printf '%-9s \033[32m%-8s\033[0m %s\n' "$m" running '常驻 ROS 节点'
      fi
    elif [ -f "$(logfile "$m")" ]; then printf '%-9s %-8s %s\n' "$m" stopped "$(logfile "$m")"; fi
  done
}

rotate_logs() {
  local any=0
  for m in "${KNOWN[@]}"; do is_running "$m" && any=1; done
  if [ $any -eq 0 ] && [ -n "$(ls -A "$RUN_DIR" 2>/dev/null)" ]; then
    mv "$RUN_DIR" "$LOG_ROOT/$(date +%Y%m%d_%H%M%S)"; mkdir -p "$RUN_DIR"
  fi
}

start_seq() {
  local m code was_running
  for m in "$@"; do
    was_running=0
    if is_running "$m"; then was_running=1; fi
    start_mod "$m" || { code=$?; c_err "启动中止于 [$m]"; return "$code"; }
    if ! after_start "$m"; then
      if [ "$was_running" -eq 0 ]; then stop_mod "$m"; fi
      c_err "[$m] 未就绪，后续模块未启动。排查后用 $0 start <剩余模块> 继续"
      return 1
    fi
  done
}

cmd=${1:-help}; shift || true
case "$cmd" in
  start|stop|restart)
    for module in "$@"; do
      [[ " ${KNOWN[*]} " == *" $module "* && -n "$module" ]] ||
        { c_err "未知模块: $module"; exit 1; }
    done
    ;;
esac
case "$cmd" in
  start|system|mapping|stop|restart)
    exec 9>"$LOG_ROOT/.robot.lock"
    flock -w 240 9 || { c_err "robot.sh 正在执行其它启停操作"; exit 1; }
    ;;
esac
case "$cmd" in
  start|system|mapping|restart|net) configure_modules ;;
esac
case "$cmd" in
  start)   if [ $# -eq 0 ]; then rotate_logs; start_seq "${ALL_NAV[@]}"; else start_seq "$@"; fi ;;
  system)  rotate_logs; SYSTEM_STARTUP=true; start_seq "${SYSTEM_MODULES[@]}" ;;
  mapping) rotate_logs; start_seq "${ALL_MAP[@]}" || exit $?
           echo "建图中。保存: ros2 service call /save_map std_srvs/srv/Trigger   停止: $0 stop" ;;
  stop)    if [ $# -eq 0 ]; then for ((i=${#KNOWN[@]}-1; i>=0; i--)); do stop_mod "${KNOWN[$i]}"; done
           else for m in "$@"; do stop_mod "$m"; done; fi ;;
  restart) for m in "$@"; do stop_mod "$m"; start_seq "$m" || exit $?; done ;;
  status)  status "$@" ;;
  log)     tail -n 200 -f "$(logfile "${1:?用法: $0 log 模块}")" ;;
  net)     net_check ;;
  *)       sed -n '2,15p' "$0" ;;
esac
