#!/usr/bin/env bash
# robot_stack 分模块启动脚本：每个模块独立进程组、独立日志，可单独启停 / 重启 / 看日志。
#
#   scripts/robot.sh start [模块...]     不带模块 = 导航全栈（顺序启动，带就绪等待）
#   scripts/robot.sh stop  [模块...]     不带模块 = 全部（逆序）
#   scripts/robot.sh restart 模块...
#   scripts/robot.sh status
#   scripts/robot.sh log 模块            tail -f 该模块日志
#   scripts/robot.sh net                 检查雷达网络（IP / 端口 / 连通性 / 残留进程）
#   scripts/robot.sh clean               停掉管理中的模块，并按进程名清掉不在 pid 文件里的残留
#   scripts/robot.sh system              开机常驻模块 + coverage + App Bridge
#   scripts/robot.sh mapping             建图：停掉 nav/loc 并重启 lio（点云清零），只起 lio 发 /map
#
# 模块：tf chassis lidar lio(含建图) loc nav safety app(mission+coverage) bridge(App接口服务) rviz
#       lio_map 是 lio 的兼容别名：二者共用同一 pid/日志/进程（canon_mod 归一），
#       建图与导航统一按 lio 启停，避免别名分裂导致"同一模块"互跳、切不回导航。
# 配置：scripts/robot.env（可用环境变量覆盖，例如 PCD=... scripts/robot.sh start）
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(dirname "$HERE")}"
[ -f "$HERE/robot.env" ] && source "$HERE/robot.env"
# robot.env 里定好了 domain / RMW（唯一的来源）。这里导出，让本脚本起的每个节点、
# 以及脚本内部的 ros2 CLI 检查都落在同一张图上；不导出的话只有本 shell 的赋值，
# 子进程会 fallback 到各自的默认值（domain 0），又是"看不见对方"。
: "${PLATFORM:=rk3588}" "${CHASSIS:=serial_v1}"
# robot_stack 不再包含仿真栈（rs_simulation 已删除，本脚本不再区分仿真/实车，始终按
# 实车路径跑）。RS_SIMULATION 这个环境变量仍固定导出为 false，因为
# rs_app_bridge/routes/system.py 里有一段"仿真下 loc 不需要先验地图"的判断仍读取它，
# 留着这个恒为 false 的开关能让那段逻辑在实车上永远走"需要先验地图"的正确分支，
# 不用再改 rs_app_bridge 。
export RS_SIMULATION=false
# 2026-12-14：删除调速/限速模块 speed_manager，速度只由控制模块决定（App /working/params
# 或 coverage.yaml 的 v_cmd/w_cmd），整条安全链不再做任何限速/换算，急停除外。
# SPEED 保留为兼容环境变量，仅作 App 未下发时的 coverage 直行默认值（m/s）。
: "${SPEED:=0.03}" "${CONTROLLER:=rpp}" "${PCD:=}" "${MAP_YAML:=}"
: "${LOG_ROOT:=$HOME/robot_logs}" "${LIDAR_IFACE:=eth0}" "${RS_MAPS_DIR:=$WS/maps}"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

# 提速：不再每次起一个 python 的 `ros2 pkg prefix`（每次约 0.5~1s），
# 直接按 ament 索引在 AMENT_PREFIX_PATH 里查，结果与 ros2 pkg prefix 一致。
declare -A _SHARE_CACHE=()
share() {
  local pkg=$1 p
  if [ -n "${_SHARE_CACHE[$pkg]+x}" ]; then printf '%s\n' "${_SHARE_CACHE[$pkg]}"; return 0; fi
  local IFS=:
  for p in ${AMENT_PREFIX_PATH:-}; do
    if [ -e "$p/share/ament_index/resource_index/packages/$pkg" ]; then
      _SHARE_CACHE[$pkg]="$p/share/$pkg"; printf '%s\n' "$p/share/$pkg"; return 0
    fi
  done
  # 兜底：索引里找不到时退回原来的做法
  p=$(ros2 pkg prefix "$pkg" 2>/dev/null) && { _SHARE_CACHE[$pkg]="$p/share/$pkg"; printf '%s\n' "$p/share/$pkg"; }
}

# ------------------------------------------------------------------ 地图解析
# 地图库约定（与 rs_app_bridge/map_store.py 一致）：
#   $RS_MAPS_DIR/<name>/<name>.{pcd,pgm,yaml}   （兼容旧结构 map.pcd / map.yaml）
#   $RS_MAPS_DIR/.selected                       App 里当前选中的地图名
# 优先级：显式 PCD > .selected > maps 下最新的 .pcd > 没有地图。
# 没有地图时 loc 整块跳过（建图/遥控/App 照常），不再"启动中止于 [loc]"。
_map_files() {   # $1=地图名；输出 "pcd<TAB>yaml"，缺的那项为空
  local name=$1 d="$RS_MAPS_DIR/$1" p='' y='' c
  for c in "$d/$name.pcd" "$d/map.pcd"; do [ -f "$c" ] && { p=$c; break; }; done
  for c in "$d/$name.yaml" "$d/map.yaml"; do [ -f "$c" ] && { y=$c; break; }; done
  printf '%s\t%s\n' "$p" "$y"
}

_map_use() {     # $1=地图名 $2=来源说明；目录里没有 pcd 时返回 1
  local p y
  IFS=$'\t' read -r p y <<< "$(_map_files "$1")"
  [ -n "$p" ] || return 1
  MAP_NAME=$1 MAP_SOURCE=$2 PCD=$p
  [ -z "$MAP_YAML" ] && MAP_YAML=$y
  MAP_AVAILABLE=true
}

resolve_map() {
  MAP_NAME='' MAP_SOURCE='' MAP_AVAILABLE=false
  # 1) 显式指定（robot.env 或 PCD=... 环境变量）。写错了要报出来，不静默兜底。
  if [ -n "$PCD" ]; then
    MAP_NAME=$(basename "$(dirname "$PCD")") MAP_SOURCE=env
    [ -z "$MAP_YAML" ] && MAP_YAML="${PCD%.*}.yaml"
    [ -f "$PCD" ] && MAP_AVAILABLE=true
    return 0
  fi
  # 2) App 当前选中的地图（maps/.selected）
  local sel; sel=$(sed -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//' "$RS_MAPS_DIR/.selected" 2>/dev/null)
  if [ -n "$sel" ] && _map_use "$sel" selected; then return 0; fi
  [ -n "$sel" ] && c_warn "maps/.selected 指向的 $sel 里没有 .pcd，忽略它另选" >&2
  # 3) 有地图但没指定 → 用最新的那张（maps/*/*.pcd 里 mtime 最新的），并把结果写回
  #    .selected，免得 App 显示"未选择地图"、/system/restart 又要求先选图。
  local newest dir
  newest=$(find "$RS_MAPS_DIR" -mindepth 2 -maxdepth 2 -type f -name '*.pcd' \
             -printf '%T@\t%p\n' 2>/dev/null | sort -rn | head -n 1)
  if [ -n "$newest" ]; then
    PCD=${newest#*$'\t'}
    dir=$(basename "$(dirname "$PCD")")
    MAP_NAME=$dir MAP_SOURCE=newest MAP_AVAILABLE=true
    MAP_YAML=$(_map_files "$dir" | cut -f2)
    [ -f "$MAP_YAML" ] || MAP_YAML="${PCD%.*}.yaml"
    [ -w "$RS_MAPS_DIR" ] && printf '%s' "$dir" > "$RS_MAPS_DIR/.selected" 2>/dev/null
  fi
  return 0
}

print_map() {
  if [ "$MAP_AVAILABLE" = true ]; then
    echo "地图: ${MAP_NAME:-?}（${MAP_SOURCE:-?}）  PCD=$PCD  MAP_YAML=${MAP_YAML:-无}"
  else
    c_warn "地图: $RS_MAPS_DIR 下没有可用地图——本次跳过 loc，其余模块照常启动"
  fi
}

configure_modules() {
  S_BRINGUP=$(share rs_bringup); S_NAV=$(share rs_navigation); S_SAFETY=$(share rs_safety)
  S_DRIVERS=$(share rs_drivers); S_FASTLIO=$(share fast_lio)
  : "${LIVOX_CFG:=$S_BRINGUP/config/mid360s_config.json}"
  if [ "$PLATFORM" = "rk3588" ]; then FASTLIO_CFG="$S_FASTLIO/config/mid360_rk3588.yaml"
  else FASTLIO_CFG="$S_FASTLIO/config/mid360_real.yaml"; fi
  # 地图：显式 PCD > .selected > 最新一张 > 没有
  resolve_map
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
      cat <<EOF
ros2 launch rs_description description.launch.py sim:=false
ros2 launch rs_bringup mid360_mount.launch.py fastlio_config:=$FASTLIO_CFG
EOF
;;
    chassis) [ "$CHASSIS" = "none" ] && return 0
      if [ "$CHASSIS" = "grinder_remote" ]; then cat <<EOF
ros2 run grinder_remote grinder_remote --ros-args --params-file $(share grinder_remote)/config/grinder_remote.yaml -p port:=${GRINDER_PORT:-/dev/ttyS3}
EOF
        return 0; fi
      cat <<EOF
ros2 run rs_drivers chassis_node --ros-args -r __node:=chassis --params-file $S_DRIVERS/config/chassis.yaml -p backend:=$CHASSIS
EOF
;;
    lidar)
      cat <<EOF
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -r __node:=livox_lidar_publisher -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame -p user_config_path:=$LIVOX_CFG
EOF
;;
    lio|lio_map)
      # 建图与定位不再互斥：本模块始终以 mapping:=true 运行，一份 FAST-LIO/sim_lio
      # 同时提供 /odom、/registered_scan（定位/导航输入）与 /map、/save_map（建图输出）。
      # 与 loc 同启时，map->odom、/global_pose、/map 交给定位节点与 map_server，
      # 这里只累积点云与里程计，避免重复 TF/话题（save_map 依旧可用）。
      local extra=""
      [ "${RS_LIO_LOCALIZATION_ACTIVE:-false}" = true ] && extra="-p publish_global_pose:=false -p publish_grid:=false"
      cat <<EOF
ros2 run fast_lio fastlio_mapping --ros-args -r __node:=laser_mapping --params-file $FASTLIO_CFG -p use_sim_time:=false -p publish.tf_en:=false -p publish.scan_publish_en:=true -p publish.map_en:=false -p pcd_save.pcd_save_en:=false
ros2 run rs_localization lio_bridge --ros-args --params-file $S_BRINGUP/config/map_export.yaml -p mapping:=true -p use_sim_time:=false -p imu_frame:=imu_link -p base_frame:=base_footprint -p pcd_path:=$(printf '%q' "$RS_MAPS_DIR/map.pcd") -p export.directory:=$(printf '%q' "$RS_MAPS_DIR") $extra
EOF
;;
    loc)
      # odom->base TF 由 lio_bridge 统一发，这里关掉以免重复。
      if [ ! -f "$PCD" ]; then
        c_err "loc: 先验点云不存在（PCD=$PCD，scripts/robot.env 或环境变量）" >&2
        return 1
      fi
      cat <<EOF
ros2 run rs_localization relocalization --ros-args --params-file $S_BRINGUP/config/localization.yaml -p pcd_path:=$(printf '%q' "$PCD") -p base_frame:=base_footprint -p gate_navigation_commands:=true -r cmd_vel:=cmd_vel_gated
EOF
      # 栅格图只影响 map_server/Nav2 静态层：有就跑，没有就只做点云重定位，
      # 不要因为 YAML 缺失把整个 loc 判死（很多时候只是这张图没导出 pgm/yaml）。
      if [ -f "$MAP_YAML" ]; then
        cat <<EOF
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$(printf '%q' "$MAP_YAML")
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_localization -p autostart:=true -p node_names:=[map_server]
EOF
      else
        c_warn "loc: 没有栅格地图（MAP_YAML=${MAP_YAML:-未指定}），只跑点云重定位，Nav2 将因缺少 /map 无法规划" >&2
      fi
;;
    nav) cat <<EOF
ros2 launch rs_navigation nav2.launch.py params_file:=$S_NAV/config/nav2_lowspeed.yaml controller:=$CONTROLLER use_sim_time:=false enable_collision_monitor:=${ENABLE_COLLISION_MONITOR:-false}
EOF
;;
    safety)
      # 安全层默认开启（实车与仿真一致）：twist_mux→safety_guard 这条链是 App 遥控
      # /cmd_vel_joy 到达底盘/Gazebo 的必经之路。设为 false 会整段跳过，导致
      # /cmd_vel_joy 无订阅者、车原地不动、仿真建图只剩出生点一圈（94% unknown）。
      # 只有明确传 ENABLE_SAFETY=false 时才关闭（临时调参用）。
      #
      # 注意：这个函数的标准输出会被 start_mod 整段当作"要执行的命令列表"
      # （cmds=$(mod_cmds "$m")），这里不能用 c_warn/echo 打印提示——那样打印的文字
      # 会被当成命令去执行，报 "command not found"。跳过时必须直接返回空字符串，
      # 由 start_mod 已有的空字符串分支统一打印"跳过（未启用）"。
      [ "${ENABLE_SAFETY:-true}" != "true" ] && return 0
      # 2026-12-14：不再启动 speed_manager（限速/换算模块）。速度只由控制模块决定，
      # 安全链只保留急停、看门狗、定位门控，不做任何限速或比例换算。
      cat <<EOF
ros2 run twist_mux twist_mux --ros-args --params-file $S_SAFETY/config/twist_mux.yaml -r cmd_vel_out:=cmd_vel_mux
ros2 run rs_safety goal_hold
ros2 run rs_safety safety_guard --ros-args --params-file $S_SAFETY/config/safety.yaml
EOF
;;
    app) cat <<EOF
ros2 run rs_mission mission_manager --ros-args -p use_sim_time:=false
ros2 run rs_navigation coverage_node --ros-args -r __node:=coverage --params-file $S_NAV/config/coverage.yaml -p use_sim_time:=false
EOF
;;
    bridge) cat <<EOF
env WS=$(printf '%q' "$WS") RS_SIMULATION=false RS_MAPS_DIR=$(printf '%q' "$RS_MAPS_DIR") RS_ROBOT_SH=$(printf '%q' "$WS/scripts/robot.sh") RS_LOG_ROOT=$(printf '%q' "$LOG_ROOT") ros2 run rs_app_bridge app_bridge --host $(printf '%q' "${APP_BRIDGE_HOST:-192.168.90.1}") --port ${APP_BRIDGE_PORT:-8000}
EOF
;;
    rviz) cat <<EOF
rviz2 -d $S_BRINGUP/rviz/slam.rviz
EOF
;;
    *) c_err "未知模块: $1"; return 1 ;;
  esac
}

# 默认全栈：建图能力已常驻在 lio，导航/定位与建图不再分两套启动。
# lidar 由用户手动单独启动（scripts/robot.sh start lidar 仍可用），默认全栈不再带它，
# 避免和手动起的 /livox_lidar_publisher 冲突导致"已有由其它进程启动的节点"而中止。
ALL_NAV=(lidar bridge tf chassis lio loc safety nav app)
# 建图态刻意不带 loc/nav：loc 会加载上一张图的 PCD/YAML（map_server 的 /map 就变成旧图），
# 并让 lio 让出 /map，App 的"实时地图"就看不到这一轮的点云了。建图时 lio 自己发 /map。
ALL_MAP=(tf chassis lio safety app)
SYSTEM_MODULES=(tf chassis app bridge)
KNOWN=(bridge tf chassis lidar lio lio_map loc nav safety app rviz)
SYSTEM_STARTUP=false

# lio 与 lio_map 是同一套常驻 LIO（都是 mapping:=true 的 FAST-LIO + lio_bridge），
# 历史上出现过两个名字，但底层进程完全一样。统一归一到 lio：pid/日志/启停共用一份。
# 否则建图按 lio_map 起、导航按 lio 起时，两份 pid 各自为政：切回导航时 stop lio
# 停不掉建图的 lio_map，start lio 又被"同一模块"保护跳过，lio 无法按"有定位"配置
# 重启 —— 这正是"建图完成切不回导航 / 启动建图提示同一模块"的根因。
canon_mod() { case "$1" in lio_map) printf 'lio' ;; *) printf '%s' "$1" ;; esac; }
pidfile() { echo "$RUN_DIR/$(canon_mod "$1").pid"; }
logfile() { echo "$RUN_DIR/$(canon_mod "$1").log"; }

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
  if [ "$module" = tf ]; then
    for node in robot_state_publisher base_to_mid360 mid360_to_imu; do
      printf '%s\n' "$nodes" | grep -qx "/$node" || return 1
    done
    return 0
  fi
  found=$(printf '%s\n' "$nodes" | grep -E '^/(grinder_remote|chassis)$' || true)
  [ -n "$found" ]
}

# 提速：`ros2 node list --no-daemon --spin-time 1` 每次要 2~3s（python 启动 + 1s 发现），
# 原来每个模块最多调 3 次，全栈 9 个模块光这一项就要几十秒。
# 现在一次 start_seq 只查一次 ROS 图并缓存：各模块的节点名互不重叠，本轮新起的节点
# 不会影响其它模块的判断，所以用启动前的快照判断"残留/外部已在跑"结果不变。
ROS_NODES_CACHE='' ROS_NODES_CACHED=0 ROS_NODES_OK=0
invalidate_nodes_cache() { ROS_NODES_CACHED=0; }
ros_nodes() {   # 输出节点列表；ros2 调不通时返回 1（与原来 `|| return 1` 语义一致）
  if [ "$ROS_NODES_CACHED" != 1 ]; then
    if ROS_NODES_CACHE=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null); then ROS_NODES_OK=1
    else ROS_NODES_OK=0; ROS_NODES_CACHE=''; fi
    ROS_NODES_CACHED=1
  fi
  [ "$ROS_NODES_OK" = 1 ] || return 1
  printf '%s\n' "$ROS_NODES_CACHE"
}

external_module_running() {
  local nodes
  nodes=$(ros_nodes) || return 1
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
  nodes=$(ros_nodes) || return 1
  if printf '%s\n' "$nodes" | grep -qE "^/($pattern)$"; then
    return 1                                 # 节点确实存在：真的在运行，不是残留
  fi
  return 0                                   # ROS 节点列表查得到、但没有这个模块的节点：残留
}

start_mod() {
  local m=$1
  local nodes pattern
  # 实车没有先验地图时 loc 整块跳过：只提示、不中止全栈（建图/遥控/App 不受影响）。
  # 显式 `start loc` 也走这里，避免又变成"启动中止于 [loc]"。
  # 但如果地图是用户显式指定的而文件不在，那是路径写错，必须报错而不是静默跳过。
  if [ "$m" = loc ] && [ "$MAP_AVAILABLE" != true ]; then
    if [ "$MAP_SOURCE" = env ]; then
      c_err "[loc] 指定的点云不存在: $PCD（scripts/robot.env 或 PCD=... 路径写错了）"
      return 1
    fi
    c_warn "[loc] 跳过：$RS_MAPS_DIR 下没有可用地图（先在 App 选图/建图，或 PCD=... $0 start loc）"
    return 0
  fi
  case "$m" in
    tf) pattern='robot_state_publisher|base_to_mid360|mid360_to_imu' ;;
    chassis) pattern='grinder_remote|chassis' ;;
    lidar) pattern='livox_lidar_publisher' ;;
    lio|lio_map) pattern='laser_mapping|lio_bridge' ;;
    loc) pattern='relocalization|ground_truth_localizer|map_server|lifecycle_manager_localization' ;;
    nav) pattern='controller_server|planner_server|bt_navigator|lifecycle_manager_navigation' ;;
    safety) pattern='twist_mux|safety_guard|goal_hold' ;;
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
      invalidate_nodes_cache
    else
      c_warn "[$m] 已在运行"; return 0
    fi
  fi
  if [[ "$m" =~ ^(tf|chassis|lidar)$ ]] && external_module_running "$m"; then
    c_warn "[$m] 常驻 ROS 节点已运行，跳过启动"
    return 0
  fi
  # lio/lio_map 已通过 canon_mod 归一为同一 pid，重复启动会走上面的
  # "[$m] 已在运行"分支；stop_mod/restart 也能停到同一份进程，不再需要别名互跳。
  # bridge 的失败方式很隐蔽：进程能起来，1~2s 后日志里才报 EADDRINUSE 退出，
  # 而 start_mod 的 1s 存活检查已经打印过"已启动"，结果 App 连不上、脚本却显示正常。
  # 先查端口，把"上次的 app_bridge 没退干净"这种情况直接说清楚。
  if [ "$m" = bridge ]; then
    local bport="${APP_BRIDGE_PORT:-8000}"
    if ss -ltnH "sport = :$bport" 2>/dev/null | grep -q .; then
      c_err "[bridge] 端口 $bport 已被占用：多半是上一次的 app_bridge 没退干净"
      ss -ltnp 2>/dev/null | grep -E "[:.]$bport[[:space:]]" | sed 's/^/    /'
      c_err "清理后重试: pkill -f app_bridge && $0 start bridge"
      return 1
    fi
  fi
  local cmds; cmds=$(mod_cmds "$m") || return 1
  [ -z "$cmds" ] && { c_warn "[$m] 跳过（未启用）"; return 0; }
  if [ -n "$pattern" ]; then
    nodes=$(ros_nodes) || {
      c_err "[$m] 无法检查 ROS 节点"
      return 1
    }
    nodes=$(printf '%s\n' "$nodes" | grep -E "^/($pattern)$" || true)
    if [ -n "$nodes" ]; then
      c_err "[$m] 已有由其它进程启动的节点: $nodes"
      c_err "若不是你自己另开的会话，这就是上次没退干净的残留（pid 文件已失效、进程还在）："
      c_err "  $0 clean         # 停掉本脚本管理的模块 + 按进程名清残留"
      c_err "  $0 start $m      # 清理后单独补起这个模块，其余已在跑的不用动"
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
  # 提速：固定 sleep 1 改为最多 1s 的短轮询——进程立刻崩溃仍能发现，正常时只等 0.4s。
  for _ in 1 2; do sleep 0.2; is_running "$m" || break; done
  is_running "$m" && sleep 0.2
  # 端口冲突这类"起来 2s 才死"的失败，要再等一会儿才看得出来；
  # 同时 bridge 真正可用是 uvicorn 绑定端口 + FastAPI lifespan（含 rclpy 节点
  # 创建/ROS 发现）跑完之后，不是进程只要存活就代表能接请求——这就是 App
  # 第一次"启动建图"常见的"无法连接车机"：start_mod 判定已启动时，bridge
  # 其实还没真正 listen/完成 lifespan，第一个 HTTP 请求打空，重试才连上。
  # 用 /health/live 轮询代替固定 sleep，确认端口真的在接请求再往下走。
  # 探测地址必须和 uvicorn 实际绑定地址一致：绑定具体 IP 时 127.0.0.1 是连不上的，
  # 写死某个部署 IP 更是换个现场就必然探测失败还假装“已启动”。
  if [ "$m" = bridge ] && is_running "$m"; then
    bport="${APP_BRIDGE_PORT:-8000}"
    bhost="${APP_BRIDGE_HEALTH_HOST:-${APP_BRIDGE_HOST:-192.168.90.1}}"
    case "$bhost" in
      0.0.0.0|'::'|127.0.0.1|localhost) probe_host=127.0.0.1 ;;
      *) probe_host="$bhost" ;;
    esac
    healthy=0
    for _ in $(seq 1 20); do
      is_running "$m" || break
      if curl -fsS -m 0.5 "http://${probe_host}:${bport}/health/live" > /dev/null 2>&1; then
        healthy=1
        break
      fi
      sleep 0.3
    done
    if [ "$healthy" -ne 1 ]; then
      c_err "[bridge] ${probe_host}:${bport}/health/live 在 20 次轮询内未就绪，判定启动失败"
      tail -n 20 "$log" >&2
      stop_mod "$m"
      return 1
    fi
  fi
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
# ------------------------------------------------------------------ 就绪等待
# wait_topic <topic> <超时秒> <说明>
# 为什么不用 `ros2 topic echo --once` 一轮定胜负：某些话题（如雷达 IMU）的 publisher
# 是「惰性创建」的——只有第一条数据要发时才会 create publisher。雷达启动后要先切工作
# 模式（Normal）、再等 IMU 数据流起来，头 1~2s 话题根本没有 publisher；此时
# `ros2 topic echo --once` 会因匹配不到 publisher 而**立即失败退出**，而不是等满超时，
# 导致「雷达明明在正常启动、却被判没数据、被回滚杀掉」的假超时（超时值改再大也没用，
# 因为 --once 根本不傻等）。
# 所以改成轮询：在超时窗口内反复检查「话题已有 publisher 且能收到数据」，任一时刻满足
# 即就绪；窗口耗尽仍未满足才判超时。这样雷达的惰性 publisher 有足够时间被创建出来。
wait_topic() {
  local t=$1 to=$2 what=$3
  local deadline now
  deadline=$(( $(date +%s) + to ))
  printf '  等待 %s (%s) ...' "$what" "$t"
  while :; do
    # 能成功 echo 到一条就立即算就绪（说明既有 publisher 又有数据）
    if timeout 5 ros2 topic echo --once --qos-reliability best_effort "$t" > /dev/null 2>&1; then
      c_ok " OK"; return 0
    fi
    now=$(date +%s)
    [ "$now" -ge "$deadline" ] && break
    sleep 0.3
  done
  c_err " 超时 ${to}s"; return 1
}

after_start() {   # 关键模块启动后的就绪检查
  case "$1" in
    lidar)
      [ "$SYSTEM_STARTUP" = true ] && return 0
      wait_topic /livox/imu  15 "雷达 IMU" || { c_err "雷达无数据，先运行: $0 net"; return 1; } ;;
    lio|lio_map)
      wait_topic /odom 30 "LIO 里程计" || return $? ;;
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
}

status() {
  local ros_nodes=''
  ros_nodes=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null || true)
  if [ "${1:-}" = --plain ]; then
    for m in "${KNOWN[@]}"; do
      [ "$m" = lio_map ] && continue    # 别名只报规范名 lio，避免状态里出现两行
      if is_running "$m" || { [[ "$m" =~ ^(tf|chassis|lidar)$ ]] && module_running_in_nodes "$m" "$ros_nodes"; }; then
        printf '%s\n' "$m"
      fi
    done
    return 0
  fi
  printf '%-9s %-8s %s\n' 模块 状态 日志
  for m in "${KNOWN[@]}"; do
    [ "$m" = lio_map ] && continue      # 别名只报规范名 lio
    if is_running "$m" || { [[ "$m" =~ ^(tf|chassis|lidar)$ ]] && module_running_in_nodes "$m" "$ros_nodes"; }; then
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

# 各模块可能留下的进程关键字（clean 用；pkill -f 按 ERE 匹配命令行）
module_procs() {
  case "$1" in
    bridge)  echo 'app_bridge' ;;
    tf)      echo 'robot_state_publisher|description.launch.py' ;;
    chassis) echo 'chassis_node|grinder_remote' ;;
    lidar)   echo 'livox_ros_driver2' ;;
    lio|lio_map) echo 'fastlio_mapping|lio_bridge' ;;
    loc)     echo 'relocalization|ground_truth_localizer|map_server|lifecycle_manager' ;;
    nav)     echo 'controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|collision_monitor|nav2' ;;
    safety)  echo 'twist_mux|goal_hold|safety_guard' ;;
    app)     echo 'mission_manager|coverage_node' ;;
    rviz)    echo 'rviz2' ;;
  esac
}

# 整机恢复：pid 文件丢了、旧会话残留还在时，stop 是够不着的（它只认 pid 文件）。
# 这里先按 pid 文件正常停，再按进程名兜底，最后复核 ROS 图与 App 端口。
clean_all() {
  local m pat hit left
  local port="${APP_BRIDGE_PORT:-8000}"
  echo "1/3 停止本脚本管理的模块"
  for ((i=${#KNOWN[@]}-1; i>=0; i--)); do stop_mod "${KNOWN[$i]}"; done
  echo "2/3 清理不在 pid 文件里的残留进程"
  for m in "${KNOWN[@]}"; do
    pat=$(module_procs "$m"); [ -z "$pat" ] && continue
    hit=$(pgrep -f -- "$pat" 2>/dev/null | tr '\n' ' ' || true)
    [ -z "$hit" ] && continue
    c_warn "[$m] 残留进程: $hit"
  done
  for m in "${KNOWN[@]}"; do
    pat=$(module_procs "$m"); [ -z "$pat" ] && continue
    pkill -TERM -f -- "$pat" 2>/dev/null
  done
  sleep 2
  for m in "${KNOWN[@]}"; do
    pat=$(module_procs "$m"); [ -z "$pat" ] && continue
    pkill -KILL -f -- "$pat" 2>/dev/null
  done
  echo "3/3 复核"
  left=$(timeout 12 ros2 node list --no-daemon --spin-time 1 2>/dev/null || true)
  if [ -n "$left" ]; then
    c_warn "仍有 ROS 节点存活（可能不属于本栈，或用了别的 domain/RMW）："
    printf '%s\n' "$left" | sed 's/^/    /'
  else
    c_ok "ROS 图已清空"
  fi
  if ss -ltnH "sport = :$port" 2>/dev/null | grep -q .; then
    c_warn "端口 $port 仍被占用："
    ss -ltnp 2>/dev/null | grep -E "[:.]$port[[:space:]]" | sed 's/^/    /'
  else
    c_ok "端口 $port 空闲"
  fi
}

start_seq() {
  local m code was_running x loc_active=0
  invalidate_nodes_cache   # 每轮启动只查一次 ROS 图
  # 每次启栈打一行环境，出问题时第一眼就能确认跑在哪张图上（domain 不对是"看不见彼此"的头号原因）。
  # 本轮是否带定位：决定 lio_bridge 要不要让出 map->odom / global_pose / map。
  for x in "$@"; do [ "$x" = loc ] && loc_active=1; done
  is_running loc && loc_active=1
  # 无图时 loc 会被 start_mod 跳过：这时必须让 lio 自己发 map->odom / global_pose /
  # /map，否则既没有定位、也没有地图，导航直接空转。
  if [ "$loc_active" = 1 ] && [ "$MAP_AVAILABLE" != true ]; then loc_active=0; fi
  if [ "$loc_active" = 1 ]; then export RS_LIO_LOCALIZATION_ACTIVE=true
  else unset RS_LIO_LOCALIZATION_ACTIVE; fi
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
  start|system|mapping|stop|restart|clean)
    exec 9>"$LOG_ROOT/.robot.lock"
    flock -w 240 9 || { c_err "robot.sh 正在执行其它启停操作"; exit 1; }
    ;;
esac
case "$cmd" in
  start|system|mapping|restart|net) configure_modules ;;
esac
case "$cmd" in
  # 带 loc 的启动（含 App 传的模块列表）都打一行"用哪张图"，便于从接口回显里定位问题
  start)
    # 起 loc = 离开建图态：清掉会话标记（与 system._change() 里 start loc 一致），
    # 避免 CLI 手动切回导航后 App 仍误报"建图中"。仅在这轮启动成功时清。
    _loc_requested=0; [ $# -eq 0 ] && _loc_requested=1
    case " $* " in *" loc "*) _loc_requested=1 ;; esac
    [ "$_loc_requested" = 1 ] && print_map
    if [ $# -eq 0 ]; then rotate_logs; start_seq "${ALL_NAV[@]}"
    else start_seq "$@"; fi
    _start_rc=$?
    if [ "$_start_rc" -eq 0 ] && [ "$_loc_requested" = 1 ]; then
      rm -f "$LOG_ROOT/mapping.session"
    fi
    exit "$_start_rc"   # 保留原有退出码语义（成功 0、失败非 0）
    ;;
  system)  rotate_logs; SYSTEM_STARTUP=true; start_seq "${SYSTEM_MODULES[@]}" ;;
  mapping)
    # 建图必须从空点云开始：FAST-LIO 的体素地图、lio_bridge 的八叉树和轨迹都在进程内存里，
    # 不重启就会把上一轮（以及导航时）的点云一起叠进新图；loc 还会把旧图的 /map 发出来。
    stop_mod nav; stop_mod loc; stop_mod lio
    rotate_logs; print_map
    start_seq "${ALL_MAP[@]}" || exit $?
    # 会话标记：App 的 /slam/status、/mode、ws 据此判断"在建图"（停止时删掉）
    [ -n "$LOG_ROOT" ] && printf '{"started":"%s","prev":[]}' "$(date -Iseconds)" > "$LOG_ROOT/mapping.session"
    echo "建图中（已清空上一轮点云）。保存: ros2 service call /save_map std_srvs/srv/Trigger   停止: $0 stop" ;;
  stop)    if [ $# -eq 0 ]; then for ((i=${#KNOWN[@]}-1; i>=0; i--)); do stop_mod "${KNOWN[$i]}"; done
           else for m in "$@"; do stop_mod "$m"; done; fi
           rm -f "$LOG_ROOT/mapping.session" ;;
  restart) for m in "$@"; do stop_mod "$m"; start_seq "$m" || exit $?; done ;;
  status)  status "$@" ;;
  log)     tail -n 200 -f "$(logfile "${1:?用法: $0 log 模块}")" ;;
  net)     net_check ;;
  clean)   clean_all ;;
  *)       sed -n '2,16p' "$0" ;;
esac