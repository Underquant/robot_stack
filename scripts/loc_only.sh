#!/usr/bin/env bash
# 本机启动「定位链路 + App Bridge」+ 可选 ros2 bag 回放
# （不启动雷达驱动 / 底盘 / 导航 / 安全）。用于本机跑 App 联调。
#
# 启动的定位链路（与 navigation.launch.py 一致）：
#   FAST-LIO(laser_mapping) → lio_bridge → relocalization（加载指定 PCD）
#   + 同名栅格图存在时附带 map_server / lifecycle_manager_localization
# Bridge：rs_app_bridge app_bridge，绑定本机 WiFi IP（自动探测，默认端口 8000），
#   这样同一 WiFi 下的 App 可直接访问；WS/RS_MAPS_DIR 等环境与定位指向同一地图库。
#
# 用法（rviz2 默认打开精简版 loc_only.rviz，加 --no-rviz 关闭）：
#   scripts/loc_only.sh --pcd maps/factory/factory.pcd                      # 实时定位 + bridge + rviz2
#   scripts/loc_only.sh --pcd maps/factory/factory.pcd --bag ~/bags/run1    # 定位 + bridge + 回放（随机 30~50s 起播）
#   scripts/loc_only.sh --pcd ... --bag ... --no-random-start               # 从头播（不跳过）
#   scripts/loc_only.sh --pcd ... --bag ... --rate 0.5 --loop --start-pause # 回放调速 / 循环 / 暂停起播
#   scripts/loc_only.sh --pcd ... --no-rviz                                 # 不打开 rviz2（无图形环境时用）
#   scripts/loc_only.sh --pcd ... --no-bridge                               # 只起定位、不起 Bridge
#   scripts/loc_only.sh --pcd ... --bridge-host 192.168.1.50                # 手动指定 Bridge 绑定 IP
#   PCD=... BAG=... START_OFFSET=40 scripts/loc_only.sh                     # 等价的环境变量写法（同 robot.sh）
#
# 回放 bag 需含 FAST-LIO 输入：/livox/lidar(Livox CustomMsg) 与 /livox/imu；
# 否则 lio_bridge 产不出 /registered_scan，定位节点收不到点云。Ctrl+C 同时停掉定位/Bridge/回放。
# 默认给回放一个 30~50s 的随机跳播，用于避开 bag 开头、观察不同起点的定位收敛。
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$(dirname "$HERE")}"

# 默认值可用环境变量覆盖（robot.env 也认 PCD/BAG）
PCD="${PCD:-}"
BAG="${BAG:-}"
MAP_YAML="${MAP_YAML:-}"
RATE=""
LOOP=false
START_PAUSE=false
RVIZ="${RVIZ:-true}"                       # 默认打开 rviz2（精简配置）；--no-rviz 关闭
START_OFFSET="${START_OFFSET:-random}"     # 回放起播秒数；random=每次随机 30~50s；none=从头
RANDOM_MIN=30 RANDOM_MAX=50
BRIDGE="${BRIDGE:-true}"                   # 默认同时起 App Bridge；--no-bridge 关闭
BRIDGE_HOST="${BRIDGE_HOST:-}"             # 空=自动探测本机 WiFi IP
BRIDGE_PORT="${BRIDGE_PORT:-${APP_BRIDGE_PORT:-8000}}"

print_help() { sed -n '2,23p' "$0"; }

# 探测本机 WiFi IPv4：优先无线网卡（/sys/class/net/*/wireless），其次默认路由出接口。
detect_wifi_ip() {
  local dev ip
  for dev in /sys/class/net/*/wireless; do
    dev="$(basename "$(dirname "$dev")")"
    ip="$(ip -4 -o addr show dev "$dev" 2>/dev/null | awk '{split($4,a,"/"); print a[1]; exit}')"
    [ -n "$ip" ] && { printf '%s' "$ip"; return 0; }
  done
  dev="$(ip -4 route show default 2>/dev/null | awk '/^default/{print $5; exit}')"
  [ -n "$dev" ] && ip="$(ip -4 -o addr show dev "$dev" 2>/dev/null | awk '{split($4,a,"/"); print a[1]; exit}')"
  [ -n "$ip" ] && { printf '%s' "$ip"; return 0; }
  return 1
}

while (($#)); do
  case "$1" in
    --pcd)             PCD="${2:?--pcd 需要一个路径}"; shift 2 ;;
    --bag)             BAG="${2:?--bag 需要一个 bag 目录}"; shift 2 ;;
    --map-yaml)        MAP_YAML="${2:?--map-yaml 需要一个 yaml 路径}"; shift 2 ;;
    --rate)            RATE="${2:?--rate 需要一个倍率}"; shift 2 ;;
    --start-offset)    START_OFFSET="${2:?--start-offset 需要秒数}"; shift 2 ;;
    --no-random-start) START_OFFSET=none; shift ;;
    --loop)            LOOP=true; shift ;;
    --start-pause)     START_PAUSE=true; shift ;;
    --rviz)            RVIZ=true; shift ;;
    --no-rviz)         RVIZ=false; shift ;;
    --bridge)          BRIDGE=true; shift ;;
    --no-bridge)       BRIDGE=false; shift ;;
    --bridge-host)     BRIDGE_HOST="${2:?--bridge-host 需要一个 IP}"; shift 2 ;;
    --bridge-port)     BRIDGE_PORT="${2:?--bridge-port 需要一个端口}"; shift 2 ;;
    -h|--help)         print_help; exit 0 ;;
    *) echo "未知参数: $1" >&2; print_help >&2; exit 1 ;;
  esac
done

# 环境：与 robot.sh 同源（domain/RMW、ament 索引、ROS humble）
[ -f "$HERE/robot.env" ] && source "$HERE/robot.env"
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

c_ok()   { printf '\033[32m%s\033[0m\n' "$*"; }
c_err()  { printf '\033[31m%s\033[0m\n' "$*" >&2; }

[ -n "$PCD" ] || { c_err "必须用 --pcd 指定先验点云（或 PCD=...）"; exit 1; }
[ -f "$PCD" ] || { c_err "先验点云不存在: $PCD"; exit 1; }
if [ -n "$BAG" ]; then
  [ -d "$BAG" ] || [ -f "$BAG" ] || { c_err "bag 不存在: $BAG"; exit 1; }
fi

# 回放时用 ROS 时钟（定位节点 use_sim_time:=true 与 bag play --clock 必须成对）；
# 无 bag 的实时定位必须用系统时钟，否则没有 /clock 时节点时间不前进、定位不收敛。
USE_SIM_TIME=false
[ -n "$BAG" ] && USE_SIM_TIME=true

# 起播秒数：random=每次随机 30~50s；none=从头；数字=指定秒数
EFFECTIVE_OFFSET=""
if [ -n "$BAG" ]; then
  case "$START_OFFSET" in
    random)
      EFFECTIVE_OFFSET=$((RANDOM_MIN + RANDOM % (RANDOM_MAX - RANDOM_MIN + 1)))
      ;;
    none|'')
      EFFECTIVE_OFFSET=""
      ;;
    *)
      if [[ "$START_OFFSET" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        EFFECTIVE_OFFSET="$START_OFFSET"
      else
        c_err "--start-offset 需要秒数（数字）、random 或 none，收到: $START_OFFSET"
        exit 1
      fi
      ;;
  esac
fi

LOG_ROOT="${LOG_ROOT:-$HOME/robot_logs}"
mkdir -p "$LOG_ROOT"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOC_LOG="$LOG_ROOT/loc_only_${STAMP}.log"
BAG_LOG="$LOG_ROOT/loc_only_bag_${STAMP}.log"
RVIZ_LOG="$LOG_ROOT/loc_only_rviz_${STAMP}.log"

# rviz 由本脚本单独起（navigation.launch.py 的 rviz 参数写死了 slam.rviz，
# 且带 nav2 面板/规划线）；这里传 false，再用精简配置 loc_only.rviz 启动。
LAUNCH_CMD=(ros2 launch rs_bringup navigation.launch.py
  "pcd_path:=$PCD"
  start_lidar:=false
  start_nav2:=false
  "use_sim_time:=$USE_SIM_TIME"
  rviz:=false)
[ -n "$MAP_YAML" ] && LAUNCH_CMD+=("map_yaml:=$MAP_YAML")

# 定位链路单独成组，便于 Ctrl+C 时整组清理
setsid "${LAUNCH_CMD[@]}" > "$LOC_LOG" 2>&1 < /dev/null &
PG_LOC=$!

PG_BAG=""
if [ -n "$BAG" ]; then
  BAG_CMD=(ros2 bag play "$BAG" --clock)
  [ -n "$RATE" ]        && BAG_CMD+=(--rate "$RATE")
  [ "$LOOP" = true ]    && BAG_CMD+=(--loop)
  [ "$START_PAUSE" = true ] && BAG_CMD+=(--start-pause)
  [ -n "$EFFECTIVE_OFFSET" ] && BAG_CMD+=(--start-offset "$EFFECTIVE_OFFSET")
  setsid "${BAG_CMD[@]}" > "$BAG_LOG" 2>&1 < /dev/null &
  PG_BAG=$!
fi

# App Bridge：绑定本机 WiFi IP，让同一 WiFi 下的 App 可直接访问。
# 环境变量与 robot.sh start bridge 同源，地图库指向同一 $WS/maps。
PG_BRIDGE=""
BRIDGE_LOG="$LOG_ROOT/loc_only_bridge_${STAMP}.log"
if [ "$BRIDGE" = true ]; then
  if [ -z "$BRIDGE_HOST" ]; then
    BRIDGE_HOST="$(detect_wifi_ip || true)"
  fi
  if [ -z "$BRIDGE_HOST" ]; then
    c_err "自动探测不到本机 WiFi IP；请用 --bridge-host <IP> 指定"
  else
    if ss -ltnH "sport = :$BRIDGE_PORT" 2>/dev/null | grep -q .; then
      c_err "Bridge 端口 $BRIDGE_PORT 已被占用，请先清理旧的 app_bridge"
      ss -ltnp 2>/dev/null | grep -E "[:.]$BRIDGE_PORT[[:space:]]" | sed 's/^/    /'
    else
      RS_MAPS_DIR="${RS_MAPS_DIR:-$WS/maps}"
      env WS="$WS" RS_SIMULATION=false RS_MAPS_DIR="$RS_MAPS_DIR" \
        RS_ROBOT_SH="$WS/scripts/robot.sh" RS_LOG_ROOT="$LOG_ROOT" \
        setsid ros2 run rs_app_bridge app_bridge --host "$BRIDGE_HOST" --port "$BRIDGE_PORT" \
        > "$BRIDGE_LOG" 2>&1 < /dev/null &
      PG_BRIDGE=$!
    fi
  fi
fi

# rviz2 加载精简配置（源码树优先，兼容 install 部署）
PG_RVIZ=""
if [ "$RVIZ" = true ]; then
  RVIZ_CFG="$WS/src/rs_bringup/rviz/loc_only.rviz"
  [ -f "$RVIZ_CFG" ] || RVIZ_CFG="$WS/install/rs_bringup/share/rs_bringup/rviz/loc_only.rviz"
  if [ -f "$RVIZ_CFG" ]; then
    setsid ros2 run rviz2 rviz2 -d "$RVIZ_CFG" --ros-args -p "use_sim_time:=$USE_SIM_TIME" \
      > "$RVIZ_LOG" 2>&1 < /dev/null &
    PG_RVIZ=$!
  else
    c_err "找不到精简 rviz 配置 loc_only.rviz，跳过 rviz2"
  fi
fi

cleanup() {
  trap - EXIT INT TERM
  [ -n "$PG_BAG" ]    && kill -TERM -- "-$PG_BAG" 2>/dev/null
  [ -n "$PG_RVIZ" ]   && kill -TERM -- "-$PG_RVIZ" 2>/dev/null
  [ -n "$PG_BRIDGE" ] && kill -TERM -- "-$PG_BRIDGE" 2>/dev/null
  kill -TERM -- "-$PG_LOC" 2>/dev/null
  sleep 1
  [ -n "$PG_BAG" ]    && kill -KILL -- "-$PG_BAG" 2>/dev/null
  [ -n "$PG_RVIZ" ]   && kill -KILL -- "-$PG_RVIZ" 2>/dev/null
  [ -n "$PG_BRIDGE" ] && kill -KILL -- "-$PG_BRIDGE" 2>/dev/null
  kill -KILL -- "-$PG_LOC" 2>/dev/null
  c_ok "定位、Bridge、回放与 rviz 已停止"
}
trap cleanup EXIT INT TERM

echo "PCD      : $PCD"
echo "bag      : ${BAG:-无（实时）}"
if [ -n "$BAG" ]; then
  if [ -n "$EFFECTIVE_OFFSET" ]; then
    echo "起播偏移 : ${EFFECTIVE_OFFSET}s  [策略: $START_OFFSET]"
  else
    echo "起播偏移 : 0s（从头播）  [策略: $START_OFFSET]"
  fi
fi
echo "时钟     : use_sim_time=$USE_SIM_TIME"
echo "rviz2    : ${PG_RVIZ:+已启动（精简配置，不含 nav2）}${PG_RVIZ:-关闭}"
echo "Bridge   : ${PG_BRIDGE:+http://$BRIDGE_HOST:$BRIDGE_PORT （同一 WiFi 可访问）}${PG_BRIDGE:-关闭}"
echo "定位日志 : $LOC_LOG"
[ -n "$PG_BAG" ]    && echo "回放日志 : $BAG_LOG"
[ -n "$PG_BRIDGE" ] && echo "Bridge日志: $BRIDGE_LOG"
[ -n "$PG_RVIZ" ]   && echo "rviz日志 : $RVIZ_LOG"
echo "定位链路已启动；Ctrl+C 停止。查看收敛: ros2 topic echo /localization/state"

# 定位链路是长驻进程：等它退出（如加载 PCD 失败）即触发清理；bag 播完不影响定位继续运行。
wait "$PG_LOC"
