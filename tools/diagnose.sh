#!/usr/bin/env bash
# robot_stack 一键诊断：跑完 docs/diagnosis_guide.md 里的全部检查项。
# 用法：先让系统处于你要排查的状态（例如 cov start 之后车在动），再运行：
#   tools/diagnose.sh                 完整检查
#   tools/diagnose.sh --quick         只查节点状态 + 速度链（跳过耗时的频率统计）
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$(dirname "${BASH_SOURCE[0]}")/../scripts/robot.env" ] && source "$(dirname "${BASH_SOURCE[0]}")/../scripts/robot.env"
set -u

QUICK=false
[ "${1:-}" = "--quick" ] && QUICK=true

ok(){ printf '\033[32m✔ %s\033[0m\n' "$*"; }
bad(){ printf '\033[31m✘ %s\033[0m\n' "$*"; }
warn(){ printf '\033[33m! %s\033[0m\n' "$*"; }
section(){ printf '\n\033[1m== %s ==\033[0m\n' "$*"; }

hz(){ timeout "${2:-6}" ros2 topic hz "$1" --window 30 2>/dev/null | awk '/average rate/{print $3; exit}'; }
once(){ timeout "${2:-6}" ros2 topic echo --once --qos-reliability best_effort "$1" 2>/dev/null; }
field(){ timeout "${2:-6}" ros2 topic echo --once --qos-reliability best_effort "$1" --field "$3" 2>/dev/null; }

# -------------------------------------------------------------------- 1. 节点
section "1. 节点存活"
nodes=$(ros2 node list 2>/dev/null)
for n in coverage relocalization lio_bridge laser_mapping livox_lidar_publisher \
         grinder_remote mission_manager controller_server planner_server \
         collision_monitor twist_mux safety_guard goal_hold speed_manager; do
  echo "$nodes" | grep -q "/$n\$" && ok "$n" || warn "$n 未运行（若该模块本就不需要可忽略，如 collision_monitor 默认关闭）"
done

# -------------------------------------------------------------------- 2. 雷达/LIO/定位链路频率
if ! $QUICK; then
section "2. 雷达 → LIO → 定位 链路频率（期望：10/10/10Hz，/global_pose 在 scheduled 模式下可能较低）"
for t in /livox/lidar /livox/imu /Odometry /cloud_registered /odom /registered_scan /global_pose; do
  h=$(hz "$t")
  if [ -n "$h" ]; then ok "$t  ${h} Hz"; else bad "$t 无数据（6s 内未收到消息）"; fi
done
fi

# -------------------------------------------------------------------- 3. 定位/安全状态
section "3. 状态话题（latched，应立即返回）"
for t in /localization/state /localization/ready /coverage/state /coverage/active /safety/state; do
  v=$(timeout 4 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable "$t" 2>/dev/null | head -1)
  [ -n "$v" ] && echo "$t -> $v" || warn "$t 无数据（节点未启动，或该状态尚未产生）"
done

# -------------------------------------------------------------------- 4. 速度链逐层
section "4. 速度链逐层（哪一层开始是 0/无输出，问题就在那一层）"
echo "cmd_topic 实际配置（coverage.yaml，架构调整后默认 cmd_vel_out，跳过安全层）:"
grep -A1 'cmd_topic:' "$(ros2 pkg prefix rs_navigation 2>/dev/null)/share/rs_navigation/config/coverage.yaml" 2>/dev/null | head -1
for t in cmd_vel_smoothed cmd_vel_localized cmd_vel_gated cmd_vel_mux cmd_vel_out; do
  np=$(ros2 topic info "/$t" 2>/dev/null | awk '/Publisher count/{print $3}')
  vx=$(field "/$t" 4 linear.x)
  printf '%-20s 发布者=%-3s linear.x=%s\n' "/$t" "${np:-0}" "${vx:--}"
done

# -------------------------------------------------------------------- 5. 底盘反馈与串口
section "5. 底盘反馈（grinder_remote，硬件上限约 8Hz，见 docs/diagnosis_guide.md 3.6 节）"
if ! $QUICK; then
  for t in /wheel_rpm /grinder/left_speed /grinder/right_speed /wheel/vel; do
    h=$(hz "$t" 5)
    [ -n "$h" ] && ok "$t  ${h} Hz" || warn "$t 无数据"
  done
fi
echo "左/右轮故障码（应为 0，非零且持续才是真故障，见 fault_mask 说明）："
echo "  left:  $(field /grinder/left_fault 4 data)"
echo "  right: $(field /grinder/right_fault 4 data)"

# -------------------------------------------------------------------- 6. CPU / 负载
section "6. 系统负载"
cat /proc/loadavg
echo "核数: $(nproc)"
echo "占用最高的几个进程："
top -bn1 -o %CPU | awk 'NR>7 && NR<=15 {printf "  %s %s %s%%\n", $1, $NF, $9}'

# -------------------------------------------------------------------- 7. 日志里的已知告警关键词
section "7. 最近日志里的关键告警（扫描 scripts/robot.sh 的日志目录）"
LOG_DIR="${LOG_ROOT:-$HOME/robot_logs}/current"
if [ -d "$LOG_DIR" ]; then
  grep -lE "falling behind|超时|timestamps differ|not declared|UnboundLocalError|package .* not found|already running|turn failed|line failed|FAILED" \
    "$LOG_DIR"/*.log 2>/dev/null | while read -r f; do
    echo "--- $(basename "$f") ---"
    grep -E "falling behind|超时|timestamps differ|not declared|UnboundLocalError|package .* not found|already running|turn failed|line failed|FAILED" "$f" | tail -5
  done
else
  warn "日志目录 $LOG_DIR 不存在（未用 scripts/robot.sh 启动，或 LOG_ROOT 配置不同）"
fi

echo
echo "完整的模块说明、频率/延迟要求表、分层排查方法见 docs/diagnosis_guide.md"
