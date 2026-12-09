#!/usr/bin/env bash
if [ -z "${BASH_VERSION:-}" ]; then
  if command -v bash >/dev/null 2>&1; then exec bash "$0" "$@"; fi
  echo "本脚本需要 bash（用到数组/[[ ]] 语法，和 /bin/sh 不兼容）。请安装 bash：apt install bash" >&2
  exit 1
fi
# 录制覆盖控制、底盘反馈和定位链路，用于复现运动故障。
# 用法示例
#   tools/record_motion.sh turn_test
#   RECORD_POINT_CLOUDS=1 tools/record_motion.sh lio_delay
#   Ctrl+C 停止录制（ros2 bag record 会自动写完当前文件再退出，不用等）。
# 存放位置：/robot_logs/bags/<标签_时间戳>/   —— 和日志同在 robot_logs 下，
#   方便 tools/collect_logs.sh 统一打包拉回去（它现在也会带上 bags/ 子目录）。
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$HERE/install/setup.bash" ] && source "$HERE/install/setup.bash"
set -u

LABEL="${1:-motion}"
BAG_ROOT="${LOG_ROOT:-$HOME/robot_stack/robot_logs}/bags"
OUT="$BAG_ROOT/${LABEL}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$BAG_ROOT"

TOPICS=(
  # FAST-LIO 原始里程计、LIO bridge 转换后的里程计、地图位姿
  /livox/imu /Odometry /odom /global_pose /localization/state /localization/ready
  /tf /tf_static

  # 覆盖任务和 Nav2 全局规划器实际返回的路径
  /coverage/state /coverage/active /coverage/path /coverage/markers /plan

  # 速度指令经过的各层和安全状态。未启动的模块由 rosbag 跳过。
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_localized /cmd_vel_gated
  /cmd_vel_joy /cmd_vel_mux /cmd_vel_out /speed/current /twist_mux/active
  /safety/state /safety/soft_estop /safety/pause /nav_hold

  # 底盘速度、故障和供电，便于对齐收到指令但轮速归零的时刻
  /wheel/vel /wheel/odom /wheel_rpm /chassis/state
  /grinder/left_fault /grinder/right_fault /grinder/left_current /grinder/right_current
  /grinder/left_voltage /grinder/right_voltage /grinder/bus_voltage
  /grinder/work_mode /grinder/reset

  # 捕获串口写入失败、看门狗和录制期间的参数变化
  /rosout /parameter_events
)

# 点云仅在需要定位雷达输入与 FAST-LIO 输出之间的延迟时录制，避免常规录制增加磁盘和 CPU 负载。
if [[ "${RECORD_POINT_CLOUDS:-0}" == 1 ]]; then
  TOPICS+=(/livox/lidar /cloud_registered)
fi

echo "录制到 $OUT"
echo "话题: ${TOPICS[*]}"
ros2 bag record -o "$OUT" -s mcap "${TOPICS[@]}"
echo "录制结束: $OUT"
