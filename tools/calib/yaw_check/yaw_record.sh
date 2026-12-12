#!/usr/bin/env bash
# 偏航（蟹行）检查：录包 + 自动往返直行。用法：tools/calib/yaw_check/yaw_record.sh [输出目录] [--ros-args ...]
# 前提：scripts/robot.sh start tf chassis lidar lio safety   （可选 loc，用于对照 /global_pose）
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
OUT="$HOME/calib_bags/yaw_$(date +%Y%m%d_%H%M%S)"
if [[ $# -gt 0 && "$1" != --* ]]; then OUT="$1"; shift; fi
mkdir -p "$(dirname "$OUT")"
set +u; source /opt/ros/humble/setup.bash; [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"; set -u
for t in /Odometry /livox/imu; do
  timeout 8 ros2 topic echo --once --qos-reliability best_effort "$t" >/dev/null 2>&1 || { echo "✘ $t 无数据，先启动 lidar + lio"; exit 1; }
done
echo "录包到 $OUT"
ros2 bag record -s mcap -o "$OUT" -s mcap \
  /Odometry /livox/imu /global_pose /calib/yaw_phase \
  /wheel/vel /wheel_rpm /cmd_vel_joy /cmd_vel_out /tf_static &
BAG=$!
trap 'kill -INT $BAG 2>/dev/null; wait $BAG 2>/dev/null' EXIT
sleep 3
python3 "$HERE/yaw_motion.py" "$@" || true
sleep 2
echo "完成。求解：python3 $HERE/yaw_solve.py $OUT"
