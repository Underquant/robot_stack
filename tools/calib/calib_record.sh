#!/usr/bin/env bash
# 外参标定：录包 + 自动运动。用法：tools/calib/calib_record.sh [输出目录]
# 前提：scripts/robot.sh start tf chassis lidar lio safety   （不需要 loc / nav / app）
# 场地：前方直线 ≥ 3 m 空地、平整地面、周围有墙/柱等结构（LIO 需要特征），人不要跟车走
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$HOME/calib_bags/extrinsic_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$OUT")"
set +u; source /opt/ros/humble/setup.bash; [ -f "$HERE/../../install/setup.bash" ] && source "$HERE/../../install/setup.bash"; set -u
for t in /Odometry /livox/imu /cloud_registered; do
  timeout 8 ros2 topic echo --once --qos-reliability best_effort "$t" >/dev/null 2>&1 || { echo "✘ $t 无数据，先启动 lidar + lio"; exit 1; }
done
echo "录包到 $OUT"
ros2 bag record -s mcap -o "$OUT" \
  /Odometry /cloud_registered /livox/imu /calib/phase \
  /wheel/odom /wheel/vel /wheel_rpm /grinder/left_speed /grinder/right_speed \
  /cmd_vel_joy /cmd_vel_out /tf_static &
BAG=$!
sleep 3
python3 "$HERE/calib_motion.py" "$@" || true
sleep 2
kill -INT $BAG; wait $BAG 2>/dev/null || true
echo "完成。求解：python3 $HERE/calib_solve.py $OUT"
