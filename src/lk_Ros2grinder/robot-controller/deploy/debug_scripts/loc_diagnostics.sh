#!/usr/bin/env bash
# 只读定位诊断。禁止在此脚本中启停服务、删除文件或发送运动指令。
set +e

INSTALL_DIR="${ROBOT_INSTALL_DIR:-/opt/robot-controller}"
DATA_LOG_DIR="${ROBOT_LOG_DIR:-/home/linaro/sb/v2.0/logs}"
MAP_DIR="${ROBOT_MAP_DIR:-/home/linaro/sb/v2.0/maps}"
LIGHTNING_YAML="${ROBOT_LIGHTNING_YAML:-$INSTALL_DIR/config/lightning.yaml}"

section() {
  printf '\n===== %s =====\n' "$1"
}

section "TIME"
date --iso-8601=seconds
uptime

section "PROCESSES"
pgrep -af 'run_loc_online|run_slam_online|lightning|loc_server|flock.*run_loc_online' || true

section "LOCK"
ls -l /tmp/run_loc_online.lock 2>&1 || true
fuser -v /tmp/run_loc_online.lock 2>&1 || true

section "LIGHTNING CONFIG"
ls -l "$LIGHTNING_YAML" 2>&1 || true
grep -nE '^[[:space:]]*(map_path|livox_lidar_topic|min_init_confidence):' "$LIGHTNING_YAML" 2>&1 || true

section "MAP"
map_path="$(sed -nE 's|^[[:space:]]*map_path:[[:space:]]*"?([^"#]*)"?.*$|\1|p' "$LIGHTNING_YAML" | head -1)"
printf 'map_path=%s\n' "$map_path"
if [ -n "$map_path" ]; then
  ls -lah "$map_path" 2>&1 || true
fi
ls -lah "$MAP_DIR" 2>&1 | tail -40 || true

section "DISK"
df -h / /tmp "$DATA_LOG_DIR" 2>&1 || true

section "ROS TOPICS"
timeout 4 ros2 topic info /lightning/confidence 2>&1 || true
timeout 4 ros2 topic info /lightning/loc_status 2>&1 || true
timeout 4 ros2 topic info /initialpose 2>&1 || true

section "RUN_LOC_ONLINE LOG"
tail -n 160 "$DATA_LOG_DIR/run_loc_online.log" 2>&1 || true

section "LOC_SERVER LOG"
tail -n 120 "$DATA_LOG_DIR/ros/robot_actions_loc_server.log" 2>&1 || true

section "GLOG FILES"
ls -lah /tmp/*lightning* /tmp/*run_loc* 2>&1 | tail -40 || true

exit 0
