#!/usr/bin/env bash
# 检查 ROS 图中是否有重复/残留节点、rosbag 播放器、同名地图发布者（“突然出现旧地图/旧点云”的常见原因）
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}"
echo "== 重复节点 =="
ros2 node list 2>/dev/null | sort | uniq -d
echo "== rosbag 播放器 =="
ros2 node list 2>/dev/null | grep -i -E 'rosbag|player' || echo "(none)"
for t in /map /global_map_cloud /registered_scan /cloud_registered /tf; do
  echo "== $t 发布者 =="
  ros2 topic info -v "$t" 2>/dev/null | grep -E 'Node name' | sort | uniq -c
done
echo "== 本机残留进程 =="
ps -eo pid,etime,cmd | grep -E 'ros2 bag|fastlio_mapping|relocalization|lio_bridge|map_server|rviz2' | grep -v grep
