#!/usr/bin/env bash
# 机器人端运行：把大点云降频后再给远程 RViz 看，减轻 WiFi 负载
#   远程 RViz 订阅 /registered_scan_remote 代替 /registered_scan
set +u; source /opt/ros/humble/setup.bash
ros2 run topic_tools throttle messages /registered_scan 2.0 /registered_scan_remote
