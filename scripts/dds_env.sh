#!/usr/bin/env bash
# DDS 网络环境：机器人和远程 PC 都 source 本文件（bash / zsh 通用）
#   机器人： source ~/robot_stack/scripts/dds_env.sh robot
#   远程 PC：source ~/robot_stack/scripts/dds_env.sh pc
#   只本机： source ~/robot_stack/scripts/dds_env.sh local
# 改这三个值即可：
export DDS_ROBOT_IP="${DDS_ROBOT_IP:-192.168.31.50}"   # 机器人 WiFi IP（建议路由器里固定）
export DDS_PC_IP="${DDS_PC_IP:-192.168.31.100}"        # 远程 PC WiFi IP
_role="${1:-robot}"
if [ "$_role" = "pc" ]; then
  export DDS_WIFI_IF="${DDS_PC_IF:-wlp2s0}"            # PC 的 WiFi 网卡名（ip -brief addr 查看）
else
  export DDS_WIFI_IF="${DDS_ROBOT_IF:-wlan0}"          # 机器人的 WiFi 网卡名
fi
_ws="${WS:-$HOME/robot_stack}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"            # 两端必须相同
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY
if [ "$_role" = "local" ]; then
  export ROS_LOCALHOST_ONLY=1
  export CYCLONEDDS_URI="file://$_ws/config/cyclonedds_robot.xml"
else
  export CYCLONEDDS_URI="file://$_ws/config/cyclonedds_wifi.xml"
fi
echo "DDS: role=$_role if=${DDS_WIFI_IF} robot=$DDS_ROBOT_IP pc=$DDS_PC_IP domain=$ROS_DOMAIN_ID"
