#!/usr/bin/env bash
# 速度链诊断：逐层检查节点是否在运行、话题是否有发布者、是否有数据
# 用法：先 cov start，再运行 tools/diag_cmd.sh
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
ok(){ printf '\033[32m✔ %s\033[0m\n' "$*"; }; bad(){ printf '\033[31m✘ %s\033[0m\n' "$*"; }
echo "== 节点 =="
nodes=$(ros2 node list 2>/dev/null)
for n in coverage collision_monitor relocalization twist_mux safety_guard goal_hold speed_manager grinder_remote controller_server planner_server; do
  echo "$nodes" | grep -q "/$n\$" && ok "$n" || bad "$n 未运行"
done
echo "== 状态 =="
for t in /localization/state /localization/ready /coverage/state /coverage/active /safety/state; do
  v=$(timeout 6 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable "$t" 2>/dev/null | head -1)
  [ -n "$v" ] && echo "$t -> $v" || bad "$t 无数据"
done
echo "== 速度链（发布者数 / 频率 / linear.x）=="
for t in /cmd_vel_smoothed /cmd_vel_localized /cmd_vel_gated /cmd_vel_mux /cmd_vel_out; do
  np=$(ros2 topic info "$t" 2>/dev/null | awk '/Publisher count/{print $3}')
  hz=$(timeout 8 ros2 topic hz "$t" 2>/dev/null | awk '/average rate/{print $3; exit}')
  vx=$(timeout 6 ros2 topic echo --once "$t" --field linear.x 2>/dev/null | head -1)
  printf '%-20s pub=%-3s hz=%-8s v=%s\n' "$t" "${np:-0}" "${hz:--}" "${vx:--}"
done
echo "== 输入 =="
for t in /global_pose /wheel/odom /registered_scan /odom; do
  hz=$(timeout 8 ros2 topic hz "$t" 2>/dev/null | awk '/average rate/{print $3; exit}')
  [ -n "$hz" ] && echo "$t ${hz} Hz" || bad "$t 无数据"
done
for t in /grinder/left_fault /grinder/right_fault; do
  echo "$t -> $(timeout 6 ros2 topic echo --once "$t" --field data 2>/dev/null | head -1)"
done
echo "== coverage 最近日志 =="
L=$(ls -t ~/robot_logs/current/app.log 2>/dev/null | head -1)
[ -n "$L" ] && grep -iE "coverage|fail|block|skip|plan|reject|abort" "$L" | tail -n 30
echo "== 当前是谁在驱动 =="
nav=$(timeout 4 ros2 topic echo --once /cmd_vel_nav --field linear.x 2>/dev/null | head -1)
echo "Nav2 控制器(RPP/MPPI) /cmd_vel_nav: ${nav:-无输出}"
ros2 topic info -v /cmd_vel_smoothed 2>/dev/null | awk '/Node name/{print "  /cmd_vel_smoothed 发布者: "$3}'
echo "FollowPath 插件: $(ros2 param get /controller_server FollowPath.plugin 2>/dev/null)"
