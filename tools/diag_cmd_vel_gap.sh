#!/usr/bin/env bash
# 定位"cmd_vel 超时 20s"的根因：safety_guard 发布端是否真的中断了，
# 还是 grinder_remote 订阅端收到了却因为某种原因没有刷新看门狗。
# 跑 cov start 转向阶段时，在另一个终端执行。
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
echo "== safety_guard 发布端：cmd_vel_out 的发布者数量/频率（应持续 ~50Hz，不该中断）=="
ros2 topic info /cmd_vel_out
timeout 8 ros2 topic hz /cmd_vel_out
echo "== grinder_remote 执行器是否卡住：节点自身 CPU 占用 + 是否仍在响应 =="
PID=$(pgrep -f 'grinder_remote$' | head -1)
echo "grinder_remote PID=$PID"
[ -n "$PID" ] && top -bn1 -p "$PID" | tail -2
echo "== 参数服务是否还能响应（卡死的节点这里会超时）=="
timeout 3 ros2 param get /grinder_remote write_rate
echo "== DDS 丢包/排队迹象 =="
timeout 5 ros2 topic hz /cmd_vel_mux
timeout 5 ros2 topic hz /chassis/state
echo "== 系统整体负载（按单核算，8 核 RK3588 满载是 800）=="
cat /proc/loadavg
nproc
