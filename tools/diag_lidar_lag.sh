#!/usr/bin/env bash
# 定位 /registered_scan 延迟来源：在同一进程里一次性采样，避免多条命令分别执行时
# 系统时钟和话题时间戳"各走各的"导致的伪差异。
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
echo "== 各级话题频率（理论应接近 10Hz）=="
for t in /livox/lidar /cloud_registered /registered_scan; do
  echo "--- $t ---"
  timeout 6 ros2 topic hz "$t" 2>/dev/null | tail -3
done

echo "== 单次采样内对比：系统时钟 vs /cloud_registered vs /registered_scan =="
python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

rclpy.init()
node = Node('diag_lidar_lag')
got = {}

def cb(name):
    def _cb(msg):
        if name not in got:
            got[name] = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, time.time())
    return _cb

from rclpy.qos import qos_profile_sensor_data
# /registered_scan 是 best_effort 发布；默认 QoS(reliable) 与它不兼容，订阅会被
# rmw 直接拒收且仅打一条 WARN("incompatible QoS")，不报错也不崩，上一版脚本因此
# 从未真正收到 /registered_scan，输出里少了那一行却不易察觉。
node.create_subscription(PointCloud2, '/cloud_registered', cb('cloud_registered'), 5)
node.create_subscription(PointCloud2, '/registered_scan', cb('registered_scan'), qos_profile_sensor_data)
t0 = time.monotonic()
while rclpy.ok() and time.monotonic() - t0 < 3 and len(got) < 2:
    rclpy.spin_once(node, timeout_sec=0.1)

for name, (stamp, recv_wall) in got.items():
    # recv_wall 是本进程收到消息那一刻的系统时间，和 stamp 做差才是真实的"消息比现在旧多少"
    print(f'{name}: header.stamp={stamp:.3f}  收到时的系统时间={recv_wall:.3f}  '
          f'滞后={recv_wall - stamp:+.3f}s')
if len(got) == 2:
    c, r = got['cloud_registered'][0], got['registered_scan'][0]
    print(f'registered_scan 相对 cloud_registered 的时间戳差: {r - c:+.3f}s '
          '（应接近 0，lio_bridge 只做坐标变换不改时间戳；明显为正=lio_bridge 转发排队慢，'
          '明显为负=两次取到的不是同一帧，忽略）')
node.destroy_node()
rclpy.try_shutdown()
PY

echo "== CPU：找占用最高的几个节点（跑 5 秒采样，含完整命令名）=="
top -bn1 -o %CPU | head -5
echo "---"
top -bn1 -o %CPU | awk 'NR>7 && NR<=20 {print}'
echo "（上面 PID 对应进程名，运行: ps -p <PID> -o pid,comm,%cpu,%mem 核对）"
