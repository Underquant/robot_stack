#!/usr/bin/env python3
"""等待 Gazebo 仿真就绪后退出（返回 0），再由 launch 启动 FAST-LIO / 定位 / Nav2 / RViz。

就绪条件（全部满足并持续 stable_time 秒）：
  1. /clock 在走（仿真已开始运行）
  2. /livox/lidar 有点云（机器人已生成、雷达在出数）
  3. /livox/imu 静止：|a| ≈ 9.8，加速度与角速度波动小（车已落地、不再弹跳）
FAST-LIO 用开头一段 IMU 估计重力和零偏，若此时车还在下落/弹跳，重力方向估错，之后会持续漂移。
"""
import argparse
import math
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2


class SimReady(Node):
    def __init__(self, a):
        super().__init__('wait_for_sim_ready')
        self.a = a
        self.clock = None
        self.lidar_n = 0
        self.imu = deque()
        self.ok_since = None
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'clock', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(PointCloud2, '/livox/lidar', self.on_lidar, qos_profile_sensor_data)
        self.create_subscription(Imu, '/livox/imu', self.on_imu, qos_profile_sensor_data)

    def on_lidar(self, m):
        if m.width * m.height > 100:
            self.lidar_n += 1

    def on_imu(self, m):
        t = time.monotonic()
        a = m.linear_acceleration
        w = m.angular_velocity
        self.imu.append((t, math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z), math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z)))
        while self.imu and t - self.imu[0][0] > self.a.window:
            self.imu.popleft()

    def check(self):
        why = []
        if self.clock is None or self.clock < self.a.min_sim_time:
            why.append(f'sim clock {self.clock}')
        if self.lidar_n < 5:
            why.append(f'lidar frames {self.lidar_n}')
        if len(self.imu) < 50:
            why.append(f'imu samples {len(self.imu)}')
        else:
            acc = [s[1] for s in self.imu]
            gyr = [s[2] for s in self.imu]
            mean = sum(acc) / len(acc)
            std = math.sqrt(sum((x - mean) ** 2 for x in acc) / len(acc))
            gmax = max(gyr)
            if abs(mean - 9.81) > self.a.acc_tol or std > self.a.acc_std or gmax > self.a.gyro_max:
                why.append(f'imu not static |a|={mean:.2f} std={std:.3f} |w|max={gmax:.3f}')
        now = time.monotonic()
        if why:
            self.ok_since = None
            return False, '; '.join(why)
        self.ok_since = self.ok_since or now
        return now - self.ok_since >= self.a.stable_time, 'stable'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--stable-time', dest='stable_time', type=float, default=2.0)
    ap.add_argument('--window', type=float, default=1.0)
    ap.add_argument('--min-sim-time', dest='min_sim_time', type=float, default=2.0)
    ap.add_argument('--acc-tol', dest='acc_tol', type=float, default=0.3)
    ap.add_argument('--acc-std', dest='acc_std', type=float, default=0.08)
    ap.add_argument('--gyro-max', dest='gyro_max', type=float, default=0.05)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = SimReady(a)
    t0, last_log, msg = time.monotonic(), 0.0, ''
    ok = False
    try:
        while rclpy.ok() and time.monotonic() - t0 < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            ok, msg = node.check()
            if ok:
                break
            if time.monotonic() - last_log > 2.0:
                node.get_logger().info(f'waiting for Gazebo: {msg}')
                last_log = time.monotonic()
    finally:
        node.get_logger().info('Gazebo ready, starting localization/navigation' if ok else f'timeout: {msg}')
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
