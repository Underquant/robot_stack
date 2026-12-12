#!/usr/bin/env python3
"""偏航检查数据采集：静止 → (前进 → 静止 → 后退 → 静止) × repeats。

- 直行全程 w=0 开环（不纠偏），这样同时能测出轮径不一致造成的曲率
- 速度发到 /cmd_vel_joy（经 twist_mux / safety_guard）
- 距离用 FAST-LIO /Odometry 判断；阶段名发布到 /calib/yaw_phase（TRANSIENT_LOCAL）
- Ctrl-C 立即发 0 速
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class YawMotion(Node):
    def __init__(self):
        super().__init__('yaw_check_motion')
        self.declare_parameters('', [
            ('cmd_topic', '/cmd_vel_joy'), ('v', 0.10), ('distance', 2.0),
            ('repeats', 3), ('rest', 3.0), ('timeout_factor', 3.0)])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.v, self.dist, self.rep, self.rest, self.tf = g('v'), g('distance'), int(g('repeats')), g('rest'), g('timeout_factor')
        self.pub = self.create_publisher(Twist, g('cmd_topic'), 10)
        self.phase_pub = self.create_publisher(
            String, '/calib/yaw_phase', QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom = None
        self.create_subscription(Odometry, '/Odometry', lambda m: setattr(self, 'odom', m), 50)

    def phase(self, name):
        self.phase_pub.publish(String(data=name))
        self.get_logger().info(f'phase: {name}')

    def send(self, v, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def hold(self, sec):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            self.send(0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

    def straight(self, dist, v):
        p0 = self.odom.pose.pose.position
        t_end = time.monotonic() + self.tf * dist / abs(v) + 2.0
        while rclpy.ok():
            p = self.odom.pose.pose.position
            if math.hypot(p.x - p0.x, p.y - p0.y) >= dist:
                break
            if time.monotonic() > t_end:
                self.get_logger().error('直行超时：检查底盘/急停')
                break
            self.send(v, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.send(0.0)

    def run(self):
        t0 = time.monotonic()
        while rclpy.ok() and self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > 10:
                raise RuntimeError('没有 /Odometry：先启动 lidar + lio')
        self.phase('static'); self.hold(self.rest + 1.0)
        for i in range(self.rep):
            self.phase(f'forward_{i}'); self.straight(self.dist, abs(self.v))
            self.phase('static'); self.hold(self.rest)
            self.phase(f'backward_{i}'); self.straight(self.dist, -abs(self.v))
            self.phase('static'); self.hold(self.rest)
        self.phase('done')


def main():
    rclpy.init()
    n = YawMotion()
    rc = 0
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        n.get_logger().error(str(e))
        rc = 1
    finally:
        for _ in range(5):
            n.send(0.0)
            time.sleep(0.02)
        n.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
