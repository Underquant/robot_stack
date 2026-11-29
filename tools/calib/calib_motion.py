#!/usr/bin/env python3
"""外参标定数据采集：自动执行 静止 → 原地正转 → 静止 → 原地反转 → 静止 → 前进 → 静止 → 后退 → 静止。

- 速度发到 /cmd_vel_joy（twist_mux 遥控通道，经过 safety_guard 急停/限速）
- 转角、距离用 FAST-LIO /Odometry 闭环判断（不依赖当前外参是否正确）
- 每个阶段在 /calib/phase 发布名称，录包后 calib_solve.py 按阶段切分
- 随时 Ctrl-C：立即发 0 速并退出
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


def yaw_rate_axis(q_prev, q):
    """两个四元数之间的相对转角（绕任意轴，rad，带符号取 z 分量方向）"""
    # q_rel = q_prev^-1 * q
    w0, x0, y0, z0 = q_prev.w, -q_prev.x, -q_prev.y, -q_prev.z
    w1, x1, y1, z1 = q.w, q.x, q.y, q.z
    w = w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1
    x = w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1
    y = w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1
    z = w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1
    s = math.sqrt(x * x + y * y + z * z)
    ang = 2 * math.atan2(s, abs(w))
    return ang, (x, y, z)


class CalibMotion(Node):
    def __init__(self):
        super().__init__('calib_motion')
        self.declare_parameters('', [
            ('cmd_topic', '/cmd_vel_joy'), ('w', 0.25), ('v', 0.10),
            ('turns', 2.0), ('distance', 2.0), ('rest', 4.0), ('timeout_factor', 3.0)])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.w, self.v, self.turns, self.dist, self.rest, self.tf = (
            g('w'), g('v'), g('turns'), g('distance'), g('rest'), g('timeout_factor'))
        self.pub = self.create_publisher(Twist, g('cmd_topic'), 10)
        self.phase_pub = self.create_publisher(String, '/calib/phase',
                                               QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom = None
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 50)

    def _on_odom(self, m):
        self.odom = m

    def phase(self, name):
        self.phase_pub.publish(String(data=name))
        self.get_logger().info(f'phase: {name}')

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def spin_for(self, sec, v=0.0, w=0.0):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            self.send(v, w)
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_odom(self):
        t0 = time.monotonic()
        while rclpy.ok() and self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > 10:
                raise RuntimeError('没有 /Odometry：先启动 lidar + lio')

    def rotate(self, angle, w):
        """原地旋转 angle（rad），用 LIO 累计转角判断"""
        acc, last = 0.0, self.odom.pose.pose.orientation
        t_end = time.monotonic() + self.tf * angle / abs(w)
        while rclpy.ok() and acc < angle:
            if time.monotonic() > t_end:
                self.get_logger().error('旋转超时：检查底盘是否真的在转')
                break
            self.send(0.0, w)
            rclpy.spin_once(self, timeout_sec=0.02)
            q = self.odom.pose.pose.orientation
            d, _ = yaw_rate_axis(last, q)
            acc += d
            last = q
        self.send(0, 0)

    def straight(self, dist, v):
        p0 = self.odom.pose.pose.position
        t_end = time.monotonic() + self.tf * dist / abs(v)
        while rclpy.ok():
            p = self.odom.pose.pose.position
            if math.hypot(p.x - p0.x, p.y - p0.y) >= dist:
                break
            if time.monotonic() > t_end:
                self.get_logger().error('直行超时')
                break
            self.send(v, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.send(0, 0)

    def run(self):
        self.wait_odom()
        rest, full = self.rest, 2 * math.pi * self.turns
        self.phase('static_0'); self.spin_for(rest + 2)
        self.phase('rotate_ccw'); self.rotate(full, abs(self.w))
        self.phase('static_1'); self.spin_for(rest)
        self.phase('rotate_cw'); self.rotate(full, -abs(self.w))
        self.phase('static_2'); self.spin_for(rest)
        self.phase('forward'); self.straight(self.dist, abs(self.v))
        self.phase('static_3'); self.spin_for(rest)
        self.phase('backward'); self.straight(self.dist, -abs(self.v))
        self.phase('static_4'); self.spin_for(rest)
        self.phase('done')


def main():
    rclpy.init()
    n = CalibMotion()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        n.get_logger().error(str(e))
        return 1
    finally:
        for _ in range(5):
            n.send(0, 0)
            time.sleep(0.02)
        n.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
