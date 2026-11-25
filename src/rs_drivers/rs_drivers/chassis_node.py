"""差速底盘节点：/cmd_vel_out -> 轮速；轮速积分 -> /wheel/odom（供 EKF 融合）；状态 -> /chassis/state"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rs_interfaces.msg import ChassisState
from . import backends  # noqa: F401 注册后端
from .chassis_base import create


class ChassisNode(Node):
    def __init__(self):
        super().__init__('chassis')
        self.declare_parameters('', [('backend', 'mock'), ('port', '/dev/ttyUSB0'), ('baud', 115200),
                                     ('wheel_separation', 0.40), ('wheel_radius', 0.08), ('rate', 50.0),
                                     ('cmd_timeout', 0.3), ('max_wheel_rad_s', 20.0)])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sep, self.rad = g('wheel_separation'), g('wheel_radius')
        self.timeout, self.wmax = g('cmd_timeout'), g('max_wheel_rad_s')
        self.be = create(g('backend'), {'port': g('port'), 'baud': g('baud')})
        self.be.open()
        self.cmd = (0.0, 0.0)
        self.last_cmd = self.get_clock().now()
        self.x = self.y = self.th = 0.0
        self.last_t = self.get_clock().now()
        self.create_subscription(Twist, 'cmd_vel_out', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, 'wheel/odom', 20)
        self.state_pub = self.create_publisher(ChassisState, 'chassis/state', 10)
        self.create_timer(1.0 / g('rate'), self.loop)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.last_cmd = self.get_clock().now()

    def loop(self):
        now = self.get_clock().now()
        v, w = self.cmd
        if (now - self.last_cmd).nanoseconds * 1e-9 > self.timeout:
            v = w = 0.0
        l = (v - w * self.sep / 2) / self.rad
        r = (v + w * self.sep / 2) / self.rad
        k = max(1.0, abs(l) / self.wmax, abs(r) / self.wmax)
        self.be.write_wheel_speed(l / k, r / k)
        fb = self.be.read()
        dt = (now - self.last_t).nanoseconds * 1e-9
        self.last_t = now
        vm = (fb.left_rad_s + fb.right_rad_s) * self.rad / 2
        wm = (fb.right_rad_s - fb.left_rad_s) * self.rad / self.sep
        self.th += wm * dt
        self.x += vm * math.cos(self.th) * dt
        self.y += vm * math.sin(self.th) * dt
        o = Odometry()
        o.header.stamp = now.to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = vm, wm
        o.twist.covariance[0] = o.twist.covariance[35] = 0.01
        self.odom_pub.publish(o)
        s = ChassisState()
        s.header.stamp = o.header.stamp
        s.battery_percent, s.battery_voltage = fb.battery_percent, fb.battery_voltage
        s.estop_pressed, s.motor_fault, s.error_code = fb.estop, fb.fault, fb.error_code
        self.state_pub.publish(s)

    def destroy_node(self):
        self.be.close()
        super().destroy_node()


def main():
    rclpy.init()
    n = ChassisNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
