#!/usr/bin/env python3
"""最小的话题转发节点：订阅一个 Twist 话题，原样发到另一个话题。

用于 collision_monitor 关闭时临时顶替它在速度链中的位置
（cmd_vel_smoothed → cmd_vel_localized），不依赖 ros-humble-topic-tools
（2026-11-28 实测该包未安装，launch 因 "package 'topic_tools' not found"
直接整体失败，连 Nav2 其余节点都没能起来）。
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TwistRelay(Node):
    def __init__(self):
        super().__init__('twist_relay')
        self.declare_parameter('in_topic', 'cmd_vel_smoothed')
        self.declare_parameter('out_topic', 'cmd_vel_localized')
        in_topic = self.get_parameter('in_topic').value
        out_topic = self.get_parameter('out_topic').value
        self._pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(Twist, in_topic, self._pub.publish, 10)
        self.get_logger().info(f'转发 {in_topic} -> {out_topic}')


def main():
    rclpy.init()
    node = TwistRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
