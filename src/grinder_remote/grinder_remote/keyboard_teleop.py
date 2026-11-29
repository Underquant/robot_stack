#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用于现场验证底盘直行和原地旋转的键盘遥控节点。

方向键和 ``WASD`` 都可用。按住方向键时终端会重复发送按键，节点在
``key_timeout`` 内持续发送速度，超时后自动停车。空格立即停车，``q`` 退出。
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class KeyboardTeleop(Node):
    """把终端按键转换成 Twist。"""

    KEY_TO_COMMAND = {
        'A': (1.0, 0.0),       # 上
        'B': (-1.0, 0.0),      # 下
        'C': (0.0, -1.0),      # 右
        'D': (0.0, 1.0),       # 左
        'w': (1.0, 0.0),
        's': (-1.0, 0.0),
        'd': (0.0, -1.0),
        'a': (0.0, 1.0),
    }

    def __init__(self):
        super().__init__('grinder_keyboard_teleop')
        # 发到 twist_mux 遥控通道（优先级 100）：经过 safety_guard 急停/限速，不与自动控制抢写底盘。
        # 只测底盘协议（不启动安全层）时：-p cmd_topic:=/cmd_vel_out
        self.declare_parameter('cmd_topic', '/cmd_vel_joy')
        self.declare_parameter('linear_speed', 0.08)
        self.declare_parameter('angular_speed', 0.16)   # = linear_speed / 0.5 m，与直行体感一致
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('key_timeout', 0.55)

        cmd_topic = self.get_parameter('cmd_topic').value
        # 自动选择：/cmd_vel_joy 没有订阅者（twist_mux 没启动，只跑了 grinder_remote）
        # → 直接发 /cmd_vel_out。安全层在运行时绝不直连底盘，避免与 safety_guard 抢写。
        if cmd_topic == '/cmd_vel_joy':
            probe = self.create_publisher(Twist, '/cmd_vel_joy', 1)
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and probe.get_subscription_count() == 0:
                rclpy.spin_once(self, timeout_sec=0.1)
            if probe.get_subscription_count() == 0:
                self.get_logger().warn('未检测到 twist_mux（安全层未启动）→ 直接发布到 /cmd_vel_out，无急停/限速保护')
                cmd_topic = '/cmd_vel_out'
            self.destroy_publisher(probe)
        self._linear_speed = self.get_parameter('linear_speed').value
        self._angular_speed = self.get_parameter('angular_speed').value
        self._key_timeout = max(0.05, self.get_parameter('key_timeout').value)
        publish_rate = max(1.0, self.get_parameter('publish_rate').value)
        self._publisher = self.create_publisher(Twist, cmd_topic, 1)
        self._stdin_fd = sys.stdin.fileno()
        self._escape = bytearray()
        self._command = (0.0, 0.0)
        self._last_key_time = 0.0
        self.quit_requested = False
        self.create_timer(1.0 / publish_rate, self._loop)
        self.get_logger().info(
            f'键盘控制发布到 {cmd_topic}，方向键/WASD 控制，空格停车，q 退出')

    def _read_keys(self):
        readable, _, _ = select.select([self._stdin_fd], [], [], 0.0)
        if not readable:
            return
        data = os.read(self._stdin_fd, 64)
        if not data:
            self.quit_requested = True
        for value in data:
            self._handle_byte(value)
            if self.quit_requested:
                return

    def _handle_byte(self, value):
        """处理一个终端字节，支持 ANSI 方向键序列。"""
        if value == 0x1b:
            self._escape[:] = b'\x1b'
            return
        key = chr(value)
        if self._escape:
            if len(self._escape) == 1 and key in ('[', 'O'):
                self._escape.append(value)
                return
            is_arrow = len(self._escape) == 2 and key in 'ABCD'
            self._escape.clear()
            if is_arrow:
                self._set_command(key)
                return
        if key == ' ':
            self.stop()
        elif key == 'q':
            self.quit_requested = True
        elif key in 'wasd':
            self._set_command(key)

    def _set_command(self, key):
        linear_sign, angular_sign = self.KEY_TO_COMMAND[key]
        self._command = (
            linear_sign * self._linear_speed,
            angular_sign * self._angular_speed,
        )
        self._last_key_time = time.monotonic()

    def stop(self):
        self._command = (0.0, 0.0)
        self._publish(*self._command)

    def _publish(self, linear, angular):
        if not rclpy.ok():
            return
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._publisher.publish(msg)

    def _loop(self):
        self._read_keys()
        if self.quit_requested:
            return
        if self._command == (0.0, 0.0):
            return
        if time.monotonic() - self._last_key_time > self._key_timeout:
            self.stop()
        else:
            self._publish(*self._command)


def main():
    if not sys.stdin.isatty():
        sys.exit('请在交互终端运行键盘控制测试。')
    fd = sys.stdin.fileno()
    original_terminal = termios.tcgetattr(fd)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        tty.setcbreak(fd)
        node = KeyboardTeleop()
        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original_terminal)
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
