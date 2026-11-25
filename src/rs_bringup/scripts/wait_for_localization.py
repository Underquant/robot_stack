#!/usr/bin/env python3
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_localization')
    ready = False

    def update(message):
        nonlocal ready
        ready = message.data

    node.create_subscription(
        Bool, 'localization/ready', update,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        while rclpy.ok() and not ready:
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ready else 1


if __name__ == '__main__':
    raise SystemExit(main())
