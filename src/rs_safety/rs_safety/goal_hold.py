"""到点锁定：Nav2 目标 SUCCEEDED/ABORTED/CANCELED 后锁住导航速度（twist_mux lock），
收到新目标（ACCEPTED/EXECUTING）后解锁。遥控(cmd_vel_joy, 优先级 100)不受影响。"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatus, GoalStatusArray
from std_msgs.msg import Bool

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
DONE = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)


class GoalHold(Node):
    def __init__(self):
        super().__init__('goal_hold')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Bool, 'nav_hold', latched)
        self.locked = None
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints'):
            self.create_subscription(GoalStatusArray, f'{action}/_action/status', self.on_status, 10)
        self.set_lock(True)                     # 启动时没有目标：锁住
        self.create_timer(0.2, lambda: self.pub.publish(Bool(data=self.locked)))   # 持续发布，满足 lock 超时

    def on_status(self, msg):
        if not msg.status_list:
            return
        latest = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
        if latest.status in ACTIVE:
            self.set_lock(False)
        elif latest.status in DONE:
            self.set_lock(True)

    def set_lock(self, lock):
        if lock != self.locked:
            self.locked = lock
            self.get_logger().info('navigation locked (goal finished)' if lock else 'navigation unlocked (new goal)')
        self.pub.publish(Bool(data=lock))


def main():
    rclpy.init()
    rclpy.spin(GoalHold())
    rclpy.try_shutdown()
