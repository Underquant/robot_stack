import math
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from .state_machine import NavigatorPort, Waypoint


class Nav2Navigator(NavigatorPort):
    def __init__(self, node, frame='map'):
        self.node, self.frame = node, frame
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.handle = None

    def go(self, wp: Waypoint, done_cb):
        if not self.client.wait_for_server(timeout_sec=2.0):
            done_cb(False, 'navigate_to_pose server unavailable')
            return
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = self.frame
        g.pose.header.stamp = self.node.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = wp.x, wp.y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(wp.yaw / 2), math.cos(wp.yaw / 2)

        def on_goal(fut):
            self.handle = fut.result()
            if not self.handle.accepted:
                done_cb(False, 'goal rejected')
                return
            self.handle.get_result_async().add_done_callback(
                lambda f: self._finish(f.result().status, wp, done_cb))
        self.client.send_goal_async(g).add_done_callback(on_goal)

    def _finish(self, status, wp, done_cb):
        if status != GoalStatus.STATUS_SUCCEEDED:
            done_cb(False, f'nav status {status}')
            return
        if wp.action.startswith('wait:'):
            sec = float(wp.action.split(':', 1)[1])
            t = {}

            def fire():
                t['timer'].cancel()
                done_cb(True, 'ok')
            t['timer'] = self.node.create_timer(sec, fire)
            return
        done_cb(True, 'ok')

    def cancel(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()
            self.handle = None
