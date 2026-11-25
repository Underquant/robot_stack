import json
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool
from rs_interfaces.msg import MissionState
from rs_interfaces.srv import MissionCommand
from .state_machine import MissionSM, Mission, Waypoint
from .nav2_navigator import Nav2Navigator


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MissionState, 'mission/state', latched)
        self.sm = MissionSM(nav=Nav2Navigator(self), on_change=self.publish)
        self.create_subscription(Bool, 'localization/ready', lambda m: self.sm.on_localization(m.data), latched)
        self.create_service(MissionCommand, 'mission/command', self.on_cmd)
        self.publish(self.sm)

    def on_cmd(self, req, res):
        try:
            p = json.loads(req.payload) if req.payload else {}
            c = req.command
            if c == 'start':
                if 'file' in p:
                    with open(p['file']) as f:
                        p = yaml.safe_load(f)
                ok, msg = self.sm.start(Mission.from_dict(p))
            elif c == 'goto':
                ok, msg = self.sm.start(Mission('goto', [Waypoint(p['x'], p['y'], p.get('yaw', 0.0))]))
            elif c in ('pause', 'resume', 'cancel'):
                ok, msg = getattr(self.sm, c)()
            else:
                ok, msg = False, f'unknown command {c}'
        except Exception as e:  # noqa: BLE001
            ok, msg = False, f'error: {e}'
        res.success, res.message = ok, msg
        return res

    def publish(self, sm):
        m = MissionState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = sm.state.value
        m.mission_id = sm.mission.mission_id if sm.mission else ''
        m.current_index = sm.index
        m.total = len(sm.mission.waypoints) if sm.mission else 0
        m.message = sm.message
        self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(MissionManager())
    rclpy.try_shutdown()
