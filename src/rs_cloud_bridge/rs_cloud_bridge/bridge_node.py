"""ROS 2 <-> 云端桥。ROS 侧只依赖标准话题/服务；云端侧只依赖 Transport 抽象与 protocol。"""
import json
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, String
from rs_interfaces.msg import MissionState, ChassisState
from rs_interfaces.srv import MissionCommand
from .protocol import Topics, validate, ack, Dedup
from .transport import MqttTransport



def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class CloudBridge(Node):
    def __init__(self, transport=None):
        super().__init__('cloud_bridge')
        self.declare_parameters('', [
            ('robot_id', os.environ.get('ROBOT_ID', 'robot001')), ('topic_prefix', 'robots'),
            ('host', os.environ.get('MQTT_HOST', 'localhost')), ('port', 1883),
            ('username', os.environ.get('MQTT_USER', '')), ('password', os.environ.get('MQTT_PASS', '')),
            ('tls', False), ('status_rate', 1.0), ('pose_rate', 5.0), ('teleop_max_v', 0.5), ('teleop_max_w', 1.0)])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.rid = g('robot_id')
        self.t = Topics(g('topic_prefix'), self.rid)
        self.tr = transport or MqttTransport(g('host'), g('port'), f'rs_{self.rid}', g('username'), g('password'),
                                             g('tls'), will_topic=self.t.online, will_payload={'online': False})
        self.vmax, self.wmax = g('teleop_max_v'), g('teleop_max_w')
        self.dedup = Dedup()
        self.st = {'robot_id': self.rid, 'localization': 'UNKNOWN', 'mission': {}, 'battery': None,
                   'safety': 'UNKNOWN', 'estop': False}
        self.pose = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, 'global_pose', self.on_pose, 10)
        self.create_subscription(Bool, 'localization/ready', self.on_loc, latched)
        self.create_subscription(MissionState, 'mission/state', self.on_mission, latched)
        self.create_subscription(ChassisState, 'chassis/state', self.on_chassis, 10)
        self.create_subscription(String, 'safety/state', self.on_safety, latched)
        self.teleop_pub = self.create_publisher(Twist, 'cmd_vel_cloud', 10)
        self.estop_pub = self.create_publisher(Bool, 'safety/soft_estop', latched)
        self.mission_cli = self.create_client(MissionCommand, 'mission/command')

        self.tr.subscribe(self.t.cmd, self.on_cloud_cmd, qos=1)
        self.tr.connect()
        self.create_timer(1.0 / g('status_rate'), self.push_status)
        self.create_timer(1.0 / g('pose_rate'), self.push_pose)
        self.create_timer(5.0, lambda: self.tr.publish(self.t.online, {'online': True, 'ts': time.time()}, 1, True))

    # ---------- ROS -> cloud ----------
    def on_pose(self, m):
        p = m.pose
        self.pose = {'x': round(p.position.x, 3), 'y': round(p.position.y, 3), 'yaw': round(yaw_of(p.orientation), 4),
                     'ts': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9}

    def on_loc(self, m):
        new = 'TRACKING' if m.data else 'NOT_READY'
        if new != self.st['localization']:
            self.event('localization', {'state': new})
        self.st['localization'] = new

    def on_mission(self, m):
        prev = self.st['mission'].get('state')
        self.st['mission'] = {'id': m.mission_id, 'state': m.state, 'index': m.current_index, 'total': m.total, 'msg': m.message}
        if prev != m.state:
            self.event('mission', self.st['mission'])

    def on_chassis(self, m):
        self.st['battery'] = {'percent': round(m.battery_percent, 1), 'voltage': round(m.battery_voltage, 2)}
        self.st['estop'] = m.estop_pressed
        if m.motor_fault:
            self.st['fault'] = m.error_code

    def on_safety(self, m):
        if m.data != self.st['safety']:
            self.event('safety', {'state': m.data})
        self.st['safety'] = m.data

    def push_status(self):
        self.tr.publish(self.t.status, dict(self.st, ts=time.time()), qos=0)

    def push_pose(self):
        if self.pose and self.st['localization'] == 'TRACKING':
            self.tr.publish(self.t.pose, self.pose, qos=0)

    def event(self, kind, data):
        self.tr.publish(self.t.event, {'kind': kind, 'data': data, 'ts': time.time()}, qos=1)

    # ---------- cloud -> ROS ----------
    def on_cloud_cmd(self, _topic, cmd):
        ok, why = validate(cmd)
        cid = cmd.get('id', '')
        if not ok:
            self.tr.publish(self.t.ack, ack(cid, False, why), qos=1)
            return
        if self.dedup.seen(cid):
            return
        typ, p = cmd['type'], cmd.get('params', {})
        reply = lambda ok_, msg='': self.tr.publish(self.t.ack, ack(cid, ok_, msg), qos=1)  # noqa: E731
        try:
            if typ.startswith('mission.') or typ == 'nav.goto':
                verb = 'goto' if typ == 'nav.goto' else typ.split('.', 1)[1]
                self.call(self.mission_cli, MissionCommand.Request(command=verb, payload=json.dumps(p)), reply)
            elif typ == 'loc.relocalize':
                # relocalization 节点自动完成全局配准，失定位后自动重试，暂不支持外部触发
                reply(False, 'not supported: relocalization is automatic')
            elif typ == 'teleop.velocity':
                t = Twist()
                t.linear.x = max(-self.vmax, min(self.vmax, float(p.get('v', 0))))
                t.angular.z = max(-self.wmax, min(self.wmax, float(p.get('w', 0))))
                self.teleop_pub.publish(t)  # 由 twist_mux 超时保护，云端需持续 >=5Hz 发送
                reply(True)
            elif typ in ('safety.estop', 'safety.release'):
                self.estop_pub.publish(Bool(data=typ == 'safety.estop'))
                reply(True)
            elif typ == 'system.ping':
                reply(True, 'pong')
        except Exception as e:  # noqa: BLE001
            reply(False, str(e))

    def call(self, cli, req, reply, field='success'):
        if not cli.wait_for_service(timeout_sec=0.5):
            reply(False, f'service {cli.srv_name} unavailable')
            return
        fut = cli.call_async(req)
        fut.add_done_callback(lambda f: reply(getattr(f.result(), field), getattr(f.result(), 'message', '')))

    def destroy_node(self):
        self.tr.publish(self.t.online, {'online': False, 'ts': time.time()}, 1, True)
        self.tr.close()
        super().destroy_node()


def main():
    rclpy.init()
    n = CloudBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
