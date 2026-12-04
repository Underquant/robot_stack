"""安全守护（定位状态来自 relocalization 的 /localization/ready）：twist_mux 输出 /cmd_vel_mux → 限速/限加速 → /cmd_vel_out → 底盘
- 指令看门狗：超时输出 0
- 自主指令门控：定位非 TRACKING、雷达掉线、急停/故障时禁止
- 硬限幅：与上层配置无关"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from rs_interfaces.msg import ChassisState
from .guard_logic import Limits, limit, autonomy_allowed


class SafetyGuard(Node):
    def __init__(self):
        super().__init__('safety_guard')
        self.declare_parameters('', [('rate', 50.0), ('cmd_timeout', 0.25), ('lidar_timeout', 0.5),
                                     ('max_v', 1.0), ('max_w', 1.5), ('max_acc_v', 1.0), ('max_acc_w', 2.0),
                                     ('lost_speed_scale', 0.0)])
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.lim = Limits(g('max_v'), g('max_w'), g('max_acc_v'), g('max_acc_w'))
        self.cmd_timeout, self.lidar_timeout = g('cmd_timeout'), g('lidar_timeout')
        self.add_on_set_parameters_callback(self.on_params)   # 调速模块在线修改 max_v / max_w
        self.cmd = Twist()
        self.t_cmd = self.t_lidar = None
        self.loc_ok = False
        self.estop = self.fault = self.soft_estop = False
        self.manual = False
        self.t_joy = None                 # 最近一次 cmd_vel_joy 时间：直接判定手动遥控
        self.v = self.w = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Twist, 'cmd_vel_mux', self.on_cmd, 10)
        # twist_mux 4.3.0 不发布 twist_mux/active，仅靠它识别手动会导致
        # manual 永远 False —— 建图时没有 /localization/ready，遥控被当成自主
        # 指令锁死（NO_LOCALIZATION）。直接订阅 cmd_vel_joy 作为手动判据，
        # 保留 active 订阅以兼容发布它的版本。
        self.create_subscription(Twist, 'cmd_vel_joy', self.on_joy, 10)
        self.create_subscription(String, 'twist_mux/active', self.on_active, latched)
        self.create_subscription(Bool, 'localization/ready', self.on_loc, latched)
        self.create_subscription(ChassisState, 'chassis/state', self.on_chassis, 10)
        # depth 加大到 20：10Hz 点云在负载抖动时若连续晚到几帧，默认 depth=5 的
        # sensor_data QoS 会让"收到帧"和"没收到帧"的判断在抖动边界来回翻转。
        lidar_qos = QoSProfile(depth=20, reliability=qos_profile_sensor_data.reliability,
                               durability=qos_profile_sensor_data.durability,
                               history=qos_profile_sensor_data.history)
        self.create_subscription(PointCloud2, 'registered_scan', self.on_lidar, lidar_qos)
        self.create_subscription(Bool, 'safety/soft_estop', lambda m: setattr(self, 'soft_estop', m.data), latched)
        self.pub = self.create_publisher(Twist, 'cmd_vel_out', 10)
        self.state_pub = self.create_publisher(String, 'safety/state', latched)
        self.dt = 1.0 / g('rate')
        self.create_timer(self.dt, self.loop)
        self._last_state = ''

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name in ('max_v', 'max_w', 'max_acc_v', 'max_acc_w'):
                if p.value <= 0:
                    return SetParametersResult(successful=False, reason=f'{p.name} must be > 0')
                setattr(self.lim, p.name, float(p.value))
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.cmd, self.t_cmd = m, self.now()

    def on_joy(self, m):
        # 收到手动遥控指令即视为 manual，带超时避免一次指令后长期放行
        self.t_joy = self.now()

    def on_active(self, m):
        self.manual = m.data in ('joystick', 'teleop', 'cloud_teleop')

    def on_loc(self, m):
        self.loc_ok = m.data

    def on_chassis(self, m):
        self.estop, self.fault = m.estop_pressed, m.motor_fault

    def on_lidar(self, _):
        self.t_lidar = self.now()

    def loop(self):
        t = self.now()
        lidar_ok = self.t_lidar is not None and t - self.t_lidar < self.lidar_timeout
        fresh = self.t_cmd is not None and t - self.t_cmd < self.cmd_timeout
        # cmd_vel_joy 近期有指令 = 手动遥控，与 active 话题判定取或
        joy_active = self.t_joy is not None and t - self.t_joy < self.cmd_timeout
        manual = self.manual or joy_active
        allowed = autonomy_allowed(manual, self.loc_ok, lidar_ok, self.estop or self.soft_estop, self.fault)
        tv, tw = (self.cmd.linear.x, self.cmd.angular.z) if (fresh and allowed) else (0.0, 0.0)
        if self.estop or self.soft_estop:
            self.v, self.w = 0.0, 0.0     # 急停：不做斜坡，立即为零
        else:
            self.v, self.w = limit(tv, tw, self.v, self.w, self.dt, self.lim)
        out = Twist()
        out.linear.x, out.angular.z = self.v, self.w
        self.pub.publish(out)
        state = 'ESTOP' if (self.estop or self.soft_estop) else 'FAULT' if self.fault else \
            'OK' if allowed else ('NO_LOCALIZATION' if not self.loc_ok else 'NO_LIDAR')
        if state != self._last_state:
            self.state_pub.publish(String(data=state))
            self.get_logger().info(f'safety state: {state}')
            self._last_state = state


def main():
    rclpy.init()
    rclpy.spin(SafetyGuard())
    rclpy.try_shutdown()
