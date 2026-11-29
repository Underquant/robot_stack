"""调速模块：统一设置整机最大速度，运行中可随时修改，立即生效。

  ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.3}"     # 直接给 m/s
  ros2 topic pub --once /speed_level std_msgs/msg/String "{data: slow}"     # 档位：slow / normal / fast
  ros2 param set /speed_manager level slow
  ros2 param set /speed_manager max_linear 0.4

作用于（同时下发，保证一致）：
  1. Nav2 controller_server（RPP desired_linear_vel / rotate_to_heading_angular_vel）—— 行驶目标速度
  2. velocity_smoother max_velocity / min_velocity —— 平滑后上限
  3. Nav2 /speed_limit（nav2_msgs/SpeedLimit）—— 控制器内部限速
  4. behavior_server 原地旋转速度（行末 90° 转弯）
  5. safety_guard max_v / max_w —— 最终硬限速（与遥控共用）
当前值发布在 /speed/current（std_msgs/String，latched）。
"""
import json

import rclpy
from nav2_msgs.msg import SpeedLimit
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String

LEVELS = {                     # 线速度 m/s（角速度由 turn_radius 统一换算）
    'slow': 0.10,
    'normal': 0.15,
    'fast': 0.20,
}
# 旋转"体感"与直行一致：原地旋转时距轴心 turn_radius 处的线速度 = 直行线速度
#   w = v / turn_radius；角加速度同理 alpha = a / turn_radius


def dparam(name, value):
    p = Parameter(name=name)
    if isinstance(value, list):
        p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[float(v) for v in value])
    else:
        p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
    return p


class SpeedManager(Node):
    def __init__(self):
        super().__init__('speed_manager')
        self.declare_parameter('level', 'normal')
        self.declare_parameter('max_linear', -1.0)        # >0 时覆盖档位
        self.declare_parameter('max_angular', -1.0)       # >0 时覆盖换算值
        self.declare_parameter('turn_radius', 0.5)        # m，约为车体外沿到驱动轴心的距离
        self.declare_parameter('hard_limit_linear', 0.6)  # 允许设置的上限
        self.declare_parameter('hard_limit_angular', 0.6)
        self.declare_parameter('safety_margin', 1.2)      # safety_guard 硬限速 = 目标 × 此系数（留给平滑超调）
        self.declare_parameter('reverse_ratio', 0.3)      # 倒车速度 = 线速度 × 比例
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cur_pub = self.create_publisher(String, 'speed/current', latched)
        self.limit_pub = self.create_publisher(SpeedLimit, 'speed_limit_nav2', latched)
        self.param_clients = {n: self.create_client(SetParameters, f'/{n}/set_parameters')
                        for n in ('controller_server', 'velocity_smoother', 'behavior_server', 'safety_guard')}
        self.create_subscription(Float32, 'speed_limit', self.on_limit, 10)
        self.create_subscription(String, 'speed_level', self.on_level, 10)
        self.add_on_set_parameters_callback(self.on_params)
        self.pending = True
        self.create_timer(1.0, self.retry)                 # 节点晚启动/重启时重新下发

    # ---------------------------------------------------------------- inputs
    def on_limit(self, m):
        self.set_parameters([rclpy.parameter.Parameter('max_linear', value=float(m.data))])

    def on_level(self, m):
        lvl = m.data.strip().lower()
        if lvl not in LEVELS:
            self.get_logger().warn(f'unknown level {lvl}, choose {list(LEVELS)}')
            return
        self.set_parameters([rclpy.parameter.Parameter('max_linear', value=-1.0),
                             rclpy.parameter.Parameter('max_angular', value=-1.0),
                             rclpy.parameter.Parameter('level', value=lvl)])

    def on_params(self, params):
        for p in params:
            if p.name == 'level' and p.value not in LEVELS:
                return SetParametersResult(successful=False, reason=f'level must be one of {list(LEVELS)}')
        self.pending = True
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------------- apply
    def target(self):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        v = LEVELS.get(g('level'), LEVELS['normal'])
        if g('max_linear') > 0:
            v = g('max_linear')
        w = v / max(0.1, g('turn_radius'))
        if g('max_angular') > 0:
            w = g('max_angular')
        return min(v, g('hard_limit_linear')), min(w, g('hard_limit_angular'))

    def _on_set_result(self, node, fut):
        # Nav2 节点在 configure 之前参数还没声明（会返回失败）→ 1 s 后重试
        try:
            res = fut.result()
        except Exception:
            self.pending = True
            return
        if any(not r.successful for r in res.results):
            self.pending = True

    def retry(self):
        if self.pending:
            self.apply()

    def apply(self):
        v, w = self.target()
        k, rr = self.get_parameter('safety_margin').value, self.get_parameter('reverse_ratio').value
        plans = {
            'controller_server': [dparam('FollowPath.desired_linear_vel', v),
                                  dparam('FollowPath.rotate_to_heading_angular_vel', w),
                                  dparam('FollowPath.regulated_linear_scaling_min_speed', min(0.15, v * 0.5))],
            'velocity_smoother': [dparam('max_velocity', [v, 0.0, w]), dparam('min_velocity', [-v * rr, 0.0, -w]),
                                  dparam('max_accel', [max(0.3, 2 * v), 0.0, max(0.3, 2 * w)]),
                                  dparam('max_decel', [-2.0, 0.0, -4.0])],
            'behavior_server': [dparam('max_rotational_vel', w), dparam('min_rotational_vel', w * 0.5),
                                dparam('rotational_acc_lim', max(0.3, 2 * w))],
            'safety_guard': [dparam('max_v', v * k), dparam('max_w', w * k)],
        }
        ok_all = True
        for node, params in plans.items():
            cli = self.param_clients[node]
            if not cli.service_is_ready():
                ok_all = False
                continue
            fut = cli.call_async(SetParameters.Request(parameters=params))
            fut.add_done_callback(lambda f, n=node: self._on_set_result(n, f))
        lim = SpeedLimit(percentage=False, speed_limit=float(v))
        self.limit_pub.publish(lim)
        self.cur_pub.publish(String(data=json.dumps({'level': self.get_parameter('level').value,
                                                     'linear': round(v, 3), 'angular': round(w, 3)})))
        if ok_all:
            self.get_logger().info(f'speed set: linear {v:.2f} m/s, angular {w:.2f} rad/s')
        self.pending = not ok_all


def _noop():
    pass


def main():
    rclpy.init()
    rclpy.spin(SpeedManager())
    rclpy.try_shutdown()
