"""底盘 Modbus 读事务与控制写请求的优先级回归。"""

import sys
import threading
import types
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent / "hl_ws/grinder_remote/grinder_remote/grinder_remote.py"


def _install_stubs():
    class Node:
        pass

    class Msg:
        def __init__(self, data=0):
            self.data = data
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.child_frame_id = ""
            self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.pose = types.SimpleNamespace(
                pose=types.SimpleNamespace(
                    position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            )
            self.twist = types.SimpleNamespace(
                twist=types.SimpleNamespace(
                    linear=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                )
            )

    rclpy = types.ModuleType("rclpy")
    rclpy.__path__ = []
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = Node
    executor_mod = types.ModuleType("rclpy.executors")
    executor_mod.ExternalShutdownException = RuntimeError
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.QoSProfile = type("QoSProfile", (), {"__init__": lambda self, **kw: None})
    qos_mod.HistoryPolicy = type("HistoryPolicy", (), {"KEEP_LAST": 1})
    qos_mod.ReliabilityPolicy = type(
        "ReliabilityPolicy", (), {"BEST_EFFORT": 1}
    )
    qos_mod.DurabilityPolicy = type(
        "DurabilityPolicy", (), {"VOLATILE": 1, "TRANSIENT_LOCAL": 2}
    )
    std_mod = types.ModuleType("std_msgs.msg")
    std_mod.Float32MultiArray = Msg
    std_mod.Int16 = Msg
    std_mod.String = Msg
    geom_mod = types.ModuleType("geometry_msgs.msg")
    geom_mod.Twist = Msg
    geom_mod.Quaternion = Msg
    nav_mod = types.ModuleType("nav_msgs.msg")
    nav_mod.Odometry = Msg
    sensor_mod = types.ModuleType("sensor_msgs.msg")
    sensor_mod.Imu = Msg
    for name, module in {
        "rclpy": rclpy,
        "rclpy.node": node_mod,
        "rclpy.executors": executor_mod,
        "rclpy.qos": qos_mod,
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": std_mod,
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": geom_mod,
        "nav_msgs": types.ModuleType("nav_msgs"),
        "nav_msgs.msg": nav_mod,
        "sensor_msgs": types.ModuleType("sensor_msgs"),
        "sensor_msgs.msg": sensor_mod,
    }.items():
        sys.modules[name] = module


_install_stubs()
_NS = {"__name__": "grinder_remote_test"}
exec(compile(SOURCE.read_text(encoding="utf-8"), str(SOURCE), "exec"), _NS)


class _Serial:
    def __init__(self, response):
        self.response = bytearray(response)
        self.resets = 0
        self.on_write = None

    def reset_input_buffer(self):
        self.resets += 1

    def write(self, _data):
        if self.on_write:
            self.on_write()

    @property
    def in_waiting(self):
        return len(self.response)

    def read(self, n):
        out = bytes(self.response[:n])
        del self.response[:n]
        return out


class GrinderModbusTest(unittest.TestCase):
    def test_write_request_does_not_abort_a_read_frame_mid_flight(self):
        response = b"\x01\x03\x04\x00\x00\x00\x00\x00\x00"
        ser = _Serial(response)
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        node._ser = ser
        node._lock = threading.Lock()
        node._write_requested = threading.Event()
        node._rx_active = False
        ser.on_write = node._write_requested.set

        got = node._transaction(b"request", len(response), timeout=0.2,
                                interruptible=True)

        self.assertEqual(got, response)
        self.assertEqual(ser.resets, 1)

    def test_read_waits_for_short_write_phase_instead_of_starving(self):
        response = b"\x01\x03\x02\x00\x00\x00\x00"
        ser = _Serial(response)
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        node._ser = ser
        node._lock = threading.Lock()

        class _ShortWritePhase(threading.Event):
            """Clear after two polls to model one short write window."""

            def __init__(self):
                super().__init__()
                self.is_set_calls = 0

            def is_set(self):
                state = super().is_set()
                if state:
                    self.is_set_calls += 1
                    if self.is_set_calls >= 2:
                        self.clear()
                return state

        node._write_requested = _ShortWritePhase()
        node._write_requested.set()
        node._rx_active = False
        got = node._transaction(b"request", len(response), timeout=0.2,
                                interruptible=True)

        self.assertEqual(got, response)
        self.assertGreaterEqual(node._write_requested.is_set_calls, 2)

    def test_wheel_heartbeat_publishes_before_fault_registers(self):
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        calls = []
        speed_modes = []

        def read_speed(reg, interruptible=True):
            speed_modes.append(interruptible)
            return 12 if reg == _NS["REG_L_SPD_FB"] else -12

        node._lock = threading.RLock()
        node._reduction = 125.0
        node._read_int16 = read_speed
        node._read_uint16 = lambda _reg, interruptible=True: None
        node._lspd_pub = types.SimpleNamespace(publish=lambda m: calls.append("L"))
        node._rspd_pub = types.SimpleNamespace(publish=lambda m: calls.append("R"))
        node._wheel_rpm_pub = types.SimpleNamespace(publish=lambda m: calls.append("RPM"))
        node._publish_wheel_vel = lambda _l, _r: calls.append("VEL")
        node._lfault_pub = types.SimpleNamespace(publish=lambda _m: None)
        node._rfault_pub = types.SimpleNamespace(publish=lambda _m: None)

        node._poll()

        self.assertEqual(calls, ["L", "R", "RPM", "VEL"])
        self.assertEqual(speed_modes, [False, False])

    def test_feedback_uses_motor_rpm_with_command_sign(self):
        """实车反馈 654 对应下发 660 motor RPM，不能再除 10 或保留反号。"""
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        left_speed = []
        right_speed = []
        wheel_rpm = []
        wheel_vel = []

        def read_speed(reg, interruptible=True):
            return -654 if reg == _NS["REG_L_SPD_FB"] else -648

        node._lock = threading.RLock()
        node._reduction = 125.0
        node._read_int16 = read_speed
        node._read_uint16 = lambda _reg, interruptible=True: 0
        node._lspd_pub = types.SimpleNamespace(
            publish=lambda msg: left_speed.append(msg.data)
        )
        node._rspd_pub = types.SimpleNamespace(
            publish=lambda msg: right_speed.append(msg.data)
        )
        node._wheel_rpm_pub = types.SimpleNamespace(
            publish=lambda msg: wheel_rpm.append(list(msg.data))
        )
        node._publish_wheel_vel = lambda left, right: wheel_vel.append(
            (left, right)
        )
        node._lfault_pub = types.SimpleNamespace(publish=lambda _msg: None)
        node._rfault_pub = types.SimpleNamespace(publish=lambda _msg: None)
        node._diag_counter = 0
        node.get_logger = lambda: types.SimpleNamespace(
            debug=lambda *_args, **_kwargs: None
        )

        node._poll()

        self.assertEqual(left_speed, [654])
        self.assertEqual(right_speed, [648])
        self.assertAlmostEqual(wheel_rpm[0][0], 654 / 125.0)
        self.assertAlmostEqual(wheel_rpm[0][1], 648 / 125.0)
        self.assertEqual(wheel_vel, [(654.0, 648.0)])

    def test_published_wheel_velocity_matches_command_scale_and_sign(self):
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        published = []
        node._wheel_r = 0.15
        node._wheel_sep = 0.80
        node._reduction = 125.0
        node._drive_reverse = False
        node._odom_frame = "odom"
        node._base_frame = "base_link"
        node._odom_linear_deadband = 0.003
        node._odom_angular_deadband = 0.025
        node._use_imu_yaw = False
        node._imu_omega = None
        node._imu_t = None
        node._odom_t = None
        node._now = lambda: 100.0
        node._vel_pub = types.SimpleNamespace(
            publish=lambda msg: published.append((msg.linear.x, msg.angular.z))
        )

        node._publish_wheel_vel(654.0, 648.0)

        wheel_rpm = (654.0 + 648.0) / 2.0 / 125.0
        expected_v = wheel_rpm * 2 * 3.141592653589793 * 0.15 / 60.0
        self.assertAlmostEqual(published[0][0], expected_v, places=4)
        self.assertGreater(published[0][0], 0.08)

    def test_wheel_odom_rejects_stationary_imu_yaw_noise(self):
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        wheel_vel = []
        odom_msgs = []
        node._wheel_r = 0.15
        node._wheel_sep = 0.80
        node._reduction = 125.0
        node._drive_reverse = False
        node._odom_frame = "odom"
        node._base_frame = "base_link"
        node._odom_linear_deadband = 0.003
        node._odom_angular_deadband = 0.025
        node._use_imu_yaw = True
        node._imu_yaw_invert = True
        node._imu_omega = -0.018
        node._imu_t = 100.4
        node._imu_stale = 0.2
        node._now = lambda: 100.5
        node._odom_t = 100.0
        node._odom_x = 0.0
        node._odom_y = 0.0
        node._odom_yaw = 0.0
        node.get_clock = lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace())
        )
        node._vel_pub = types.SimpleNamespace(
            publish=lambda msg: wheel_vel.append((msg.linear.x, msg.angular.z))
        )
        node._odom_pub = types.SimpleNamespace(publish=odom_msgs.append)

        node._publish_wheel_vel(0.0, 0.0)

        self.assertAlmostEqual(wheel_vel[0][1], 0.018, places=6)
        self.assertEqual(odom_msgs[0].twist.twist.angular.z, 0.0)
        self.assertEqual(odom_msgs[0].pose.pose.orientation.z, 0.0)
        self.assertEqual(node._odom_yaw, 0.0)

    def test_wheel_odom_keeps_real_in_place_turn(self):
        node = _NS["GrinderRemote"].__new__(_NS["GrinderRemote"])
        odom_msgs = []
        node._wheel_r = 0.15
        node._wheel_sep = 0.80
        node._reduction = 125.0
        node._drive_reverse = False
        node._odom_frame = "odom"
        node._base_frame = "base_link"
        node._odom_linear_deadband = 0.003
        node._odom_angular_deadband = 0.025
        node._use_imu_yaw = True
        node._imu_yaw_invert = True
        node._imu_omega = -0.08
        node._imu_t = 100.4
        node._imu_stale = 0.2
        node._now = lambda: 100.5
        node._odom_t = 100.0
        node._odom_x = 0.0
        node._odom_y = 0.0
        node._odom_yaw = 0.0
        node.get_clock = lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace())
        )
        node._vel_pub = types.SimpleNamespace(publish=lambda _msg: None)
        node._odom_pub = types.SimpleNamespace(publish=odom_msgs.append)

        node._publish_wheel_vel(0.0, 0.0)

        self.assertAlmostEqual(odom_msgs[0].twist.twist.angular.z, 0.08, places=6)
        self.assertAlmostEqual(node._odom_yaw, 0.04, places=6)


if __name__ == "__main__":
    unittest.main()
