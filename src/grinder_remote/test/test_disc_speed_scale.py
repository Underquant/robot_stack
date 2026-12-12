"""磨盘转速 0x4012 量程回归：话题 rpm -> 变频器百分比(100=满刻度)。

现场 2026-12-12：此前把 App 的 350 rpm 原值写进 0x4012（变频器按百分比
解释 -> 350% 饱和），表现为声音和显示转速不成比例。换算必须落在写寄存器
那一刻，同时保持 /grinder/disc_speed 话题仍是 rpm 语义。
"""
import math
import types
import unittest

# 不依赖 ROS：把模块当纯脚本加载，只取换算函数和寄存器常量。
_NS = {'__name__': 'grinder_remote_scale_test'}


def _load():
    from pathlib import Path
    src = Path(__file__).resolve().parents[1] / 'grinder_remote' / 'grinder_remote.py'
    # 顶层 import 了 rclpy/serial，用最小的桩让模块能 exec 到定义处。
    class _Node:
        pass

    rclpy = types.ModuleType('rclpy')
    rclpy.__path__ = []
    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = _Node
    exec_mod = types.ModuleType('rclpy.executors')
    exec_mod.ExternalShutdownException = RuntimeError
    qos_mod = types.ModuleType('rclpy.qos')
    qos_mod.QoSProfile = type('QoSProfile', (), {'__init__': lambda self, **kw: None})
    qos_mod.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    qos_mod.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1, TRANSIENT_LOCAL=2)
    class Msg:
        def __init__(self, data=0):
            self.data = data

    std_mod = types.ModuleType('std_msgs.msg')
    std_mod.Int16 = Msg
    std_mod.Float32MultiArray = Msg
    geom_mod = types.ModuleType('geometry_msgs.msg')
    geom_mod.Twist = Msg
    geom_mod.Quaternion = Msg
    nav_mod = types.ModuleType('nav_msgs.msg')
    nav_mod.Odometry = Msg
    sensor_mod = types.ModuleType('sensor_msgs.msg')
    sensor_mod.Imu = Msg
    itf_mod = types.ModuleType('rs_interfaces.msg')
    itf_mod.ChassisState = Msg
    for name, mod in {
        'rclpy': rclpy, 'rclpy.node': node_mod, 'rclpy.executors': exec_mod,
        'rclpy.qos': qos_mod, 'std_msgs': types.ModuleType('std_msgs'),
        'std_msgs.msg': std_mod, 'geometry_msgs': types.ModuleType('geometry_msgs'),
        'geometry_msgs.msg': geom_mod, 'nav_msgs': types.ModuleType('nav_msgs'),
        'nav_msgs.msg': nav_mod, 'sensor_msgs': types.ModuleType('sensor_msgs'),
        'sensor_msgs.msg': sensor_mod, 'rs_interfaces': types.ModuleType('rs_interfaces'),
        'rs_interfaces.msg': itf_mod,
    }.items():
        import sys
        sys.modules[name] = mod
    exec(compile(src.read_text(encoding='utf-8'), str(src), 'exec'), _NS)


_load()


class DiscSpeedScaleTest(unittest.TestCase):
    def test_rpm_maps_to_percent_of_full_scale(self):
        fn = _NS['rpm_to_vfd_pct']
        self.assertEqual(fn(0), 0)
        self.assertEqual(fn(1800), 100)
        self.assertEqual(fn(350), 19)      # 350/1800*100 = 19.4 -> 19
        self.assertEqual(fn(1200), 67)     # 66.7 -> 67
        self.assertEqual(fn(900), 50)

    def test_clamps_out_of_range(self):
        fn = _NS['rpm_to_vfd_pct']
        self.assertEqual(fn(-100), 0)
        self.assertEqual(fn(9999), 100)

    def test_full_scale_is_configurable(self):
        fn = _NS['rpm_to_vfd_pct']
        self.assertEqual(fn(900, full=900), 100)   # 现场额定 900rpm 的机型
        self.assertEqual(fn(350, full=900), 39)

    def test_callback_writes_percent_not_raw_rpm(self):
        """回归核心：_disc_speed_cb 必须写换算后的值，不能写 msg.data 原值。"""
        written = []

        class _NodeStub:
            _disc_rpm_full = 1800.0
            _write_reg = lambda self, reg, val: written.append((reg, val))

        cb = _NS['GrinderRemote']._disc_speed_cb
        cb(_NodeStub(), types.SimpleNamespace(data=350))
        self.assertEqual(written, [(_NS['REG_DISC_SPD'], 19)])

        written.clear()
        cb(_NodeStub(), types.SimpleNamespace(data=1800))
        self.assertEqual(written, [(_NS['REG_DISC_SPD'], 100)])


if __name__ == '__main__':
    unittest.main()
