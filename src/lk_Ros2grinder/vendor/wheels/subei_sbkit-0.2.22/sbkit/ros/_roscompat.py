"""ROS2 兼容层 — 无 rclpy 环境（如 Windows 开发机）时安装 rclpy / ROS 消息桩

作用：
  在未安装 ROS2（rclpy 及 geometry_msgs/nav_msgs/std_msgs/visualization_msgs 消息包）
  的机器上，让本库可以正常 import，从而在 SIMULATION_MODE 下启动 Web 后端，
  用于本机开发/演示/看前端界面。

生效条件：
  仅当 `import rclpy` 失败（或加载异常）时安装桩；机器人上真实 ROS2 环境不受影响。

桩的能力：
  - rclpy.init / shutdown / ok / MultiThreadedExecutor：保证生命周期代码可运行
  - Node（create_timer / create_publisher / create_subscription / get_clock）
  - 常用 ROS2 消息类（Twist / Odometry / Path / String / Float32 / Marker ...）
  桩不提供真实 DDS 通信，订阅回调不会触发，数据由上层工程的模拟数据模块生成。
"""

import sys
import threading
import time
import types

try:
    import rclpy  # noqa: F401
    ROS_AVAILABLE = True
except Exception:  # ImportError 或 DLL 加载失败等
    ROS_AVAILABLE = False


if ROS_AVAILABLE:
    # Real ROS may be present while a test/application provides a deliberately
    # minimal rclpy stub.  Fill only attributes those partial stubs omit.
    try:
        from rclpy import qos as _qos

        class _CompatReliabilityPolicy:
            BEST_EFFORT = 1
            RELIABLE = 2

        class _CompatDurabilityPolicy:
            VOLATILE = 1
            TRANSIENT_LOCAL = 2

        class _CompatHistoryPolicy:
            KEEP_LAST = 1
            KEEP_ALL = 2

        for _name, _value in {
            "ReliabilityPolicy": _CompatReliabilityPolicy,
            "DurabilityPolicy": _CompatDurabilityPolicy,
            "HistoryPolicy": _CompatHistoryPolicy,
        }.items():
            if not hasattr(_qos, _name):
                setattr(_qos, _name, _value)
    except Exception:
        pass

    try:
        from rclpy import executors as _executors

        if not hasattr(_executors, "ExternalShutdownException"):
            class _ExternalShutdownException(RuntimeError):
                pass

            _executors.ExternalShutdownException = _ExternalShutdownException
    except Exception:
        pass
else:
    # ════════════════════════════════════════════════════════════
    # 一、消息桩：任意属性读写，缺失属性自动创建嵌套 _Msg（模拟 ROS2 msg 结构）
    # ════════════════════════════════════════════════════════════

    class _Msg:
        """通用消息基类：缺失属性读取时自动创建嵌套 _Msg"""

        def __init__(self, **kwargs):
            for k, v in kwargs.items():
                object.__setattr__(self, k, v)

        def __getattr__(self, name):
            if name.startswith("__") and name.endswith("__"):
                raise AttributeError(name)
            obj = _Msg()
            object.__setattr__(self, name, obj)
            return obj

        def __setattr__(self, name, value):
            object.__setattr__(self, name, value)

        def __repr__(self):
            return f"<sim_ros.{type(self).__name__}>"

    class Header(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "frame_id", "")
            object.__setattr__(self, "stamp", _Msg())
            super().__init__(**kwargs)

    class Pose(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "covariance", [0.0] * 36)
            super().__init__(**kwargs)

    class Twist(_Msg):
        pass

    class Vector3(_Msg):
        pass

    class Point(_Msg):
        pass

    class Point32(_Msg):
        pass

    class Quaternion(_Msg):
        pass

    class Polygon(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "points", [])
            super().__init__(**kwargs)

    class PolygonStamped(_Msg):
        pass

    class PoseStamped(_Msg):
        pass

    class PoseWithCovarianceStamped(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "pose", Pose())
            super().__init__(**kwargs)

    class Odometry(_Msg):
        pass

    class Path(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "poses", [])
            super().__init__(**kwargs)

    class String(_Msg):
        def __init__(self, data="", **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Int32(_Msg):
        def __init__(self, data=0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Float32(_Msg):
        def __init__(self, data=0.0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Float64(_Msg):
        def __init__(self, data=0.0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Int16(_Msg):
        def __init__(self, data=0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Int64(_Msg):
        def __init__(self, data=0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Bool(_Msg):
        def __init__(self, data=False, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class UInt8(_Msg):
        def __init__(self, data=0, **kwargs):
            object.__setattr__(self, "data", data)
            super().__init__(**kwargs)

    class Empty(_Msg):
        pass

    class Float32MultiArray(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "data", [])
            super().__init__(**kwargs)

    class Marker(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "points", [])
            super().__init__(**kwargs)

    class MarkerArray(_Msg):
        def __init__(self, **kwargs):
            object.__setattr__(self, "markers", [])
            super().__init__(**kwargs)

    # ════════════════════════════════════════════════════════════
    # 二、rclpy 桩（Node / Publisher / Subscription / Executor / QoS）
    # ════════════════════════════════════════════════════════════

    class _Timer:
        def __init__(self, period, callback):
            self.period = period
            self.callback = callback

    class _Publisher:
        def __init__(self, msg_cls, topic, depth):
            self.msg_cls = msg_cls
            self.topic = topic
            self.depth = depth

        def publish(self, msg):
            pass

    class _Subscription:
        def __init__(self, msg_cls, topic, callback, qos):
            self.msg_cls = msg_cls
            self.topic = topic
            self.callback = callback
            self.qos = qos

    class _Clock:
        def now(self):
            return _Stamp()

    class _Stamp:
        def to_msg(self):
            return _Msg()

    class _Node:
        """模拟 ROS2 Node — 仅提供接口签名，不产生真实 DDS 通信"""

        def __init__(self, node_name="sim_node"):
            self.node_name = node_name
            self._timers = []
            self._publishers = []
            self._subscriptions = []

        def create_timer(self, period, callback):
            timer = _Timer(period, callback)
            self._timers.append(timer)
            return timer

        def create_publisher(self, msg_cls, topic, depth=10):
            pub = _Publisher(msg_cls, topic, depth)
            self._publishers.append(pub)
            return pub

        def create_subscription(self, msg_cls, topic, callback, qos=None):
            sub = _Subscription(msg_cls, topic, callback, qos)
            self._subscriptions.append(sub)
            return sub

        def destroy_node(self):
            pass

        def get_clock(self):
            return _Clock()

    class _Executor:
        def __init__(self):
            self._nodes = []
            self._stop = threading.Event()

        def add_node(self, node):
            self._nodes.append(node)

        def spin(self):
            while not self._stop.is_set():
                time.sleep(0.5)

        def shutdown(self, timeout_sec=None):
            self._stop.set()

    class _ReliabilityPolicy:
        BEST_EFFORT = 1
        RELIABLE = 2

    class _DurabilityPolicy:
        VOLATILE = 1
        TRANSIENT_LOCAL = 2

    class _HistoryPolicy:
        KEEP_LAST = 1
        KEEP_ALL = 2

    class _QoSProfile:
        def __init__(self, reliability=None, durability=None, history=None, depth=10, **kwargs):
            self.reliability = reliability
            self.durability = durability
            self.history = history
            self.depth = depth

    # rclpy 模块状态
    _ROS_STATE = {"ok": True}

    def _rclpy_init():
        _ROS_STATE["ok"] = True

    def _rclpy_shutdown():
        _ROS_STATE["ok"] = False

    def _rclpy_ok():
        return _ROS_STATE["ok"]

    def _module(name):
        return types.ModuleType(name)

    # ════════════════════════════════════════════════════════════
    # 三、注册桩模块到 sys.modules（此后 `import rclpy` / `from xxx.msg import Y` 均成功）
    # ════════════════════════════════════════════════════════════

    rclpy = _module("rclpy")
    rclpy.init = _rclpy_init
    rclpy.shutdown = _rclpy_shutdown
    rclpy.ok = _rclpy_ok

    rclpy.node = _module("rclpy.node")
    rclpy.node.Node = _Node

    rclpy.qos = _module("rclpy.qos")
    rclpy.qos.QoSProfile = _QoSProfile
    rclpy.qos.ReliabilityPolicy = _ReliabilityPolicy
    rclpy.qos.DurabilityPolicy = _DurabilityPolicy
    rclpy.qos.HistoryPolicy = _HistoryPolicy

    rclpy.publisher = _module("rclpy.publisher")
    rclpy.publisher.Publisher = _Publisher

    rclpy.subscription = _module("rclpy.subscription")
    rclpy.subscription.Subscription = _Subscription

    rclpy.time = _module("rclpy.time")
    rclpy.time.Time = _Msg

    rclpy.executors = _module("rclpy.executors")
    rclpy.executors.Executor = _Executor
    rclpy.executors.MultiThreadedExecutor = _Executor

    geometry_msgs = _module("geometry_msgs")
    geometry_msgs.msg = _module("geometry_msgs.msg")
    for _cls in (Twist, Vector3, Point, Point32, Polygon, PolygonStamped,
                 PoseStamped, PoseWithCovarianceStamped, Quaternion, Header, Pose):
        setattr(geometry_msgs.msg, _cls.__name__, _cls)

    nav_msgs = _module("nav_msgs")
    nav_msgs.msg = _module("nav_msgs.msg")
    nav_msgs.msg.Odometry = Odometry
    nav_msgs.msg.Path = Path

    std_msgs = _module("std_msgs")
    std_msgs.msg = _module("std_msgs.msg")
    for _cls in (String, Int32, Float32, Float64, Int16, Int64, Bool, UInt8,
                 Empty, Float32MultiArray, Header):
        setattr(std_msgs.msg, _cls.__name__, _cls)

    visualization_msgs = _module("visualization_msgs")
    visualization_msgs.msg = _module("visualization_msgs.msg")
    visualization_msgs.msg.Marker = Marker
    visualization_msgs.msg.MarkerArray = MarkerArray

    # 显式逐名注册
    _modules = {
        "rclpy": rclpy,
        "rclpy.node": rclpy.node,
        "rclpy.qos": rclpy.qos,
        "rclpy.publisher": rclpy.publisher,
        "rclpy.subscription": rclpy.subscription,
        "rclpy.time": rclpy.time,
        "rclpy.executors": rclpy.executors,
        "geometry_msgs": geometry_msgs,
        "geometry_msgs.msg": geometry_msgs.msg,
        "nav_msgs": nav_msgs,
        "nav_msgs.msg": nav_msgs.msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs.msg,
        "visualization_msgs": visualization_msgs,
        "visualization_msgs.msg": visualization_msgs.msg,
    }
    for _name, _mod in _modules.items():
        sys.modules.setdefault(_name, _mod)
