"""回归：App 方案回显不再锁死在 0（2026-12-15 实车日志「所有 variant=0」）。

根因：bridge 的 applied_variant() 只读 coverage_node 的 /coverage/variant_applied
回执，无回执（coverage 重启早于 bridge、作业中拒绝切换）就回退硬编码 0 →
WS /region/current 永远报 0，App 下次 set-variant 又发 0。修复：
  - set_path_variant() 受理即记录「用户意图」到 _requested_variant/_requested_edge_sweep；
  - applied_variant() 无回执时回退到本地记录，coverage 实时回执到达后覆盖之。

用最小 rclpy 桩加载真实 ros_bridge 模块，直接测 AppBridgeNode 的这两个方法。
"""
import json
import sys
import threading
import types

import pytest

pytest.importorskip('fastapi')


@pytest.fixture()
def bridge_node(monkeypatch):
    """用桩替换 rclpy 相关依赖，import 真实 AppBridgeNode 类但不跑 __init__。"""
    # ---- 造 ROS msg 桩（Int32/Bool 只需能取 .data）----
    def _msg_cls(default):
        class _M:
            def __init__(self, data=default):
                self.data = data
        return _M

    msgs = {}
    for name in ('Bool', 'Empty', 'Float32', 'Int16', 'Int32', 'String'):
        msgs[name] = _msg_cls(0 if name in ('Int16', 'Int32', 'Float32') else (False if name == 'Bool' else ''))

    class _Node:
        def __init__(self, *a, **k):
            pass
        def create_publisher(self, *a, **k):
            return types.SimpleNamespace(publish=lambda m: None)
        def create_subscription(self, *a, **k):
            return None
        def create_client(self, *a, **k):
            return None
        def create_timer(self, *a, **k):
            return None
        def get_parameter(self, *a, **k):
            return types.SimpleNamespace(value=0)

    rclpy_stub = types.ModuleType('rclpy')
    rclpy_stub.__path__ = []  # 让 from rclpy.node import ... 当作子模块解析
    rclpy_stub.Node = _Node
    rclpy_stub.ok = lambda: True
    # 把所有 from X import Y 的模块补齐
    stubs = {
        'rclpy': rclpy_stub,
        'rclpy.action': types.ModuleType('rclpy.action'),
        'rclpy.callback_groups': types.ModuleType('rclpy.callback_groups'),
        'rclpy.executors': types.ModuleType('rclpy.executors'),
        'rclpy.qos': types.ModuleType('rclpy.qos'),
        'action_msgs': types.ModuleType('action_msgs'),
        'action_msgs.msg': types.ModuleType('action_msgs.msg'),
        'geometry_msgs': types.ModuleType('geometry_msgs'),
        'geometry_msgs.msg': types.ModuleType('geometry_msgs.msg'),
        'nav_msgs': types.ModuleType('nav_msgs'),
        'nav_msgs.msg': types.ModuleType('nav_msgs.msg'),
        'nav2_msgs': types.ModuleType('nav2_msgs'),
        'nav2_msgs.action': types.ModuleType('nav2_msgs.action'),
        'rcl_interfaces': types.ModuleType('rcl_interfaces'),
        'rcl_interfaces.msg': types.ModuleType('rcl_interfaces.msg'),
        'rcl_interfaces.srv': types.ModuleType('rcl_interfaces.srv'),
        'std_msgs': types.ModuleType('std_msgs'),
        'std_msgs.msg': types.ModuleType('std_msgs.msg'),
        'std_srvs': types.ModuleType('std_srvs'),
        'std_srvs.srv': types.ModuleType('std_srvs.srv'),
        'rs_interfaces': types.ModuleType('rs_interfaces'),
        'rs_interfaces.msg': types.ModuleType('rs_interfaces.msg'),
        'rs_interfaces.srv': types.ModuleType('rs_interfaces.srv'),
    }
    stubs['rclpy.action'].ActionClient = object
    stubs['rclpy.callback_groups'].ReentrantCallbackGroup = object
    stubs['rclpy.executors'].MultiThreadedExecutor = object
    class _Enum:
        TRANSIENT_LOCAL = 1
        VOLATILE = 2
        RELIABLE = 3
        BEST_EFFORT = 4
        SYSTEM_DEFAULT = 5

    stubs['rclpy.qos'].DurabilityPolicy = _Enum
    stubs['rclpy.qos'].ReliabilityPolicy = _Enum
    stubs['rclpy.qos'].QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    stubs['action_msgs.msg'].GoalStatus = object
    for k in ('PoseStamped', 'PoseWithCovarianceStamped', 'Twist'):
        setattr(stubs['geometry_msgs.msg'], k, object)
    for k in ('Odometry', 'OccupancyGrid', 'Path'):
        setattr(stubs['nav_msgs.msg'], k, object)
    stubs['nav2_msgs.action'].NavigateToPose = object
    for k in ('Parameter', 'ParameterType', 'ParameterValue'):
        setattr(stubs['rcl_interfaces.msg'], k, object)
    stubs['rcl_interfaces.srv'].SetParameters = object
    for k, cls in msgs.items():
        setattr(stubs['std_msgs.msg'], k, cls)
    stubs['std_srvs.srv'].Trigger = object
    for k in ('ChassisState', 'LocalizationStatus', 'MissionState'):
        setattr(stubs['rs_interfaces.msg'], k, object)
    for k in ('MissionCommand', 'CalibrateVoxel', 'GetScanPoints'):
        setattr(stubs['rs_interfaces.srv'], k, object)

    # 子模块挂到父包属性（from rclpy.node import Node 需要 rclpy.node 属性存在）
    for name, mod in stubs.items():
        if '.' in name:
            parent_name, child = name.rsplit('.', 1)
            if parent_name in stubs:
                setattr(stubs[parent_name], child, mod)
        monkeypatch.setitem(sys.modules, name, mod)
    stubs['rclpy.node'] = types.ModuleType('rclpy.node')
    stubs['rclpy.node'].Node = _Node
    setattr(rclpy_stub, 'node', stubs['rclpy.node'])
    monkeypatch.setitem(sys.modules, 'rclpy.node', stubs['rclpy.node'])

    sys.modules.pop('rs_app_bridge.ros_bridge', None)
    import importlib
    rb = importlib.import_module('rs_app_bridge.ros_bridge')

    # 不跑 __init__（会碰 create_timer/executor），只手工装最小状态
    node = object.__new__(rb.AppBridgeNode)
    node._lock = threading.RLock()
    node._latest = {}
    node._requested_variant = 0
    node._requested_edge_sweep = False
    node.path_variant_pub = types.SimpleNamespace(publish=lambda m: None)
    node.edge_sweep_pub = types.SimpleNamespace(publish=lambda m: None)
    return node, rb


def test_applied_variant_falls_back_to_last_requested(bridge_node):
    node, _rb = bridge_node
    # 无回执：下发非 0 后，回显应是用户意图而非硬编码 0
    node.set_path_variant(7, True)
    echoed = node.applied_variant()
    assert echoed['variant'] == 7
    assert echoed['edge_sweep'] is True
    assert echoed['available'] is False


def test_coverage_echo_overrides_local_request(bridge_node):
    node, rb = bridge_node
    node.set_path_variant(7, True)
    # coverage 实时回执到达 → 权威值覆盖本地意图（作业中被拒绝时的真实值）
    node._latest[rb.TOPIC_VARIANT_APPLIED] = (
        types.SimpleNamespace(data=json.dumps({'variant': 2, 'edge_sweep': False})),
        0.0,
    )
    echoed = node.applied_variant()
    assert echoed['variant'] == 2
    assert echoed['edge_sweep'] is False
    assert echoed['available'] is True


def test_slash_topic_cache_readable_by_bare_key(bridge_node):
    """回归 2026-12-15：segment_total/progress/job_state 话题带斜杠发布，
    但 HTTP /region/current 与 WS 用不带斜杠的 key 读——不兼容时永远读到 0/空。
    """
    node, _rb = bridge_node
    msg = types.SimpleNamespace(data=5)
    # 模拟订阅回调：话题名带前导斜杠（协议常量口径）
    node._make_cache_cb('/segment_total')(msg)
    # 两种 key 都必须命中（发布侧带斜杠、读取侧不带斜杠/带斜杠）
    assert node.get_latest('segment_total', max_age=None)[0] is msg
    assert node.get_latest('/segment_total', max_age=None)[0] is msg

    prog = types.SimpleNamespace(data='0/4 已完成0%')
    node._make_cache_cb('/segment_progress')(prog)
    assert node.get_latest('segment_progress', max_age=None)[0] is prog

    js = types.SimpleNamespace(data='ready')
    node._make_cache_cb('/job_state')(js)
    assert node.get_latest('job_state', max_age=None)[0] is js
