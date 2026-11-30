"""轻量共享状态 — 空闲/建图/导航/区域作业 (跨进程, 经 /robot_mode 话题广播)

四个 Action Server 独立进程, 用 ROS 话题共享当前机器人模式:
  * bind(node)    创建 发布器+订阅器+心跳 (幂等, 各 server __init__ 调一次)
  * set_mode      更新并广播模式 (建图/导航/区域作业 开始与结束时调用)
  * get_mode      读全局当前模式 (本地缓存 + TTL 防卡死)
  * can_start     按互斥规则判断能否进入目标模式
  * command_lock  全局指令锁上下文管理器 (同机 flock, 任一时刻只允许一个指令执行)
                  —— 四个 server 统一用它包裹受锁正文, 退出(含异常/提前 return)自动释放

互斥规则:
  * 仅 IDLE 可进入 MAPPING / NAVIGATION / REGION, 三者之间不能直接切换
  * 重复进入同模式判定为"已在状态" (幂等, 调用方自行决定按成功或报错处理)
  * NAVIGATION(nav_server 点选导航) 与 REGION(region_server 区域清扫) 是**两个独立模式**:
    两者共用执行端 path_follower 与 /global_path, 但路径生成、入口 action、进度来源都不同。
    曾经两者共用一个值, 导致代码里读起来像"清扫就是导航", 故拆开。
TTL: 广播方崩溃/退出时状态超时自动回 IDLE, 避免永久卡死
心跳: 仅"持有非空闲模式"的节点每 5s 重发一次, 让长时间建图/导航不被 TTL 误判,
      也供中途加入的订阅者(如 odom_bridge) 及时拿到当前模式; 空闲节点不广播, 避免互相覆盖
QoS:  /robot_mode 用 TRANSIENT_LOCAL(保留最后一条), 新启动的订阅者一连上就拿到当前模式
启动: **不广播 idle** — 新进程对全局模式只应"先听", 否则任一 server 重启都会打断在跑的作业/导航
"""
import contextlib
import os
import threading
import time

from std_msgs.msg import String

from .json_codec import dumps_json, loads_object
from .protocol import CMD_LOCK_FILE, LATCHED_QOS, TOPIC_MODE

MODE_IDLE = "idle"
MODE_MAPPING = "mapping"
MODE_NAVIGATION = "navigation"   # nav_server 点选导航
MODE_REGION = "region"           # region_server 区域清扫作业 (与导航平级, 共用执行端 path_follower)

# can_start 的 reason 会作为指令失败文案原样下发到 App(见 base.ActionNodeBase._cmd_result),
# 故用中文名 —— 原先直接把英文模式名拼进文案("当前处于 navigation, 不能直接进入 region")。
_MODE_TEXT = {
    MODE_IDLE: "空闲",
    MODE_MAPPING: "建图",
    MODE_NAVIGATION: "导航",
    MODE_REGION: "区域作业",
}

_TTL_SEC = 20.0        # 状态广播最大间隔, 超过视为失效 (回 idle); 心跳 5s, 持有者崩溃后 <20s 内释放
_HEARTBEAT_SEC = 5.0   # 非空闲持有者的心跳周期

# /robot_mode 用 TRANSIENT_LOCAL(见 protocol.LATCHED_QOS): 发布器保留最后一条模式消息,
# 新启动/重启的 server 一连上就拿到当前模式, 不用等 5s 心跳,
# 避免"刚起来还没听到 → 以为全局 idle"的空窗。

_cache = {}          # node -> (mode, 最近更新时间戳)
_own = {}            # node -> 本节点当前持有的模式 (仅非 idle 参与心跳)
_lock = threading.Lock()


def bind(node):
    """创建 发布器+订阅器+心跳 (幂等), 但不广播任何模式

    启动时刻**不表态**: 新起的 server 对全局模式一无所知, 只应"先听"。原实现无条件
    set_mode(node, MODE_IDLE) 会往 /robot_mode 广播一条 idle, 被其它进程的 _on_msg_cb
    无条件写进本地缓存, 于是任一 server 重启都会让正在跑的作业/导航在 0.2s 内读到
    idle → _send_stop + abort。当前模式由持有者的心跳(或 TRANSIENT_LOCAL 保留的
    最后一条消息)提供, 空闲进程不广播。
    """
    with _lock:
        if node in _cache:
            return
        _cache[node] = (MODE_IDLE, 0.0)
        _own[node] = MODE_IDLE
    node._state_pub = node.create_publisher(String, TOPIC_MODE, LATCHED_QOS)
    node.create_subscription(String, TOPIC_MODE, _on_msg_cb(node), LATCHED_QOS)
    node._state_timer = node.create_timer(_HEARTBEAT_SEC, _heartbeat_cb(node))


def _heartbeat_cb(node):
    def _cb():
        with _lock:
            own = _own.get(node, MODE_IDLE)
        if own == MODE_IDLE:
            return  # 空闲不广播, 避免与持有者互相覆盖
        node._state_pub.publish(String(data=dumps_json({"mode": own})))
        with _lock:
            _cache[node] = (own, time.time())
    return _cb


def _on_msg_cb(node):
    def _cb(msg):
        try:
            mode = loads_object(msg.data).get("mode", MODE_IDLE)
        except Exception:
            mode = MODE_IDLE
        with _lock:
            _cache[node] = (mode, time.time())
    return _cb


def set_mode(node, mode):
    """更新并广播模式 (本地缓存同步刷新; 本节点成为该模式的持有者)"""
    with _lock:
        _own[node] = mode
    node._state_pub.publish(String(data=dumps_json({"mode": mode})))
    with _lock:
        _cache[node] = (mode, time.time())


def get_mode(node):
    """当前全局模式; 广播超时未更新则视为 idle"""
    with _lock:
        mode, ts = _cache.get(node, (MODE_IDLE, 0.0))
    if time.time() - ts > _TTL_SEC:
        return MODE_IDLE
    return mode


def can_start(node, target):
    """能否进入 target 模式 -> (ok, reason)

    reason 会原样进 App 文案, 见 _MODE_TEXT 注释。
    """
    cur = get_mode(node)
    if cur == MODE_IDLE:
        return True, ""
    if cur == target:
        return False, f"已在{_MODE_TEXT.get(target, target)}中"
    return False, (f"当前处于{_MODE_TEXT.get(cur, cur)}，"
                   f"不能直接进入{_MODE_TEXT.get(target, target)}")


# ---- 全局指令锁 (同机跨进程互斥, 任一时刻只允许一个指令执行) ----
_cmd_lock_fd = None

# 拿不到锁时的统一文案。四个 server 各写过一份 → 改口径必须四处同改, 故收到这里。
# 安全动作(0x1504 停止 / 0x1404 停止导航 等)按约定**不取锁**, 不走这条文案。
LOCK_BUSY_MSG = "已有指令执行中，请稍后再试"


def _try_lock():
    """尝试获取指令锁 -> bool; 获取不到说明已有指令在执行中

    仅供 command_lock() 使用: 拿锁与放锁必须成对, 直接配对调用漏写 unlock 就会
    永久持锁(后续所有指令被拒), 故收成私有, 对外只暴露上下文管理器。
    """
    global _cmd_lock_fd
    fd = os.open(CMD_LOCK_FILE, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        import fcntl  # Linux 机器端; 延迟导入避免 Windows 侧 import 失败
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        try:
            os.close(fd)
        except Exception:
            pass
        return False
    _cmd_lock_fd = fd
    return True


def _unlock():
    """释放指令锁 (仅供 command_lock() 使用)"""
    global _cmd_lock_fd
    if _cmd_lock_fd is not None:
        try:
            import fcntl
            fcntl.flock(_cmd_lock_fd, fcntl.LOCK_UN)
        except Exception:
            pass
        try:
            os.close(_cmd_lock_fd)
        except Exception:
            pass
        _cmd_lock_fd = None


@contextlib.contextmanager
def command_lock():
    """指令锁上下文 — 用法:

        with state.command_lock() as locked:
            if not locked:
                goal_handle.abort()
                return <该 server 的失败 Result>(state.LOCK_BUSY_MSG)
            ... 受锁正文 ...

    退出(正常/异常/提前 return)自动释放, 调用方不再手写 unlock —— 此前每个 server
    都是 "try_lock 失败→abort→返回" + "try/finally: unlock" 两段样板, nav_server 还在
    规划失败分支手工补了一次 unlock, 新增提前返回时漏写就会永久持锁(后续所有指令被拒)。

    yield 的是"本次是否拿到锁": 未拿到时同样会走 __exit__, 但因为没拿到就不会去
    unlock —— 这一点很关键, _cmd_lock_fd 是**模块级**变量而非线程局部, 若未拿到锁也
    调 unlock(), 会把同一进程内另一个线程(executor 4 线程)持有的锁给放掉。
    """
    acquired = _try_lock()
    try:
        yield acquired
    finally:
        if acquired:
            _unlock()
