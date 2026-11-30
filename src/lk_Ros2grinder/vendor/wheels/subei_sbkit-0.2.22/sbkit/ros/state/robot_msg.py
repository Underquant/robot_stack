"""
机器人通信状态 — 单例模式
列出所有通信端点的定义和实时状态。

类型：subscribe / publish / action / service
每个端点记录：是否已创建、是否在持续收发数据
"""

import importlib
import threading
import time
from dataclasses import dataclass, field

# ── 话题常量 ──
# 只保留 _docs/主控资料（master_panel.py + 技术文档.docx）定义的对接口。
# 底盘私有话题（/app/ctrl_fb、/cmd_vel、/tf、/map_cmd_group 等）在各自使用模块内以字符串字面量维护。
TOPIC_ODOM_BASE = "/odom_base"      # 真实主控(master_panel.py)订阅的里程计话题
TOPIC_TF = "/tf"                    # 坐标变换 tf2_msgs（map → base_link，地图位姿）
TOPIC_JOINT_STATES = "/joint_states"  # 轮关节状态 sensor_msgs/JointState
TOPIC_LIGHTNING_CONF = "/lightning/confidence"  # NDT 置信度（主控订阅）
TOPIC_SEGMENT_PROGRESS = "/segment_progress"    # 段进度文本（主控订阅）
TOPIC_JOB_STATE = "/job_state"                  # 作业状态 idle/ready/running/paused（主控订阅）
TOPIC_FULL_PATH = "/full_path"                  # 完整路径 Marker（主控订阅）
TOPIC_SEGMENT_LABELS = "/segment_labels"        # 段标签 MarkerArray（主控订阅）
TOPIC_WHEEL_RPM = "/wheel_rpm"                  # 左右轮实际转速 Float32MultiArray: [左轮, 右轮]
TOPIC_RESUME_PATH = "/resume_path"              # 续打剩余路径 nav_msgs/Path（主控订阅，TRANSIENT_LOCAL）
TOPIC_OBSTACLE_STATUS = "/obstacle_status"      # 执行端避障状态上报 std_msgs/String JSON（主控订阅）
TOPIC_CMD_VEL_MANUAL = "/cmd_vel_manual"        # 手动速度指令 geometry_msgs/Twist（对齐主控 manual_vel_pub）

# ── 预定义端点表 ──
# 与 _docs/主控资料（master_panel.py + 技术文档.docx）保持一致，只列本项目（v2.0 中控）对接的话题：
#   subscribe = v2.0 接收（主控资料 3.2 / 3.3 主控面板订阅的话题）
#   publish   = v2.0 发送（主控资料 3.1 主控面板发布的话题）
# 底盘私有接口（/app/ctrl_fb、/cmd_vel、/ctrl_cmd、/tf、Action/Service 等）不在此展示。
MSG_DEFS: list[tuple[str, str, str]] = [
    # ── 订阅 ──
    (TOPIC_ODOM_BASE,        "subscribe", "里程计(主控)"),
    (TOPIC_TF,               "subscribe", "坐标变换"),
    (TOPIC_JOINT_STATES,     "subscribe", "关节状态"),
    (TOPIC_FULL_PATH,        "subscribe", "完整路径"),
    (TOPIC_SEGMENT_LABELS,   "subscribe", "段标签"),
    (TOPIC_RESUME_PATH,      "subscribe", "续打路径"),
    (TOPIC_SEGMENT_PROGRESS, "subscribe", "段进度"),
    (TOPIC_JOB_STATE,        "subscribe", "作业状态"),
    (TOPIC_OBSTACLE_STATUS,  "subscribe", "避障状态"),
    (TOPIC_LIGHTNING_CONF,   "subscribe", "NDT置信度"),
    (TOPIC_WHEEL_RPM,        "subscribe", "轮速(左/右)"),
    # ── 发布 ──
    ("/selected_region",        "publish", "框选作业区域"),
    ("/master_panel/cmd",       "publish", "导航指令"),
    ("/mode",                   "publish", "手自动模式"),
    ("/obstacle_mode",          "publish", "停障开关"),
    (TOPIC_CMD_VEL_MANUAL,      "publish", "手动速度指令"),
    ("/working_width",          "publish", "作业宽度"),
    ("/robot_width",            "publish", "机器人宽度"),
    ("/map_file",               "publish", "地图文件路径"),
    ("/map_yaml",               "publish", "地图YAML路径"),
    ("/path_variant",           "publish", "路径方案编号"),
    ("/initialpose",            "publish", "初始位姿"),
    ("/lightning/confirm_init", "publish", "确认初始位姿"),
    ("/global_path",            "publish", "全局路径"),
]


# ── 机型话题兼容 ──
# 旧工程仍从本模块导入这些名字。只有在实际访问时才加载 vendors/grinder，
# 新主控删除该目录后，通用 robot_msg 仍可独立导入。
_GRINDER_TOPIC_NAMES = frozenset({
    "TOPIC_VFD_RUN_SPEED",
    "TOPIC_VFD_STATUS",
    "TOPIC_GRINDER_DISC_LIFT",
    "TOPIC_GRINDER_LIGHT",
    "TOPIC_GRINDER_RESET",
    "TOPIC_GRINDER_LEFT_SPEED",
    "TOPIC_GRINDER_RIGHT_SPEED",
    "TOPIC_GRINDER_LEFT_FAULT",
    "TOPIC_GRINDER_RIGHT_FAULT",
    "TOPIC_GRINDER_LEFT_VOLTAGE",
    "TOPIC_GRINDER_RIGHT_VOLTAGE",
    "TOPIC_GRINDER_LEFT_CURRENT",
    "TOPIC_GRINDER_RIGHT_CURRENT",
    "TOPIC_GRINDER_BUS_VOLTAGE",
    "TOPIC_GRINDER_VFD_CURRENT",
    "TOPIC_GRINDER_DISC_RPM",
    "TOPIC_VFD_BUS_VOLTAGE",
    "TOPIC_VFD_CURRENT",
})


@dataclass
class TopicEntry:
    """单条端点的实时状态"""
    topic: str                # 话题地址
    msg_type: str             # subscribe / publish / action / service
    display_name: str         # 中文名称
    subscribed: bool = False  # 是否已创建/订阅
    responsive: bool = False  # 是否在持续收发
    last_rx: float = 0.0      # 上次收发时间戳
    rx_count: int = 0         # 累计接收次数
    tx_count: int = 0         # 累计发送次数
    sub_type: str = ""        # 实际订阅使用的消息类型（如 std_msgs/String）
    sub_status: str = "—"     # 订阅状态：成功 / 失败 / —

    def to_dict(self) -> dict:
        return {
            "name": self.display_name,
            "topic": self.topic,
            "type": self.msg_type,
            "subscribed": self.subscribed,
            "responsive": self.responsive,
            "sub_status": self.sub_status,
            "last_rx": self.last_rx,
            "rx_count": self.rx_count,
            "tx_count": self.tx_count,
            "sub_type": self.sub_type,
        }


class RobotMsg:
    """通信端点状态管理器 — 单例，线程安全"""

    def __init__(self):
        self._lock = threading.RLock()
        self._entries: dict[str, TopicEntry] = {}
        for address, typ, name in MSG_DEFS:
            self._entries[address] = TopicEntry(
                topic=address, msg_type=typ, display_name=name)

    def register_defs(self, defs: list[tuple[str, str, str]]) -> None:
        """Merge machine-specific endpoints without replacing generic ones."""

        with self._lock:
            for address, typ, name in defs:
                if address in self._entries:
                    continue
                self._entries[address] = TopicEntry(
                    topic=address,
                    msg_type=typ,
                    display_name=name,
                )

    # ── 实时状态更新（由 twist_node.py 调用）──

    def set_subscribed(self, topic: str, subscribed: bool):
        """设置端点是否已创建"""
        with self._lock:
            e = self._entries.get(topic)
            if e is not None:
                e.subscribed = subscribed
                e.sub_status = "成功" if subscribed else "失败"

    def on_message(self, topic: str):
        """收到消息（subscribe 型）"""
        with self._lock:
            e = self._entries.get(topic)
            if e is not None:
                e.subscribed = True      # 有数据来 → 一定有订阅
                e.last_rx = time.time()
                e.rx_count += 1
                e.responsive = True

    def on_publish(self, topic: str):
        """发送消息（publish 型）"""
        with self._lock:
            e = self._entries.get(topic)
            if e is not None:
                e.subscribed = True      # 能发数据 → 一定已创建
                e.last_rx = time.time()
                e.tx_count += 1
                e.responsive = True

    # ── 定时刷新（由 timer_callback 调用）──

    def refresh(self):
        """定期刷新：超时未收到数据的设为无响应"""
        now = time.time()
        with self._lock:
            for e in self._entries.values():
                if e.msg_type in ("subscribe", "publish") and e.rx_count > 0:
                    if now - e.last_rx > 5.0:
                        e.responsive = False

    # ── 快照 ──

    def full_snapshot(self) -> dict:
        """返回所有端点的完整状态（与 robot_err.full_snapshot 同级）"""
        with self._lock:
            return {
                "topics": [e.to_dict() for e in self._entries.values()],
            }

    def get_topic(self, topic: str) -> dict | None:
        """查询单个端点"""
        with self._lock:
            e = self._entries.get(topic)
            return e.to_dict() if e else None

    def to_dict(self) -> dict:
        """返回结构化字典，与 robot_state.to_dict() 风格统一"""
        with self._lock:
            total = len(self._entries)
            online = sum(1 for e in self._entries.values() if e.responsive)
            return {
                "summary": {"total": total, "online": online},
                "topics": [e.to_dict() for e in self._entries.values()],
            }


# ── 全局单例 ──
robot_msg = RobotMsg()


def register_message_defs(defs: list[tuple[str, str, str]]) -> None:
    """Register vendor endpoints in both ``MSG_DEFS`` and the singleton."""

    known = {item[0] for item in MSG_DEFS}
    for item in defs:
        if item[0] not in known:
            MSG_DEFS.append(item)
            known.add(item[0])
    robot_msg.register_defs(defs)


def __getattr__(name: str):
    if name not in _GRINDER_TOPIC_NAMES:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    try:
        topics = importlib.import_module("..vendors.grinder.topics", __package__)
    except ImportError as exc:
        raise AttributeError(
            f"module {__name__!r} has no attribute {name!r} "
            "（需要可选的 sbkit.ros.vendors.grinder 包）"
        ) from exc
    value = getattr(topics, name)
    globals()[name] = value
    register_message_defs(topics.MSG_DEFS)
    return value


def __dir__():
    return sorted(set(globals()) | set(_GRINDER_TOPIC_NAMES))
