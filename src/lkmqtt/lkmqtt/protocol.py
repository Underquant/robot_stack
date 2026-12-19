"""机器人端协议常量 + 主题模板（单一事实来源）。

对齐 subei-ros-mqtt 协议清单，机器人端完整主题集合：

【订阅（接收下行）】
    /sys/{deviceNo}/rrpc/request/{msgId}   —— 指令入口（按 deviceNo 区分是哪台机器）

【发布（上行）】
    /sys/{deviceNo}/rrpc/response/{msgId}  —— 指令回执 + 主动推送（按 type 区分）
    robot/{deviceNo}/status                —— 状态上报
    robot/{deviceNo}/online                —— 上下线通知
    robot/{deviceNo}/resp                  —— 指令回执
    robot/{deviceNo}/log                   —— 运行日志
    robot/{deviceNo}/{module}/status       —— L3 业务模块状态（当前模块：clean）
    robot/{deviceNo}/{module}/event        —— L3 业务模块事件（当前模块：clean）

/app/* 属于浏览器↔服务器（不经机器人），不涉及。
"""
import os
import sys
import uuid

# ---------- 平台 broker ----------
BROKER_HOST = os.environ.get("MQTT_HOST", "36.137.168.187")
BROKER_PORT = int(os.environ.get("MQTT_PORT", "1883"))
BROKER_USERNAME = os.environ.get("MQTT_USERNAME", "ygd_hl_robot")
BROKER_PASSWORD = os.environ.get("MQTT_PASSWORD", "hladming@ygd15963.")


def _default_client_id() -> str:
    """默认 client_id：固定前缀 + 随机 uuid，每次进程启动生成一次，避免多客户端冲突。"""
    return f"ygd_hl_root_{uuid.uuid4()}"


# 可通过 MQTT_CLIENT_ID 环境变量覆盖；否则随机生成（每个进程一个唯一值）
CLIENT_ID = os.environ.get("MQTT_CLIENT_ID") or _default_client_id()
KEEPALIVE = int(os.environ.get("MQTT_KEEPALIVE", "60"))
QOS = int(os.environ.get("MQTT_QOS", "1"))

# ---------- 设备编号（前缀 90 的 15 位数字）----------
def _default_device_no() -> str:
    """默认设备编号：接 lkCommon 唯一派生实现，避免再出现硬编码漂移。

    优先级：
      1. 环境变量 DEVICE_NO（平台下发 / 联调指定时覆盖）
      2. lkCommon.commonIot.device_no.get_device_no()（硬件指纹派生 + 缓存）
      3. 上面都不可用才回退到内置默认值（仅用于脱离工程单独跑本文件）
    """
    try:
        from lkCommon.commonIot.device_no import get_device_no
        return get_device_no()
    except Exception:
        pass
    # 源码布局兜底：colcon 未 install 时，lkCommon 在工程根但不在 sys.path
    try:
        root = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
        if root not in sys.path:
            sys.path.insert(0, root)
        from lkCommon.commonIot.device_no import get_device_no
        return get_device_no()
    except Exception:
        return "900770477761100"


DEVICE_NO = os.environ.get("DEVICE_NO", "").strip() or _default_device_no()

# L3 业务模块（当前登记的模块：clean）
MODULE = os.environ.get("MODULE", "clean")

# 底盘控制限幅上限（对齐 sb ros_config，可环境变量覆盖）
MAX_LINEAR = float(os.environ.get("MAX_LINEAR_SPEED", "1.0"))
MAX_ANGULAR = float(os.environ.get("MAX_ANGULAR_SPEED", "0.8"))


# ============================================================
# 下行主题（平台 -> 机器人，机器人订阅）
# ============================================================
def rrpc_request_topic(device_no: str, msg_id: str) -> str:
    """指令入口（协议清单 2.1）。按 deviceNo 区分是哪台机器。"""
    return f"/sys/{device_no}/rrpc/request/{msg_id}"


# ============================================================
# 上行主题（机器人 -> 平台，机器人发布）
# ============================================================
def rrpc_response_topic(device_no: str, msg_id: str) -> str:
    """指令回执 + 主动推送（按 type 区分）。"""
    return f"/sys/{device_no}/rrpc/response/{msg_id}"


def robot_status_topic(device_no: str) -> str:
    """状态上报。"""
    return f"robot/{device_no}/status"


def robot_online_topic(device_no: str) -> str:
    """上下线通知。"""
    return f"robot/{device_no}/online"


def robot_resp_topic(device_no: str) -> str:
    """指令回执。"""
    return f"robot/{device_no}/resp"


def robot_log_topic(device_no: str) -> str:
    """运行日志。"""
    return f"robot/{device_no}/log"


def robot_module_status_topic(device_no: str, module: str = None) -> str:
    """L3 业务模块状态。"""
    return f"robot/{device_no}/{module or MODULE}/status"


def robot_module_event_topic(device_no: str, module: str = None) -> str:
    """L3 业务模块事件。"""
    return f"robot/{device_no}/{module or MODULE}/event"


# ============================================================
# 订阅过滤器（机器人端订阅指令入口）
# ============================================================
# 只订阅本车机（DEVICE_NO）的下行指令，不接收其他设备。
# 需要观察所有设备时（联调），可临时改成通配符：
#   SUBSCRIBE_FILTERS = [rrpc_request_topic("+", "+")]
SUBSCRIBE_FILTERS = [
    rrpc_request_topic(DEVICE_NO, "+"),   # /sys/{deviceNo}/rrpc/request/+
]

# 兼容环境变量覆盖
_extra = os.environ.get("MQTT_TOPIC_FILTERS")
if _extra:
    SUBSCRIBE_FILTERS = _extra.split(",")


# ============================================================
# 上行类型词表（主动推送按 type 区分）
# ============================================================
UPLINK_TYPES = {
    "status": "状态快照 + 遥测 + 报警（约 0.5s 一拍）",
    "online": "上下线通知",
    "log": "运行日志（后端已忽略，改走 HTTP）",
    "taskResult": "任务终态（后端已忽略，改走 HTTP）",
    "alertReport": "告警产生/恢复即时推送",
    "mapEvent": "建图结束事件",
    "mapArchiveDone": "整图存档导出结束",
}


# ============================================================
# 下行指令字典（机器人端需处理的指令）
# ============================================================

# 协议指令（用 type 字段）
TYPE_COMMANDS = [
    "configRead", "configWrite", "dataRead", "dataUpdate",
    "alarmClear", "subscribeList", "videoStart", "videoStop",
    "paramGet", "paramWrite", "logGet", "taskGet",
]

# 动作指令（用 action 字段）
ACTION_COMMANDS = [
    "move", "stop", "lift", "nav", "loc", "slam",
    "map_point", "map_area", "map", "grind_job", "grind_region",
    "grind_path", "grind_vfd", "grind_aux", "grind_motor",
    "alert", "selfcheck", "debug", "ad", "firmware",
]
