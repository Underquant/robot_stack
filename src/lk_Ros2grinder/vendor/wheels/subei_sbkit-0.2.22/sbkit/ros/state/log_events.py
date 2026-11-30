"""车机 ROS 节点日志事件桥 — 把 /sb/log_event 上的事件交给上层工程写入日志库

车机节点进程(Action Server / path_follower / segment_planner)只 source ROS 环境,
import 不到后端包(sbkit.common / 本库 / 上层工程), 自己无法写 sys_log / sys_log_err;
它们经 sb_ros_log 把日志事件发到 ROS 话题 /sb/log_event:

  {"kind":"operation", "node":"nav_server", "action":"导航指令",
   "description":"导航指令 0x1401 → success (12.3s)", "result":0, "error_message":"", "ts":...}
  {"kind":"error", "node":"path_follower", "level":"ERROR", "message":"...", "ts":...}

本模块由后端进程内的 TwistPublisher 订阅该话题后调用 emit(), 再由上层工程在启动时
注册的回调写库 —— 与 robot_err.set_on_error_callback 同样的分工(本库收口, 上层工程落库)。
"""

# 日志事件话题 (车机 → 后端)。与 ros_pkg 内 sb_ros_log 包的
# TOPIC_LOG_EVENT 必须一致
TOPIC_LOG_EVENT = "/sb/log_event"

# 车机节点名 → 日志 module 分类 (App 操作日志按 module 筛选: robot/navigation/slam)
_NODE_MODULE = {
    "mapping_server": "slam",
    "loc_server": "navigation",
    "nav_server": "navigation",
    "region_server": "region",
    "segment_planner": "region",
    "path_follower": "robot",
}

# 事件回调 (payload: dict) -> None，由 app 层注册
_on_event = None


def module_of(node: str) -> str:
    """车机节点名 → module 分类 (未知节点归 robot)"""
    return _NODE_MODULE.get(str(node or ""), "robot")


def set_on_event_callback(callback) -> None:
    """注册事件回调（由 app 层在启动时注册，将事件写入 sys_log / sys_log_err）"""
    global _on_event
    _on_event = callback


def emit(payload: dict) -> None:
    """转发一条日志事件；未注册回调或回调抛异常都不影响 ROS 回调线程"""
    callback = _on_event
    if callback is None:
        return
    try:
        callback(payload)
    except Exception:
        pass
