# -*- coding: utf-8 -*-
"""rclpy 日志统一入口 —— 修复 Cython 源码保护后 warn/error 必抛 ValueError 的问题。

本模块是唯一实现: robot_actions 与 robot_path_follower 都从这里 import,
不再各自维护一份(两份实现曾以"两包独立部署"为由各放一份, 但两者始终由同一份
deploy/ros2/remote_update_ros.py 一起上传/一起 colcon build, 前提并不成立)。

背景（2026-09-11 车机实测）:
  部署链用 Cython 把包编译成 .so 后, rclpy 用来标识"日志调用点"的
  CallerId(function_name, file_path, f_lineno, f_lasti) 在编译产物里会折叠 ——
  不同行的日志语句可能算出同一个 CallerId。而 rclpy 要求"同一调用点严重度不可变"
  (rcutils_logger.RcutilsLogger.log 内 `severity != context['severity']` 即 raise),
  于是同一函数里 info() 之后再 warn()/error() 必抛
  `ValueError: Logger severity cannot be changed between calls.`。

  致命之处: segment_planner 走单线程 rclpy.spin, 回调里逃出的异常会穿过 spin()
  直接结束进程 —— 一次日志就把整个节点打死, 后续作业区域/路径方案全部失效。

对策（两层）:
  1) warn/error 各绑定一个**独立的 RcutilsLogger 实例**, 实例名沿用节点名
     (rclpy 的 CallerId 缓存 self.contexts 是实例属性, 名称才决定级别过滤与格式化)。
     两个实例的 contexts 互相隔离 → 即使 CallerId 被折叠成同一个, 也落在不同字典里,
     物理上不可能再触发严重度冲突。
     (INFO 不需要走本模块: `self.get_logger().info()` 用的是节点自己的实例, 与这两个
     天然不同实例, 已不会撞 —— 约定见各节点文件头"warn/error 走 sb_ros_log 封装"。)
  2) 日志永不向业务抛异常: 极端情况下退回 print, 保证"记日志"不会中断 ROS 回调。

用法:
  from sb_ros_log.log import log_warn, log_error
  log_warn(self, "xxx")        # self 是 rclpy Node, 也可直接传 logger
  log_error(self, f"...{e}")

日志入库（错误日志 / 操作日志）:
  车机节点进程 import 不到 /opt/robot-controller 下的后端包(sbCommon/sbRos/app),
  无法自己写 sys_log / sys_log_err。这里把日志事件经 ROS 话题 TOPIC_LOG_EVENT 发给
  后端进程(其 TwistPublisher 订阅后写库):
    - log_warn / log_error → kind="error"    → 后端写 sys_log_err
    - log_event            → kind="operation" → 后端写 sys_log(操作日志, result 0/1)
  话题不可用(非 Node / rclpy 异常)时静默跳过, 绝不影响业务回调与文件日志。
"""

import json
import time

try:
    from rclpy.impl.rcutils_logger import RcutilsLogger
except Exception:            # 离线环境(无 rclpy)导入时不炸, 走 print 兜底
    RcutilsLogger = None

# 日志事件话题 (车机 → 后端)。与后端 sbRos/state/log_events.py 的 TOPIC_LOG_EVENT 一致
TOPIC_LOG_EVENT = "/sb/log_event"

# 每个 logger 名 → (warn, error) 两个独立实例, 复用避免每次新建
_LOGGERS = {}

# Node 实例 → 事件 publisher (false 表示创建失败, 不再重试)
_EVENT_PUBS = {}


def _publisher(src):
    """取(惰性建)事件 publisher; 传入的不是 Node(如直接传 logger)时返回 None"""
    key = id(src)
    pub = _EVENT_PUBS.get(key)
    if pub is not None:
        return pub or None
    try:
        if not hasattr(src, "create_publisher"):
            raise RuntimeError("非 rclpy Node, 无法发布日志事件")
        from std_msgs.msg import String
        pub = src.create_publisher(String, TOPIC_LOG_EVENT, 50)
    except Exception:
        _EVENT_PUBS[key] = False
        return None
    _EVENT_PUBS[key] = pub
    return pub


def _publish_event(src, payload: dict):
    """发布一条日志事件, 全程不抛异常"""
    try:
        pub = _publisher(src)
        if pub is None:
            return
        from std_msgs.msg import String
        pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
    except Exception:
        pass


def log_event(src, action: str, description: str, result: int = 0,
              error_message: str = ""):
    """上报一条操作日志(指令)事件 → 后端 sys_log

    Args:
        action: 动作标签(如 "建图指令"/"导航指令"), 后端直接作为操作类型展示
        description: 描述(含参数), 后端存 description
        result: 0=成功 1=失败; 失败时 error_message 一并入库
    """
    _publish_event(src, {
        "kind": "operation",
        "node": _logger_name(src),
        "action": str(action),
        "description": str(description),
        "result": 1 if result else 0,
        "error_message": str(error_message or ""),
        "ts": time.time(),
    })


def _logger_name(src):
    """取节点名: 优先 get_logger().name, 其次 .name, 都没有则空(默认 logger)"""
    try:
        return src.get_logger().name
    except AttributeError:
        return getattr(src, "name", "") or ""


def _emit(level, src, msg):
    """level: 0=WARN 1=ERROR; 全程不抛异常"""
    text = str(msg)
    # 同步上报后端 sys_log_err (话题不可用时静默跳过, 不影响下面的 ROS logger 输出)
    _publish_event(src, {
        "kind": "error",
        "level": ("WARN", "ERROR")[level],
        "node": _logger_name(src),
        "message": text,
        "ts": time.time(),
    })
    try:
        name = _logger_name(src)
        loggers = _LOGGERS.get(name)
        if loggers is None:
            if RcutilsLogger is None:
                raise RuntimeError("rclpy logger 不可用")
            loggers = (RcutilsLogger(name=name), RcutilsLogger(name=name))
            _LOGGERS[name] = loggers
        logger = loggers[level]
        if level == 0:
            logger.warning(text)
        else:
            logger.error(text)
    except Exception:
        # 兜底: 日志失败绝不能影响业务回调 (stdout/stderr 会被 ctl 脚本落盘)
        tag = ("WARN", "ERROR")[level]
        try:
            print(f"[{tag}] [{_logger_name(src)}]: {text}", flush=True)
        except Exception:
            pass


def log_warn(src, msg):
    _emit(0, src, msg)


def log_error(src, msg):
    _emit(1, src, msg)


def shutdown_rclpy():
    """幂等关闭 rclpy。

    SIGINT/SIGTERM 处理链可能已经关闭 context，随后 ``spin`` 返回；此时再次
    调用 ``rclpy.shutdown()`` 会抛 ``rcl_shutdown already called``，把正常停止
    记录成 Traceback。清理阶段的异常不能改变进程的业务退出结果。
    """
    try:
        import rclpy
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass
