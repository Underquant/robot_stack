"""ROS 生命周期管理 — init/shutdown/executor/restart/健康检查"""

import os
import threading

import rclpy

from ..config import ROS_LOG_DIR
from ..state.robot_state import robot_state, RobotStatus
from ..state.robot_err import robot_err
from . import ros_twist as _tn
from .ros_twist import TwistPublisher
from ..state.robot_msg import TOPIC_CMD_VEL_MANUAL
from ...common import log
from ...common import ok_result, err_result
from ..diagnostics import diagnose_ros
from ..motion_authority import MOTION_AUTHORITY


_executor: rclpy.executors.Executor | None = None
_executor_thread: threading.Thread | None = None
_shutting_down: bool = False


# ═══════════════════════════════════════════════════════════
#  ROS 初始化
# ═══════════════════════════════════════════════════════════

def init_ros() -> TwistPublisher:
    """初始化 ROS2 并创建 TwistPublisher 节点"""
    os.environ.setdefault('ROS_LOG_DIR', ROS_LOG_DIR)
    os.makedirs(ROS_LOG_DIR, exist_ok=True)

    # 确保之前的 context 已清理
    try:
        rclpy.shutdown()
    except Exception:
        pass
    MOTION_AUTHORITY.reset()

    log.info("rclpy.init()...")
    rclpy.init()
    log.info("rclpy.init() 完成")

    log.info("创建 TwistPublisher 节点 (robot_controller)...")
    try:
        _tn.twist_publisher = TwistPublisher(node_name='robot_controller')
    except Exception as e:
        log("ros2", "FATAL", f"TwistPublisher 创建失败: {e}")
        raise

    robot_state.set_online()
    log.info("ROS2 节点已启动 (robot_controller)")
    return _tn.twist_publisher


# ═══════════════════════════════════════════════════════════
#  Executor 生命周期
# ═══════════════════════════════════════════════════════════

def start_executor() -> rclpy.executors.Executor:
    """启动 ROS executor（daemon 线程）"""
    global _executor, _executor_thread
    _executor = rclpy.executors.MultiThreadedExecutor()
    _executor.add_node(_tn.twist_publisher)

    def _spin() -> None:
        global _shutting_down
        try:
            _executor.spin()
        except Exception as exc:
            # shutdown 时的 context invalid 是正常退出，不报错
            if _shutting_down or not rclpy.ok():
                return
            log("ros2", "FATAL", f"ROS executor 崩溃: {exc}")
            robot_state.set_abnormal(f"ROS executor 崩溃: {exc}")
            robot_err.add_fault("E_ROSCRASH", f"ROS executor 崩溃: {exc}")

    _executor_thread = threading.Thread(target=_spin, daemon=True)
    _executor_thread.start()
    log.info("ROS executor 已启动")
    return _executor


def stop_executor() -> None:
    """停止 executor + shutdown ROS"""
    global _executor, _executor_thread, _shutting_down
    _shutting_down = True
    if _executor:
        _executor.shutdown(timeout_sec=3.0)
        _executor = None
    if _executor_thread and _executor_thread.is_alive():
        _executor_thread.join(timeout=5.0)
        _executor_thread = None
    shutdown_ros()
    log.info("ROS executor 已停止")


# ═══════════════════════════════════════════════════════════
#  状态查询 & 关闭
# ═══════════════════════════════════════════════════════════

def is_ros_healthy() -> bool:
    return (
        robot_state.robot_status == RobotStatus.ONLINE
        and _tn.twist_publisher is not None
        and rclpy.ok()
    )


def get_ros_health_report(
    *,
    required_topics=(),
    required_services=(),
    required_actions=(),
    topic_ages=None,
    max_topic_age=None,
):
    """Return structured ROS health details for the current process."""

    executor_alive = bool(
        _executor_thread is not None and _executor_thread.is_alive()
    )
    node = _tn.twist_publisher if robot_state.robot_status == RobotStatus.ONLINE else None
    return diagnose_ros(
        rclpy_ok=rclpy.ok(),
        node=node,
        executor_alive=executor_alive,
        required_topics=required_topics,
        required_services=required_services,
        required_actions=required_actions,
        topic_ages=topic_ages,
        max_topic_age=max_topic_age,
    )


def get_ros2_info() -> dict:
    status_str = robot_state.robot_status_str
    tp = _tn.twist_publisher
    lease = MOTION_AUTHORITY.current
    motion_owner = (
        {
            "source": lease.source,
            "owner": lease.owner,
            "priority": lease.priority,
        }
        if lease is not None
        else None
    )
    if not tp or status_str != "online":
        return {
            "status": status_str,
            "node_name": "N/A",
            "publish_count": 0,
            "odom_count": 0,
            "publishing_topics": [],
            "subscribing_topics": [],
            "publish_rate_hz": 0,
            "reason": robot_state.robot_status_reason,
            "motion_owner": motion_owner,
        }
    return {
        "status": "running" if rclpy.ok() else "stopped",
        "node_name": "robot_controller",
        "publish_count": tp.publish_count,
        "odom_count": tp.odom_count,
        "publishing_topics": [TOPIC_CMD_VEL_MANUAL],
        "subscribing_topics": [],
        "publish_rate_hz": 50,
        "motion_owner": motion_owner,
    }


def shutdown_ros() -> None:
    robot_state.set_offline("ROS 已关闭")
    robot_state.map_pose_available = False
    if _tn.twist_publisher:
        stop_manual = getattr(_tn.twist_publisher, "stop_manual_control", None)
        if callable(stop_manual):
            stop_manual(reason="ros_shutdown")
        _tn.twist_publisher.destroy_node()
        _tn.twist_publisher = None
    MOTION_AUTHORITY.revoke("ros_shutdown")
    if rclpy.ok():
        rclpy.shutdown()
    log.info("ROS2 节点已关闭")


# ═══════════════════════════════════════════════════════════
#  重启
# ═══════════════════════════════════════════════════════════

def restart_ros() -> dict:
    global _executor, _executor_thread, _shutting_down
    try:
        # 停 executor
        if _executor:
            try:
                _executor.shutdown(timeout_sec=3.0)
            except Exception:
                log.warn("重启时关闭executor异常（可忽略）", module="ros2")
            _executor = None
        if _executor_thread and _executor_thread.is_alive():
            _executor_thread.join(timeout=5.0)
            _executor_thread = None

        # 销毁节点
        if _tn.twist_publisher:
            try:
                _tn.twist_publisher.destroy_node()
            except Exception:
                log.warn("重启时销毁节点异常（可忽略）", module="ros2")
            _tn.twist_publisher = None

        # shutdown rclpy
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            log.warn("重启时关闭rclpy异常（可忽略）", module="ros2")

        # 重新初始化
        _shutting_down = False
        init_ros()
        start_executor()
        robot_err.remove("E_ROSCRASH")
        log("ros2", "RESTART", "ROS 已成功重启")
        return ok_result("ROS 已重启")
    except Exception as e:
        robot_state.set_abnormal(f"ROS 重启失败: {e}")
        robot_err.add_fault("E_RESTARTFAIL", f"ROS 重启失败: {e}")
        log("ros2", "ERROR", f"ROS 重启失败: {e}")
        return err_result(f"ROS 重启失败: {e}")
