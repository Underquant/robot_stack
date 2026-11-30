"""机器人操作 HTTP 层封装 — 路由共用的"拒绝即记日志+抛 AppError"入口

实现已下沉到 sbRos/utils/robot_ops.py（sbRosMqtt 也要用这些函数，车机侧不应反向
依赖 app 路由层），本模块只保留依赖 FastAPI / AppError 的部分，并把下沉的函数与
文案常量原样再导出，使既有调用点无需改导入路径。
"""

from sbkit.web.exceptions import AppError
from sbkit.ros.utils.robot_ops import (  # noqa: F401  (再导出，供 app/routes 使用)
    ROS_UNAVAILABLE_MSG, NAV_BUSY_MSG,
    CODE_VFD_NOT_READY, CODE_MOTOR_FAULT, CODE_NO_ORIGIN, CODE_GATE,
    validate_speed, is_charging, is_ros_healthy, is_nav_running, is_job_running,
    is_task_running,
    mode_label, check_move_available, check_task_start_available, check_job_hardware_ready,
    sync_work_settings_to_robot, sync_region_to_robot, clear_job_cache,
    apply_twist, stop_twist,
)

__all__ = [
    'ROS_UNAVAILABLE_MSG', 'NAV_BUSY_MSG',
    'CODE_VFD_NOT_READY', 'CODE_MOTOR_FAULT', 'CODE_NO_ORIGIN', 'CODE_GATE',
    'validate_speed', 'is_charging', 'is_ros_healthy', 'is_nav_running', 'is_job_running',
    'is_task_running',
    'mode_label', 'check_move_available', 'check_task_start_available', 'check_job_hardware_ready',
    'sync_work_settings_to_robot', 'sync_region_to_robot', 'clear_job_cache',
    'apply_twist', 'stop_twist',
    'ensure_not_charging', 'ensure_ros_healthy', 'require_polygon_points',
]


async def ensure_not_charging(op_log, desc: str, deny_msg: str):
    """充电中禁止执行作业/建图操作：拒绝时先记一条失败日志，再抛 403。

    op_log 为 OperationLogger 实例（可 await 调用）；desc 为动作描述（如"开始建图"）。
    """
    if is_charging():
        await op_log(f"{desc}: 充电中", result=1, error_message=deny_msg)
        raise AppError(status_code=403, message=deny_msg)


async def ensure_ros_healthy(op_log, desc: str):
    """ROS 不可用时：先记一条失败日志，再抛 503（统一文案见 ROS_UNAVAILABLE_MSG）"""
    if not is_ros_healthy():
        await op_log(desc, result=1, error_message="ROS 不可用")
        raise AppError(status_code=503, message=ROS_UNAVAILABLE_MSG)


def require_polygon_points(data: dict, message: str = "points 至少需要 3 个顶点") -> list:
    """框选多边形顶点校验（发布选区 region.py 与预估段数 mapPath.py 共用）

    两处原本各写一份同样的三行校验；不合法直接抛 400。注意调用方此前也不写失败
    操作日志，行为保持一致。
    """
    points = data.get("points") or []
    if not isinstance(points, list) or len(points) < 3:
        raise AppError(status_code=400, message=message)
    return points
