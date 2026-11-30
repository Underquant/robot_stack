"""机器人手动移动控制路由（/move /stop）

支持 SIMULATION_MODE：
  - 真实模式：apply_twist → 发布 cmd_vel；模拟模式直接写入 robot_state
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError
from app.utils import OperationLogger
from app.services import lidar_offset_calib
from app.utils.robot_helpers import (validate_speed, apply_twist, stop_twist,
                                    check_move_available, ROS_UNAVAILABLE_MSG)
from sbkit.ros import robot_state
from sbkit.ros import log_move_action, log_stop_action
from sbkit.ros.config import SIMULATION_MODE
from sbkit import get_current_user, ok_result

router = APIRouter(prefix="/api/v1")


@router.post("/move")
async def move_robot(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    try:
        linear_x = float(data.get("linear_x", 0.0))
        linear_y = float(data.get("linear_y", 0.0))
        angular_z = float(data.get("angular_z", 0.0))
    except (TypeError, ValueError):
        await op_log("移动机器人失败: 速度参数非法", result=1, error_message="速度参数必须是数字")
        raise AppError(status_code=400, message="速度参数必须是数字")

    # 输入范围校验
    err_msg = validate_speed(linear_x, linear_y, angular_z)
    if err_msg:
        await op_log("移动机器人: 速度超出范围", result=1, error_message=err_msg)
        raise AppError(status_code=400, message=err_msg)

    block = check_move_available()
    if block:
        await op_log("移动机器人: " + block, result=1, error_message=block)
        code = 503 if block == ROS_UNAVAILABLE_MSG else 403
        raise AppError(status_code=code, message=block)

    # 雷达纠偏标定期间车在自转采点，人手插一脚会毁了这一轮采样（且两边同时驱动底盘）
    if lidar_offset_calib.is_running():
        msg = "雷达纠偏标定进行中，暂不能手动移动"
        await op_log("移动机器人: " + msg, result=1, error_message=msg)
        raise AppError(status_code=403, message=msg)

    # 模拟模式：直接写 robot_state，供 build_status_data 下次轮询生成运动数据
    if SIMULATION_MODE:
        robot_state.command_linear = linear_x
        robot_state.command_angular = angular_z
        direction = log_move_action(linear_x, angular_z)
        await op_log(f"[SIM] 移动机器人: ({linear_x}, {angular_z}) {direction}")
        return ok_result({"linear_x": linear_x, "linear_y": linear_y, "angular_z": angular_z, "simulation": True})

    if not apply_twist(linear_x, linear_y, angular_z):
        msg = "底盘控制权被其他运动任务持有，手动指令未下发"
        await op_log("移动机器人被拒绝: " + msg, result=1, error_message=msg)
        raise AppError(status_code=409, message=msg)
    direction = log_move_action(linear_x, angular_z)
    await op_log(f"移动机器人: ({linear_x}, {angular_z}) {direction}")
    return ok_result({"linear_x": linear_x, "linear_y": linear_y, "angular_z": angular_z, "simulation": False})


@router.post("/stop")
async def stop_robot(request: Request, data: dict = None, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    if not SIMULATION_MODE:
        try:
            from app.utils.robot_helpers import is_ros_healthy as _h
            if not _h():
                await op_log("停止机器人失败", result=1, error_message="ROS 不可用，请尝试 /api/v1/ros/restart")
                raise AppError(status_code=503, message="ROS 不可用，请尝试 /api/v1/ros/restart")
        except AppError:
            raise
        except Exception:
            pass
        stop_twist()

    is_emergency = bool(data.get("emergency", False)) if isinstance(data, dict) else False

    if SIMULATION_MODE:
        robot_state.command_linear = 0.0
        robot_state.command_angular = 0.0

    log_stop_action(is_emergency)

    emergency_str = "紧急停止" if is_emergency else ""
    await op_log(f"[SIM] 停止机器人{emergency_str}" if SIMULATION_MODE else f"停止机器人{emergency_str}")
    return ok_result({"simulation": SIMULATION_MODE}, message="Robot stopped")
