"""升降平台控制路由（/lift/status /lift/control）

主控资料无升降 Service 接口，升降状态直接写 robot_state（状态机缓存）。
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError
from app.utils import OperationLogger
from app.utils.robot_helpers import check_move_available
from sbkit.ros import robot_state, ros_bridge
from sbkit.ros.config import SIMULATION_MODE
from sbkit import get_current_user, ok_result

router = APIRouter(prefix="/api/v1")


@router.get("/lift/status")
async def lift_status(current_user: dict = Depends(get_current_user)):
    """获取升降平台状态"""
    if SIMULATION_MODE:
        return ok_result({"state": robot_state.lift_state, "simulation": True})
    return ros_bridge.get_lift_status()


@router.post("/lift/control")
async def lift_control(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """升降平台控制: cmd=0停止/1升起/2下降"""
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    try:
        cmd = int(data.get("cmd", 0))
    except (TypeError, ValueError):
        raise AppError(status_code=400, message="cmd must be 0(停止), 1(升起) or 2(下降)")
    if cmd not in (0, 1, 2):
        await op_log(f"升降控制: cmd={cmd}", result=1, error_message=f"无效cmd: {cmd}")
        raise AppError(status_code=400, message="cmd must be 0(停止), 1(升起) or 2(下降)")

    # 升降不影响行进链路, 不做"任务进行中禁止"判断
    block = check_move_available(block_on_task=False)
    if block:
        await op_log("升降控制: " + block, result=1, error_message=block)
        code = 403 if "充电" in block else 503
        raise AppError(status_code=code, message=block)

    # 主控资料无升降 Service 接口，升降状态直接写 robot_state（状态机缓存）
    target = cmd
    robot_state.lift_state = target
    await op_log(f"升降控制: cmd={cmd} -> state={target}")
    return ok_result({"state": robot_state.lift_state, "cmd": cmd})
