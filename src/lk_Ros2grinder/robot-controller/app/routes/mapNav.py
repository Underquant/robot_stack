import asyncio
import math

from fastapi import APIRouter, Depends, Request

from app.services.robot_stack import invoke
from app.utils import OperationLogger
from sbkit import get_current_user

router = APIRouter(prefix="/api/v1/nav")


@router.get("/status")
def nav_status(current_user: dict = Depends(get_current_user)):
    return invoke("nav_status")


@router.post("/goal")
async def nav_set_goal(data: dict, request: Request = None, current_user: dict = Depends(get_current_user)):
    """提交 Nav2 目标，等待受理后立即回包。"""
    op_log = OperationLogger(current_user, request, module="navigation", action_type="EXECUTE")
    from sbkit.ros import robot_state
    if robot_state.is_charging:
        return {"status": "error", "message": "充电中禁止导航"}
    try:
        goal_x = float(data["x"])
        goal_y = float(data["y"])
        if not all(map(math.isfinite, (goal_x, goal_y))):
            raise ValueError
    except (KeyError, TypeError, ValueError):
        return {"status": "error", "message": "无效的导航目标坐标"}

    result = await asyncio.to_thread(invoke, "navigate", goal_x, goal_y)
    error = result.get("message", "") if result["status"] == "error" else ""
    await op_log(f"设置导航目标: ({goal_x:.1f},{goal_y:.1f})",
                 result=int(bool(error)), error_message=error)
    return result


@router.post("/cancel")
async def nav_cancel(data: dict = None, request: Request = None, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="navigation", action_type="EXECUTE")
    result = await asyncio.to_thread(invoke, "cancel_navigation")
    await op_log("取消导航")
    return result
