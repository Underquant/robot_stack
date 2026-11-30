"""Android localization routes backed by robot_stack."""
import asyncio
import math

from fastapi import APIRouter, Depends, Request

from app.services.robot_stack import invoke
from app.utils import OperationLogger
from sbkit import err_result, get_current_user, ok_result
from sbkit.ros import robot_state

loc_router = APIRouter(prefix="/api/v1/slam")


@loc_router.get("/scan")
async def localization_laser_scan(current_user: dict = Depends(get_current_user)):
    return ok_result({"available": False, "reason": "scan_contract_pending", "points": []})


@loc_router.get("/tf_pose")
async def localization_tf_pose(current_user: dict = Depends(get_current_user)):
    pose = invoke("localization_pose")
    if pose and "yaw" in pose:
        return ok_result({**pose, "available": True, "yaw_deg": round(math.degrees(pose["yaw"]), 2)})
    return ok_result({"available": False, "x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0})


async def _localize(data, request, current_user, hint=None):
    name = data.get("map_name") or robot_state.selected_map
    if not isinstance(name, str) or not name.strip():
        return err_result("未选中地图，请在界面先选择地图")
    result = await asyncio.to_thread(invoke, "localize", name.strip(), hint)
    log = OperationLogger(current_user, request, module="map", action_type="UPDATE")
    error = result.get("message", "") if result["status"] == "error" else ""
    await log("自动定位" if hint is None else "设置机器人原点",
              result=int(bool(error)), error_message=error)
    return result


@loc_router.post("/origin/auto")
async def auto_locate_origin(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    return await _localize(data, request, current_user)


@loc_router.post("/origin")
async def set_robot_origin(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    if data.get("odom_x") is not None or data.get("odom_y") is not None:
        return err_result("人工标原点的里程计锚点语义待确认")
    try:
        hint = tuple(float(data[key]) for key in ("x", "y", "theta"))
        if not all(math.isfinite(value) for value in hint):
            raise ValueError
    except (KeyError, TypeError, ValueError):
        return err_result("无效的初始位姿，需要 x、y、theta")
    return await _localize(data, request, current_user, hint)
