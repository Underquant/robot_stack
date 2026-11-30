"""Android SLAM routes backed by robot_stack."""
import asyncio

from fastapi import APIRouter, Depends, Request

from app.services.robot_stack import get_slam_status, invoke
from app.utils import OperationLogger
from app.utils.robot_helpers import ensure_not_charging
from sbkit import err_result, get_current_user, ok_result

router = APIRouter(prefix="/api/v1/slam")


@router.get("/status")
def slam_status():
    return ok_result(get_slam_status())


@router.post("/start")
async def slam_start(request: Request, current_user: dict = Depends(get_current_user)):
    log = OperationLogger(current_user, request, module="slam", action_type="EXECUTE")
    await ensure_not_charging(log, "开始建图", "充电中禁止建图")
    result = await asyncio.to_thread(invoke, "start_mapping")
    error = result.get("message", "") if result["status"] == "error" else ""
    await log("开始建图", result=int(bool(error)), error_message=error)
    return result


@router.post("/stop")
async def slam_stop(request: Request, save: bool = True, current_user: dict = Depends(get_current_user)):
    result = await asyncio.to_thread(invoke, "stop_mapping", save)
    log = OperationLogger(current_user, request, module="slam", action_type="EXECUTE")
    error = result.get("message", "") if result["status"] == "error" else ""
    await log("停止建图", result=int(bool(error)), error_message=error)
    return result


@router.get("/map")
def slam_map():
    frame = invoke("map_frame")
    return ok_result(frame) if frame and "data" in frame else err_result("当前建图会话尚未收到地图")


@router.get("/save/status")
def slam_save_status():
    return invoke("get_save_status")


@router.post("/save")
async def slam_save(request: Request, data: dict = None, current_user: dict = Depends(get_current_user)):
    return await asyncio.to_thread(invoke, "save_map", (data or {}).get("name"))
