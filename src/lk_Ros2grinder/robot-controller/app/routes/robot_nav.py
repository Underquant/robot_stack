"""置信度与段进度路由（拆分自原 robot.py）

保留接口：
  - 置信度：随 build_status_data 状态包经 WS 推送（不再提供 REST 接口）
  - /segment_progress /segment_progress/set（段进度）

说明：
  - 点选导航走 /api/v1/nav/goal（mapNav.py），放车重定位走 /api/v1/slam/origin（mapLoc.py）；
  - 旧的 /nav/start /nav/stop /pose/set 在真实机器人上 0 次调用，属遗留接口，已删除。
"""

from fastapi import APIRouter, Depends, Request

from app.utils import AppError
from app.utils import OperationLogger
from sbkit.ros import robot_state, ros_bridge
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.state.robot_msg import TOPIC_SEGMENT_PROGRESS
from sbkit import get_current_user, ok_result

router = APIRouter(prefix="/api/v1")


# ── 段进度读取 + 模拟模式可手动设置 ──

@router.get("/segment_progress")
async def get_segment_progress(current_user: dict = Depends(get_current_user)):
    """读取 /segment_progress 段进度文本（真实模式：ROS；模拟模式：robot_state）"""
    if SIMULATION_MODE:
        txt = robot_state.segment_progress or ""
        return ok_result({"text": txt, "simulation": True})
    try:
        raw = ros_bridge.get_last_message(TOPIC_SEGMENT_PROGRESS)
    except Exception:
        raw = None
    txt = "" if raw is None else str(raw)
    return ok_result({"text": txt, "simulation": False})


@router.post("/segment_progress/set")
async def set_segment_progress(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """模拟模式下手动设置段进度文本（调试用）；真实模式拒绝"""
    op_log = OperationLogger(current_user, request, module="robot", action_type="EXECUTE")
    if not SIMULATION_MODE:
        await op_log("设置段进度被拒绝: 仅模拟模式允许", result=1,
                     error_message="仅模拟模式下允许手动设置段进度")
        raise AppError(status_code=403, message="仅模拟模式下允许手动设置段进度")
    text = "" if data is None else str(data.get("text", ""))
    robot_state.segment_progress = text
    await op_log(f"[SIM] 段进度: {text}")
    return ok_result({"text": text, "simulation": True})
