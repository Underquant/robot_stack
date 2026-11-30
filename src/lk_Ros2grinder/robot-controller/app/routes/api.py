from fastapi import APIRouter, Depends, Request
from fastapi.responses import JSONResponse, RedirectResponse

from app import app
from app.services.robot_stack import pending_contract
from app.utils import OperationLogger
from sbkit.ros import ros_lifecycle
from app.routes.auth import router as auth_router
from app.routes.system import router as system_router
from app.routes.wifi import router as wifi_router
from app.routes.robot import router as robot_router
from app.routes.robot_device import router as robot_device_router
from app.routes.robot_move import router as robot_move_router
from app.routes.robot_lift import router as robot_lift_router
from app.routes.robot_nav import router as robot_nav_router
from app.routes.map import router as map_router
from app.routes.mapSlam import router as map_slam_router
from app.routes.mapPoint import point_router as map_point_router
from app.routes.mapLoc import loc_router as map_loc_router
from app.routes.mapArea import area_router as map_area_router
from app.routes.mapNav import router as map_nav_router
from app.routes.log import router as log_router
from app.routes.vfd import router as _vfd_router
from app.routes.mapPath import router as _mapPath_router
from app.routes.region import router as _region_router
from app.routes.resume import router as _resume_router
from app.routes.sweep_params import router as _params_router
from app.routes.auxiliary import router as _aux_router
from app.routes.camera import router as _camera_router
from app.routes.sweep_statistics import router as _statistics_router
from app.routes.sweep import router as _sweep_router
from app.routes.task import router as _task_router
from app.routes import ws  # noqa: F401 注册 WebSocket 端点 /ws
from sbkit import ok_result, get_current_user

router = APIRouter(prefix="/api/v1")


# ── 旧路径兼容重定向 ──────────────────────────────────────────────
# 使用 middleware 而非通配路由，避免重定向目的地 /api/v1/... 被再次捕获，
# 从而导致无限重定向循环。同时使用 307 保留原始 HTTP 方法（如 POST）。
_OLD_API_PREFIX = "/api/"
_NEW_API_PREFIX = "/api/v1/"


# Keep the Android routes visible while their hardware/ROS contracts are reviewed.
_PENDING_WRITES = {
    "/api/v1/move": "手动控制",
    "/api/v1/stop": "手动停止及急停确认",
    "/api/v1/lift/control": "升降",
    "/api/v1/vfd/cmd": "磨盘开关",
    "/api/v1/vfd/speed": "磨盘转速",
    "/api/v1/vfd/freq": "磨盘频率",
    "/api/v1/path/set-variant": "覆盖路径方案",
    "/api/v1/path/next-variant": "覆盖路径方案",
    "/api/v1/working/params": "作业参数",
}


@app.middleware("http")
async def api_old_path_redirect(request: Request, call_next):
    path = request.url.path
    # 仅重定向 /api/xxx 但排除 /api/v1/xxx 和 /api/ws/xxx
    if path.startswith(_OLD_API_PREFIX) and not path.startswith(_NEW_API_PREFIX) and not path.startswith("/api/ws/"):
        new_path = _NEW_API_PREFIX + path[len(_OLD_API_PREFIX):]
        query = request.url.query
        url = f"{new_path}?{query}" if query else new_path
        return RedirectResponse(url=url, status_code=307)  # 307 保留 POST 等方法
    if request.method in {"POST", "PUT", "PATCH", "DELETE"}:
        feature = _PENDING_WRITES.get(path)
        if feature is None and (path.startswith("/api/v1/region/") or path.startswith("/api/v1/resume/")):
            feature = "区域作业及断点续作"
        if feature is not None:
            return JSONResponse(pending_contract(feature))
    return await call_next(request)


@app.get("/")
async def get_index():
    return {"service": "ROS2 Robot Controller", "api": "/api/v1", "docs": "/docs"}


@router.get("/ros/status")
async def ros_health():
    """检查 ROS 是否健康运行"""
    return ok_result({
        "healthy": ros_lifecycle.is_ros_healthy(),
        "ros_info": ros_lifecycle.get_ros2_info(),
    })


@router.post("/ros/restart")
async def ros_restart(request: Request, current_user: dict = Depends(get_current_user)):
    """手动重启 ROS（executor 崩溃后尝试恢复）"""
    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")
    result = ros_lifecycle.restart_ros()
    if result.get("status") == "error":
        await op_log("重启ROS", result=1, error_message=result.get("message", ""))
    else:
        await op_log("重启ROS")
    return result


app.include_router(auth_router)
app.include_router(system_router)
app.include_router(wifi_router)
app.include_router(robot_router)
app.include_router(robot_device_router)
app.include_router(robot_move_router)
app.include_router(robot_lift_router)
app.include_router(robot_nav_router)
app.include_router(map_router)
app.include_router(map_slam_router)
app.include_router(map_point_router)
app.include_router(map_loc_router)
app.include_router(map_area_router)
app.include_router(map_nav_router)
app.include_router(log_router)
app.include_router(_vfd_router)
app.include_router(_mapPath_router)
app.include_router(_region_router)
app.include_router(_resume_router)
app.include_router(_params_router)
app.include_router(_aux_router)
app.include_router(_camera_router)
app.include_router(_statistics_router)
app.include_router(_sweep_router)
app.include_router(_task_router)
app.include_router(router)
