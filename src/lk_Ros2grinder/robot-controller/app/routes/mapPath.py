"""
路径方案 + 作业宽度/机器人宽度 参数路由
  path_variant: Int32 0~23
    0~7   弓字形（与真实主控 master_panel.py 一致：start_idx = v % 4; v<4 横 else 竖）
    8~11  螺旋·外圈→内圈（起点角 v%4）
    12~15 螺旋·内圈→外圈（终点角 v%4）
    16~19 错位交错光栅·横向（起点角 v%4，行间偏移半磨盘宽）
    20~23 错位交错光栅·纵向（起点角 v%4）
  edge_sweep: bool 贴边补扫（主路径完成后沿边界补扫一圈，可搭配任意主路径）
  working_width: Float32 0.02~2.2 m
  robot_width: Float32 0.02~3.0 m

支持 SIMULATION_MODE：true 时直接写入 robot_state，不发布 ROS2 话题
"""

import asyncio
import time

from fastapi import APIRouter, Depends, Request

from app.utils import AppError, OperationLogger
from app.utils.robot_helpers import (
    NAV_BUSY_MSG, is_nav_running, is_job_running, require_polygon_points,
    sync_work_settings_to_robot, sync_region_to_robot,
)
from sbkit.ros.vendors.grinder.job_utils import (
    decode_path_variant, next_path_variant, validate_working_param,
    estimate_region_stats, list_variants,
)
from sbkit.ros import ros_bridge, robot_state, send_region_command, CMD_REGION_VARIANT, CMD_REGION_PARAMS
from sbkit.ros.config import SIMULATION_MODE
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1")

# 作业进行中拒绝切换路径方案：新方案的几何与已完成进度无法衔接
_JOB_BUSY_MSG = ("作业进行中，无法切换路径方案：新方案的路径几何与已完成进度无法衔接，"
                 "切换会让机器人掉头奔向新路径起点。请先停止作业。")


async def _wait_full_path_update(before: list, timeout: float = 1.0) -> list | None:
    """真实模式：等待主控通过 /full_path 回传新路径点。

    before 为发布 variant 之前的路径快照（必须在发布前记录，避免主控抢先回传
    导致误判无变化）；等待其内容变化且非空（主控重算路径后发布新 Marker，
    app 端 ros_twist 回调写入 robot_state.full_path_pts）。超时返回 None。

    timeout 取 1.0s 而不是车机的重算耗时（全图 ~10s）：等再久也等不到，反而把
    HTTP 响应拖住；超时后不兜底生成，改由 WS 推送车机的权威路径给前端。
    """
    deadline = time.monotonic() + timeout
    while True:
        pts = list(robot_state.full_path_pts or [])
        if pts and pts != before:
            return pts
        if time.monotonic() >= deadline:
            return None
        await asyncio.sleep(0.1)


def _pub_variant(v: int, edge_sweep: bool | None = None):
    """真实模式：走 region_server Action (0x1502)；模拟模式：写入 robot_state。

    返回 None 表示成功，返回 str 为错误消息（供调用方 raise AppError 502）。
    """
    if SIMULATION_MODE:
        robot_state.set_path_variant(v)
        if edge_sweep is not None:
            robot_state.edge_sweep = edge_sweep
        log("grinder", "SIM_path_variant", f"v={v} edge_sweep={edge_sweep}")
        return None
    res = send_region_command(CMD_REGION_VARIANT, variant=v, edge_sweep=edge_sweep)
    if res.get("status") != "success":
        log("grinder", "REGION_VARIANT_FAIL", f"{v}: {res.get('message', '')}")
        return res.get("message", "设置路径方案失败")
    # 同步本地状态：即使主控/segment_planner 未回传 /full_path，
    # 本地兜底 mapPath 也使用新方案生成（方案 B：不依赖 master_panel）
    robot_state.set_path_variant(v)
    if edge_sweep is not None:
        robot_state.edge_sweep = edge_sweep
    log("grinder", "REGION_VARIANT", f"{v} edge_sweep={edge_sweep}")
    return None


@router.get("/path/variants")
async def list_path_variants(current_user: dict = Depends(get_current_user)):
    """返回全部 24 种路径方案元数据（含推荐标识）+ 贴边补扫状态"""
    return ok_result({
        "variants": list_variants(),
        "edge_sweep": bool(robot_state.edge_sweep),
        "simulation": SIMULATION_MODE,
    })


@router.get("/path/variant-info")
async def get_path_variant_info(variant: int = 1, current_user: dict = Depends(get_current_user)):
    info = decode_path_variant(variant)
    return ok_result({
        "variant": info.variant,
        "corner": info.corner,
        "corner_name": info.corner_name,
        "scan_dir": info.scan_dir,
        "scan_dir_name": info.scan_dir_name,
        "horizontal": info.scan_horizontal,
        "description": info.description,
    })


@router.post("/path/set-variant")
async def set_path_variant(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="mapPath", action_type="UPDATE")
    v = data.get("variant", 0)
    try:
        v = int(v)
    except (TypeError, ValueError):
        await op_log("路径方案设置失败", result=1, error_message="variant 必须是整数 0~23")
        raise AppError(status_code=400, message="variant 必须是整数 0~23")
    # 标准化到 0~23（0~7 与主控弓字一致，8~15 螺旋，16~23 错位交错光栅）
    v = v % 24
    # 导航进行中禁止重算（先于作业判断：模拟模式两者共用 nav_active，按 stage 分流）
    if is_nav_running():
        await op_log("路径方案设置被拒绝: 导航进行中", result=1, error_message=NAV_BUSY_MSG)
        raise AppError(status_code=409, message=NAV_BUSY_MSG)
    # 作业进行中禁止切换（含 edge_sweep：它会改变整条路径几何）
    if is_job_running():
        await op_log("路径方案设置被拒绝: 作业进行中", result=1, error_message=_JOB_BUSY_MSG)
        raise AppError(status_code=409, message=_JOB_BUSY_MSG)
    edge_sweep = bool(data.get("edge_sweep", False))
    info = decode_path_variant(v)
    # 真实模式：发布 variant 前先快照旧路径，用于判断主控是否已回传新路径
    before = list(robot_state.full_path_pts or [])
    # 补推作业设置：车机侧参数是内存值，节点重启即回硬编码初值(如 working_width=0.12),
    # 而后端存的是用户设的值 → 不补推则本次重算仍按初值规划, 表现为"改了宽度路径不变"
    if not SIMULATION_MODE:
        failed = await asyncio.to_thread(sync_work_settings_to_robot)
        if failed:
            log("grinder", "SYNC_SETTINGS_FAIL", "; ".join(failed))
        # 补推作业选区：车机 segment_planner 的选区是内存值，节点重启(部署发布)即丢，
        # 而后端还留着上次的多边形 → 不补推则本次切方案被车机按"无选中区域"忽略
        # (日志: 收到方案切换(N)但无选中区域，忽略)，App 收到 path_pts_count=null、
        # 预览路径不更新，全程无报错(2026-09-11 实测)。纯配置指令不涉及运动；
        # 车机侧选区未变会自行跳过重算，不会清掉已有作业进度。
        failed_region = await asyncio.to_thread(sync_region_to_robot)
        if failed_region:
            log("grinder", "SYNC_REGION_FAIL", failed_region)
    err_msg = await asyncio.to_thread(_pub_variant, v, edge_sweep)
    if err_msg:
        await op_log("路径方案设置失败", result=1, error_message=err_msg)
        raise AppError(status_code=502, message=err_msg)

    # ── 生成/等待路径点并触发推送 ──
    # 模拟模式：调 mapPath(force=True) 生成路径点并写入 robot_state，同时在 HTTP 响应里直接返回路径点
    # 真实模式：variant 已通过 ROS 话题发布，路径点由主控重算并通过 /full_path 回调写入，
    #           此处短暂等待回传，让 HTTP 响应携带最新路径点（超时则保持 null，前端走 WS 推送兜底）
    path_pts_count = None
    path_region_source = None
    full_path_pts = None
    if SIMULATION_MODE:
        try:
            from app.services.sim_data import mapPath
            pts = mapPath(force=True)
            path_pts_count = len(pts) if pts else 0
            full_path_pts = pts if pts else None
            # 标识路径使用的区域来源：用户框选 or 地图边界兜底
            path_region_source = "region_polygon" if robot_state.region_polygon else "map_bounds_fallback"
            # 触发 WS 下一次广播立即执行（不必等 0.5s tick），让其他已连接客户端也收到 full_path_pts
            robot_state.force_broadcast = True
        except Exception as e:
            log("grinder", "PATH_GEN_FAIL", f"mapPath 异常: {e}")
    else:
        pts = await _wait_full_path_update(before)
        if pts:
            path_pts_count = len(pts)
            full_path_pts = pts
            # 真实模式下 region_polygon 由主控端选择，app 端仅在模拟模式维护；
            # 若 app 端有值则如实标注，否则保持 null
            path_region_source = "region_polygon" if robot_state.region_polygon else "full_path_callback"
            robot_state.force_broadcast = True
        # 超时（车机全图重算常 >3s）不做本地兜底：后端 sim_data 与车机 path_planner
        # 是两套实现，几何/点数/段数必然不同，一旦写进 robot_state 就会覆盖车机随后
        # 回传的真实路径，表现为「App 画的路径与车机实际路径对不上号 / 叠两条 / 界面
        # 文字与路径不一致」。路径的唯一来源是车机 /full_path（ros_twist 回调写入后由
        # WS 推给 App），本响应留 null 即可，前端下一次 WS 推送会拿到权威路径。
    await op_log(
        f"设置路径方案: {info.description} (sim={SIMULATION_MODE}) edge_sweep={edge_sweep}"
        + (f" → 生成 {path_pts_count} 点 ({path_region_source})" if path_pts_count is not None else "")
    )
    return ok_result({
        "variant": v,
        "description": info.description,
        "edge_sweep": edge_sweep,
        "simulation": SIMULATION_MODE,
        "path_pts_count": path_pts_count,
        "path_region_source": path_region_source,
        # 模拟模式下直接返回路径点，前端收到 HTTP 响应即可绘制，不必等 WS 推送
        "full_path_pts": full_path_pts,
    })


@router.post("/path/next-variant")
async def next_variant(data: dict = None, request: Request = None, current_user: dict = Depends(get_current_user)):
    # OperationLogger 需要 request，无 request 场景降级
    try:
        op_log = OperationLogger(current_user, request, module="mapPath", action_type="UPDATE")
    except Exception:
        op_log = None
    current = 0
    if isinstance(data, dict):
        try:
            current = int(data.get("current", 0))
        except (TypeError, ValueError):
            current = 0
    if is_nav_running():
        if op_log:
            await op_log("切换路径方案被拒绝: 导航进行中", result=1, error_message=NAV_BUSY_MSG)
        raise AppError(status_code=409, message=NAV_BUSY_MSG)
    if is_job_running():
        if op_log:
            await op_log("切换路径方案被拒绝: 作业进行中", result=1, error_message=_JOB_BUSY_MSG)
        raise AppError(status_code=409, message=_JOB_BUSY_MSG)
    nv = next_path_variant(current)
    info = decode_path_variant(nv)
    err_msg = await asyncio.to_thread(_pub_variant, nv)
    if err_msg:
        if op_log:
            await op_log("切换路径方案失败", result=1, error_message=err_msg)
        raise AppError(status_code=502, message=err_msg)
    prev_desc = decode_path_variant(current).description
    if op_log:
        await op_log(f"切换路径方案: {prev_desc} → {info.description} (sim={SIMULATION_MODE})")
    return ok_result({"variant": nv, "description": info.description, "simulation": SIMULATION_MODE})


@router.post("/working/params")
async def set_working_params(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="mapPath", action_type="UPDATE")
    errors = []
    applied = {}
    w = data.get("working_width")
    rw = data.get("robot_width")
    if "working_width" in data:
        err = validate_working_param("作业宽度", w, 0.02, 2.2)
        if err:
            errors.append(err)
        else:
            applied["working_width"] = float(w)
    if "robot_width" in data:
        err = validate_working_param("机器人宽度", rw, 0.02, 3.0)
        if err:
            errors.append(err)
        else:
            applied["robot_width"] = float(rw)
    # 作业速度（App 滑杆）：直行 m/s / 旋转 rad/s，执行端 path_follower 实时应用
    if "work_speed" in data:
        err = validate_working_param("作业速度", data.get("work_speed"), 0.01, 0.5)
        if err:
            errors.append(err)
        else:
            applied["work_speed"] = float(data["work_speed"])
    if "turn_speed" in data:
        err = validate_working_param("转向速度", data.get("turn_speed"), 0.01, 0.5)
        if err:
            errors.append(err)
        else:
            applied["turn_speed"] = float(data["turn_speed"])
    # 真实模式：走 region_server Action (0x1507)
    if applied and not errors and not SIMULATION_MODE:
        res = await asyncio.to_thread(send_region_command, CMD_REGION_PARAMS, **applied)
        if res.get("status") != "success":
            await op_log("作业参数设置失败", result=1, error_message=res.get("message", ""))
            raise AppError(status_code=502, message=res.get("message", "设置作业参数失败"))
    # 仅在下发确认后更新共享状态，避免失败请求被 WS 广播成“已生效”。
    if applied and not errors:
        robot_state.set_working_params(**applied)
    if errors:
        await op_log("作业参数设置失败", result=1, error_message="; ".join(errors))
        raise AppError(status_code=400, message="; ".join(errors))
    await op_log(f"作业参数设置: {applied} (sim={SIMULATION_MODE})")
    return ok_result({**applied, "simulation": SIMULATION_MODE})


@router.post("/region/stats")
async def region_stats(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """基于框选多边形估算作业段数、面积、时长（纯计算，无需 ROS）

    请求：{ "points": [[x,y],...], "variant": 1, "working_width": 2.0, "robot_width": 2.5 }
    """
    op_log = OperationLogger(current_user, request, module="mapPath", action_type="EXECUTE")
    points = require_polygon_points(data)
    variant = int(data.get("variant", robot_state.path_variant))
    working_width = float(data.get("working_width", robot_state.working_width))
    robot_width = float(data.get("robot_width", robot_state.robot_width))
    # 预计时长用真实作业速度（App 作业页滑杆经 0x1507 下发的值），不用函数内兜底值
    stats = estimate_region_stats(points, variant, working_width, robot_width,
                                  speed_mps=robot_state.work_speed)
    info = decode_path_variant(variant)
    await op_log(
        f"区域估算: variant={variant} area={stats['total_area_m2']}m² "
        f"segments={stats['total_segments']} 约{stats['estimated_duration_min']}分钟"
    )
    return ok_result({
        "variant": variant,
        "variant_description": info.description,
        "working_width": working_width,
        "robot_width": robot_width,
        **stats,
    })
