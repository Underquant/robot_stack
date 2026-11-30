"""
续打/断点续扫 (region_server Action 模式, 对齐 0x1505/0x1506):
  GET  /api/v1/resume/status  → 获取续打状态（剩余点数）
  POST /api/v1/resume/start   → 0x1505 断点续打: 真实模式走 region_server, 模拟模式写 robot_state
  POST /api/v1/resume/save    → 保存 progress.json（前端暂停时调用, region_server 0x1505 读取）
  POST /api/v1/resume/clear   → 0x1506 清除续打进度

支持 SIMULATION_MODE：
  模拟模式下 start 不走 Action，只写入 robot_state 的 segment_progress、nav 状态等。
"""

import asyncio
import os
from fastapi import APIRouter, Depends, Request
from app.utils import AppError, OperationLogger
from app.utils.robot_helpers import check_task_start_available, check_job_hardware_ready
from sbkit.common.io.json_io import read_json, write_json
from sbkit.ros import ros_bridge, robot_state, send_region_command, CMD_REGION_RESUME, CMD_REGION_CLEAR
from sbkit.ros.config import DATA_DIR, SIMULATION_MODE
from sbkit.ros.state.robot_msg import TOPIC_RESUME_PATH
from sbkit.ros.vendors.grinder.job_utils import segment_progress_text
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1/resume")

# 续打进度：与 region_server（0x1505 读它续打、0x1506 删它）**必须同一份**，
# 故落**数据面** dir_data（config.yaml 的 dir_data，默认 ~/sb/v2.0/data）。
# 改前真实模式散在 ~/map/progress.json（用户家目录根下）、模拟模式落在 dir_map ——
# 两套落点、都不在部署布局表 / 持久化名单里；模拟与真机表现还不一致。
PROGRESS_JSON = os.path.join(DATA_DIR, "progress.json")


def _extract_poses(path_obj) -> list:
    """兼容多种 /resume_path 返回结构"""
    if path_obj is None:
        return []
    if isinstance(path_obj, dict):
        if "poses" in path_obj and isinstance(path_obj["poses"], list):
            return path_obj["poses"]
        if "points" in path_obj and isinstance(path_obj["points"], list):
            return path_obj["points"]
    if isinstance(path_obj, list):
        return path_obj
    return []


def _read_progress_file() -> list:
    """从 progress.json 读取保存的剩余 pose 列表"""
    if not os.path.isfile(PROGRESS_JSON):
        return []
    data = read_json(PROGRESS_JSON)
    if data is None:
        log("grinder", "progress_json_read_FAIL", f"解析失败: {PROGRESS_JSON}")
        return []
    return _extract_poses(data)


def _write_progress_file(poses: list) -> None:
    try:
        write_json(PROGRESS_JSON, {"poses": poses})
    except Exception as e:
        log("grinder", "progress_json_write_FAIL", str(e))


@router.get("/status")
async def resume_status(current_user: dict = Depends(get_current_user)):
    """
    获取续打状态：
    - 真实模式：从 ros_bridge 取 /resume_path 的最后一帧
    - 模拟模式：直接从 progress.json 读取
    """
    if SIMULATION_MODE:
        poses = _read_progress_file()
    else:
        try:
            raw = ros_bridge.get_last_message(TOPIC_RESUME_PATH)
        except Exception as e:
            log("grinder", "RX_resume_fail", str(e))
            raw = None
        poses = _extract_poses(raw)
        # 同时尝试加载文件，给前端更完整的判断
        if not poses:
            poses = _read_progress_file()

    progress_exists = os.path.isfile(PROGRESS_JSON)
    total = len(poses)
    # 键名沿用协议旧称，但**单位是"点"不是"段"**：续打的进度单位是路径点（poses 条数），
    # 与 /segment_progress 话题（分母 = 末段号，见 grinder_utils.parse_segment_progress）
    # 不是一回事，别把这里的值接进段进度/作业记录段数。当前 App 只读 remaining_points。
    progress_text = segment_progress_text(0, total, 0) if total > 0 else ""
    return ok_result({
        "remaining_points": total,
        "progress_file_exists": progress_exists,
        "progress_file": PROGRESS_JSON,
        "simulation": SIMULATION_MODE,
        "segment_progress": progress_text,
    })


@router.post("/start")
async def resume_start(request: Request, current_user: dict = Depends(get_current_user)):
    """断点续打 (region_server 0x1505)

    真实模式：走 Action, 由 region_server 读缓存 /resume_path + progress.json,
    发布 /global_path 并触发 start; 模拟模式：直接写 robot_state。
    """
    op_log = OperationLogger(current_user, request, module="resume", action_type="EXECUTE")

    # 只能从空闲启动：建图/导航/手动/充电中启动续打会与在跑的任务争抢底盘
    block = check_task_start_available("续打")
    if block:
        await op_log("续打启动失败", result=1, error_message=block)
        raise AppError(status_code=409, message=block)
    # 硬件与定位前置（与 MQTT grind_job resume 同一道门禁，协议 21 § 业务码 4501/4502/4506）：
    # 续打会开磨盘并按缓存的 /resume_path 行走，电机故障 / 变频器母线异常 / 未标原点定位
    # 不可用时同样不能下发 0x1505 —— 上面那道只管运行态。业务码只进审计日志。
    if not SIMULATION_MODE:
        blocked = check_job_hardware_ready("续打")
        if blocked:
            await op_log("续打启动失败", result=1, error_message=f"[{blocked[0]}] {blocked[1]}")
            raise AppError(status_code=409, message=blocked[1])

    if SIMULATION_MODE:
        poses = _read_progress_file()
        if not poses:
            await op_log("续打启动失败", result=1, error_message="续打路径为空，无法执行")
            raise AppError(status_code=400, message="续打路径为空，无法执行")
        # 模拟：只更新 nav 状态，**不写 segment_progress** —— 续打的单位是路径点(poses 条数)，
        # 而 segment_progress 的分母是末段号(见 grinder_utils 口径说明)，写进去会让
        # sweep_record 把点数当段数记、协议 21 也会上报错的段数。点数只走 remaining_points。
        total = len(poses)
        robot_state.begin_job(stage="resuming", servo=None)
        log("grinder", "SIM_resume_start", f"{total} poses")
        await op_log(f"执行续打: 剩余 {total} 点 (sim=True)")
        return ok_result({"remaining_poses": total, "simulation": True})

    res = await asyncio.to_thread(send_region_command, CMD_REGION_RESUME)
    if res.get("status") != "success":
        await op_log("续打启动失败", result=1, error_message=res.get("message", ""))
        raise AppError(status_code=502, message=res.get("message", "续打启动失败"))
    # 续打同属"路径中": 切 JOB 模式, 结束出口由 action_region 的 result waiter 回调负责
    robot_state.begin_job(stage="resuming", servo=None)
    await op_log("执行续打 (region_server 0x1505)")
    return ok_result({"simulation": False})


@router.post("/save")
async def resume_save(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """保存续打进度（前端在暂停时调用）

    请求：{ "poses": [ ... ] }。兼容旧客户端多传的 "current_index"/"total"（路径点序号），
    但**只用来落盘 poses**，不再写 robot_state.segment_progress（单位不符，见下方注释）。
    """
    op_log = OperationLogger(current_user, request, module="resume", action_type="UPDATE")
    poses_in = data.get("poses") or []
    poses = _extract_poses({"poses": poses_in}) if isinstance(poses_in, list) else _extract_poses(poses_in)
    if not poses:
        await op_log("保存续打进度失败", result=1, error_message="poses 不能为空")
        raise AppError(status_code=400, message="poses 不能为空")
    _write_progress_file(poses)
    # 原先这里把 current_index/total 拼成 "cur/total 已完成 pct%（暂停）" 写进
    # robot_state.segment_progress —— 两个数都是**路径点**序号/总数，而该字段的分母是
    # 末段号(见 grinder_utils 口径说明)，下游 sweep_record/协议 21 会把点数当段数。
    # 续打进度已完整落在 progress.json + remaining_points 里，无需再借段进度字段表达。
    await op_log(f"保存续打进度: {len(poses)} poses -> {PROGRESS_JSON}")
    return ok_result({
        "saved": True,
        "remaining": len(poses),
        "progress_file": PROGRESS_JSON,
    })


@router.post("/clear")
async def resume_clear(request: Request, current_user: dict = Depends(get_current_user)):
    """清除续打进度 (region_server 0x1506)

    真实模式：走 Action, 由 region_server 删除 ~/map/progress.json 并清空缓存;
    模拟模式：直接删除本地 progress.json。
    """
    op_log = OperationLogger(current_user, request, module="resume", action_type="DELETE")
    if SIMULATION_MODE:
        removed = False
        if os.path.isfile(PROGRESS_JSON):
            try:
                os.remove(PROGRESS_JSON)
                removed = True
            except Exception as e:
                await op_log("清除续打进度失败", result=1, error_message=f"删除 progress.json 失败: {e}")
                raise AppError(status_code=500, message=f"删除 progress.json 失败: {e}")
        robot_state.segment_progress = ""
        robot_state.end_job(servo=None)
        await op_log(f"清除续打进度 (sim=True) removed={removed}")
        return ok_result({"removed": removed, "progress_file": PROGRESS_JSON})

    res = await asyncio.to_thread(send_region_command, CMD_REGION_CLEAR)
    if res.get("status") != "success":
        await op_log("清除续打失败", result=1, error_message=res.get("message", ""))
        raise AppError(status_code=502, message=res.get("message", "清除续打进度失败"))
    await op_log("清除续打进度 (region_server 0x1506)")
    return ok_result({"removed": True, "progress_file": PROGRESS_JSON})
