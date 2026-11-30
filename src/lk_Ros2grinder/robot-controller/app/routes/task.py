"""
任务管理路由 — 对应需求文档 5.5 章 TaskEntity 14+ 接口

接口清单：
  —— 查询类 ——
  GET    /api/v1/tasks                  任务列表（分页+状态+关键词）
  GET    /api/v1/tasks/{id}             任务详情（含waypoints+actions）
  GET    /api/v1/tasks/current/progress 当前执行任务进度
  GET    /api/v1/tasks/all/works        工作记录列表（TaskWorkEntity）
  GET    /api/v1/tasks/{id}/works       单任务工作记录
  GET    /api/v1/tasks/{id}/logs        单任务日志
  GET    /api/v1/tasks/{id}/report      单任务报告（汇总+执行历史）

  —— 变更类 ——
  POST   /api/v1/tasks                  创建（含waypoints+actions，事务式）
  PUT    /api/v1/tasks/{id}             修改
  DELETE /api/v1/tasks/{id}             删除
  POST   /api/v1/tasks/{id}/duplicate   复制为新任务

  —— 执行控制类 ——
  POST   /api/v1/tasks/{id}/start            启动
  PUT    /api/v1/tasks/{id}/pause            暂停
  PUT    /api/v1/tasks/{id}/resume           继续
  PUT    /api/v1/tasks/{id}/end              手动结束
  POST   /api/v1/tasks/{id}/confirm-step     确认步骤（step_auto=0 等待时）
  POST   /api/v1/tasks/{id}/confirm-complete 前端确认全部完成
  PUT    /api/v1/tasks/{id}/select-waypoint  跳过/跳到指定途经点
"""

from typing import Optional
import asyncio

from fastapi import APIRouter, Depends, Request, HTTPException
from pydantic import BaseModel, Field

from app.services import task_manager
from sbkit.web.operation_log import log_operation
from sbkit import get_current_user, ok_result, err_result, log

router = APIRouter(prefix="/api/v1/tasks")


# ===========================================================
# 请求模型
# ===========================================================
class ActionModel(BaseModel):
    action_type: int = Field(0, ge=0, le=99)
    action_params: dict = Field(default_factory=dict)
    order_index: int = 0


class WaypointModel(BaseModel):
    name: str = ""
    point_name: str = ""
    order_index: int = 0
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    speed: float = 0.0
    is_step_auto: int = 1
    is_dynamic: int = 0
    priority: int = 0
    actions: list[ActionModel] = Field(default_factory=list)


class TaskCreateModel(BaseModel):
    task_name: str = Field(..., min_length=1, max_length=128)
    task_type: int = 1
    priority: int = 0
    map_name: str = ""
    params: dict = Field(default_factory=dict)
    cron_expr: Optional[dict] = None
    waypoints: list[WaypointModel] = Field(default_factory=list)


class TaskUpdateModel(BaseModel):
    task_name: Optional[str] = None
    task_type: Optional[int] = None
    priority: Optional[int] = None
    map_name: Optional[str] = None
    params: Optional[dict] = None
    cron_expr: Optional[dict] = None
    waypoints: Optional[list[WaypointModel]] = None


class DuplicateModel(BaseModel):
    new_name: Optional[str] = None


class SelectWaypointModel(BaseModel):
    task_item_id: int


# ===========================================================
# 查询
# ===========================================================
@router.get("")
async def list_tasks(
    status: str = "",
    keyword: str = "",
    page: int = 1,
    page_size: int = 20,
    current_user: dict = Depends(get_current_user),
):
    """任务列表（分页 + 状态 + 关键词）"""
    page = max(1, int(page))
    page_size = max(1, min(100, int(page_size)))
    rows, total = task_manager.list_tasks(status=status, keyword=keyword, page=page, page_size=page_size)
    return ok_result({
        "total": total,
        "page": page,
        "page_size": page_size,
        "items": [task_manager.task_to_summary(r) for r in rows],
    })


@router.get("/current/progress")
async def current_progress(current_user: dict = Depends(get_current_user)):
    """当前执行任务进度"""
    return ok_result(task_manager.get_progress())


@router.get("/{task_id}")
async def get_task(task_id: int, current_user: dict = Depends(get_current_user)):
    """任务详情（含 waypoints + actions）"""
    d = task_manager.get_task_detail(task_id)
    if not d:
        raise HTTPException(status_code=404, detail="任务不存在")
    return ok_result(d)


@router.get("/all/works")
async def list_all_works(
    task_id: Optional[int] = None,
    limit: int = 100,
    current_user: dict = Depends(get_current_user),
):
    """工作记录（可按任务过滤）"""
    limit = max(1, min(500, int(limit)))
    rows = task_manager.list_works(task_id=task_id, limit=limit)
    return ok_result({
        "total": len(rows),
        "works": [task_manager.work_to_dict(w) for w in rows],
    })


@router.get("/{task_id}/works")
async def list_task_works(task_id: int, limit: int = 100, current_user: dict = Depends(get_current_user)):
    """单任务工作记录"""
    limit = max(1, min(500, int(limit)))
    rows = task_manager.list_works(task_id=task_id, limit=limit)
    return ok_result({
        "total": len(rows),
        "works": [task_manager.work_to_dict(w) for w in rows],
    })


@router.get("/{task_id}/logs")
async def list_task_logs(
    task_id: int,
    work_id: Optional[int] = None,
    limit: int = 200,
    current_user: dict = Depends(get_current_user),
):
    """任务日志（可按某次执行过滤）"""
    limit = max(1, min(1000, int(limit)))
    rows = task_manager.list_logs(task_id=task_id, work_id=work_id, limit=limit)
    return ok_result({
        "total": len(rows),
        "logs": [task_manager.log_to_dict(l) for l in rows],
    })


@router.get("/{task_id}/report")
async def task_report(task_id: int, current_user: dict = Depends(get_current_user)):
    """任务报告 = 详情 + 最近 20 条 works + 统计"""
    d = task_manager.get_task_detail(task_id)
    if not d:
        raise HTTPException(status_code=404, detail="任务不存在")
    works = task_manager.list_works(task_id=task_id, limit=20)
    work_dicts = [task_manager.work_to_dict(w) for w in works]
    completed_n = sum(1 for w in work_dicts if w.get("status") == "completed")
    failed_n = sum(1 for w in work_dicts if w.get("status") == "failed")
    total_duration = sum(float(w.get("duration_sec") or 0) for w in work_dicts)
    total_mileage = sum(float(w.get("mileage_m") or 0) for w in work_dicts)
    return ok_result({
        "task": d,
        "works": work_dicts,
        "stats": {
            "exec_count": len(work_dicts),
            "completed_count": completed_n,
            "failed_count": failed_n,
            "canceled_count": len(work_dicts) - completed_n - failed_n,
            "total_duration_sec": round(total_duration, 1),
            "total_mileage_m": round(total_mileage, 2),
        },
    })


# ===========================================================
# 变更
# ===========================================================
@router.post("")
async def create_task(
    req: Request,
    body: TaskCreateModel,
    current_user: dict = Depends(get_current_user),
):
    """创建任务（含途经点+动作，事务式）"""
    data = body.model_dump()
    ok, msg, new_id = task_manager.create_task(data)
    if not ok:
        log_operation(action_type="CREATE", module="task", description=msg,
                      user_id=current_user.get("user_id"), username=current_user.get("username"),
                      request=req, request_params=data, result=1, error_message=msg)
        return err_result(msg)
    log_operation(action_type="CREATE", module="task",
                  description=f"创建任务#{new_id} {body.task_name}（途经点{len(body.waypoints)}个）",
                  user_id=current_user.get("user_id"), username=current_user.get("username"),
                  target_id=new_id, target_name=body.task_name, request=req, request_params=data)
    return ok_result({"id": new_id, "message": msg})


@router.put("/{task_id}")
async def update_task(
    task_id: int,
    req: Request,
    body: TaskUpdateModel,
    current_user: dict = Depends(get_current_user),
):
    """修改任务（运行中禁止）"""
    data = {k: v for k, v in body.model_dump().items() if v is not None}
    ok, msg = task_manager.update_task(task_id, data)
    if not ok:
        log_operation("UPDATE", "task", msg,
                      current_user.get("user_id"), current_user.get("username"),
                      task_id, request=req, request_params=data, result=1, error_message=msg)
        return err_result(msg)
    log_operation("UPDATE", "task", f"修改任务#{task_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req, request_params=data)
    return ok_result({"message": msg})


@router.delete("/{task_id}")
async def delete_task(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """删除任务（运行中禁止）"""
    ok, msg = task_manager.delete_task(task_id)
    if not ok:
        log_operation("DELETE", "task", msg,
                      current_user.get("user_id"), current_user.get("username"),
                      task_id, request=req, result=1, error_message=msg)
        return err_result(msg)
    log_operation("DELETE", "task", f"删除任务#{task_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": msg})


@router.post("/{task_id}/duplicate")
async def duplicate_task(
    task_id: int,
    req: Request,
    body: Optional[DuplicateModel] = None,
    current_user: dict = Depends(get_current_user),
):
    """复制任务（途经点+动作原样复制，new_name 默认 原名_副本）"""
    new_name = (body.new_name if body else None) or ""
    ok, msg, new_id = task_manager.duplicate_task(task_id, new_name)
    if not ok:
        log_operation("CREATE", "task", msg,
                      current_user.get("user_id"), current_user.get("username"),
                      request=req, result=1, error_message=msg)
        return err_result(msg)
    log_operation("CREATE", "task",
                  f"复制任务#{task_id}→#{new_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  target_id=new_id, request=req)
    return ok_result({"id": new_id, "message": msg})


# ===========================================================
# 执行控制
# ===========================================================
@router.post("/{task_id}/start")
async def start_task(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """启动任务"""
    executor = current_user.get("username") or "web"
    ok, msg, work_id = await asyncio.to_thread(task_manager.start_task, task_id, executor=executor)
    if not ok:
        log_operation("EXECUTE", "task", f"启动#{task_id}失败：{msg}",
                      current_user.get("user_id"), current_user.get("username"),
                      task_id, request=req, result=1, error_message=msg)
        return err_result(msg)
    log_operation("EXECUTE", "task", f"启动任务#{task_id} → 执行记录#{work_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"work_id": work_id, "message": msg})


@router.put("/{task_id}/pause")
async def pause_task(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """暂停任务"""
    ok, msg = task_manager.pause_task(task_id)
    if not ok:
        return err_result(msg)
    log_operation("EXECUTE", "task", f"暂停任务#{task_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": msg})


@router.put("/{task_id}/resume")
async def resume_task(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """继续任务"""
    ok, msg = await asyncio.to_thread(task_manager.resume_task, task_id)
    if not ok:
        return err_result(msg)
    log_operation("EXECUTE", "task", f"继续任务#{task_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": msg})


@router.put("/{task_id}/end")
async def end_task(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """手动结束任务"""
    ok, msg = task_manager.end_task(task_id, reason="manual_end")
    if not ok:
        return err_result(msg)
    log_operation("EXECUTE", "task", f"手动结束任务#{task_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": msg})


@router.post("/{task_id}/confirm-step")
async def confirm_step(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """确认当前步骤完成（step_auto=0 等待确认时用）"""
    ok, msg = await asyncio.to_thread(task_manager.confirm_step, task_id)
    if not ok:
        return err_result(msg)
    log_operation("EXECUTE", "task", f"任务#{task_id} 步骤确认",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": msg})


@router.post("/{task_id}/confirm-complete")
async def confirm_complete(
    task_id: int,
    req: Request,
    current_user: dict = Depends(get_current_user),
):
    """前端确认任务全部完成（兜底：强制置为 completed，当运行态不一致时用）"""
    from app.database import db, TaskEntity
    task = db().find_by_id(TaskEntity, task_id)
    if not task:
        raise HTTPException(status_code=404, detail="任务不存在")
    task.status = "completed"
    db().update(task)
    # 若仍在运行内存中，清理（本端点定位是兜底置为 completed, 失败不影响返回）
    task_manager.end_task(task_id, reason="confirm_complete")
    log_operation("EXECUTE", "task", f"任务#{task_id} 前端确认完成",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req)
    return ok_result({"message": "已标记为 completed"})


@router.put("/{task_id}/select-waypoint")
async def select_waypoint(
    task_id: int,
    req: Request,
    body: SelectWaypointModel,
    current_user: dict = Depends(get_current_user),
):
    """跳到指定途经点（高级功能：直接切换 item_index 并重新发导航）"""
    ok, msg = await asyncio.to_thread(task_manager._jump_to_item, task_id, body.task_item_id)
    if not ok:
        return err_result(msg)
    log_operation("EXECUTE", "task", f"任务#{task_id} 跳转到途经点#{body.task_item_id}",
                  current_user.get("user_id"), current_user.get("username"),
                  task_id, request=req,
                  request_params={"task_item_id": body.task_item_id})
    return ok_result({"message": msg})
