"""系统日志路由 — 操作日志/错误日志查询与管理 + App 崩溃异常接收"""

import json
from datetime import datetime
from typing import Optional

from fastapi import APIRouter, Depends, Query

from app.database import db
from app.database.entities import SysAppCrashEntity, SysLogEntity, SysLogErrEntity
from sbkit import err_result, ok_result, page_result, Queryable, get_current_user

router = APIRouter(prefix="/api/v1/log")


def _sys_log_to_dict(log: SysLogEntity) -> dict:
    return {
        "id": log.id,
        "user_id": log.user_id,
        "username": log.username,
        "action_type": log.action_type,
        "module": log.module,
        "target_id": log.target_id,
        "target_name": log.target_name,
        "description": log.description,
        "request_method": log.request_method,
        "request_path": log.request_path,
        "request_params": log.request_params,
        "ip_address": log.ip_address,
        "user_agent": log.user_agent,
        "result": log.result,
        "error_message": log.error_message,
        "created_at": str(log.created_at) if log.created_at else "",
    }


def _sys_log_err_to_dict(log: SysLogErrEntity) -> dict:
    return {
        "id": log.id,
        "level": log.level,
        "module": log.module,
        "error_type": log.error_type,
        "error_message": log.error_message,
        "stack_trace": log.stack_trace,
        "request_method": log.request_method,
        "request_path": log.request_path,
        "request_params": log.request_params,
        "ip_address": log.ip_address,
        "user_agent": log.user_agent,
        "user_id": log.user_id,
        "username": log.username,
        "extra_info": log.extra_info,
        "created_at": str(log.created_at) if log.created_at else "",
    }


@router.get("/operation")
async def get_sys_log_list(
    page: int = Query(1, ge=1),
    page_size: int = Query(20, ge=1, le=100),
    action_type: Optional[str] = Query(None),
    module: Optional[str] = Query(None),
    username: Optional[str] = Query(None),
    start_time: Optional[str] = Query(None),
    end_time: Optional[str] = Query(None),
    result: Optional[int] = Query(None),
    current_user: dict = Depends(get_current_user),
):
    """获取操作日志列表（分页）"""
    builder = Queryable(SysLogEntity)

    if action_type:
        builder.Where({"action_type": action_type})
    if module:
        builder.Where({"module": module})
    if username:
        builder.WhereLike(lambda it: it.username, f"%{username}%")
    if start_time:
        builder.Where({"created_at": ("ge", start_time)})
    if end_time:
        builder.Where({"created_at": ("le", end_time)})
    if result is not None:
        builder.Where({"result": result})

    result = builder.OrderByDesc(lambda it: it.created_at).ToPageList(page, page_size, db())
    return page_result([_sys_log_to_dict(item) for item in result['items']], result['total'], page, page_size)


@router.get("/operation/{log_id}")
async def get_sys_log_detail(log_id: int, current_user: dict = Depends(get_current_user)):
    """获取操作日志详情"""
    log_item = Queryable(SysLogEntity).InSingle(db(), log_id)
    if not log_item:
        return err_result("日志不存在")
    return ok_result(_sys_log_to_dict(log_item))


@router.delete("/operation/{log_id}")
async def delete_sys_log(log_id: int, current_user: dict = Depends(get_current_user)):
    """删除操作日志"""
    result = db().delete_by(SysLogEntity, id=log_id)
    if result:
        return ok_result(message="删除成功")
    return err_result("日志不存在")


@router.post("/operation/batch-delete")
async def batch_delete_sys_logs(data: dict, current_user: dict = Depends(get_current_user)):
    """批量删除操作日志"""
    ids = data.get("ids", [])
    if not ids:
        return err_result("请选择要删除的日志")
    db().Deleteable(SysLogEntity).WhereIn(lambda s: s.id, ids).ExecuteCommand()
    return ok_result(message=f"成功删除 {len(ids)} 条日志")


@router.get("/error")
async def get_sys_log_err_list(
    page: int = Query(1, ge=1),
    page_size: int = Query(20, ge=1, le=100),
    level: Optional[str] = Query(None),
    module: Optional[str] = Query(None),
    username: Optional[str] = Query(None),
    start_time: Optional[str] = Query(None),
    end_time: Optional[str] = Query(None),
    current_user: dict = Depends(get_current_user),
):
    """获取错误日志列表（分页）"""
    builder = Queryable(SysLogErrEntity)

    if level:
        builder.Where({"level": level})
    if module:
        builder.Where({"module": module})
    if username:
        builder.WhereLike(lambda it: it.username, f"%{username}%")
    if start_time:
        builder.Where({"created_at": ("ge", start_time)})
    if end_time:
        builder.Where({"created_at": ("le", end_time)})

    result = builder.OrderByDesc(lambda it: it.created_at).ToPageList(page, page_size, db())
    return page_result([_sys_log_err_to_dict(item) for item in result['items']], result['total'], page, page_size)


@router.get("/error/{log_id}")
async def get_sys_log_err_detail(log_id: int, current_user: dict = Depends(get_current_user)):
    """获取错误日志详情"""
    log_item = Queryable(SysLogErrEntity).InSingle(db(), log_id)
    if not log_item:
        return err_result("日志不存在")
    return ok_result(_sys_log_err_to_dict(log_item))


@router.delete("/error/{log_id}")
async def delete_sys_log_err(log_id: int, current_user: dict = Depends(get_current_user)):
    """删除错误日志"""
    result = db().delete_by(SysLogErrEntity, id=log_id)
    if result:
        return ok_result(message="删除成功")
    return err_result("日志不存在")


@router.post("/error/batch-delete")
async def batch_delete_sys_log_errs(data: dict, current_user: dict = Depends(get_current_user)):
    """批量删除错误日志"""
    ids = data.get("ids", [])
    if not ids:
        return err_result("请选择要删除的日志")
    db().Deleteable(SysLogErrEntity).WhereIn(lambda s: s.id, ids).ExecuteCommand()
    return ok_result(message=f"成功删除 {len(ids)} 条日志")


@router.delete("/clear")
async def clear_all_logs(
    log_type: str = Query("all", description="日志类型: operation/error/all"),
    current_user: dict = Depends(get_current_user),
):
    """清空日志"""
    if log_type in ("operation", "all"):
        db().Deleteable(SysLogEntity).Where(lambda s: s.id >= 0).ExecuteCommand()
    if log_type in ("error", "all"):
        db().Deleteable(SysLogErrEntity).Where(lambda s: s.id >= 0).ExecuteCommand()
    return ok_result(message="日志已清空")


# ══════════════════════════════════════════════════════════════
#  App 崩溃异常接收（协议 10 § 异常日志上报）
# ══════════════════════════════════════════════════════════════

_CRASH_TYPES = ("crash", "unhandled", "other")


def _parse_crash_time(text) -> Optional[datetime]:
    """App 上报的崩溃时刻 → datetime；缺失 / 解析失败返回 None（落库时按当前时刻兜底）"""
    text = str(text or "").strip()
    if not text:
        return None
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%dT%H:%M:%S"):
        try:
            return datetime.strptime(text, fmt)
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(text).replace(tzinfo=None)
    except ValueError:
        return None


@router.post("/crash/report")
async def report_app_crash(data: dict):
    """接收 App 闪退 / 未处理异常并落库（协议 10 § 异常日志上报）

    这是 App → 车机本机后端的入口：**先落本地、再发网络** —— 本端点只负责入库并回 `err_id`，
    真正的平台转发由 `app_crash_upload.upload_loop` 后台任务带签到令牌完成
    （App 崩溃时自身网络不可靠，故不直连平台）。

    **不校验登录**：闪退可能发生在登录前，强制鉴权会让这类崩溃永远丢失。
    """
    message = str(data.get("message") or "").strip()
    if not message:
        return err_result("message 不能为空")

    err_type = str(data.get("err_type") or "crash").strip() or "crash"
    if err_type not in _CRASH_TYPES:
        err_type = "other"

    raw_data = data.get("data")
    try:
        data_text = json.dumps(raw_data if isinstance(raw_data, dict) else {}, ensure_ascii=False)
    except (TypeError, ValueError):
        data_text = "{}"

    row = SysAppCrashEntity()
    row.err_type = err_type
    row.module = str(data.get("module") or "app").strip() or "app"
    row.code = str(data.get("code") or "")
    row.message = message
    row.stack = str(data.get("stack") or "")
    row.data = data_text
    row.app_version = str(data.get("app_version") or "")
    row.created_at = _parse_crash_time(data.get("created_at"))
    row.before_insert()
    db().insert(row)
    return ok_result({"err_id": int(row.id)})


@router.post("/error/self-test")
async def error_self_test(current_user: dict = Depends(get_current_user)):
    """异常上报链路自检（诊断用，勿在正常运行时调用）

    人为抛出一个未处理异常，端到端验证「后端 5xx / 未捕获异常 → sys_log_err → /report 的 kind=error」：
    调用后本应返回 HTTP 500，同时 sys_log_err 落一条 module=log、error_type=RuntimeError 的记录，
    随下一批日志上报出现于 /api/RosDeviceLog/report 的 logs[]（kind=error）。
    """
    raise RuntimeError("异常上报自检：人为触发的未处理异常")