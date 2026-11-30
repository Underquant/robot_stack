"""App 崩溃异常上报：本地库 `sys_app_crash` → `errors[]`、独立游标 HTTP 上报

见 `.doc/MQTT协议/10-HTTP接口.md` § 异常日志上报：异常与运行日志**分端点上报、各自维护游标**。
本模块只做一件事 —— 把 App（闪退 / 未处理异常）经本机路由落进 `sys_app_crash` 的记录，
由后台任务串行转发到 `/api/RosDeviceLog/error`。

端点、鉴权、批量、串行、退避重试、幂等去重的口径与 `log_upload` **完全一致**
（复用同一份令牌、同一组 `log_upload_*` 参数），差别只有三点：
1. 端点路径为 `/api/RosDeviceLog/error`，报文外层用 `errors[]` 而非 `logs[]`；
2. 只一类记录、**独立游标** `data/error_upload_cursor.json`，键为 `err_id`；
3. 条目的 `created_at` 是**崩溃发生时刻**、`app_version` 是**崩溃时 App 版本**（非上报时版本）。

事实源是本地库：游标是「**已确认上报的最大 `err_id`**」，**先落盘再发下一批**；
游标只前进不后退，故掉电 / 进程重启最多重发最后一批，由平台按幂等键 `(device_no, err_id)` 吸收。
"""

import os

from app.database import SysAppCrashEntity, db
from app.services.platform_http import endpoint, http_ready, post_json
from app.services.platform_sign import current_token, sign_token
from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff
from sbkit.common.io.json_io import read_json
from sbkit.common.io.json_io import json_object
from app.utils.platform_context import current_robot_name
from sbkit.common.io.upload import (
    UploadAttemptState,
    accepted_all,
    is_accepted_response,
    is_permanent_client_error,
    response_message,
)
from sbkit.common.runtime.time_utils import to_local_iso
from sbkit import Queryable, get_config_int, log, util_iso_time
from sbkit.ros import config as ros_config
from sbkit.ros.config import APP_VERSION, DATA_DIR, DEVICE_NO
from sbRosMqtt.src.atomic_json import atomic_write_json

# 上报端点路径（由协议固定，接在 platform_http_host 之后）
_ERROR_REPORT_PATH = "/api/RosDeviceLog/error"

# 游标文件：与运行日志的两个游标互相独立
_CURSOR_FILE = os.path.join(DATA_DIR, "error_upload_cursor.json")

# 堆栈上限（协议 10 § errors[] 条目：受网关单请求体上限约束，超长由设备侧截断、保留顶部帧）
_MAX_STACK = 8000

# 本批被 4xx 拒的次数（换批即清零）及唯一一次 401 重签机会
_attempt = UploadAttemptState()


# ══════════════════════════════════════════════════════════════
#  DB 行 → errors[] 条目（协议 10 § errors[] 条目）
# ══════════════════════════════════════════════════════════════

def _error_item(row: SysAppCrashEntity) -> dict:
    """崩溃行 → `errors[]` 条目（`err_id` = 本地自增主键，协议 10 § errors[] 条目）"""
    stack = str(row.stack or "")
    if len(stack) > _MAX_STACK:
        stack = stack[:_MAX_STACK]   # 保留顶部帧
    return {
        "err_id": int(row.id),
        "err_type": str(row.err_type or "other"),
        "module": str(row.module or "app"),
        "code": str(row.code or ""),
        "message": str(row.message or ""),
        "stack": stack,
        "created_at": to_local_iso(row.created_at),
        "data": json_object(row.data),
    }


def _fetch_rows(after_id: int, limit: int) -> list:
    """取 `id > after_id` 的崩溃记录（按 id 升序，最多 limit 条）"""
    return (
        Queryable(SysAppCrashEntity)
        .Where(lambda it: it.id > after_id)
        .OrderBy(lambda it: it.id)
        .Take(limit)
        .ToList(db())
    )


def fetch_errors_window(since_cutoff, limit: int) -> tuple:
    """`logGet` 读出口：`created_at > since_cutoff` 的前 limit 条异常 → `(items, has_more)`

    与 `/api/RosDeviceLog/error` 上报同源（同一份 `errors[]` 条目、同序）；
    多取一条判 `has_more`。`since_cutoff` 为本地库口径 `'YYYY-MM-DD HH:MM:SS'`（None = 不限）。
    """
    query = Queryable(SysAppCrashEntity)
    if since_cutoff:
        query = query.Where(lambda it: it.created_at > since_cutoff)
    rows = query.OrderBy(lambda it: it.id).Take(limit + 1).ToList(db())
    items = [_error_item(row) for row in rows[:limit]]
    return items, len(rows) > limit


# ══════════════════════════════════════════════════════════════
#  游标（「已确认上报的最大 err_id」）
# ══════════════════════════════════════════════════════════════

def _load_cursor() -> int:
    """读游标；文件缺失 / 损坏一律当作「一条都没上报过」"""
    data = read_json(_CURSOR_FILE, None)
    if not isinstance(data, dict):
        return 0
    try:
        return max(0, int(data.get("err_id") or 0))
    except (TypeError, ValueError):
        return 0


def _advance_cursor(err_id: int) -> None:
    """推进游标并落盘（原子写）—— 必须在本批「有结论」之后、发下一批之前

    落盘失败只记本地日志：游标退回上一批，平台按幂等键去重，代价是重发一批。
    """
    if err_id <= _load_cursor():
        return
    try:
        atomic_write_json(_CURSOR_FILE, {"err_id": int(err_id)}, indent=2)
    except OSError as e:
        log("app_crash", "WARN", f"异常上报游标落盘失败（下次将重发本批）: {e}")


def _next_batch(limit: int):
    """组一批 → (items, advance, app_version)

    异常按 `created_at` 升序（`err_id` 同向递增），截到 `limit` 条。
    `advance` 是本批最大 `err_id`；`app_version` 取本批最早一条的版本
    （协议 10 § 请求：`app_version` 是**异常发生时**的版本，崩溃后可能已升级）。
    """
    rows = _fetch_rows(_load_cursor(), limit)
    items = [_error_item(row) for row in rows]
    app_version = str(rows[0].app_version or "") if rows else ""
    advance = int(rows[-1].id) if rows else 0
    return items, advance, app_version


# ══════════════════════════════════════════════════════════════
#  一批的发送与结论（协议 10 § 响应 / § 退避重试）
# ══════════════════════════════════════════════════════════════

def _envelope(items: list, app_version: str) -> dict:
    """报文外层字段（协议 10 § 请求）—— 取值口径同 06 § 公共信封约定"""
    return {
        "device_id": DEVICE_NO,
        "device_no": DEVICE_NO,
        "robot_name": current_robot_name(),
        # 现读而非导入期冻结：机型热切换后上报的 robot_type 才是当前生效机型
        "robot_type": ros_config.ROBOT_TYPE,
        "app_version": app_version or APP_VERSION,
        "sent_at": util_iso_time(),
        "count": len(items),
        "errors": items,
    }


def _post_error(payload: dict, token: str, connect_s: float, read_s: float):
    """POST 一批异常 → (HTTP 状态码, 响应 JSON 或 None)；连接 / 超时等异常抛 OSError"""
    return post_json(
        endpoint(_ERROR_REPORT_PATH), payload,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s, read_s=read_s,
    )


def _send_once() -> str:
    """发一批 → 'sent'（已确认并推进）/ 'empty'（无积压）/ 'no_token'（未签到跳过）/
    'retry' / 'drop'（丢弃本批）"""
    # **签到成功之前不存在上报**（协议 10 § 签到换令牌）：未拿到令牌时一条都不发，
    # 异常留在库里，等 sign_loop 签到成功后自然开始补传
    token = current_token()
    if not token:
        return "no_token"

    # 平台侧硬顶 200 条/批（协议 10 § 批量）
    limit = min(200, max(1, get_config_int("log_upload_batch", 50)))
    items, advance, app_version = _next_batch(limit)
    if not items:
        return "empty"

    # 同一批（游标身份）连续失败才累计，换批清零
    _attempt.begin(advance)

    connect_s = max(1, get_config_int("log_upload_timeout_connect_s", 5))
    read_s = max(1, get_config_int("log_upload_timeout_read_s", 15))

    try:
        status, body = _post_error(_envelope(items, app_version), token, connect_s, read_s)
    except OSError as e:
        log("app_crash", "WARN", f"异常上报失败（第 {len(items)} 条，网络异常）: {e}")
        return "retry"

    # 401 = 令牌已被后续签到轮换掉：先重新签到换一次再重发本批，**不计入** 4xx 次数；
    # 同一批只换一次 —— 换过令牌仍 401 说明不是令牌过期，落回下面的 4xx 处置
    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("app_crash", "WARN", "上报令牌已失效，已重新签到换发，本批重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, body):
            reason = response_message(body, "响应非 JSON")
            log("app_crash", "WARN", f"平台拒绝本批({len(items)} 条): {reason}")
            return "retry"
        if not accepted_all(body, len(items)):
            accepted = body.get("accepted")
            log("app_crash", "WARN", f"平台只受理 {accepted}/{len(items)} 条，本批不推进")
            return "retry"
        _advance_cursor(advance)
        log("app_crash", "SENT", f"已上报 {len(items)} 条异常（游标 {advance}）")
        return "sent"

    if is_permanent_client_error(status):
        max_retry = max(1, get_config_int("log_upload_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(max_retry)
        if exhausted:
            # 不可自愈的拒绝（路径错 / 凭据失效 / body 超限）：达次数即丢弃本批，
            # 只记设备本地错误日志，不新增协议字段
            reason = response_message(body)
            log("app_crash", "ERROR",
                f"异常上报连续 {max_retry} 次被拒(HTTP {status} {reason})，丢弃本批 {len(items)} 条")
            _advance_cursor(advance)
            return "drop"
        log("app_crash", "WARN", f"异常上报被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"

    # 429 / 5xx / 其余非 200：平台侧限流或故障，可自愈，无限重试
    log("app_crash", "WARN", f"异常上报未受理(HTTP {status})，稍后重试")
    return "retry"


# ══════════════════════════════════════════════════════════════
#  后台任务
# ══════════════════════════════════════════════════════════════

async def upload_loop():
    """异常上报后台任务（协议 10 § 上传语义）

    与日志上报**同一节拍**（`log_upload_interval` 秒一轮）、单批在途、串行：
    上一批有结论才发下一批。未签到成功时（'no_token'）只按间隔空转等令牌 —— 见 sign_loop。
    """
    if not http_ready():
        return

    interval = max(1, get_config_int("log_upload_interval", 10))
    backoff_init = max(1, get_config_int("log_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("log_upload_backoff_max_s", 300))

    log("app_crash", "UPLOAD",
        f"异常上报已启动: {endpoint(_ERROR_REPORT_PATH)}（间隔 {interval}s）")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        # sent / empty / no_token / drop 都按间隔节流，不因积压加速（协议 10 § 限速）
        on_error=lambda exc: log(
            "app_crash", "ERROR", f"异常上报任务异常: {exc}"
        ),
    )


__all__ = ["upload_loop", "fetch_errors_window"]
