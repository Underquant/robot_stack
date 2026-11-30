"""操作日志 / 错误日志：数据库行 → 上报条目、HTTP 批量上报、本地保留期清理

上报通道见 `.doc/mqtt协议/10-HTTP接口.md` —— **HTTP 批量上报**（不走 MQTT）。本模块四件事：
1. `fetch_logs()`：把 DB 行映射成协议定义的 `logs[]` 条目（按 `id` 升序、游标式分批）；
2. `sign_loop()`：每 `_SIGN_CHECK_INTERVAL_S` 秒检测令牌 —— **没签到成功就不存在上报**；
3. `upload_loop()`：后台串行上传 —— 两类合并成一批、整批确认才推进游标、失败按退避重试；
4. `cleanup_expired()` / `retention_loop()`：按 `log_retention_days` 清理超期日志。

端点只配 `platform_http_host`（HTTP 域名），路径 `/api/RosDeviceLog/report` 由协议固定；
凭据不是平台预置，而是**先签到换访问令牌**（当前平台免密钥，设备自报 device_no；见 platform_sign）。

事实源是本地库：每类各一个「**已确认上报的最大 `log_id`**」游标，落在
`data/log_upload_cursor.json`，**先落盘再发下一批**。游标只前进不后退，
故掉电 / 进程重启最多重发最后一批，由平台按幂等键 `(device_no, kind, log_id)` 吸收；
保留期清理掉的未上报记录（10 § 补传有效期）同属放弃，不回头补。
"""

import asyncio
import os
from datetime import datetime, timedelta

from app.database import db, SysAppCrashEntity, SysLogEntity, SysLogErrEntity
from app.services.platform_http import endpoint, http_host, post_json
from app.services.platform_sign import current_token, sign_token
from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff
from sbkit.common.io.json_io import read_json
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
_LOG_REPORT_PATH = "/api/RosDeviceLog/report"

# kind → 实体类（kind 取值 `operation` / `error` 见协议 10 册）
_ENTITY = {"operation": SysLogEntity, "error": SysLogErrEntity}

# 每类一个游标，键名与 kind 同字面（协议 10 § 幂等与去重）
_KINDS = ("operation", "error")

# 清理周期（天级保留期，每小时查一次足够）
_CLEANUP_INTERVAL_S = 3600

# 未签到成功时的检测间隔：已持有令牌就空闲跳过（协议 10 § 签到换令牌）
_SIGN_CHECK_INTERVAL_S = 60

_CURSOR_FILE = os.path.join(DATA_DIR, "log_upload_cursor.json")

# 本批被 4xx 拒的次数（换批即清零）及唯一一次 401 重签机会
_attempt = UploadAttemptState()


# ══════════════════════════════════════════════════════════════
#  DB 行 → logs[] 条目（协议 10 § logs[] 条目）
# ══════════════════════════════════════════════════════════════

def _operation_item(row: SysLogEntity) -> dict:
    """操作日志行 → 上报条目（成功 info / 失败 warn，level 词表见协议 10 § logs[] 条目）"""
    ok = int(row.result or 0) == 0
    return {
        "log_id": int(row.id),
        "kind": "operation",
        "level": "info" if ok else "warn",
        "module": str(row.module or "app"),
        "message": str(row.description or ""),
        "created_at": to_local_iso(row.created_at),
        "data": {
            "action_type": row.action_type,
            "result": int(row.result or 0),
            "error_message": row.error_message,
            "username": row.username,
        },
    }


def _error_item(row: SysLogErrEntity) -> dict:
    """错误日志行 → 上报条目（WARN → warn，其余 → error）"""
    level = str(row.level or "ERROR").upper()
    return {
        "log_id": int(row.id),
        "kind": "error",
        "level": "warn" if level == "WARN" else "error",
        "module": str(row.module or "app"),
        "message": str(row.error_message or ""),
        "created_at": to_local_iso(row.created_at),
        "data": {
            "error_type": row.error_type,
            "stack_trace": row.stack_trace,
        },
    }


def fetch_logs(kind: str, after_id: int, limit: int) -> list:
    """取 `id > after_id` 的日志行（按 id 升序，最多 limit 条）"""
    entity = _ENTITY.get(kind)
    if entity is None:
        return []
    rows = (
        Queryable(entity)
        .Where(lambda it: it.id > after_id)
        .OrderBy(lambda it: it.id)
        .Take(limit)
        .ToList(db())
    )
    builder = _operation_item if kind == "operation" else _error_item
    return [builder(row) for row in rows]


def fetch_logs_since(kind: str, since_cutoff, limit: int) -> list:
    """取 `created_at > since_cutoff` 的日志行（按 id 升序，最多 limit 条）

    `since_cutoff` 为本地库口径 `'YYYY-MM-DD HH:MM:SS'`（None = 不限时刻）；
    `id` 与 `created_at` 同向递增（见 `_next_batch` 说明），故按 id 排序即按时间排序。
    """
    entity = _ENTITY.get(kind)
    if entity is None:
        return []
    query = Queryable(entity)
    if since_cutoff:
        query = query.Where(lambda it: it.created_at > since_cutoff)
    rows = query.OrderBy(lambda it: it.id).Take(limit).ToList(db())
    builder = _operation_item if kind == "operation" else _error_item
    return [builder(row) for row in rows]


def fetch_logs_window(since_cutoff, limit: int) -> tuple:
    """`logGet` 读出口：两类日志合并后取 `created_at > since_cutoff` 的前 limit 条 → `(items, has_more)`

    与上行的 `_next_batch` 同源同序（同一份 `logs[]` 条目、同样的 `(created_at, kind, log_id)` 排序），
    只是把「游标之后」换成「某时刻之后」—— 协议 05A § logGet 要求与上报同一份本地数据。
    每类各多取一条即可判定全局前缀是否被 `limit` 截断。
    """
    merged = []
    for kind in _KINDS:
        merged.extend(fetch_logs_since(kind, since_cutoff, limit + 1))
    merged.sort(key=lambda it: (it["created_at"], it["kind"], it["log_id"]))
    return merged[:limit], len(merged) > limit


# ══════════════════════════════════════════════════════════════
#  游标（每类「已确认上报的最大 log_id」）
# ══════════════════════════════════════════════════════════════

def _load_cursors() -> dict:
    """读游标；文件缺失 / 损坏一律当作「一条都没上报过」"""
    data = read_json(_CURSOR_FILE, None)
    if not isinstance(data, dict):
        return {kind: 0 for kind in _KINDS}
    out = {}
    for kind in _KINDS:
        try:
            out[kind] = max(0, int(data.get(kind) or 0))
        except (TypeError, ValueError):
            out[kind] = 0
    return out


def _advance_cursors(advance: dict) -> None:
    """推进游标并落盘（原子写）—— 必须在本批「有结论」之后、发下一批之前

    落盘失败只记本地日志：游标退回上一批，平台按幂等键去重，代价是重发一批。
    """
    cursors = _load_cursors()
    changed = False
    for kind, log_id in advance.items():
        if log_id > cursors.get(kind, 0):
            cursors[kind] = log_id
            changed = True
    if not changed:
        return
    try:
        atomic_write_json(_CURSOR_FILE, cursors, indent=2)
    except OSError as e:
        log("log_upload", "WARN", f"上报游标落盘失败（下次将重发本批）: {e}")


def _next_batch(limit: int):
    """组一批 → (items, advance)

    两类**合并成一批**（协议 10 § 批量，少一次请求），按 `created_at` 升序（`log_id` 同向递增），
    再截到 `limit` 条。`advance` 是本批各类的最大 `log_id` ——
    同类的 `id` 与 `created_at` 同向，故截断后仍是各类的前缀，推进游标不会漏记录。
    """
    cursors = _load_cursors()
    merged = []
    for kind in _KINDS:
        merged.extend(fetch_logs(kind, cursors[kind], limit))
    merged.sort(key=lambda it: (it["created_at"], it["kind"], it["log_id"]))
    items = merged[:limit]
    advance = {}
    for it in items:
        if it["log_id"] > advance.get(it["kind"], 0):
            advance[it["kind"]] = it["log_id"]
    return items, advance


# ══════════════════════════════════════════════════════════════
#  一批的发送与结论（协议 10 § 响应 / § 退避重试）
# ══════════════════════════════════════════════════════════════

def _envelope(items: list) -> dict:
    """报文外层字段（协议 10 § 请求）—— 取值口径同 06 § 公共信封约定

    `device_id` 与 `device_no` 同值：配置里的 `device_id` 只供本机界面用、不随上行报文发出。
    """
    return {
        "device_id": DEVICE_NO,
        "device_no": DEVICE_NO,
        "robot_name": current_robot_name(),
        # 现读而非导入期冻结：机型热切换后上报的 robot_type 才是当前生效机型
        "robot_type": ros_config.ROBOT_TYPE,
        "app_version": APP_VERSION,
        "sent_at": util_iso_time(),
        "count": len(items),
        "logs": items,
    }


def _post_report(payload: dict, token: str, connect_s: float, read_s: float):
    """POST 一批日志 → (HTTP 状态码, 响应 JSON 或 None)；连接 / 超时等异常抛 OSError

    鉴权与 MQTT 同口径（协议 10 § 日志上报）：令牌走 `Authorization: Bearer`，
    设备号另带 `X-Device-No` —— 平台优先取头，头缺失才回落正文 `device_no`。
    """
    return post_json(
        endpoint(_LOG_REPORT_PATH), payload,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s, read_s=read_s,
    )


def _send_once() -> str:
    """发一批 → 'sent'（已确认并推进）/ 'empty'（无积压）/ 'no_token'（未签到跳过）/
    'retry' / 'drop'（丢弃本批）"""
    # **签到成功之前不存在上报**（协议 10 § 签到换令牌：设备不自持平台账号）：
    # 未拿到令牌时一条都不发，日志留在库里，等 sign_loop 签到成功后自然开始补传
    token = current_token()
    if not token:
        return "no_token"

    # 平台侧硬顶 200 条/批（协议 10 § 批量）：配大了也只发 200 —— 否则每批都被
    # 200+success:false 拒（属可自愈、不计 4xx 次数），队列会永久堵死
    limit = min(200, max(1, get_config_int("log_upload_batch", 50)))
    items, advance = _next_batch(limit)
    if not items:
        return "empty"

    # 同一批（各类游标构成的身份）连续失败才累计，换批清零
    key = tuple(sorted(advance.items()))
    _attempt.begin(key)

    connect_s = max(1, get_config_int("log_upload_timeout_connect_s", 5))
    read_s = max(1, get_config_int("log_upload_timeout_read_s", 15))

    try:
        status, body = _post_report(_envelope(items), token, connect_s, read_s)
    except OSError as e:
        # 网络异常 / 超时：可自愈，不推进、不丢，按退避重发同一批
        log("log_upload", "WARN", f"日志上报失败（第 {len(items)} 条，网络异常）: {e}")
        return "retry"

    # 401 = 令牌已被后续签到轮换掉：先重新签到换一次再重发本批，**不计入** 4xx 次数；
    # 同一批只换一次 —— 换过令牌仍 401 说明不是令牌过期，落回下面的 4xx 处置，
    # 免得平台持续 401 时无限换令牌重试（协议 10 § 设备按响应决定推进还是重发）
    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("log_upload", "WARN", "上报令牌已失效，已重新签到换发，本批重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, body):
            reason = response_message(body, "响应非 JSON")
            log("log_upload", "WARN", f"平台拒绝本批({len(items)} 条): {reason}")
            return "retry"
        if not accepted_all(body, len(items)):
            # 部分成功：L3 未确认前按「整批成功才推进」，不推进（不丢）
            accepted = body.get("accepted")
            log("log_upload", "WARN", f"平台只受理 {accepted}/{len(items)} 条，本批不推进")
            return "retry"
        _advance_cursors(advance)
        log("log_upload", "SENT", f"已上报 {len(items)} 条日志（游标 {dict(advance)}）")
        return "sent"

    if is_permanent_client_error(status):
        max_retry = max(1, get_config_int("log_upload_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(max_retry)
        if exhausted:
            # 不可自愈的拒绝（路径错 / 凭据失效 / body 超限）：
            # 达次数即丢弃本批，只记设备本地错误日志，不新增协议字段
            reason = response_message(body)
            log("log_upload", "ERROR",
                f"日志上报连续 {max_retry} 次被拒(HTTP {status} {reason})，丢弃本批 {len(items)} 条")
            _advance_cursors(advance)
            return "drop"
        log("log_upload", "WARN", f"日志上报被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"

    # 429 / 5xx / 其余非 200：平台侧限流或故障，可自愈，无限重试
    log("log_upload", "WARN", f"日志上报未受理(HTTP {status})，稍后重试")
    return "retry"


# ══════════════════════════════════════════════════════════════
#  后台任务
# ══════════════════════════════════════════════════════════════

def _http_ready() -> bool:
    """平台 HTTP 就绪检查（协议 10 § 端点与鉴权）

    `platform_http_host` 留空 = 关闭**全部** HTTP 能力（签到不跑、日志只入库，不当故障处理）；
    配成非 HTTPS 同样不发，只记本地错误日志。返回 False 时调用方直接结束任务。
    """
    host = http_host()
    if not host:
        log("log_upload", "INFO", "未配置 platform_http_host，签到与日志上报均不跑")
        return False
    if not host.lower().startswith("https://"):
        log("log_upload", "ERROR", f"platform_http_host 必须为 https:// 域名，已停用 HTTP 能力: {host}")
        return False
    return True


async def sign_loop():
    """签到换令牌后台任务（协议 10 § 签到换令牌）

    **签到成功之前不存在上报** —— 上报任务见没有令牌就跳过本批，日志留在库里；
    这里每 `_SIGN_CHECK_INTERVAL_S` 秒检测一次：凭据（平台建档 / 网络，平台当前免密钥）一就位即签到，
    日志随即开始补传。已持有令牌时只做空闲检测（轮换由上报遇 `401` 时重签承担）。

    签到成败都已在 platform_sign 内记本地日志，此处不重复记。
    """
    if not _http_ready():
        return
    while True:
        if not current_token():
            sign_token()
        await asyncio.sleep(_SIGN_CHECK_INTERVAL_S)


async def upload_loop():
    """日志上报后台任务（协议 10 § 上传语义）

    单批在途、串行：上一批有结论才发下一批，故吞吐上限 = batch ÷ interval。
    未签到成功时（'no_token'）一条都不发，只按间隔空转等令牌 —— 见 sign_loop。
    """
    if not _http_ready():
        return

    interval = max(1, get_config_int("log_upload_interval", 10))
    backoff_init = max(1, get_config_int("log_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("log_upload_backoff_max_s", 300))

    log("log_upload", "UPLOAD",
        f"日志上报已启动: {endpoint(_LOG_REPORT_PATH)}"
        f"（间隔 {interval}s，单批 {get_config_int('log_upload_batch', 50)} 条）")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        # sent / empty / no_token / drop 都按间隔节流，不因积压加速（协议 10 § 限速）
        on_error=lambda exc: log(
            "log_upload", "ERROR", f"日志上报任务异常: {exc}"
        ),
    )


def cleanup_expired() -> int:
    """删除超过 `log_retention_days` 的日志，返回删除条数（<=0 表示不自动清理）"""
    days = get_config_int("log_retention_days", 30)
    if days <= 0:
        return 0
    # created_at 在库里是 'YYYY-MM-DD HH:MM:SS' 字符串，比较值须用同格式
    cutoff = (datetime.now() - timedelta(days=days)).strftime('%Y-%m-%d %H:%M:%S')
    removed = 0
    # App 崩溃异常（sys_app_crash）同受保留期约束（协议 10 § 异常日志上报）
    for entity in (SysLogEntity, SysLogErrEntity, SysAppCrashEntity):
        removed += db().Deleteable(entity).Where(lambda it: it.created_at < cutoff).ExecuteCommand() or 0
    if removed:
        log("sys_log", "CLEANUP", f"清理超过 {days} 天的日志 {removed} 条")
    return removed


async def retention_loop():
    """保留期清理后台任务 —— 启动先跑一轮，之后每小时一次"""
    while True:
        try:
            await asyncio.to_thread(cleanup_expired)
        except Exception as e:
            log("sys_log", "CLEANUP_ERR", f"日志保留期清理失败: {e}")
        await asyncio.sleep(_CLEANUP_INTERVAL_S)


__all__ = ["fetch_logs", "fetch_logs_window", "sign_loop", "upload_loop",
           "cleanup_expired", "retention_loop"]
