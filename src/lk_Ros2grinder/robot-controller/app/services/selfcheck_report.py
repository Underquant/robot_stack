"""自检结果上报（HTTP）— 逐份入队、必达（协议 10 § 自检结果上报）

MQTT 侧只发触发信号（协议 12 § selfcheck/run，不带任何内容）；**自检结果全部走本端点**：

    POST {platform_http_host}/api/RosDeviceSelfCheck/report

**结果逐份入队、不合并**：每次自检是**独立一份**（各带 `session`），彼此不可覆盖 ——
断线期间多次触发**各留一份**、恢复后**逐份补传**（与参数上报的「只留最新一份」相反，
同任务上报的逐条终态，协议 10 § 离线队列）。

队列：上限 **1000** 条（溢出**丢最旧**）、有效期 **24h**、按入队顺序**单份在途**补传
（协议 10 § 离线队列）。落盘 `data/selfcheck_report_queue.json`，进程重启不丢。

端点只配 `platform_http_host`（路径由协议固定）；令牌与日志 / 任务 / 参数上报**同一份**
（platform_sign）。触发来源三选一（`platform` / `local` / `boot`），设备侧各自生成
`session` 后同样走本模块 —— 平台据 `source` 只读留痕（协议 12 § 设备侧口径）。
"""

import asyncio
import json
import os
import threading
import time

from app.services.platform_http import endpoint, http_ready, post_json
from app.services.platform_sign import current_token, sign_token
from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff
from sbkit.common.runtime.durable_json_queue import DurableJsonQueue
from sbkit.common.io.upload import (
    UploadAttemptState,
    is_accepted_response,
    is_permanent_client_error,
    response_message,
)
from sbkit import get_config_int, log, fmt_datetime
from sbkit.ros import DEVICE_ID, DEVICE_NO
from sbkit.ros.config import DATA_DIR

# 上报端点路径（由协议固定，接在 platform_http_host 之后）
_SELFCHECK_REPORT_PATH = "/api/RosDeviceSelfCheck/report"

_QUEUE_FILE = os.path.join(DATA_DIR, "selfcheck_report_queue.json")

_MAX = 1000                      # 队列上限（协议 10 § 离线队列：溢出丢最旧）
_TTL_S = 24 * 3600               # 有效期（同上：结果产生后 24h 未报成功即丢弃）

# 触发来源（协议 10 § 自检结果上报：只读留痕，不参与过滤 / 分档）
SOURCE_PLATFORM = "platform"     # 平台 MQTT selfcheck/run
SOURCE_LOCAL = "local"           # 设备本地界面「系统自检」
SOURCE_BOOT = "boot"             # 开机自检

_queue = DurableJsonQueue(
    _QUEUE_FILE,
    name="自检上报",
    max_items=_MAX,
    ttl_seconds=_TTL_S,
    log_fn=lambda level, message: log("selfcheck_report", level, message),
)

# 队首那条被 4xx 拒的次数（换条即清零）及唯一一次 401 重签机会
_attempt = UploadAttemptState()

# session 流水计数（进程内递增；配合秒级时间戳保证设备内唯一）
_seq = 0
_seq_lock = threading.Lock()


# ══════════════════════════════════════════════════════════════
#  会话 id 与报文体
# ══════════════════════════════════════════════════════════════

def new_session() -> str:
    """生成一次自检的会话 id（设备内唯一，协议 10 § 自检结果上报）

    格式不作硬约定（≤64 字符即可）—— 平台只作字符串比较、不解析语义。
    `SC` + 秒级时间戳 + 进程内流水号后缀，保证同秒内多次触发也不撞号。
    """
    global _seq
    with _seq_lock:
        _seq += 1
        n = _seq
    return f"SC{time.strftime('%Y%m%d%H%M%S')}{n % 1000:03d}"


def build_body(result: dict, session: str, source: str) -> dict:
    """自检结果 + `session` / `source` → 报文体（协议 10 § 自检结果上报）

    `run_selfcheck()` 返回的就是 v2 报文形态（`report_version` / `started_at` /
    `finished_at` / `device` / `context` / `summary` / `categories`），这里只补
    `session` / `source` 两个触发侧字段，按协议字段顺序重排并做体积兜底。
    """
    r = result if isinstance(result, dict) else {}
    body = {
        "report_version": r.get("report_version") or 2,
        "session": session,
        "source": source,
        "timestamp": r.get("timestamp") or fmt_datetime(),
        "started_at": r.get("started_at") or fmt_datetime(),
        "finished_at": r.get("finished_at") or r.get("timestamp") or fmt_datetime(),
        "elapsed_ms": r.get("elapsed_ms"),
        "simulation": r.get("simulation"),
        "device_id": r.get("device_id") or DEVICE_ID,
        "device_no": r.get("device_no") or DEVICE_NO,
        "device": r.get("device") or {},
        "context": r.get("context") or {},
        "summary": r.get("summary") or {},
        "categories": r.get("categories") or [],
    }
    _shrink_to_limit(body)
    return body


# ══════════════════════════════════════════════════════════════
#  体积上限（协议 10 § 体积上限与降级顺序：≤ 64 KiB，不得删项、不得删 status / code）
# ══════════════════════════════════════════════════════════════

_MAX_BODY_BYTES = 64 * 1024

_EXCERPT_MAX = 512        # 第 1 步：evidence[].excerpt 截断
_TEXT_MAX = 256           # 第 3 步：detail / hint 截断


def _body_bytes(body: dict) -> int:
    """按 UTF-8 正文估算报文体积（与平台校验口径一致）"""
    try:
        return len(json.dumps(body, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    except (TypeError, ValueError):
        return 0


def _items_of(body: dict):
    """遍历所有检查项（分类级降级项也在 items 里，故只需一层）"""
    for cat in body.get("categories") or []:
        if not isinstance(cat, dict):
            continue
        for it in cat.get("items") or []:
            if isinstance(it, dict):
                yield it


def _shrink_to_limit(body: dict) -> None:
    """超 64 KiB 时按协议顺序降级（就地修改）

    1. `evidence[].excerpt` 截断到 512 字符；
    2. 删除 `kind=log_tail` 的 `evidence[]`（保留 `kind=file`）；
    3. `detail` / `hint` 各截断到 256 字符。
    三步走完仍超限只记日志 —— 宁可让平台拒收（4xx 可重试可丢弃），也不能删项丢证据。
    """
    if _body_bytes(body) <= _MAX_BODY_BYTES:
        return

    for it in _items_of(body):
        for ev in it.get("evidence") or []:
            if isinstance(ev, dict) and isinstance(ev.get("excerpt"), str):
                ev["excerpt"] = ev["excerpt"][:_EXCERPT_MAX]
    if _body_bytes(body) <= _MAX_BODY_BYTES:
        return

    for it in _items_of(body):
        evs = it.get("evidence")
        if isinstance(evs, list):
            kept = [ev for ev in evs
                    if not (isinstance(ev, dict) and ev.get("kind") == "log_tail")]
            if kept:
                it["evidence"] = kept
            else:
                it.pop("evidence", None)
    if _body_bytes(body) <= _MAX_BODY_BYTES:
        return

    for it in _items_of(body):
        for field in ("detail", "hint"):
            val = it.get(field)
            if isinstance(val, str):
                it[field] = val[:_TEXT_MAX]
    if _body_bytes(body) > _MAX_BODY_BYTES:
        log("selfcheck_report", "WARN",
            f"自检报文降级后仍超 {_MAX_BODY_BYTES // 1024} KiB（{_body_bytes(body)} B），平台可能拒收")


# ══════════════════════════════════════════════════════════════
#  触发（平台 / 本地 / 开机）
# ══════════════════════════════════════════════════════════════

def trigger(source: str) -> str:
    """生成 `session`、后台跑一遍自检并上报；返回 `session`（MQTT 应答需同步回填）

    **异步**：自检数百毫秒到数秒，不能拖住调用方（MQTT 回调线程 / HTTP 请求线程）——
    调用方先拿到 `session` 同步应答，实际执行与上报在后台线程完成（协议 12 § 异步）。
    自检本身只读无副作用、整体永不失败，故上报**恒发一次**（协议 12 § 单项降级）。

    **一次只能一个自检进行中**：已在跑时抛 `SelfcheckBusy`（调用方回「请稍后重试」），
    不排队、不并发 —— 这里的预判是为了让平台侧立刻收到拒绝，线程内 `run_selfcheck`
    还有同一把锁兜住竞态。
    """
    from sbkit.web.selfcheck import busy_error, is_running

    if is_running():
        raise busy_error()

    session = new_session()
    threading.Thread(target=_run_and_enqueue, args=(session, source),
                     name="selfcheck-run", daemon=True).start()
    return session


def _run_and_enqueue(session: str, source: str) -> None:
    """后台执行自检并入队（`run_selfcheck()` 内部已保证永不抛异常）"""
    from sbkit.web.selfcheck import SelfcheckBusy, run_selfcheck
    try:
        result = run_selfcheck()
    except SelfcheckBusy as e:
        # 预判通过后、真正开跑前被别的入口抢到锁：不产出一份空结果去凑数
        log("selfcheck_report", "WARN", f"并发自检被跳过: {e}")
        return
    except Exception as e:            # 兜底：run_selfcheck 理论上不抛，防意外中断上报
        log("selfcheck_report", "ERROR", f"自检执行异常: {e}")
        result = {}
    enqueue(build_body(result, session, source), session)


def report_result(result: dict, source: str) -> str:
    """把**已跑完**的自检结果入队上报（本地界面已同步取过结果时用，避免重复采一次）

    返回本次 `session`。
    """
    session = new_session()
    enqueue(build_body(result, session, source), session)
    return session


async def boot_check(wait_s: float = 60.0, poll_s: float = 2.0) -> None:
    """开机自检（协议 10 § 触发时机 ③）：等车机程序就绪后跑一次并上报，`source=boot`

    后端启动瞬间 ROS 节点 / 话题尚未起来，立刻采会大面积「没有数据」，
    故先等 `ros_lifecycle.is_ros_healthy()`（最多 `wait_s` 秒）；超时照常执行 ——
    这样链路真起不来时也能留下一份「开机时车机程序不通」的诊断。
    """
    from sbkit.ros import ros_lifecycle     # 延迟导入：避免与 sbkit 初始化顺序耦合

    deadline = time.monotonic() + max(1.0, wait_s)
    while time.monotonic() < deadline:
        try:
            if ros_lifecycle.is_ros_healthy():
                break
        except Exception:
            pass
        await asyncio.sleep(poll_s)
    from sbkit.web.selfcheck import SelfcheckBusy
    try:
        trigger(SOURCE_BOOT)
    except SelfcheckBusy as e:
        # 开机自检要等 ROS 就绪（最长 60s），期间若平台已手动触发过一次，这次就跳过
        log("selfcheck_report", "WARN", f"开机自检跳过: {e}")


def enqueue(body: dict, session: str) -> None:
    """入队一份自检结果；平台按 `(device_no, session)` 去重，同 `session` 已在队列则跳过"""
    if _queue.enqueue(str(session or ""), body):
        log("selfcheck_report", "ENQUEUE", f"自检结果待上报 {session}")


def pending_count() -> int:
    """当前待上报份数（观测用）"""
    return _queue.count()


# ══════════════════════════════════════════════════════════════
#  发送
# ══════════════════════════════════════════════════════════════

def _post_report(body: dict, token: str):
    """POST 一份报文 → (HTTP 状态码, 响应 JSON 或 None)；连接 / 超时等异常抛 OSError"""
    connect_s = max(1, get_config_int("selfcheck_upload_timeout_connect_s", 5))
    read_s = max(1, get_config_int("selfcheck_upload_timeout_read_s", 15))
    return post_json(
        endpoint(_SELFCHECK_REPORT_PATH), body,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s, read_s=read_s,
    )


def _send_once() -> str:
    """发队首一份 → `sent` / `empty` / `no_token` / `retry` / `drop`"""
    item = _queue.peek()
    if item is None:
        return "empty"
    idem = item.get("idem")

    # **签到成功之前不存在上报**：未拿到令牌时一份都不发，结果留在队列里等补传
    token = current_token()
    if not token:
        return "no_token"

    _attempt.begin(idem)

    try:
        status, resp = _post_report(item["payload"], token)
    except OSError as e:
        log("selfcheck_report", "WARN", f"自检结果上报失败（网络异常）: {e}")
        return "retry"

    # 401 = 令牌已被后续签到轮换掉：先重新签到换一次再重发本份，**不计入** 4xx 次数；
    # 同一份只换一次 —— 换过仍 401 说明不是令牌过期，落回下面的 4xx 处置（协议 10 § 失败）
    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("selfcheck_report", "WARN", "上报令牌已失效，已重新签到换发，本份重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, resp):
            reason = response_message(resp, "响应非 JSON")
            log("selfcheck_report", "WARN", f"平台拒绝自检结果 {idem}: {reason}")
            return "retry"
        _pop_head(idem)
        log("selfcheck_report", "SENT", f"已上报自检结果 {idem}")
        return "sent"

    if is_permanent_client_error(status):
        max_retry = max(1, get_config_int("selfcheck_upload_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(max_retry)
        if exhausted:
            # 不可自愈的拒绝：达次数即丢弃本份，只记设备本地日志，不新增协议字段
            reason = response_message(resp)
            log("selfcheck_report", "ERROR",
                f"自检结果连续 {max_retry} 次被拒(HTTP {status} {reason})，丢弃 {idem}")
            _pop_head(idem)
            return "drop"
        log("selfcheck_report", "WARN", f"自检结果被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"

    # 429 / 5xx / 其余非 200：平台侧限流或故障，可自愈，无限重试
    log("selfcheck_report", "WARN", f"自检结果未受理(HTTP {status})，稍后重试")
    return "retry"


def _pop_head(idem) -> None:
    """出队首份（确认成功 / 达次数丢弃时调）；按 `idem` 认账，防并发重复弹出"""
    _queue.pop_if_head(idem)


# ══════════════════════════════════════════════════════════════
#  后台任务
# ══════════════════════════════════════════════════════════════

async def upload_loop():
    """自检结果上报后台任务：串行出队（单份在途），成功才出队，失败按退避重试"""
    if not http_ready():
        return

    interval = max(1, get_config_int("selfcheck_upload_interval", 10))
    backoff_init = max(1, get_config_int("selfcheck_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("selfcheck_upload_backoff_max_s", 300))

    log("selfcheck_report", "UPLOAD", f"自检结果上报已启动: {endpoint(_SELFCHECK_REPORT_PATH)}（间隔 {interval}s）")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        on_error=lambda exc: log(
            "selfcheck_report", "ERROR", f"自检结果上报任务异常: {exc}"
        ),
    )


__all__ = ["SOURCE_PLATFORM", "SOURCE_LOCAL", "SOURCE_BOOT",
           "new_session", "build_body", "trigger", "report_result", "boot_check",
           "enqueue", "pending_count", "upload_loop"]
