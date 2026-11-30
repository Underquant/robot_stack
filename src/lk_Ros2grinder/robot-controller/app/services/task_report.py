"""任务上报（HTTP）— 开始 best-effort、结束必达（协议 10 § 任务上报）

每个任务**分两次上报**（同一路径 `/api/RosDeviceTask/report`）：

| 时机 | 内容 | 送达要求 |
|---|---|---|
| 任务开始（进入执行） | `task`（`status=running`）+ `steps` + `logs=[]` | **best-effort**：发一次即结束，失败**不重试、不入队** |
| 任务结束（终态） | `task`（终态）+ `steps` + `logs`（全量） | **必达**：落本地持久队列、退避重试、按序补传 |

原 MQTT 上行 `type=taskResult` **已下线**，本模块取代它。

本模块只负责**传输与队列**，报文体由调用方（`sbRosMqtt.src.p21_task_result`）组装：

- `build_body(task, steps, logs)`：补公共信封（`device_id` / `device_no` / `robot_name` /
  `robot_type` / `sent_at`）**并补齐明细 / 日志的恒空可选键**（`steps[].abnormal` /
  `steps[].evidence` = `[]`、`logs[].media_url` = `null`，协议 10 § 明细块 steps / 日志块 logs）
  → 可直接发的报文体；
- `send_start(body)`：开始上报，后台线程发一次，不重试不入队；
- `enqueue(body, task_id)`：结束上报入队（幂等键 `(device_no, task_id, part)`，本机不分片故 `part` 省略）；
- `upload_loop()`：后台串行出队上报（**单条在途**），成功才出队。

队列只承载结束上报：上限 **1000** 条（溢出**丢最旧**）、有效期 **24h**、按终态产生顺序补传
（协议 10 § 离线队列）。落盘 `data/task_report_queue.json`，进程重启不丢。

端点只配 `platform_http_host`（路径由协议固定）；令牌与日志 / 参数上报**同一份**（platform_sign）。
"""

import os
import threading

from app.services.platform_http import endpoint, http_ready, post_json
from app.services.platform_sign import current_token, sign_token
from sbkit.common.resilience.async_worker import retry_upload_loop
from sbkit.common.resilience.backoff import ExponentialBackoff
from sbkit.common.runtime.durable_json_queue import DurableJsonQueue
from app.utils.platform_context import current_robot_name
from sbkit.common.io.upload import (
    UploadAttemptState,
    is_accepted_response,
    is_permanent_client_error,
    response_message,
)
from sbkit import get_config_int, log, fmt_datetime
from sbkit.ros import config as ros_config
from sbkit.ros.config import DATA_DIR, DEVICE_NO

# 上报端点路径（由协议固定，接在 platform_http_host 之后）
_TASK_REPORT_PATH = "/api/RosDeviceTask/report"

_QUEUE_FILE = os.path.join(DATA_DIR, "task_report_queue.json")

_MAX = 1000                      # 队列上限（协议 10 § 离线队列：溢出丢最旧）
_TTL_S = 24 * 3600               # 有效期（同上：终态产生后 24h 未报成功即丢弃）

_queue = DurableJsonQueue(
    _QUEUE_FILE,
    name="任务上报",
    max_items=_MAX,
    ttl_seconds=_TTL_S,
    log_fn=lambda level, message: log("task_report", level, message),
)

# 队首那条被 4xx 拒的次数（换条即清零）及唯一一次 401 重签机会
_attempt = UploadAttemptState()


# ══════════════════════════════════════════════════════════════
#  报文体（公共信封 + 三个块）
# ══════════════════════════════════════════════════════════════

def _fill_steps(steps: list) -> list:
    """逐行补齐协议承诺「无则 `[]`」的两个可选键（协议 10 § 明细块 steps）

    `abnormal`（该行异常清单）与 `evidence`（该行证据文件）本机一律不产出内容，
    但协议把「无内容」写成**空数组 `[]`** 而非省略 —— 这里统一补上，免得平台侧
    要对「键不存在」与「空数组」两种形态各写一遍。

    返回**新行**而非就地改：调用方（`p21_task_result`）传进来的是作业会话里的行对象，
    会话还要落盘 `task_session.json`，不该被报文体形态（空数组 / null）污染。
    """
    return [dict(row,
                 abnormal=row.get("abnormal") or [],
                 evidence=row.get("evidence") or [])
            for row in steps]


def _fill_logs(logs: list) -> list:
    """逐行补 `media_url`（协议 10 § 日志块 logs：通道未开通时**恒为 `null`**）"""
    return [dict(row, media_url=row.get("media_url")) for row in logs]


def build_body(task: dict, steps: list, logs: list) -> dict:
    """三个块 + 公共信封 → 报文体（协议 10 § 请求）

    `device_no` / `robot_name` / `robot_type` 一律**现读**：机型与编号可经 `configWrite`
    热改，冻结成导入期的值会让换号 / 换机型后的上报仍带旧值。
    本机不分片（明细与日志规模远低于 128 KiB），`part` / `parts` 省略。

    明细 / 日志行在这里统一补齐协议承诺恒空的键（见 `_fill_steps` / `_fill_logs`）——
    放在这个唯一出口，调用方（`_start_body` / `_finish_body`）不必各自记得写。
    """
    return {
        "device_id": DEVICE_NO,
        "device_no": DEVICE_NO,
        "robot_name": current_robot_name(),
        "robot_type": ros_config.ROBOT_TYPE,
        "sent_at": fmt_datetime(),
        "task": task,
        "steps": _fill_steps(steps),
        "logs": _fill_logs(logs),
    }


def enqueue(body: dict, idem: str) -> None:
    """结束上报入队；同幂等键已在队列中则跳过（平台按 `(device_no, task_id, part)` 去重）"""
    if _queue.enqueue(str(idem or ""), body):
        log("task_report", "ENQUEUE", f"任务终态待上报 {idem}")


def pending_count() -> int:
    """当前待上报条数（观测用）"""
    return _queue.count()


# ══════════════════════════════════════════════════════════════
#  发送
# ══════════════════════════════════════════════════════════════

def _post_report(body: dict, token: str):
    """POST 一份报文 → (HTTP 状态码, 响应 JSON 或 None)；连接 / 超时等异常抛 OSError"""
    connect_s = max(1, get_config_int("task_upload_timeout_connect_s", 5))
    read_s = max(1, get_config_int("task_upload_timeout_read_s", 15))
    return post_json(
        endpoint(_TASK_REPORT_PATH), body,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s, read_s=read_s,
    )


def send_start(body: dict) -> None:
    """开始上报（best-effort）：后台线程发一次即结束

    无论响应是什么都**不重试、不入离线队列**（协议 10 § 任务上报）—— 结束上报会带全量
    `task` + `steps` 覆盖补齐，开始上报丢了不影响最终结果。用后台线程是因为调用方
    （MQTT 指令处理）在同步链路上，不能被一次 HTTPS 往返拖住。
    """
    if not isinstance(body, dict):
        return
    threading.Thread(target=_post_start, args=(body,), name="task-start-report", daemon=True).start()


def _post_start(body: dict) -> None:
    token = current_token()
    if not token:
        return   # 未签到 = 本能力未就绪，不值得记日志（结束上报那次会走队列）
    try:
        status, resp = _post_report(body, token)
    except OSError as e:
        log("task_report", "WARN", f"任务开始上报失败（best-effort，不重试）: {e}")
        return
    if status != 200 or not (isinstance(resp, dict) and resp.get("success")):
        reason = resp.get("message") if isinstance(resp, dict) else "响应非 JSON"
        log("task_report", "WARN", f"任务开始上报未被受理(HTTP {status} {reason})，按 best-effort 放弃")


def _send_once() -> str:
    """发队首一条 → `sent` / `empty` / `no_token` / `retry` / `drop`"""
    item = _queue.peek()
    if item is None:
        return "empty"
    idem = item.get("idem")

    # **签到成功之前不存在上报**：未拿到令牌时一条都不发，终态留在队列里等补传
    token = current_token()
    if not token:
        return "no_token"

    _attempt.begin(idem)

    try:
        status, resp = _post_report(item["payload"], token)
    except OSError as e:
        log("task_report", "WARN", f"任务终态上报失败（网络异常）: {e}")
        return "retry"

    # 401 = 令牌已被后续签到轮换掉：先重新签到换一次再重发本条，**不计入** 4xx 次数；
    # 同一条只换一次 —— 换过仍 401 说明不是令牌过期，落回下面的 4xx 处置
    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("task_report", "WARN", "上报令牌已失效，已重新签到换发，本条重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, resp):
            reason = response_message(resp, "响应非 JSON")
            log("task_report", "WARN", f"平台拒绝任务终态 {idem}: {reason}")
            return "retry"
        _pop_head(idem)
        log("task_report", "SENT", f"已上报任务终态 {idem}")
        return "sent"

    if is_permanent_client_error(status):
        max_retry = max(1, get_config_int("task_upload_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(max_retry)
        if exhausted:
            # 不可自愈的拒绝：达次数即丢弃本条，只记设备本地日志，不新增协议字段
            reason = response_message(resp)
            log("task_report", "ERROR",
                f"任务终态连续 {max_retry} 次被拒(HTTP {status} {reason})，丢弃 {idem}")
            _pop_head(idem)
            return "drop"
        log("task_report", "WARN", f"任务终态被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"

    # 429 / 5xx / 其余非 200：平台侧限流或故障，可自愈，无限重试
    log("task_report", "WARN", f"任务终态未受理(HTTP {status})，稍后重试")
    return "retry"


def _pop_head(idem) -> None:
    """出队首条（确认成功 / 达次数丢弃时调）；按 `idem` 认账，防并发重复弹出"""
    _queue.pop_if_head(idem)


# ══════════════════════════════════════════════════════════════
#  后台任务
# ══════════════════════════════════════════════════════════════

async def upload_loop():
    """任务终态上报后台任务：串行出队（单条在途），成功才出队，失败按退避重试"""
    if not http_ready():
        return

    interval = max(1, get_config_int("task_upload_interval", 10))
    backoff_init = max(1, get_config_int("task_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("task_upload_backoff_max_s", 300))

    log("task_report", "UPLOAD", f"任务上报已启动: {endpoint(_TASK_REPORT_PATH)}（间隔 {interval}s）")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        on_error=lambda exc: log(
            "task_report", "ERROR", f"任务上报任务异常: {exc}"
        ),
    )


__all__ = ["build_body", "send_start", "enqueue", "pending_count", "upload_loop"]
