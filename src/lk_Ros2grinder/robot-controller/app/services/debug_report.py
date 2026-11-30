"""调试脚本结果 HTTP 上报：持久队列、串行发送、失败退避。"""

from __future__ import annotations

import os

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
from sbkit import get_config_int, log
from sbkit.ros.config import DATA_DIR, DEVICE_NO

_REPORT_PATH = "/api/RosDeviceDebug/report"
_QUEUE_FILE = os.path.join(DATA_DIR, "debug_report_queue.json")
_MAX = 200
_TTL_S = 7 * 24 * 3600

_queue = DurableJsonQueue(
    _QUEUE_FILE,
    name="调试结果上报",
    max_items=_MAX,
    ttl_seconds=_TTL_S,
    log_fn=lambda level, message: log("debug_report", level, message),
)
_attempt = UploadAttemptState()


def enqueue(body: dict, report_id: str) -> bool:
    if _queue.enqueue(str(report_id or ""), body):
        log("debug_report", "ENQUEUE", f"调试结果待上报 {report_id}")
        return True
    return False


def pending_count() -> int:
    return _queue.count()


def _post_report(body: dict, token: str):
    connect_s = max(1, get_config_int("debug_report_timeout_connect_s", 5))
    read_s = max(1, get_config_int("debug_report_timeout_read_s", 20))
    return post_json(
        endpoint(_REPORT_PATH),
        body,
        headers={"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO},
        connect_s=connect_s,
        read_s=read_s,
    )


def _send_once() -> str:
    item = _queue.peek()
    if item is None:
        return "empty"
    report_id = item.get("idem")
    token = current_token()
    if not token:
        return "no_token"
    _attempt.begin(report_id)
    try:
        status, resp = _post_report(item["payload"], token)
    except OSError as exc:
        log("debug_report", "WARN", f"调试结果上报网络异常 {report_id}: {exc}")
        return "retry"

    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("debug_report", "WARN", "调试结果上报令牌失效，已重新签到")
            return "retry"
    if status == 200:
        if not is_accepted_response(status, resp):
            log("debug_report", "WARN",
                f"平台拒绝调试结果 {report_id}: {response_message(resp, '响应非 JSON')}")
            return "retry"
        _queue.pop_if_head(report_id)
        log("debug_report", "SENT", f"已上报调试结果 {report_id}")
        return "sent"
    if is_permanent_client_error(status):
        maximum = max(1, get_config_int("debug_report_max_retry", 10))
        failures, exhausted = _attempt.record_rejection(maximum)
        if exhausted:
            _queue.pop_if_head(report_id)
            log("debug_report", "ERROR",
                f"调试结果连续 {maximum} 次被拒(HTTP {status})，丢弃 {report_id}")
            return "drop"
        log("debug_report", "WARN",
            f"调试结果被拒(HTTP {status})，第 {failures} 次重试")
        return "retry"
    return "retry"


async def upload_loop() -> None:
    if not http_ready():
        return
    interval = max(1, get_config_int("debug_report_interval", 10))
    initial = max(1, get_config_int("debug_report_backoff_initial_s", 5))
    maximum = max(initial, get_config_int("debug_report_backoff_max_s", 300))
    log("debug_report", "UPLOAD", f"调试结果上报已启动: {endpoint(_REPORT_PATH)}")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(initial, maximum),
        on_error=lambda exc: log(
            "debug_report", "ERROR", f"调试结果上报任务异常: {exc}"
        ),
    )


__all__ = ["enqueue", "pending_count", "upload_loop"]
