"""通用文件上传（协议 10 § 文件上传（通用））

平台需要分析设备侧的原始文件（作业过程记录、证据快照、故障包……），JSON 报文装不下，
故开一条**通用文件通道**：`POST /api/RosDeviceFile/upload`，用 `biz_type` 区分用途、
`ref_id` 关联业务对象（作业号 / 告警 id），设备侧统一走本模块的持久队列上传。

传输有两种形态，由平台决定，设备侧自动选择：

* **OSS 直传**（优先）—— 先向 `POST /api/RosDeviceFile/ticket` 取预签名地址，
  再把 gzip 正文 `PUT` 到平台现签的地址（阿里云 OSS / 同形态对象存储均可）。
  设备**不持 AK/SK**，签名全在地址里；平台可在票据里带 `complete_url`，设备直传成功后再
  回调一份 JSON 让平台确认入库。
* **平台代理** —— `multipart/form-data` 直接 POST 到 `RosDeviceFile/upload`。

票据端点回 `404/405/501`（平台尚未启用直传）时，本进程**永久回落代理**，不再反复探测；
票据回 `mode=proxy` 时只本条回落。直传地址只接受 **HTTPS**。

当前接入的用途（`biz_type`）：

* `job_log` —— 车机 `path_follower` 的 `job_*.jsonl`（plan / seg / track / pause / end，
  `track` 为 5 Hz 实走位姿）。作业结束时压缩入队，元信息写进任务上报的 `task.log_file`；
  平台按 `(device_no, biz_type, ref_id)` 与任务终态关联，**文件先到 / 后到均可**。

送达要求（必达）：入本地持久队列、退避重试、串行补传；成功或 4xx 达次数才出队。
体积上限在设备侧预检（原始 / gzip 双限），超限**跳过上传**而不是截断文件。
"""

import gzip
import hashlib
import os
import shutil
import time

from app.services.platform_http import endpoint, http_ready, post_json, post_multipart, put_bytes
from app.services.platform_sign import current_token, oss_profile, sign_token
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

# 端点路径（协议固定，接在 platform_http_host 之后）
_UPLOAD_PATH = "/api/RosDeviceFile/upload"
_TICKET_PATH = "/api/RosDeviceFile/ticket"

_PENDING_DIR = os.path.join(DATA_DIR, "file_upload_pending")
_QUEUE_FILE = os.path.join(DATA_DIR, "file_upload_queue.json")

BIZ_JOB_LOG = "job_log"

_MAX = 200                       # 队列上限（作业一天数条，够覆盖多日未上报）
_TTL_S = 7 * 24 * 3600           # 有效期：超期不再补传（原文件仍按保留期留在本机）

_QUEUE = None

# 平台没有票据端点（404/405/501），或签到时明确关闭了直传 → 本进程不再探测，全部走代理
_proxy_only = False


def _queue() -> DurableJsonQueue:
    """延迟建队列：`DATA_DIR` 在部分启动路径（单测 / 工具脚本）可能尚未就绪"""
    global _QUEUE
    if _QUEUE is None:
        _QUEUE = DurableJsonQueue(
            _QUEUE_FILE,
            name="文件上传",
            max_items=_MAX,
            ttl_seconds=_TTL_S,
            log_fn=lambda level, message: log("file_upload", level, message),
        )
    return _QUEUE


_attempt = UploadAttemptState()


def _limits() -> tuple:
    raw = max(1, get_config_int("file_upload_max_raw_mb", 128)) * 1024 * 1024
    gz = max(1, get_config_int("file_upload_max_gzip_mb", 16)) * 1024 * 1024
    # 平台若随签到下发了单文件上限（原始字节），与本地配置取较小值 —— 超了直接跳过，
    # 不把注定被拒的文件传上去（协议 10 § 签到换令牌 data.oss.max_file_bytes）
    cap = int(oss_profile().get("max_file_bytes") or 0)
    if cap > 0:
        raw = min(raw, cap)
    return raw, gz


def _safe_id(value: str) -> str:
    """业务 id → 文件名安全串（作业号形如 J20261020…，这里仍兜一层）"""
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in str(value or ""))


def _digest(path: str, limit: int) -> tuple:
    """单遍读取：`(sha256 hex, 原始字节数, 行数)`；超过 [limit] 抛 ValueError"""
    h = hashlib.sha256()
    size = 0
    lines = 0
    with open(path, "rb") as f:
        while True:
            chunk = f.read(1024 * 1024)
            if not chunk:
                break
            size += len(chunk)
            if size > limit:
                raise ValueError(f"文件超过 {limit // (1024 * 1024)}MB 上限")
            h.update(chunk)
            lines += chunk.count(b"\n")
    return h.hexdigest(), size, lines


def enqueue(biz_type: str, ref_id: str, src_path: str, extra: dict = None) -> dict:
    """把一份文件压入上传队列 → 元信息（失败返回 `{}`）

    只做本地准备（sha256 / 行数 / gzip），**不发网络**。gzip 级别取 1：文本文件已能压到约
    1/8，而 CPU 开销只有 6 级的零头 —— 作业日志在「作业结束」响应链路上同步调用本函数，
    压缩耗时直接体现为 App 的结束 / 急停响应延迟。

    [extra] 为随文件一起上报的附加字段（如作业日志的 `started_at` / `ended_at`）。
    """
    if not biz_type or not ref_id or not src_path or not os.path.isfile(src_path):
        return {}
    raw_limit, gz_limit = _limits()
    name = os.path.basename(src_path)
    try:
        digest, raw_bytes, lines = _digest(src_path, raw_limit)
    except (OSError, ValueError) as e:
        log("file_upload", "WARN", f"文件不可用，跳过上传 {biz_type}/{ref_id} {name}: {e}")
        return {}

    os.makedirs(_PENDING_DIR, exist_ok=True)
    # 文件名带 sha 前缀：同一业务对象重传不同内容时互不覆盖（平台侧按幂等键覆盖）
    gz_path = os.path.join(
        _PENDING_DIR,
        f"{_safe_id(biz_type)}_{_safe_id(ref_id)}_{digest[:12]}.gz",
    )
    try:
        with open(src_path, "rb") as fin, gzip.open(gz_path, "wb", compresslevel=1) as fout:
            shutil.copyfileobj(fin, fout, 1024 * 1024)
        gz_bytes = os.path.getsize(gz_path)
    except OSError as e:
        log("file_upload", "WARN", f"压缩失败，跳过上传 {biz_type}/{ref_id} {name}: {e}")
        return {}
    if gz_bytes > gz_limit:
        try:
            os.remove(gz_path)
        except OSError:
            pass
        log("file_upload", "WARN",
            f"压缩后 {gz_bytes // 1024}KB 超过上限，跳过上传 {biz_type}/{ref_id} {name}")
        return {}

    meta = {
        "biz_type": biz_type,
        "ref_id": str(ref_id),
        "name": name,
        "encoding": "gzip",
        "bytes": raw_bytes,
        "gzip_bytes": gz_bytes,
        "lines": lines,
        "sha256": digest,
    }
    # 先赋给局部变量再遍历：Cython 3.3 在 annotation_typing=False 下对
    # `for k, v in (extra or {}).items()` 会在 infer_type 里崩（arg_types = [arg.infer_type...
    # → TypeError: 'NoneType' object is not iterable），预处理阶段直接编译失败。
    extra = extra or {}
    for key, value in extra.items():
        meta[key] = value

    idem = f"{biz_type}:{ref_id}:{digest[:16]}"
    _queue().enqueue(idem, {"meta": meta, "path": gz_path})
    log("file_upload", "ENQUEUE",
        f"待上传 {biz_type}/{ref_id}（{name} {raw_bytes // 1024}KB / {lines} 行 → "
        f"{gz_bytes // 1024}KB）")
    return meta


def enqueue_job_log(task_id: str, src_path: str, started_at: str = "", ended_at: str = "") -> dict:
    """作业过程记录（`job_*.jsonl`）入队 → 任务上报 `task.log_file` 的元信息"""
    return enqueue(BIZ_JOB_LOG, task_id, src_path,
                   extra={"started_at": started_at or "", "ended_at": ended_at or ""})


def _item_path(item: dict) -> str:
    """队列条目里的本地 gzip 路径（路径与元信息一起放在 payload 里）"""
    return str((item.get("payload") or {}).get("path") or "")


def _drop_file(item: dict) -> None:
    try:
        os.remove(_item_path(item))
    except OSError:
        pass


def _prune_pending() -> None:
    """清理超过队列有效期仍未上传的 gzip 副本（队列条目已被 TTL 清掉，文件不能一直留着）"""
    cutoff = _TTL_S + 24 * 3600
    try:
        names = os.listdir(_PENDING_DIR)
    except OSError:
        return
    now = time.time()
    for name in names:
        path = os.path.join(_PENDING_DIR, name)
        try:
            if now - os.path.getmtime(path) > cutoff:
                os.remove(path)
        except OSError:
            pass


def pending_count() -> int:
    """当前待上传份数（观测用）"""
    return _queue().count()


def _timeouts() -> tuple:
    connect_s = max(1, get_config_int("file_upload_timeout_connect_s", 5))
    read_s = max(10, get_config_int("file_upload_timeout_read_s", 120))
    return connect_s, read_s


def _auth_headers(token: str) -> dict:
    return {"Authorization": f"Bearer {token}", "X-Device-No": DEVICE_NO}


def _meta_payload(meta: dict) -> dict:
    """票据 / 完成确认共用的 JSON 字段（与 multipart 表单同口径，数值保持数值）"""
    payload = {
        "device_no": DEVICE_NO,
        "biz_type": str(meta.get("biz_type") or ""),
        "ref_id": str(meta.get("ref_id") or ""),
        "name": str(meta.get("name") or ""),
        "encoding": "gzip",
        "bytes": int(meta.get("bytes") or 0),
        "gzip_bytes": int(meta.get("gzip_bytes") or 0),
        "lines": int(meta.get("lines") or 0),
        "sha256": str(meta.get("sha256") or ""),
    }
    for key in ("started_at", "ended_at"):
        if meta.get(key):
            payload[key] = str(meta[key])
    return payload


def _reject(item: dict, idem: str, status: int, resp) -> str:
    """永久 4xx 计次；达上限出队放弃"""
    max_retry = max(1, get_config_int("file_upload_max_retry", 10))
    failures, exhausted = _attempt.record_rejection(max_retry)
    if exhausted:
        reason = response_message(resp)
        log("file_upload", "ERROR",
            f"连续 {max_retry} 次被拒(HTTP {status} {reason})，放弃 {idem}")
        _queue().pop_if_head(idem)
        _drop_file(item)
        return "drop"
    log("file_upload", "WARN", f"被拒(HTTP {status})，第 {failures} 次重试")
    return "retry"


def _resign(what: str) -> bool:
    """401 后换令牌（同一在途条目只允许一次）→ 是否已换到新令牌"""
    if not _attempt.claim_resign():
        return False
    if not sign_token(force=True):
        return False
    log("file_upload", "WARN", f"{what}令牌已失效，已重新签到换发，本条重发")
    return True


def _parse_ticket(resp) -> tuple:
    """票据响应 → `(mode, upload)`

    `mode`：`oss`（upload 为直传参数）/ `proxy`（改用 multipart）/ `bad`（票据不完整）。
    """
    data = resp.get("data") if isinstance(resp.get("data"), dict) else resp
    mode = str(data.get("mode") or "proxy").strip().lower()
    if mode != "oss":
        return "proxy", None
    upload = data.get("upload") if isinstance(data.get("upload"), dict) else {}
    url = str(upload.get("url") or "").strip()
    method = str(upload.get("method") or "PUT").strip().upper()
    if not url or method != "PUT":
        log("file_upload", "WARN", f"上传票据缺地址或方法不支持（{method or '-'}）")
        return "bad", None
    if not url.lower().startswith("https://"):
        # 不把带签名的地址整条打进日志
        log("file_upload", "ERROR", "上传票据不是 HTTPS，拒绝直传")
        return "bad", None
    headers = {str(k): str(v) for k, v in (upload.get("headers") or {}).items()}
    complete_url = str(upload.get("complete_url") or data.get("complete_url") or "").strip()
    if complete_url.startswith("/"):
        complete_url = endpoint(complete_url)
    if complete_url and not complete_url.lower().startswith("https://"):
        complete_url = ""
    return "oss", {"url": url, "headers": headers, "complete_url": complete_url}


def _try_oss(item: dict, meta: dict, token: str) -> str:
    """取票 + 直传 → `sent` / `retry` / `drop` / `proxy` / `unsupported`"""
    idem = str(item.get("idem") or "")
    connect_s, read_s = _timeouts()

    try:
        status, resp = post_json(endpoint(_TICKET_PATH), _meta_payload(meta),
                                 headers=_auth_headers(token),
                                 connect_s=connect_s, read_s=read_s)
    except OSError as e:
        log("file_upload", "WARN", f"申请上传票据失败（网络异常）: {e}")
        return "retry"

    if status in (404, 405, 501):
        return "unsupported"
    if status == 401:
        if _resign("上传票据"):
            return "retry"
        return _reject(item, idem, status, resp)
    if not is_accepted_response(status, resp):
        log("file_upload", "WARN", f"申请上传票据未受理(HTTP {status})，稍后重试")
        return "retry"

    mode, upload = _parse_ticket(resp)
    if mode == "proxy":
        return "proxy"
    if mode != "oss":
        return "retry"

    with open(_item_path(item), "rb") as f:
        content = f.read()
    try:
        put_status, _ = put_bytes(upload["url"], content, headers=upload["headers"],
                                  connect_s=connect_s, read_s=read_s)
    except OSError as e:
        log("file_upload", "WARN", f"直传失败（网络异常）: {e}")
        return "retry"

    if put_status in (401, 403):
        # 预签名过期 / 被拒：下一轮重新取票即可（与令牌无关）
        log("file_upload", "WARN", f"直传被拒(HTTP {put_status})，重新取票后重试")
        return "retry"
    if put_status not in (200, 201, 204):
        log("file_upload", "WARN", f"直传失败(HTTP {put_status})，稍后重试")
        return "retry"

    if upload["complete_url"]:
        try:
            c_status, c_resp = post_json(upload["complete_url"], _meta_payload(meta),
                                         headers=_auth_headers(token),
                                         connect_s=connect_s, read_s=read_s)
        except OSError as e:
            log("file_upload", "WARN", f"直传完成确认失败（网络异常）: {e}")
            return "retry"
        if c_status == 401:
            if _resign("完成确认"):
                return "retry"
            return _reject(item, idem, c_status, c_resp)
        if not is_accepted_response(c_status, c_resp):
            log("file_upload", "WARN", f"直传完成确认未受理(HTTP {c_status})，稍后重试")
            return "retry"

    _queue().pop_if_head(idem)
    _drop_file(item)
    log("file_upload", "SENT", f"已直传 {idem}")
    return "sent"


def _post(item: dict, token: str):
    meta = item.get("payload", {}).get("meta") or {}
    path = _item_path(item)
    with open(path, "rb") as f:
        content = f.read()
    fields = {
        "biz_type": str(meta.get("biz_type") or ""),
        "ref_id": str(meta.get("ref_id") or ""),
        "device_no": DEVICE_NO,
        "name": str(meta.get("name") or os.path.basename(path)),
        "encoding": "gzip",
        "bytes": str(meta.get("bytes") or 0),
        "lines": str(meta.get("lines") or 0),
        "sha256": str(meta.get("sha256") or ""),
    }
    for key in ("started_at", "ended_at"):
        if meta.get(key):
            fields[key] = str(meta[key])
    connect_s, read_s = _timeouts()
    return post_multipart(
        endpoint(_UPLOAD_PATH), fields,
        file_field="file", filename=str(meta.get("name") or "file") + ".gz",
        content=content,
        headers=_auth_headers(token),
        connect_s=connect_s, read_s=read_s,
    )


def _send_proxy(item: dict, idem: str, token: str) -> str:
    """平台代理上传（multipart）→ `sent` / `retry` / `drop`"""
    try:
        status, resp = _post(item, token)
    except OSError as e:
        log("file_upload", "WARN", f"上传失败（网络异常）: {e}")
        return "retry"

    if status == 401 and _attempt.claim_resign():
        if sign_token(force=True):
            log("file_upload", "WARN", "上传令牌已失效，已重新签到换发，本条重发")
            return "retry"

    if status == 200:
        if not is_accepted_response(status, resp):
            reason = response_message(resp, "响应非 JSON")
            log("file_upload", "WARN", f"平台拒绝 {idem}: {reason}")
            return "retry"
        _queue().pop_if_head(idem)
        _drop_file(item)
        log("file_upload", "SENT", f"已上传 {idem}")
        return "sent"

    if is_permanent_client_error(status):
        return _reject(item, idem, status, resp)

    log("file_upload", "WARN", f"未受理(HTTP {status})，稍后重试")
    return "retry"


def _send_once() -> str:
    """发队首一份 → `sent` / `empty` / `no_token` / `retry` / `drop`"""
    global _proxy_only

    item = _queue().peek()
    if item is None:
        return "empty"
    idem = str(item.get("idem") or "")

    # 本地副本丢了（被清理 / 落盘失败）：重试也没有内容可发，直接出队
    if not os.path.isfile(_item_path(item)):
        log("file_upload", "WARN", f"本地副本不存在，放弃 {idem}")
        _queue().pop_if_head(idem)
        return "drop"

    token = current_token()
    if not token:
        return "no_token"

    _attempt.begin(idem)
    meta = item.get("payload", {}).get("meta") or {}

    if not _proxy_only:
        # 签到已下发对象存储配置时，听平台的：关了直传 / 模式不支持就不要再探票据
        profile = oss_profile()
        if profile and not profile.get("enabled"):
            _proxy_only = True
            log("file_upload", "INFO", "签到时平台未启用文件直传，改走平台代理上传")
        elif profile and str(profile.get("mode") or "ticket") != "ticket":
            _proxy_only = True
            log("file_upload", "WARN",
                f"平台下发直传模式 {profile.get('mode')}，设备仅支持 ticket，改走平台代理上传")

    if not _proxy_only:
        outcome = _try_oss(item, meta, token)
        if outcome == "unsupported":
            _proxy_only = True
            log("file_upload", "INFO", "平台未提供上传票据端点(HTTP 404)，改走平台代理上传")
        elif outcome in ("sent", "retry", "drop"):
            return outcome
        # "proxy" —— 平台指定本条走代理

    return _send_proxy(item, idem, token)


async def upload_loop():
    """文件上传后台任务：串行出队（单条在途），成功才出队，失败按退避重试"""
    if not http_ready():
        return

    interval = max(1, get_config_int("file_upload_interval", 10))
    backoff_init = max(1, get_config_int("file_upload_backoff_initial_s", 5))
    backoff_max = max(backoff_init, get_config_int("file_upload_backoff_max_s", 300))

    os.makedirs(_PENDING_DIR, exist_ok=True)
    _prune_pending()
    log("file_upload", "UPLOAD", f"文件上传已启动: {endpoint(_UPLOAD_PATH)}")
    await retry_upload_loop(
        execute=_send_once,
        interval_seconds=interval,
        backoff=ExponentialBackoff(backoff_init, backoff_max),
        on_error=lambda exc: log("file_upload", "ERROR", f"文件上传任务异常: {exc}"),
    )


__all__ = ["BIZ_JOB_LOG", "enqueue", "enqueue_job_log", "pending_count", "upload_loop"]
