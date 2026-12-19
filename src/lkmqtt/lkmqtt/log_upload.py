"""日志文件 HTTP 批量上报（不走 MQTT，数据源 = 本地日志文件）。

行为：
  1. 上线时   —— 读「今天」的日志文件，取末尾 200 条（行），立即上报一次
  2. 定时发送 —— 每 10s 从上次游标位置增量读取新行，续传
  3. 通道     —— HTTP POST {platform_http_host}/api/RosDeviceLog/report

日志文件布局对齐 sb 项目 logging.py：LOG_DIR/YYYYMMDD/{filename}.log，每行一条。
游标 = 每个文件的已读行数，持久化到 data/log_upload_cursor.json，断点续传不重不漏。

依赖：仅标准库 + src.atomic_json + src.protocol。
"""
import json
import os
import threading
import time
import urllib.request
import urllib.error

from . import atomic_json
from . import protocol

# ---------- 配置（可用环境变量覆盖） ----------
PLATFORM_HTTP_HOST = os.environ.get("PLATFORM_HTTP_HOST", "")   # 平台 HTTPS 域名，留空关闭
_SIGN_PATH = "/api/RosDevice/sign"            # 签到端点（按需调整）
_LOG_REPORT_PATH = "/api/RosDeviceLog/report"  # 日志上报端点

# 日志目录（对齐 sb 项目：LOG_DIR/YYYYMMDD/{filename}.log）
LOG_DIR = os.environ.get(
    "ROBOT_LOG_DIR",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"),
)
# 要上报的日志文件名（默认全部 *.log；用逗号分隔可指定）
LOG_FILES = os.environ.get("LOG_REPORT_FILES", "")

_LOG_UPLOAD_INTERVAL = float(os.environ.get("LOG_UPLOAD_INTERVAL", "10"))   # 定时间隔 s
_LOG_BOOT_LINES = int(os.environ.get("LOG_BOOT_LINES", "200"))              # 上线发送最近 N 条
_LOG_BATCH = int(os.environ.get("LOG_UPLOAD_BATCH", "50"))                  # 定时单批条数
_SIGN_INTERVAL = float(os.environ.get("LOG_SIGN_INTERVAL", "60"))           # 签到检测 s
_CONNECT_TIMEOUT = 5
_READ_TIMEOUT = 15
_BACKOFF_MIN = 5.0
_BACKOFF_MAX = 300.0

# 游标文件：记录 {filename: 已读行数}
_CURSOR_FILE = os.environ.get(
    "LOG_CURSOR_FILE",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                 "data", "log_upload_cursor.json"),
)

# ---------- 全局状态 ----------
_lock = threading.Lock()
_token = None
_token_expire = 0.0
_cursors = {}      # {filename: 已读行数}
_running = False
_threads = []


def _http_ready() -> bool:
    return bool(PLATFORM_HTTP_HOST) and PLATFORM_HTTP_HOST.startswith("https://")


def _endpoint(path: str) -> str:
    return PLATFORM_HTTP_HOST.rstrip("/") + path


def _load_cursors():
    global _cursors
    data = atomic_json.atomic_read_json(_CURSOR_FILE, default=None)
    if isinstance(data, dict):
        _cursors = {k: int(v) for k, v in data.items()
                    if isinstance(v, (int, float))}


def _save_cursors():
    with _lock:
        atomic_json.atomic_write_json(_CURSOR_FILE, dict(_cursors))


# ---------- 日志文件定位 ----------
def _today_dir() -> str:
    return os.path.join(LOG_DIR, time.strftime("%Y%m%d"))


def _list_log_files() -> list:
    """列出要上报的日志文件绝对路径（今天的目录，平铺或按天目录都支持）。"""
    result = []
    want = [x.strip() for x in LOG_FILES.split(",") if x.strip()] if LOG_FILES else None

    # 今天的目录
    d = _today_dir()
    if os.path.isdir(d):
        for name in sorted(os.listdir(d)):
            if name.endswith(".log") and (want is None or name in want):
                result.append(os.path.join(d, name))
    # 平铺（LOG_DIR 直接放 .log）
    if os.path.isdir(LOG_DIR):
        for name in sorted(os.listdir(LOG_DIR)):
            if name.endswith(".log") and (want is None or name in want):
                p = os.path.join(LOG_DIR, name)
                if p not in result:
                    result.append(p)
    return result


def _read_lines(path: str, start_line: int = 0, max_lines: int = None) -> list:
    """从第 start_line 行（0 起）读取，最多 max_lines 行。"""
    if not os.path.isfile(path):
        return []
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except OSError:
        return []
    if start_line >= len(lines):
        return []
    lines = lines[start_line:]
    if max_lines is not None:
        lines = lines[:max_lines]
    return lines


def _read_tail(path: str, n: int) -> list:
    """读文件末尾 n 行。"""
    if not os.path.isfile(path):
        return []
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except OSError:
        return []
    return lines[-n:] if n > 0 else lines


# ---------- 签到 ----------
def _sign() -> bool:
    global _token, _token_expire
    payload = json.dumps({"device_no": protocol.DEVICE_NO}).encode("utf-8")
    req = urllib.request.Request(
        _endpoint(_SIGN_PATH), data=payload, method="POST",
        headers={"Content-Type": "application/json", "X-Device-No": protocol.DEVICE_NO},
    )
    try:
        with urllib.request.urlopen(req, timeout=_READ_TIMEOUT) as resp:
            body = json.loads(resp.read().decode("utf-8"))
        token = (body.get("token") or body.get("data", {}).get("token")
                 or body.get("access_token"))
        if not token:
            return False
        _token = token
        _token_expire = time.time() + (body.get("expires_in", 3600) or 3600)
        return True
    except Exception as e:
        print(f"[log_upload] 签到失败: {type(e).__name__}: {e}")
        return False


def _ensure_token() -> bool:
    if _token and time.time() < _token_expire - 60:
        return True
    return _sign()


# ---------- 上报 ----------
def _envelope(batch):
    return {
        "device_id": protocol.DEVICE_NO,
        "device_no": protocol.DEVICE_NO,
        "robot_name": os.environ.get("ROBOT_NAME", ""),
        "robot_type": os.environ.get("ROBOT_TYPE", ""),
        "app_version": os.environ.get("APP_VERSION", ""),
        "sent_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "count": len(batch),
        "logs": batch,
    }


def _post_report(payload: dict):
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        _endpoint(_LOG_REPORT_PATH), data=data, method="POST",
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {_token}",
            "X-Device-No": protocol.DEVICE_NO,
        },
    )
    with urllib.request.urlopen(req, timeout=_READ_TIMEOUT) as resp:
        return resp.status, resp.read().decode("utf-8", errors="replace")


def _post_batch(batch) -> str:
    """发送一批日志行，返回 'sent' / 'retry'。"""
    if not batch:
        return "empty"
    try:
        status, _body = _post_report(_envelope(batch))
    except urllib.error.HTTPError as e:
        status = e.code
    except Exception as e:
        print(f"[log_upload] 上报异常: {type(e).__name__}: {e}")
        return "retry"
    return "sent" if status == 200 else "retry"


# ---------- 上线发送：最近 200 条 ----------
def _boot_report():
    """上线时读今天日志文件的末尾 N 条，上报一次，并把游标推进到文件末尾。"""
    if not _http_ready() or not _ensure_token():
        print("[log_upload] 上线上报跳过（http 未就绪或无 token）")
        return
    files = _list_log_files()
    if not files:
        print("[log_upload] 无日志文件，跳过上线上报")
        return
    for path in files:
        name = os.path.basename(path)
        tail = _read_tail(path, _LOG_BOOT_LINES)
        if not tail:
            continue
        # 上报最近 200 条（一行一条，去换行）
        batch = [ln.rstrip("\n") for ln in tail]
        result = _post_batch(batch)
        if result == "sent":
            # 游标推进到文件末尾，避免定时阶段重复发这 200 条
            with _lock:
                _cursors[name] = _file_line_count(path)
            _save_cursors()
            print(f"[log_upload] 上线发送 {name} 最近 {len(batch)} 条 -> sent")
        else:
            print(f"[log_upload] 上线发送 {name} 失败，稍后定时重试")


def _file_line_count(path: str) -> int:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return sum(1 for _ in f)
    except OSError:
        return 0


# ---------- 定时增量发送 ----------
def _incremental_report():
    """定时从游标位置增量读取新行，续传。返回是否发了一批。"""
    if not _http_ready() or not _ensure_token():
        return False
    files = _list_log_files()
    sent_any = False
    for path in files:
        name = os.path.basename(path)
        with _lock:
            start = _cursors.get(name, 0)
        new_lines = _read_lines(path, start, _LOG_BATCH)
        if not new_lines:
            continue
        batch = [ln.rstrip("\n") for ln in new_lines]
        result = _post_batch(batch)
        if result == "sent":
            with _lock:
                _cursors[name] = start + len(batch)
            _save_cursors()
            print(f"[log_upload] 增量发送 {name} +{len(batch)} 条")
            sent_any = True
        else:
            # 失败不推进游标，下次重试
            break
    return sent_any


# ---------- 后台循环 ----------
def _sign_loop():
    while _running:
        try:
            if _http_ready() and not _token:
                _sign()
        except Exception as e:
            print(f"[log_upload] sign_loop 异常: {e}")
        time.sleep(_SIGN_INTERVAL)


def _upload_loop():
    backoff = _BACKOFF_MIN
    while _running:
        try:
            if not _http_ready():
                time.sleep(_LOG_UPLOAD_INTERVAL)
                continue
            sent = _incremental_report()
            if sent:
                backoff = _BACKOFF_MIN
                time.sleep(_LOG_UPLOAD_INTERVAL)
            else:
                time.sleep(backoff)
                backoff = min(backoff * 2, _BACKOFF_MAX)
        except Exception as e:
            print(f"[log_upload] upload_loop 异常: {e}")
            time.sleep(backoff)
            backoff = min(backoff * 2, _BACKOFF_MAX)


# ---------- 生命周期 ----------
def start_log_upload(boot_lines: int = None):
    """启动日志上报：先上线发最近 N 条，再起后台定时增量发送。幂等。

    boot_lines: 上线发送的最近条数，缺省用 LOG_BOOT_LINES（200）。
    """
    global _running, _threads, _LOG_BOOT_LINES
    if boot_lines is not None:
        _LOG_BOOT_LINES = int(boot_lines)
    with _lock:
        if _running:
            return
        _running = True
        _load_cursors()

    # 上线立即发最近 200 条（后台线程先跑，不阻塞调用方）
    threading.Thread(target=_boot_report, daemon=True, name="log-boot").start()

    _threads = [
        threading.Thread(target=_sign_loop, daemon=True, name="log-sign"),
        threading.Thread(target=_upload_loop, daemon=True, name="log-upload"),
    ]
    for t in _threads:
        t.start()
    print(f"[log_upload] 已启动 (host={PLATFORM_HTTP_HOST or '(关闭)'}, "
          f"log_dir={LOG_DIR}, 上线发最近 {_LOG_BOOT_LINES} 条)")


def stop_log_upload():
    global _running
    _running = False


__all__ = [
    "start_log_upload",
    "stop_log_upload",
    "_boot_report",
    "_incremental_report",
    "LOG_DIR",
]
