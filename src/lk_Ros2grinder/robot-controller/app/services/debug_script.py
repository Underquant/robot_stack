"""受控调试脚本执行器。

MQTT 只能引用随包分发的 manifest 中登记的脚本 ID，不接受脚本正文、任意命令
或自由参数。执行结果交给 debug_report 的持久队列通过 HTTP 上报。
"""

from __future__ import annotations

import json
import hashlib
import hmac
import os
import platform
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from datetime import datetime
from pathlib import Path
from typing import Any

from sbkit import get_config, get_config_bool, get_config_int, log
from sbkit.ros import APP_VERSION, DEVICE_ID, DEVICE_NO
from sbkit.ros import config as ros_config

_PROJECT_ROOT = Path(__file__).resolve().parents[2]
_DEFAULT_SCRIPT_DIR = _PROJECT_ROOT / "deploy" / "debug_scripts"
_MANIFEST_NAME = "manifest.json"
_INTERPRETERS = {"bash": "/bin/bash", "python": sys.executable}
_DEFAULT_TIMEOUT_S = 60
_MAX_TIMEOUT_S = 300
_DEFAULT_OUTPUT_KB = 48
_MAX_OUTPUT_KB = 96

_run_lock = threading.Lock()
_busy = False
_current: dict[str, str] = {}
_last_report_id = ""
_seen_nonces: dict[str, float] = {}
_nonce_lock = threading.Lock()

_SECRET_PATTERNS = (
    (re.compile(r"(?im)^(\s*(?:platform_mqtt_pass|platform_device_secret|"
                r"platform_log_token|ARM_SERVER_TOKEN)\s*:\s*).*$"),
     r"\1***"),
    (re.compile(r"(?i)(Authorization\s*:\s*Bearer\s+)\S+"), r"\1***"),
    (re.compile(r"(?i)((?:password|passwd|token|secret)\s*[=:]\s*)\S+"), r"\1***"),
)


def enabled() -> bool:
    return get_config_bool("debug_script_enabled", True)


def custom_enabled() -> bool:
    return enabled() and get_config_bool("debug_script_custom_enabled", False)


def _custom_secret() -> str:
    return str(get_config(
        "debug_script_custom_secret", "",
        env_var="ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET",
    ) or "").strip()


def verify_custom_request(
    *,
    script_type: str,
    content: str,
    timestamp: Any,
    nonce: str,
    signature: str,
) -> tuple[bool, str]:
    """校验自定义脚本的 HMAC、时间窗和 nonce 防重放。"""

    if not custom_enabled():
        return False, "自定义调试脚本未启用"
    secret = _custom_secret()
    if not secret:
        return False, "设备未配置自定义调试脚本密钥"
    if script_type not in ("bash", "python"):
        return False, "script_type 只能是 bash 或 python"
    if not isinstance(content, str) or not content.strip():
        return False, "content 不能为空"
    max_bytes = max(4, get_config_int("debug_script_custom_max_script_kb", 64)) * 1024
    if len(content.encode("utf-8")) > max_bytes:
        return False, f"脚本正文超过 {max_bytes // 1024} KiB 上限"
    try:
        ts = int(timestamp)
    except (TypeError, ValueError):
        return False, "timestamp 必须是 Unix 秒"
    skew = max(30, get_config_int("debug_script_custom_timestamp_skew_s", 300))
    if abs(int(time.time()) - ts) > skew:
        return False, "timestamp 超出允许时间窗"
    nonce = str(nonce or "").strip()
    if not (8 <= len(nonce) <= 64):
        return False, "nonce 长度必须为 8~64"
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest()
    message = f"{script_type}\n{ts}\n{nonce}\n{digest}"
    expected = hmac.new(secret.encode(), message.encode(), hashlib.sha256).hexdigest()
    if not hmac.compare_digest(expected, str(signature or "").lower()):
        return False, "signature 校验失败"
    now = time.monotonic()
    with _nonce_lock:
        for old_nonce, seen_at in list(_seen_nonces.items()):
            if now - seen_at > skew + 60:
                _seen_nonces.pop(old_nonce, None)
        if nonce in _seen_nonces:
            return False, "nonce 已使用"
        _seen_nonces[nonce] = now
    return True, ""


def _script_dir() -> Path:
    override = os.environ.get("ROBOT_DEBUG_SCRIPT_DIR", "").strip()
    return Path(override).resolve() if override else _DEFAULT_SCRIPT_DIR


def _load_manifest() -> list[dict[str, Any]]:
    path = _script_dir() / _MANIFEST_NAME
    try:
        with path.open("r", encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, ValueError) as exc:
        log("debug_script", "ERROR", f"调试脚本清单不可用: {path}: {exc}")
        return []
    rows = data.get("scripts") if isinstance(data, dict) else None
    return [row for row in (rows or []) if isinstance(row, dict)]


def list_scripts() -> list[dict[str, Any]]:
    """返回可公开给平台的脚本元数据。"""

    result = []
    for row in _load_manifest():
        script_id = str(row.get("id") or "").strip()
        file_name = str(row.get("file") or "").strip()
        interpreter = str(row.get("interpreter") or "bash").strip().lower()
        if not script_id or not file_name or interpreter not in _INTERPRETERS:
            continue
        if not _resolve_script(row):
            continue
        result.append({
            "id": script_id,
            "description": str(row.get("description") or ""),
            "timeout_s": _timeout_of(row),
        })
    return result


def _resolve_script(row: dict[str, Any]) -> tuple[Path, str] | None:
    base = _script_dir()
    candidate = (base / str(row.get("file") or "")).resolve()
    try:
        candidate.relative_to(base)
    except ValueError:
        return None
    interpreter = str(row.get("interpreter") or "bash").lower()
    if interpreter not in _INTERPRETERS or not candidate.is_file():
        return None
    return candidate, interpreter


def _find_script(script_id: str) -> dict[str, Any] | None:
    key = str(script_id or "").strip()
    for row in _load_manifest():
        if str(row.get("id") or "").strip() == key:
            return row
    return None


def _timeout_of(row: dict[str, Any]) -> int:
    try:
        requested = int(row.get("timeout_s") or _DEFAULT_TIMEOUT_S)
    except (TypeError, ValueError):
        requested = _DEFAULT_TIMEOUT_S
    global_cap = max(1, get_config_int("debug_script_max_runtime_s", _MAX_TIMEOUT_S))
    return max(1, min(requested, global_cap, _MAX_TIMEOUT_S))


def _output_limit() -> int:
    kb = get_config_int("debug_script_max_output_kb", _DEFAULT_OUTPUT_KB)
    return max(4, min(int(kb), _MAX_OUTPUT_KB)) * 1024


def _sanitize(text: str) -> str:
    for pattern, replacement in _SECRET_PATTERNS:
        text = pattern.sub(replacement, text)
    return text


def _trim_output(raw: bytes, limit: int) -> tuple[str, bool]:
    truncated = len(raw) > limit
    data = raw[:limit]
    text = _sanitize(data.decode("utf-8", "replace"))
    if truncated:
        text += f"\n…（输出超过 {limit // 1024} KiB，已截断）"
    return text, truncated


def _new_report_id() -> str:
    return f"DBG{time.strftime('%Y%m%d%H%M%S')}{uuid.uuid4().hex[:8]}"


def status() -> dict[str, Any]:
    with _run_lock:
        busy = _busy
        current = dict(_current)
    return {
        "enabled": enabled(),
        "busy": busy,
        "current": current,
        "last_report_id": _last_report_id,
        "scripts": len(list_scripts()),
    }


def start_script(script_id: str, request_id: str = "") -> dict[str, Any]:
    """异步启动一个白名单脚本；返回受理信息或错误。"""

    global _busy, _current, _last_report_id
    if not enabled():
        return {"ok": False, "code": 4003, "message": "调试脚本功能已关闭"}

    row = _find_script(script_id)
    resolved = _resolve_script(row) if row else None
    if not row or not resolved:
        return {"ok": False, "code": 400, "message": f"未知或不可用的调试脚本: {script_id}"}

    with _run_lock:
        if _busy:
            return {"ok": False, "code": 4003, "message": "已有调试脚本正在执行"}
        _busy = True
        report_id = _new_report_id()
        _last_report_id = report_id
        _current = {
            "report_id": report_id,
            "script": str(row.get("id")),
            "request_id": str(request_id or ""),
        }

    thread = threading.Thread(
        target=_run_and_enqueue,
        args=(dict(row), report_id, str(request_id or "")),
        name=f"debug-script-{row.get('id')}",
        daemon=True,
    )
    thread.start()
    return {
        "ok": True,
        "report_id": report_id,
        "script": str(row.get("id")),
        "timeout_s": _timeout_of(row),
        "report_path": "/api/RosDeviceDebug/report",
    }


def start_custom_script(
    *,
    script_type: str,
    content: str,
    timeout_s: int,
    request_id: str = "",
) -> dict[str, Any]:
    """启动已通过 HMAC 校验的自定义脚本文本。"""

    global _busy, _current, _last_report_id
    if not custom_enabled():
        return {"ok": False, "code": 4003, "message": "自定义调试脚本未启用"}
    if not isinstance(content, str) or not content.strip():
        return {"ok": False, "code": 400, "message": "脚本正文不能为空"}
    with _run_lock:
        if _busy:
            return {"ok": False, "code": 4003, "message": "已有调试脚本正在执行"}
        _busy = True
        report_id = _new_report_id()
        _last_report_id = report_id
        _current = {
            "report_id": report_id,
            "script": "custom",
            "request_id": str(request_id or ""),
        }
    row = {
        "id": "custom",
        "description": "MQTT 自定义调试脚本",
        "interpreter": script_type,
        "timeout_s": max(1, int(timeout_s or 60)),
        "content": content,
    }
    threading.Thread(
        target=_run_and_enqueue,
        args=(row, report_id, str(request_id or "")),
        name="debug-script-custom",
        daemon=True,
    ).start()
    return {
        "ok": True,
        "report_id": report_id,
        "script": "custom",
        "timeout_s": _timeout_of(row),
        "report_path": "/api/RosDeviceDebug/report",
    }


def _run_and_enqueue(row: dict[str, Any], report_id: str, request_id: str) -> None:
    global _busy, _current
    try:
        report = execute_script(row, report_id=report_id, request_id=request_id)
        from app.services import debug_report
        debug_report.enqueue(report, report_id)
    except Exception as exc:
        log("debug_script", "ERROR", f"调试脚本执行异常 {report_id}: {type(exc).__name__}: {exc}")
    finally:
        with _run_lock:
            _busy = False
            _current = {}


def execute_script(
    row: dict[str, Any],
    *,
    report_id: str,
    request_id: str = "",
) -> dict[str, Any]:
    """同步执行已解析的 manifest 条目，返回完整 HTTP 报文。"""

    content = row.get("content")
    if isinstance(content, str):
        interpreter = str(row.get("interpreter") or "")
        if interpreter not in _INTERPRETERS:
            raise ValueError("不支持的自定义脚本类型")
        suffix = ".py" if interpreter == "python" else ".sh"
        fd, temp_path = tempfile.mkstemp(
            prefix=f"custom_{report_id}_{uuid.uuid4().hex[:8]}_",
            suffix=suffix,
        )
        path = Path(temp_path)
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            handle.write(content)
        try:
            os.chmod(path, 0o600)
        except OSError:
            pass
    else:
        resolved = _resolve_script(row)
        if not resolved:
            raise FileNotFoundError("调试脚本不存在或不在允许目录内")
        path, interpreter = resolved
    timeout_s = _timeout_of(row)
    limit = _output_limit()
    started_wall = datetime.now().astimezone()
    started = time.monotonic()
    timed_out = False
    stdout_raw = b""
    stderr_raw = b""
    exit_code = -1
    try:
        script_sha256 = hashlib.sha256(content.encode()).hexdigest() if isinstance(content, str) else ""
        process = subprocess.Popen(
            [_INTERPRETERS[interpreter], str(path)],
            cwd=str(_script_dir()),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
        try:
            stdout_raw, stderr_raw = process.communicate(timeout=timeout_s)
            exit_code = int(process.returncode)
        except subprocess.TimeoutExpired as exc:
            timed_out = True
            try:
                os.killpg(process.pid, 9)
            except OSError:
                process.kill()
            stdout_raw, stderr_raw = process.communicate()
            stdout_raw = (stdout_raw or b"") + (exc.stdout or b"")
            stderr_raw = (stderr_raw or b"") + (exc.stderr or b"")
    except OSError as exc:
        stderr_raw = f"调试脚本启动失败: {type(exc).__name__}: {exc}".encode()
    finally:
        if isinstance(content, str):
            try:
                path.unlink()
            except OSError:
                pass

    duration_ms = int((time.monotonic() - started) * 1000)
    stdout, out_truncated = _trim_output(stdout_raw or b"", limit)
    stderr, err_truncated = _trim_output(stderr_raw or b"", limit // 2)
    result_status = "timeout" if timed_out else ("success" if exit_code == 0 else "failed")
    return {
        "report_version": 1,
        "report_id": report_id,
        "mqtt_request_id": request_id,
        "script": str(row.get("id") or ""),
        "script_type": interpreter,
        "script_sha256": script_sha256,
        "description": str(row.get("description") or ""),
        "status": result_status,
        "exit_code": exit_code,
        "timed_out": timed_out,
        "started_at": started_wall.isoformat(timespec="milliseconds"),
        "finished_at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
        "duration_ms": duration_ms,
        "truncated": out_truncated or err_truncated,
        "stdout": stdout,
        "stderr": stderr,
        "device_id": DEVICE_ID,
        "device_no": DEVICE_NO,
        "robot_type": ros_config.ROBOT_TYPE,
        "firmware": APP_VERSION,
        "host": {
            "hostname": socket.gethostname(),
            "platform": platform.platform(),
        },
    }


__all__ = [
    "custom_enabled",
    "enabled",
    "execute_script",
    "list_scripts",
    "start_custom_script",
    "start_script",
    "status",
    "verify_custom_request",
]
