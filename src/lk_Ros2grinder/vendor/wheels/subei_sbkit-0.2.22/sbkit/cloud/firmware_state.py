"""Firmware session persistence, state gates and history records."""

from __future__ import annotations

import json
import os
import shutil
import threading
import time

from ..common import log
from ..common.config.config_utils import get_project_root
from ..common.io.json_io import atomic_write_json
from ..commonIot import util_iso_time
from ..ros import RobotMode, robot_state
from ..ros.config import FIRMWARE_UPGRADE_TIMEOUT_S

INJECTED_DATA_DIR = ""

CODE_INVALID = 400
CODE_BUSY = 4003
CODE_INTERNAL = 500
CODE_VERIFY = 4601
CODE_NO_SPACE = 4602
CODE_BATTERY = 4603
CODE_NO_PACKAGE = 4604
CODE_NO_SESSION = 4605
CODE_BAD_VERSION = 4606
CODE_PARTS = 4607
CODE_MODEL = 4608
CODE_CHANNEL = 4609

EXCLUSIVE_STATES = ("downloading", "verifying", "ready", "flashing", "rebooting")
CONTEXT_STATES = EXCLUSIVE_STATES + ("failed",)
ABORTABLE = ("downloading", "ready", "failed")
TIMEOUT_STATES = ("downloading", "ready")

DECLARED_SOURCES = ("url",)
CHUNK_CHARS_MIN = 4096
CHUNK_CHARS_MAX = 524288
MANIFEST_NAME = "firmware_manifest.json"
RECORDS_MAX = 20

LOCK = threading.RLock()
session: dict | None = None
records: list[dict] = []
loaded = False
downloading = False


def set_data_dir(path: str) -> None:
    global INJECTED_DATA_DIR
    INJECTED_DATA_DIR = path


def reset_state() -> None:
    """Clear in-memory firmware state; primarily for process/test isolation."""

    global loaded, session, downloading
    with LOCK:
        loaded = False
        session = None
        downloading = False
        records.clear()
        exit_upgrading()


def data_dir() -> str:
    return INJECTED_DATA_DIR or os.path.join(get_project_root(), "data")


def session_file() -> str:
    return os.path.join(data_dir(), "firmware_session.json")


def records_file() -> str:
    return os.path.join(data_dir(), "firmware_records.json")


def ota_dir() -> str:
    return os.path.join(data_dir(), "ota")


def ensure_loaded() -> None:
    global loaded, session
    if loaded:
        return
    with LOCK:
        if loaded:
            return
        loaded = True
        try:
            with open(session_file(), "r", encoding="utf-8") as handle:
                data = json.load(handle)
            if isinstance(data, dict) and data.get("session"):
                session = data
        except FileNotFoundError:
            pass
        except Exception as exc:
            log("mqtt", "WARN", f"读取固件升级会话失败: {exc}")
        try:
            with open(records_file(), "r", encoding="utf-8") as handle:
                data = json.load(handle)
            if isinstance(data, list):
                records.extend(
                    item for item in data if isinstance(item, dict)
                )
        except FileNotFoundError:
            pass
        except Exception as exc:
            log("mqtt", "WARN", f"读取固件升级记录失败: {exc}")
        if session or records:
            log(
                "mqtt",
                "FW",
                "固件升级台账已恢复: "
                f"state={(session or {}).get('state', 'idle')} "
                f"记录 {len(records)} 条",
            )


def write_json(path: str, value) -> None:
    try:
        atomic_write_json(path, value, indent=2)
    except Exception as exc:
        log("mqtt", "WARN", f"保存 {os.path.basename(path)} 失败: {exc}")


def save_session_locked() -> None:
    write_json(session_file(), session)


def save_records_locked() -> None:
    write_json(records_file(), records)


def percent_of(value: dict) -> float:
    state_name = value.get("state")
    if state_name == "ready":
        return 0.0
    if state_name == "rebooting":
        return 100.0
    return round(float(value.get("percent") or 0.0), 1)


def expires_at(value: dict) -> str:
    return util_iso_time(
        float(value.get("last_progress_at") or 0)
        + FIRMWARE_UPGRADE_TIMEOUT_S
    )


def exclusive_locked() -> bool:
    return bool(session and session.get("state") in EXCLUSIVE_STATES)


def context_locked() -> bool:
    return bool(session and session.get("state") in CONTEXT_STATES)


def is_upgrading() -> bool:
    ensure_loaded()
    with LOCK:
        return exclusive_locked()


def snapshot() -> dict:
    ensure_loaded()
    with LOCK:
        current = session
        if not context_locked() or current is None:
            return {"state": "idle", "percent": 0}
        state_name = current["state"]
        result = {
            "state": state_name,
            "percent": percent_of(current),
            "session": current.get("session", ""),
            "from_version": current.get("from_version", ""),
            "to_version": current.get("to_version", ""),
            "source_kind": current.get("source_kind", ""),
        }
        if state_name in TIMEOUT_STATES:
            result["session_expires_at"] = expires_at(current)
        if state_name == "failed" and current.get("error"):
            result["error"] = dict(current["error"])
        return result


def enter_upgrading() -> bool:
    mode = robot_state.robot_mode
    if mode == RobotMode.UPGRADING:
        return True
    if mode != RobotMode.IDLE:
        return False
    try:
        return bool(robot_state.set_mode(RobotMode.UPGRADING))
    except Exception as exc:
        log("mqtt", "ERROR", f"置 upgrading 模式失败: {exc}")
        return False


def exit_upgrading() -> None:
    try:
        if robot_state.robot_mode == RobotMode.UPGRADING:
            robot_state.set_mode(RobotMode.IDLE)
    except Exception as exc:
        log("mqtt", "WARN", f"退出 upgrading 模式失败: {exc}")


def finalize_locked(
    current: dict,
    result: str,
    code: int,
    message: str,
) -> dict:
    record = {
        "session": current.get("session", ""),
        "from_version": current.get("from_version", ""),
        "to_version": current.get("to_version", ""),
        "source_kind": current.get("source_kind", ""),
        "result": result,
        "result_code": int(code or 0),
        "message": str(message or ""),
        "started_at": current.get("started_at", ""),
        "ended_at": util_iso_time(),
    }
    records.append(record)
    del records[:-RECORDS_MAX]
    save_records_locked()
    return record


def last_result_locked() -> dict:
    if not records:
        return {}
    record = records[-1]
    return {
        "session": record.get("session", ""),
        "from_version": record.get("from_version", ""),
        "to_version": record.get("to_version", ""),
        "result": record.get("result", ""),
        "ended_at": record.get("ended_at", ""),
    }


def clear_session_locked() -> None:
    global session
    session = None
    save_session_locked()
    exit_upgrading()


def cleanup_package(session_id: str) -> None:
    paths = (
        os.path.join(ota_dir(), f"{session_id}.bin"),
        os.path.join(ota_dir(), f"{session_id}.parts"),
    )
    for path in paths:
        try:
            if os.path.isdir(path):
                shutil.rmtree(path, ignore_errors=True)
            elif os.path.exists(path):
                os.remove(path)
        except Exception as exc:
            log("mqtt", "WARN", f"清理固件包失败 [{path}]: {exc}")


def fail_session(session_id: str, code: int, message: str) -> None:
    if not session_id:
        return
    with LOCK:
        current = session
        if not current or current.get("session") != session_id:
            return
        current["state"] = "failed"
        current["error"] = {"code": int(code), "msg": str(message)}
        finalize_locked(current, "failed", code, message)
        current["last_progress_at"] = time.time()
        save_session_locked()
        exit_upgrading()
    log("mqtt", "FW", f"固件升级失败 [{code}] {message}")


def get_session(session_id: str) -> dict | None:
    with LOCK:
        current = session
        if current and current.get("session") == session_id:
            return dict(current)
    return None


__all__ = [
    "ABORTABLE",
    "CHUNK_CHARS_MAX",
    "CHUNK_CHARS_MIN",
    "CODE_BAD_VERSION",
    "CODE_BATTERY",
    "CODE_BUSY",
    "CODE_CHANNEL",
    "CODE_INTERNAL",
    "CODE_INVALID",
    "CODE_MODEL",
    "CODE_NO_PACKAGE",
    "CODE_NO_SESSION",
    "CODE_NO_SPACE",
    "CODE_PARTS",
    "CODE_VERIFY",
    "CONTEXT_STATES",
    "DECLARED_SOURCES",
    "EXCLUSIVE_STATES",
    "LOCK",
    "MANIFEST_NAME",
    "RECORDS_MAX",
    "TIMEOUT_STATES",
    "cleanup_package",
    "clear_session_locked",
    "context_locked",
    "data_dir",
    "downloading",
    "enter_upgrading",
    "ensure_loaded",
    "exclusive_locked",
    "exit_upgrading",
    "expires_at",
    "fail_session",
    "finalize_locked",
    "get_session",
    "is_upgrading",
    "last_result_locked",
    "loaded",
    "ota_dir",
    "percent_of",
    "records",
    "records_file",
    "reset_state",
    "save_records_locked",
    "save_session_locked",
    "session",
    "session_file",
    "set_data_dir",
    "snapshot",
    "write_json",
]
