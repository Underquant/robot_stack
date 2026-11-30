"""Firmware protocol command handlers."""

from __future__ import annotations

import base64
import os
import re
import threading
import time
import uuid

from ..common import log
from ..commonIot import util_iso_time
from ..ros import APP_VERSION, RobotMode, robot_state
from ..ros.config import FIRMWARE_MIN_BATTERY_PCT, FIRMWARE_MIN_FREE_MB
from . import firmware_state as state
from .firmware_runtime import flash_worker, tick
from .firmware_transfer import (
    battery_pct,
    commit_parts,
    free_mb,
    package_path,
    parts_dir,
    received_parts,
    run_verify,
    start_download,
    version_allowed,
)
from .module_base import cmd_of, err, ok, page_args


def op_start(payload: dict) -> dict:
    version = payload.get("version")
    if not isinstance(version, str) or not version.strip():
        return err(
            "firmware",
            "upgrade",
            "upgrade/start 必须携带 version（目标版本号）",
            code=state.CODE_INVALID,
        )
    target_version = version.strip()
    source = payload.get("source")
    if not isinstance(source, dict):
        return err(
            "firmware",
            "upgrade",
            "upgrade/start 必须携带 source 对象",
            code=state.CODE_INVALID,
        )
    force = bool(payload.get("force", False))

    state.ensure_loaded()
    with state.LOCK:
        if state.exclusive_locked():
            return err(
                "firmware",
                "upgrade",
                f"已有升级会话未清理（state={state.session.get('state')}），"
                "请先 abort 或等其终结",
                code=state.CODE_BUSY,
            )

    if robot_state.robot_mode != RobotMode.IDLE:
        return err(
            "firmware",
            "upgrade",
            f"机器人当前模式 {robot_state.robot_mode_str}，"
            "固件升级只能从空闲(idle)启动",
            code=state.CODE_BUSY,
        )
    if not version_allowed(APP_VERSION, target_version, force):
        return err(
            "firmware",
            "upgrade",
            f"目标版本不合法（当前 {APP_VERSION} → {target_version}）："
            "等于当前版本、或降级且未带 force=true",
            code=state.CODE_BAD_VERSION,
        )

    kind = str(source.get("kind") or "").strip().lower()
    if kind not in ("url", "chunked"):
        return err(
            "firmware",
            "upgrade",
            f"source.kind 取值非法: {kind or '未声明'}"
            "（只能是 url / chunked）",
            code=state.CODE_INVALID,
        )
    if kind not in state.DECLARED_SOURCES:
        return err(
            "firmware",
            "upgrade",
            f"取包通道不被允许: {kind}"
            f"（本机声明 {'/'.join(state.DECLARED_SOURCES)}）",
            code=state.CODE_CHANNEL,
        )

    url = str(source.get("url") or "").strip()
    if kind == "url":
        if not url:
            return err(
                "firmware",
                "upgrade",
                "source.url 必填",
                code=state.CODE_INVALID,
            )
        if not url.lower().startswith("https://"):
            return err(
                "firmware",
                "upgrade",
                "url 通道必须使用 HTTPS 直链（明文 http:// 一律拒绝）",
                code=state.CODE_CHANNEL,
            )
    sha256 = str(source.get("sha256") or "").strip().lower()
    if not re.fullmatch(r"[0-9a-f]{64}", sha256):
        return err(
            "firmware",
            "upgrade",
            "source.sha256 必须是 64 位小写十六进制",
            code=state.CODE_INVALID,
        )
    try:
        size = int(source.get("size"))
    except (TypeError, ValueError):
        return err(
            "firmware",
            "upgrade",
            "source.size 必须是整数（字节）",
            code=state.CODE_INVALID,
        )
    if size <= 0:
        return err(
            "firmware",
            "upgrade",
            "source.size 必须大于 0",
            code=state.CODE_INVALID,
        )

    parts = chunk_chars = None
    if kind == "chunked":
        try:
            parts = int(source.get("parts"))
            chunk_chars = int(source.get("chunk_chars"))
        except (TypeError, ValueError):
            return err(
                "firmware",
                "upgrade",
                "chunked 通道的 source.parts / source.chunk_chars "
                "必须显式给出且为整数",
                code=state.CODE_INVALID,
            )
        if parts < 1:
            return err(
                "firmware",
                "upgrade",
                "source.parts 必须不小于 1",
                code=state.CODE_INVALID,
            )
        if not state.CHUNK_CHARS_MIN <= chunk_chars <= state.CHUNK_CHARS_MAX:
            return err(
                "firmware",
                "upgrade",
                f"source.chunk_chars 取值 {state.CHUNK_CHARS_MIN} "
                f"~ {state.CHUNK_CHARS_MAX}",
                code=state.CODE_INVALID,
            )

    # 与平台统一口径：BMS 无采样（None）或读到 0 都属读数不可信，放行不拦；
    # 真没电的设备不会在线收指令。仅 0 < 电量 < 门槛 才判真实低电
    percentage = battery_pct()
    if percentage is not None and 0 < percentage < FIRMWARE_MIN_BATTERY_PCT:
        return err(
            "firmware",
            "upgrade",
            f"电量不足（{percentage:.0f}% < "
            f"{FIRMWARE_MIN_BATTERY_PCT}%）",
            code=state.CODE_BATTERY,
        )
    available_mb = free_mb()
    if available_mb < FIRMWARE_MIN_FREE_MB:
        return err(
            "firmware",
            "upgrade",
            f"可用空间不足（{available_mb:.0f}MB < "
            f"{FIRMWARE_MIN_FREE_MB}MB）",
            code=state.CODE_NO_SPACE,
        )

    with state.LOCK:
        stale = state.session.get("session", "") if state.session else ""
        if stale:
            state.clear_session_locked()
    if stale:
        state.cleanup_package(stale)
        log("mqtt", "FW", f"op=start 覆盖 failed 标记（旧 session={stale}）")

    if not state.enter_upgrading():
        return err(
            "firmware",
            "upgrade",
            "进入升级模式被拒绝（设备非空闲）",
            code=state.CODE_BUSY,
        )

    session_id = uuid.uuid4().hex[:8]
    now = time.time()
    new_session = {
        "session": session_id,
        "state": "downloading",
        "from_version": APP_VERSION,
        "to_version": target_version,
        "source_kind": kind,
        "source": {
            "kind": kind,
            "url": url,
            "sha256": sha256,
            "size": size,
            "parts": parts,
            "chunk_chars": chunk_chars,
        },
        "started_at": util_iso_time(now),
        "last_progress_at": now,
        "percent": 0.0,
        "package_path": package_path(session_id),
        "error": None,
    }
    with state.LOCK:
        state.session = new_session
        state.save_session_locked()

    if kind == "url":
        start_download()
    log(
        "mqtt",
        "FW",
        f"升级会话已建立 session={session_id} "
        f"{APP_VERSION} → {target_version} 通道={kind} size={size}",
    )
    return ok(
        "firmware",
        "upgrade",
        {
            "op": "start",
            "session": session_id,
            "state": "downloading",
            "to_version": target_version,
            "session_expires_at": state.expires_at(new_session),
        },
    )


def op_part(payload: dict) -> dict:
    session_id = str(payload.get("session") or "").strip()
    current = state.get_session(session_id)
    if not current:
        return err(
            "firmware",
            "upgrade",
            "升级会话不存在或已过期",
            code=state.CODE_NO_SESSION,
        )
    if current.get("source_kind") != "chunked":
        return err(
            "firmware",
            "upgrade",
            "本会话取包通道不是 chunked，不接受 op=part",
            code=state.CODE_CHANNEL,
        )
    source = current.get("source") or {}
    part_count = int(source.get("parts") or 0)
    chunk_chars = int(source.get("chunk_chars") or 0)
    index = payload.get("index")
    if (
        isinstance(index, bool)
        or not isinstance(index, int)
        or not 0 <= index < part_count
    ):
        return err(
            "firmware",
            "upgrade",
            f"index 必须是 0 ~ {part_count - 1} 的整数",
            code=state.CODE_INVALID,
        )
    data = payload.get("data")
    if not isinstance(data, str) or not data:
        return err(
            "firmware",
            "upgrade",
            "data 必须是该片的 base64 文本",
            code=state.CODE_INVALID,
        )
    if len(data) > chunk_chars:
        return err(
            "firmware",
            "upgrade",
            f"data 长度 {len(data)} 超过 chunk_chars({chunk_chars})",
            code=state.CODE_INVALID,
        )
    try:
        blob = base64.b64decode(data, validate=True)
    except Exception:
        return err(
            "firmware",
            "upgrade",
            "data 不是合法的 base64",
            code=state.CODE_INVALID,
        )
    directory = parts_dir(session_id)
    try:
        os.makedirs(directory, exist_ok=True)
        with open(os.path.join(directory, f"{index}.bin"), "wb") as handle:
            handle.write(blob)
    except Exception as exc:
        return err(
            "firmware",
            "upgrade",
            f"写入分片失败: {exc}",
            code=state.CODE_INTERNAL,
        )
    received = received_parts(session_id)
    from .firmware_transfer import progress

    progress(
        session_id,
        min(99.0, len(received) * 100.0 / max(part_count, 1)),
    )
    return ok(
        "firmware",
        "upgrade",
        {
            "op": "part",
            "session": session_id,
            "received": len(received),
            "total": part_count,
        },
    )


def op_commit(payload: dict) -> dict:
    session_id = str(payload.get("session") or "").strip()
    current = state.get_session(session_id)
    if not current:
        return err(
            "firmware",
            "upgrade",
            "升级会话不存在或已过期",
            code=state.CODE_NO_SESSION,
        )
    if current.get("source_kind") != "chunked":
        return err(
            "firmware",
            "upgrade",
            "本会话取包通道不是 chunked，不接受 op=commit",
            code=state.CODE_CHANNEL,
        )
    part_count = int((current.get("source") or {}).get("parts") or 0)
    received = received_parts(session_id)
    if len(received) != part_count or received[:part_count] != list(
        range(part_count)
    ):
        return err(
            "firmware",
            "upgrade",
            f"分片不完整（已收 {len(received)}/{part_count}），"
            "请补发缺片后重新 commit",
            code=state.CODE_PARTS,
        )
    if not commit_parts(session_id, part_count):
        return err(
            "firmware",
            "upgrade",
            "分片拼装失败",
            code=state.CODE_INTERNAL,
        )
    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return err(
                "firmware",
                "upgrade",
                "升级会话不存在或已过期",
                code=state.CODE_NO_SESSION,
            )
        current["state"] = "verifying"
        current["percent"] = 99.0
        current["last_progress_at"] = time.time()
        state.save_session_locked()
    threading.Thread(
        target=run_verify,
        args=(session_id,),
        name="fw-verify",
        daemon=True,
    ).start()
    return ok(
        "firmware",
        "upgrade",
        {"op": "commit", "session": session_id, "state": "verifying"},
    )


def cmd_apply(payload: dict) -> dict:
    session_id = str(payload.get("session") or "").strip()
    with state.LOCK:
        current = state.session
        if not current or not session_id or current.get("session") != session_id:
            return err(
                "firmware",
                "apply",
                "升级会话不存在或已过期",
                code=state.CODE_NO_SESSION,
            )
        current_state = current.get("state")
        if current_state != "ready":
            return err(
                "firmware",
                "apply",
                f"无待安装的固件包（当前 state={current_state}）",
                code=state.CODE_NO_PACKAGE,
            )
        current["state"] = "flashing"
        current["percent"] = 0.0
        current["last_progress_at"] = time.time()
        state.save_session_locked()
        target_version = current.get("to_version", "")
    threading.Thread(
        target=flash_worker,
        args=(session_id,),
        name="fw-flash",
        daemon=True,
    ).start()
    log("mqtt", "FW", f"开始刷写 session={session_id} → {target_version}")
    return ok(
        "firmware",
        "apply",
        {
            "session": session_id,
            "state": "flashing",
            "to_version": target_version,
        },
    )


def cmd_abort(payload: dict) -> dict:
    session_id = str(payload.get("session") or "").strip()
    with state.LOCK:
        current = state.session
        if not current or not session_id or current.get("session") != session_id:
            return err(
                "firmware",
                "abort",
                "升级会话不存在或已过期",
                code=state.CODE_NO_SESSION,
            )
        current_state = current.get("state")
        if current_state not in state.ABORTABLE:
            return err(
                "firmware",
                "abort",
                f"{current_state} 阶段禁止 abort（中断刷写有变砖风险）",
                code=state.CODE_BUSY,
            )
        if current_state == "failed":
            state.clear_session_locked()
        else:
            message = "升级已中止，已丢弃固件包"
            state.finalize_locked(current, "aborted", 0, message)
            state.clear_session_locked()
    state.cleanup_package(session_id)
    log(
        "mqtt",
        "FW",
        f"abort 完成 session={session_id}（原 state={current_state}）",
    )
    return ok(
        "firmware",
        "abort",
        {"session": session_id, "state": "idle"},
    )


def cmd_get(payload: dict) -> dict:
    state.ensure_loaded()
    with state.LOCK:
        result = {
            "firmware": APP_VERSION,
            "state": "idle",
            "percent": 0,
            "last_result": state.last_result_locked(),
        }
        if state.context_locked():
            current = state.session
            state_name = current["state"]
            result.update({
                "state": state_name,
                "session": current.get("session", ""),
                "from_version": current.get("from_version", ""),
                "to_version": current.get("to_version", ""),
                "source_kind": current.get("source_kind", ""),
                "percent": state.percent_of(current),
            })
            if state_name in state.TIMEOUT_STATES:
                result["session_expires_at"] = state.expires_at(current)
            if state_name == "failed" and current.get("error"):
                result["error"] = dict(current["error"])
    return ok("firmware", "get", result)


def cmd_list(payload: dict) -> dict:
    try:
        offset, limit = page_args(payload)
    except ValueError as exc:
        return err(
            "firmware",
            "list",
            str(exc),
            code=state.CODE_INVALID,
        )
    state.ensure_loaded()
    with state.LOCK:
        items = list(reversed(state.records))
    total = len(items)
    page = items[offset:offset + limit]
    result = ok(
        "firmware",
        "list",
        {"count": len(page), "records": page},
    )
    if offset + len(page) < total:
        result.update({
            "total": total,
            "has_more": True,
            "offset": offset,
            "limit": limit,
        })
    return result


def handle_firmware(payload: dict) -> dict:
    command = cmd_of(payload)
    tick()
    if command == "upgrade":
        operation = str(payload.get("op") or "").strip().lower()
        handlers = {
            "start": op_start,
            "part": op_part,
            "commit": op_commit,
        }
        handler = handlers.get(operation)
        if handler is None:
            return err(
                "firmware",
                "upgrade",
                "op 必须是 start / part / commit",
                code=state.CODE_INVALID,
            )
        return handler(payload)
    handlers = {
        "apply": cmd_apply,
        "abort": cmd_abort,
        "get": cmd_get,
        "list": cmd_list,
    }
    handler = handlers.get(command)
    if handler is None:
        return err(
            "firmware",
            command,
            "cmd 必须是 upgrade / apply / abort / get / list",
            code=state.CODE_INVALID,
        )
    return handler(payload)


__all__ = ["handle_firmware"]
