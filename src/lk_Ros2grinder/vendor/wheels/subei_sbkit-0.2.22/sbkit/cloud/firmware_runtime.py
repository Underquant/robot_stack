"""Firmware flashing, reboot reconciliation and session self-healing."""

from __future__ import annotations

import os
import subprocess
import time

from ..common import log
from ..ros import APP_VERSION
from ..ros.config import FIRMWARE_APPLY_SCRIPT, FIRMWARE_UPGRADE_TIMEOUT_S
from . import firmware_state as state

FLASH_TIMEOUT_SECONDS = 1800
REBOOT_WAIT_SECONDS = 1800


def finalize_success(session_id: str) -> None:
    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return
        target_version = current.get("to_version", "")
        state.finalize_locked(current, "success", 0, "")
        state.clear_session_locked()
    log("mqtt", "FW", f"固件升级成功，当前版本 {target_version}")


def flash_worker(session_id: str) -> None:
    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return
        package = current.get("package_path")
        target_version = str(current.get("to_version") or "")
        sha256 = str((current.get("source") or {}).get("sha256") or "")

    from .firmware_transfer import package_path

    package = package or package_path(session_id)
    script = FIRMWARE_APPLY_SCRIPT
    if not os.path.isfile(script):
        state.fail_session(
            session_id,
            state.CODE_INTERNAL,
            f"缺少刷写脚本（{script}），无法刷写",
        )
        return
    command = ["/bin/bash", script, package, target_version]
    if sha256:
        command.append(sha256)
    try:
        process = subprocess.run(
            command,
            timeout=FLASH_TIMEOUT_SECONDS,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
    except subprocess.TimeoutExpired:
        state.fail_session(
            session_id,
            state.CODE_INTERNAL,
            f"刷写脚本超时（>{FLASH_TIMEOUT_SECONDS}s）",
        )
        return
    except Exception as exc:
        state.fail_session(
            session_id,
            state.CODE_INTERNAL,
            f"刷写脚本执行异常: {exc}",
        )
        return
    if process.returncode != 0:
        tail = (process.stdout or b"").decode(
            "utf-8",
            "replace",
        ).strip()[-300:]
        state.fail_session(
            session_id,
            state.CODE_INTERNAL,
            f"刷写脚本退出码 {process.returncode}: {tail}",
        )
        return

    with state.LOCK:
        current = state.session
        if not current or current.get("session") != session_id:
            return
        current["state"] = "rebooting"
        current["percent"] = 100.0
        current["last_progress_at"] = time.time()
        state.save_session_locked()
    log(
        "mqtt",
        "FW",
        f"刷写脚本执行完成，等待重启确认目标版本 {target_version}",
    )
    time.sleep(REBOOT_WAIT_SECONDS)
    current = state.get_session(session_id)
    if not current:
        return
    if APP_VERSION == current.get("to_version"):
        finalize_success(session_id)
    else:
        state.fail_session(
            session_id,
            state.CODE_INTERNAL,
            f"刷写后未达目标版本（当前 {APP_VERSION} != "
            f"{current.get('to_version')}），已回退原版本",
        )


def reconcile_on_boot() -> None:
    state.ensure_loaded()
    with state.LOCK:
        current = state.session
        if not current:
            return
        state_name = current.get("state")
        session_id = current.get("session", "")
        target_version = current.get("to_version", "")

    if state_name in ("flashing", "rebooting"):
        if APP_VERSION == target_version:
            finalize_success(session_id)
        else:
            state.fail_session(
                session_id,
                state.CODE_INTERNAL,
                f"重启后未达目标版本（当前 {APP_VERSION} != "
                f"{target_version}），已回退原版本",
            )
        return
    if state_name == "verifying":
        from .firmware_transfer import run_verify

        run_verify(session_id)
        return
    if state_name == "downloading":
        if current.get("source_kind") == "url":
            from .firmware_transfer import start_download

            start_download()
        else:
            tick()
        return
    if state_name == "ready":
        state.enter_upgrading()
        tick()
    elif state_name == "failed":
        state.exit_upgrading()


def tick() -> None:
    state.ensure_loaded()
    with state.LOCK:
        current = state.session
        busy = state.exclusive_locked()
        expired = bool(
            current
            and current.get("state") in state.TIMEOUT_STATES
            and time.time() - float(current.get("last_progress_at") or 0)
            > FIRMWARE_UPGRADE_TIMEOUT_S
        )
    if not busy:
        state.exit_upgrading()
        return
    if expired:
        auto_abort()


def auto_abort() -> None:
    with state.LOCK:
        current = state.session
        if not current or current.get("state") not in state.TIMEOUT_STATES:
            return
        session_id = current.get("session", "")
        message = (
            f"升级会话超时（{FIRMWARE_UPGRADE_TIMEOUT_S}s 无进展），"
            "设备自动中止"
        )
        state.finalize_locked(current, "aborted", 0, message)
        state.clear_session_locked()
    state.cleanup_package(session_id)
    log(
        "mqtt",
        "FW",
        f"升级会话超时自动中止，已丢弃固件包（session={session_id}）",
    )


__all__ = [
    "FLASH_TIMEOUT_SECONDS",
    "REBOOT_WAIT_SECONDS",
    "auto_abort",
    "finalize_success",
    "flash_worker",
    "reconcile_on_boot",
    "tick",
]
