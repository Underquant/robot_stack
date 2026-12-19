"""固件升级会话状态（对齐 sb p09_firmware_handler）。

平台下发的 OTA 报文（action=firmware）由本模块维护会话；真正的取包与刷写
在车机侧由 HTTP 下载 + deploy/ota/apply.sh 完成，本模块只保存会话状态，
供 App 升级弹窗（WS upgrade_status）读取。

真刷写入口：bash <INSTALL_DIR>/deploy/ota/apply.sh <包路径> <目标版本> <sha256>
"""
from __future__ import annotations

import threading

_lock = threading.Lock()

# 会话状态（单例）：idle / downloading / verifying / ready / flashing / rebooting / failed
_session: dict = {"state": "idle", "percent": 0.0}


def snapshot() -> dict:
    """返回当前会话快照（副本）。"""
    with _lock:
        return dict(_session)


def set_state(state: str, **fields) -> None:
    """更新会话状态（firmware 指令处理链路调用）。"""
    with _lock:
        _session["state"] = state
        _session.update(fields)


def reset() -> None:
    with _lock:
        _session.clear()
        _session.update({"state": "idle", "percent": 0.0})


__all__ = ["snapshot", "set_state", "reset"]
