"""Robot online/status publication and adaptive cadence."""

from __future__ import annotations

import threading
import time

from ..commonIot import is_connected, publish_push, publish_status
from ..ros import APP_VERSION, build_status_data
from ..ros import config as ros_config
from . import outbox
from .alert import alerts_snapshot, sync_alerts
from .firmware import DECLARED_SOURCES, snapshot as firmware_snapshot
from .firmware import tick as firmware_tick
from .push_util import envelope

CAPABILITIES = ("nav", "grind", "water", "vacuum", "charge")
FIRMWARE_SOURCES = list(DECLARED_SOURCES)

STATUS_INTERVAL_FAST = ros_config.STATUS_INTERVAL_FAST_MS / 1000.0
STATUS_INTERVAL_SLOW = float(ros_config.STATUS_INTERVAL_SLOW_S)
STATUS_FAST_MODES = ("mapping", "job", "navigation", "upgrading")

_status_pace_lock = threading.Lock()
_last_status_push = 0.0


def status_interval(data: dict) -> float:
    if str(data.get("robot_mode") or "") in STATUS_FAST_MODES:
        return STATUS_INTERVAL_FAST
    if (data.get("nav") or {}).get("active"):
        return STATUS_INTERVAL_FAST
    return STATUS_INTERVAL_SLOW


def flatten_io(io: dict) -> dict:
    groups = [io.get("di"), io.get("do")]
    if not any(isinstance(group, list) for group in groups):
        return io
    result = {}
    for group in groups:
        for item in group or []:
            if isinstance(item, dict) and item.get("name"):
                result[str(item["name"])] = bool(item.get("value"))
    return result


def publish_online_notice(online: bool = True, reason: str = "") -> bool:
    if online:
        payload = envelope({
            "type": "online",
            "firmware": APP_VERSION,
            "capabilities": list(CAPABILITIES),
            "firmware_source": list(FIRMWARE_SOURCES),
            "online": True,
        })
    else:
        payload = envelope({
            "type": "online",
            "online": False,
            "reason": reason or "shutdown",
        })
    return publish_push(payload, qos=1)


def publish_robot_status(data: dict | None = None) -> None:
    global _last_status_push

    if data is None:
        snapshot = build_status_data()
    else:
        snapshot = dict(data)
    sync_alerts(snapshot)
    firmware_tick()
    outbox.flush()
    if not is_connected():
        return

    now = time.time()
    interval = status_interval(snapshot)
    with _status_pace_lock:
        if now - _last_status_push < interval:
            return
        _last_status_push = now

    snapshot["action"] = "realtime"
    if isinstance(snapshot.get("io"), dict):
        snapshot["io"] = flatten_io(snapshot["io"])
    snapshot["alarms"] = alerts_snapshot()
    snapshot["firmware_upgrade"] = firmware_snapshot()
    publish_status(snapshot)


__all__ = [
    "CAPABILITIES",
    "FIRMWARE_SOURCES",
    "STATUS_FAST_MODES",
    "STATUS_INTERVAL_FAST",
    "STATUS_INTERVAL_SLOW",
    "flatten_io",
    "publish_online_notice",
    "publish_robot_status",
    "status_interval",
]
