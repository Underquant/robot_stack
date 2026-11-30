"""Alert ledger, lifecycle and real-time report publication."""

from __future__ import annotations

import json
import os
import threading
import time

from ..common import log
from ..common.config.config_utils import get_project_root
from ..common.io.json_io import atomic_write_json
from ..commonIot import is_connected, publish_push, util_iso_time
from . import outbox
from .push_util import envelope

PLATFORM_LEVELS = ("info", "warn", "critical")
LEVEL_MAP = {
    "fault": "critical",
    "severe": "critical",
    "critical": "critical",
    "error": "critical",
    "warning": "warn",
    "warn": "warn",
    "info": "info",
}
HISTORY_MAX = 500

INJECTED_DATA_DIR = ""
LOCK = threading.RLock()
records: list[dict] = []
recovered_ids: list[str] = []
sequence = {"date": "", "n": 0}
loaded = False


def set_data_dir(path: str) -> None:
    global INJECTED_DATA_DIR
    INJECTED_DATA_DIR = path


def reset_state() -> None:
    global loaded
    with LOCK:
        loaded = False
        records.clear()
        recovered_ids.clear()
        sequence["date"] = ""
        sequence["n"] = 0


def data_dir() -> str:
    return INJECTED_DATA_DIR or os.path.join(get_project_root(), "data")


def ledger_file() -> str:
    return os.path.join(data_dir(), "alert_ledger.json")


def ensure_loaded() -> None:
    global loaded
    if loaded:
        return
    with LOCK:
        if loaded:
            return
        loaded = True
        try:
            with open(ledger_file(), "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except FileNotFoundError:
            return
        except Exception as exc:
            log("mqtt", "WARN", f"读取告警台账失败: {exc}")
            return
        if not isinstance(data, dict):
            return
        records.extend(
            item
            for item in (data.get("records") or [])
            if isinstance(item, dict)
        )
        sequence["date"] = str(data.get("seq_date") or "")
        try:
            sequence["n"] = int(data.get("seq") or 0)
        except (TypeError, ValueError):
            sequence["n"] = 0
        log(
            "mqtt",
            "ALARM",
            f"告警台账已恢复: {len(records)} 条记录，"
            f"序号 {sequence['date']}-{sequence['n']}",
        )


def save_locked() -> None:
    try:
        atomic_write_json(
            ledger_file(),
            {
                "seq_date": sequence["date"],
                "seq": sequence["n"],
                "records": records,
            },
            indent=2,
        )
    except Exception as exc:
        log("mqtt", "WARN", f"保存告警台账失败: {exc}")


def trim_locked() -> None:
    closed = [record for record in records if record.get("recovered_at")]
    if len(closed) <= HISTORY_MAX:
        return
    keep = {id(record) for record in closed[-HISTORY_MAX:]}
    records[:] = [
        record
        for record in records
        if not record.get("recovered_at") or id(record) in keep
    ]


def find_locked(key: tuple) -> dict | None:
    for record in reversed(records):
        if (
            not record.get("recovered_at")
            and (record.get("category"), record.get("code")) == key
        ):
            return record
    return None


def new_alert_id(now: float) -> str:
    day = time.strftime("%Y%m%d", time.localtime(now))
    if sequence["date"] != day:
        sequence["date"] = day
        sequence["n"] = 0
    sequence["n"] += 1
    return f"AL{day}{sequence['n']:03d}"


def to_platform_level(source_level) -> str:
    key = str(getattr(source_level, "value", source_level) or "").strip().lower()
    return LEVEL_MAP.get(key, "warn")


def normalize_level(level) -> str:
    key = str(getattr(level, "value", level) or "").strip().lower()
    return key if key in PLATFORM_LEVELS else to_platform_level(key)


def raise_locked(
    category: str,
    code: str,
    level: str,
    source_level: str,
    text: str,
    extra: dict,
    now: float,
) -> dict:
    record = {
        "alert_id": new_alert_id(now),
        "level": level,
        "source_level": source_level,
        "category": category,
        "code": code,
        "text": text,
        "occurred_at": util_iso_time(now),
        "extra": dict(extra or {}),
        "recovered_at": None,
    }
    records.append(record)
    return record


def public_record(record: dict) -> dict:
    return {
        "alert_id": record["alert_id"],
        "level": record["level"],
        "source_level": record["source_level"],
        "category": record["category"],
        "code": record["code"],
        "text": record["text"],
        "occurred_at": record["occurred_at"],
        "extra": dict(record.get("extra") or {}),
    }


def with_closure(record: dict) -> dict:
    result = public_record(record)
    if record.get("recovered_at"):
        result["recovered_at"] = record["recovered_at"]
    return result


def push_alert_report(record: dict, recovered: bool) -> None:
    data = public_record(record)
    data["recovered"] = bool(recovered)
    payload = envelope({"type": "alertReport", "data": data})
    idem = f"{record['alert_id']}:{int(bool(recovered))}"
    if not is_connected():
        outbox.enqueue(payload, idem)
        return
    try:
        publish_push(payload, qos=1)
    except Exception as exc:
        log("mqtt", "ERROR", f"alertReport 推送异常: {exc}")
        outbox.enqueue(payload, idem)


def raise_alert(
    category: str,
    code: str,
    level,
    text: str = "",
    source_level: str = "",
    extra: dict | None = None,
) -> dict | None:
    ensure_loaded()
    key = (str(category), str(code))
    with LOCK:
        if find_locked(key) is not None:
            return None
        normalized_level = normalize_level(level)
        record = raise_locked(
            key[0],
            key[1],
            normalized_level,
            source_level or normalized_level,
            text,
            extra or {},
            time.time(),
        )
        trim_locked()
        save_locked()
    push_alert_report(record, False)
    log(
        "mqtt",
        "ALARM",
        f"告警产生 {record['category']}/{record['code']} "
        f"level={record['level']} id={record['alert_id']} {record['text']}",
    )
    return public_record(record)


def recover_alert(category: str, code: str) -> dict | None:
    ensure_loaded()
    key = (str(category), str(code))
    with LOCK:
        record = find_locked(key)
        if record is None:
            return None
        record["recovered_at"] = util_iso_time()
        recovered_ids.append(record["alert_id"])
        trim_locked()
        save_locked()
    push_alert_report(record, True)
    log(
        "mqtt",
        "ALARM",
        f"告警恢复 {record['category']}/{record['code']} "
        f"id={record['alert_id']}",
    )
    return public_record(record)


def clear_history() -> int:
    ensure_loaded()
    with LOCK:
        before = len(records)
        records[:] = [
            record for record in records if not record.get("recovered_at")
        ]
        removed = before - len(records)
        save_locked()
    return removed


def pending_count() -> int:
    ensure_loaded()
    with LOCK:
        return sum(not record.get("recovered_at") for record in records)


def alerts_snapshot() -> dict:
    ensure_loaded()
    with LOCK:
        active = [
            public_record(record)
            for record in records
            if not record.get("recovered_at")
        ]
        result = {
            "pending": len(active),
            "recovered": list(recovered_ids),
        }
        recovered_ids.clear()
        if active:
            result["active"] = active
        return result


__all__ = [
    "HISTORY_MAX",
    "LEVEL_MAP",
    "LOCK",
    "PLATFORM_LEVELS",
    "alerts_snapshot",
    "clear_history",
    "data_dir",
    "ensure_loaded",
    "find_locked",
    "ledger_file",
    "normalize_level",
    "pending_count",
    "public_record",
    "push_alert_report",
    "raise_alert",
    "raise_locked",
    "recover_alert",
    "recovered_ids",
    "records",
    "reset_state",
    "save_locked",
    "sequence",
    "set_data_dir",
    "to_platform_level",
    "trim_locked",
    "with_closure",
]
