"""alert/list protocol command and filters."""

from __future__ import annotations

from datetime import datetime

from . import alert_state as state
from .module_base import cmd_of, err, ok, page_args

CODE_INVALID = 400


def _optional_enum(raw, allowed: tuple, field: str) -> str:
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        return ""
    value = str(raw).strip().lower()
    if value not in allowed:
        raise ValueError(f"{field} 必须是 {' / '.join(allowed)}")
    return value


def _optional_string(raw) -> str:
    if raw is None:
        return ""
    return str(raw).strip()


def _optional_time(raw, field: str) -> float | None:
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        return None
    if not isinstance(raw, str):
        raise ValueError(f"{field} 必须是 ISO 8601 字符串")
    try:
        value = datetime.fromisoformat(raw.strip().replace("Z", "+00:00"))
    except ValueError:
        raise ValueError(f"{field} 不是合法的 ISO 8601 时间: {raw}") from None
    if value.tzinfo is None:
        value = value.astimezone()
    return value.timestamp()


def _occurred_timestamp(record: dict) -> float | None:
    raw = str(record.get("occurred_at") or "")
    if not raw:
        return None
    try:
        return datetime.fromisoformat(raw.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def _matches(
    record: dict,
    level: str,
    category: str,
    code: str,
    alert_state: str,
    since,
    until,
) -> bool:
    if level and record.get("level") != level:
        return False
    if category and record.get("category") != category:
        return False
    if code and record.get("code") != code:
        return False
    recovered = bool(record.get("recovered_at"))
    if alert_state == "active" and recovered:
        return False
    if alert_state == "recovered" and not recovered:
        return False
    occurred = _occurred_timestamp(record)
    if since is not None and (occurred is None or occurred < since):
        return False
    if until is not None and (occurred is None or occurred > until):
        return False
    return True


def handle_alert(payload: dict) -> dict:
    command = cmd_of(payload)
    if command != "list":
        return err(
            "alert",
            command,
            "cmd 必须是 list",
            code=CODE_INVALID,
        )
    try:
        level = _optional_enum(
            payload.get("level"),
            state.PLATFORM_LEVELS,
            "level",
        )
        since = _optional_time(payload.get("since"), "since")
        until = _optional_time(payload.get("until"), "until")
        offset, limit = page_args(payload)
    except ValueError as exc:
        return err("alert", command, str(exc), code=CODE_INVALID)

    category = _optional_string(payload.get("category"))
    code = _optional_string(payload.get("code"))
    alert_state = _optional_string(payload.get("state")).lower() or "all"
    if alert_state not in ("active", "recovered", "all"):
        return err(
            "alert",
            command,
            "state 必须是 active / recovered / all",
            code=CODE_INVALID,
        )

    state.ensure_loaded()
    with state.LOCK:
        items = [
            state.with_closure(record)
            for record in state.records
            if _matches(
                record,
                level,
                category,
                code,
                alert_state,
                since,
                until,
            )
        ]
        pending = sum(
            not record.get("recovered_at")
            for record in state.records
        )
    items.reverse()
    total = len(items)
    page = items[offset:offset + limit]
    result = ok(
        "alert",
        command,
        {"count": len(page), "alerts": page, "pending": pending},
    )
    if offset + len(page) < total:
        result.update({
            "total": total,
            "has_more": True,
            "offset": offset,
            "limit": limit,
        })
    return result


__all__ = ["handle_alert"]
