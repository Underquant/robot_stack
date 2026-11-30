"""Public alert domain facade."""

from __future__ import annotations

from .alert_commands import handle_alert
from .alert_rules import sync_alerts
from .alert_state import (
    alerts_snapshot,
    clear_history,
    pending_count,
    raise_alert,
    recover_alert,
    set_data_dir,
    to_platform_level,
)

__all__ = [
    "alerts_snapshot",
    "clear_history",
    "handle_alert",
    "pending_count",
    "raise_alert",
    "recover_alert",
    "set_data_dir",
    "sync_alerts",
    "to_platform_level",
]
