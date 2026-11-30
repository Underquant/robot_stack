"""Public firmware upgrade facade."""

from __future__ import annotations

from .firmware_commands import handle_firmware
from .firmware_runtime import reconcile_on_boot, tick
from .firmware_state import (
    DECLARED_SOURCES,
    is_upgrading,
    set_data_dir,
    snapshot,
)

__all__ = [
    "DECLARED_SOURCES",
    "handle_firmware",
    "is_upgrading",
    "reconcile_on_boot",
    "set_data_dir",
    "snapshot",
    "tick",
]
