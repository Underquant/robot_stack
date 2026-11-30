"""Realtime status schema composition."""

from __future__ import annotations

from .field_meta_status_health import health_groups
from .field_meta_status_operation import operation_groups
from .field_meta_status_runtime import runtime_groups


def status_groups() -> list:
    return runtime_groups() + operation_groups() + health_groups()


__all__ = ["status_groups"]
