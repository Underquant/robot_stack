"""Injected runtime services shared by cloud modules."""

from __future__ import annotations

from ..common import log
from ..ros.protocols import LidarApplyProtocol, OperationLogProtocol

operation_log: OperationLogProtocol | None = None
lidar_apply: LidarApplyProtocol | None = None


def set_operation_log(impl: OperationLogProtocol | None) -> None:
    global operation_log
    operation_log = impl


def set_lidar_apply(impl: LidarApplyProtocol | None) -> None:
    global lidar_apply
    lidar_apply = impl


def op_log(user: str, action: str, detail: str = "") -> None:
    if operation_log is None:
        log("mqtt", "WARN", f"未注入操作日志，忽略：{action}")
        return
    operation_log.log_operation(user, action, detail)


def op_log_error(source: str, message: str, detail: str = "") -> None:
    if operation_log is None:
        log("mqtt", "WARN", f"未注入操作日志，忽略错误记录：{source}")
        return
    operation_log.log_error(source, message, detail)


__all__ = [
    "lidar_apply",
    "operation_log",
    "op_log",
    "op_log_error",
    "set_lidar_apply",
    "set_operation_log",
]
