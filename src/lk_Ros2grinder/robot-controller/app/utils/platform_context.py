"""平台上报共用的运行时上下文。"""

from __future__ import annotations

from sbkit.ros.config import ROBOT_NAME


def current_robot_name() -> str:
    """读取当前可热更新的机器人名称，失败时回落到启动配置。"""

    try:
        from sbRosMqtt.src import p05_runtime_config
        return p05_runtime_config.get("robot_name") or ROBOT_NAME
    except Exception:
        return ROBOT_NAME


__all__ = ["current_robot_name"]
