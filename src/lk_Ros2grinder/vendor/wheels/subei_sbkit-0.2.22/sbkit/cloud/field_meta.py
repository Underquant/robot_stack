"""MQTT _fieldMeta assembly."""

from __future__ import annotations

from ..commonIot import util_section as section
from .field_meta_diagnostics import robot_err_groups, robot_msg_groups
from .field_meta_robot import robot_config_groups, robot_state_groups
from .field_meta_status import status_groups


def build() -> dict:
    return {
        "robot_state": section("机器人状态", robot_state_groups()),
        "robot_config": section("可写配置", robot_config_groups()),
        "robot_msg": section("通讯状态", robot_msg_groups()),
        "robot_err": section("报警信息", robot_err_groups()),
        "status": section("实时状态推送", status_groups()),
    }


__all__ = ["build"]
