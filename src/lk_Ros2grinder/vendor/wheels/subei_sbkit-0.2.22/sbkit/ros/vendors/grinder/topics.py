"""Grinder-specific ROS topic constants and endpoint definitions.

The literal topic names are part of the deployed protocol and intentionally
remain unchanged. Generic ``sbkit.ros`` modules load this module only when the
grinder vendor package is present.
"""

from __future__ import annotations


TOPIC_VFD_RUN_SPEED = "/vfd/run_speed"
TOPIC_VFD_STATUS = "/vfd/status"
TOPIC_GRINDER_DISC_LIFT = "/grinder/disc_lift"
TOPIC_GRINDER_LIGHT = "/grinder/light"
TOPIC_GRINDER_RESET = "/grinder/reset"
TOPIC_GRINDER_LEFT_SPEED = "/grinder/left_speed"
TOPIC_GRINDER_RIGHT_SPEED = "/grinder/right_speed"
TOPIC_GRINDER_LEFT_FAULT = "/grinder/left_fault"
TOPIC_GRINDER_RIGHT_FAULT = "/grinder/right_fault"
TOPIC_GRINDER_LEFT_VOLTAGE = "/grinder/left_voltage"
TOPIC_GRINDER_RIGHT_VOLTAGE = "/grinder/right_voltage"
TOPIC_GRINDER_LEFT_CURRENT = "/grinder/left_current"
TOPIC_GRINDER_RIGHT_CURRENT = "/grinder/right_current"
TOPIC_GRINDER_BUS_VOLTAGE = "/grinder/bus_voltage"
TOPIC_GRINDER_VFD_CURRENT = "/grinder/vfd_current"
TOPIC_GRINDER_DISC_RPM = "/grinder/disc_rpm"
TOPIC_VFD_BUS_VOLTAGE = "/vfd/bus_voltage"
TOPIC_VFD_CURRENT = "/vfd/current"


MSG_DEFS: list[tuple[str, str, str]] = [
    (TOPIC_GRINDER_LEFT_SPEED, "subscribe", "左电机转速"),
    (TOPIC_GRINDER_RIGHT_SPEED, "subscribe", "右电机转速"),
    (TOPIC_GRINDER_LEFT_FAULT, "subscribe", "左电机故障码"),
    (TOPIC_GRINDER_RIGHT_FAULT, "subscribe", "右电机故障码"),
    (TOPIC_GRINDER_LEFT_VOLTAGE, "subscribe", "左电机电压"),
    (TOPIC_GRINDER_RIGHT_VOLTAGE, "subscribe", "右电机电压"),
    (TOPIC_GRINDER_LEFT_CURRENT, "subscribe", "左电机电流"),
    (TOPIC_GRINDER_RIGHT_CURRENT, "subscribe", "右电机电流"),
    (TOPIC_GRINDER_BUS_VOLTAGE, "subscribe", "变频母线电压"),
    (TOPIC_GRINDER_VFD_CURRENT, "subscribe", "变频输出电流"),
    (TOPIC_GRINDER_DISC_RPM, "subscribe", "作业电机转速"),
    (TOPIC_VFD_BUS_VOLTAGE, "subscribe", "VFD母线电压"),
    (TOPIC_VFD_CURRENT, "subscribe", "VFD运行电流"),
    (TOPIC_VFD_RUN_SPEED, "publish", "VFD转速指令"),
    (TOPIC_VFD_STATUS, "publish", "VFD开关指令"),
    (TOPIC_GRINDER_DISC_LIFT, "publish", "磨盘升降指令"),
    (TOPIC_GRINDER_LIGHT, "publish", "前照灯开关指令"),
    (TOPIC_GRINDER_RESET, "publish", "左右电机复位指令"),
]


def register() -> None:
    """Merge these endpoints into the generic ``robot_msg`` registry."""

    from ...state.robot_msg import register_message_defs

    register_message_defs(MSG_DEFS)


__all__ = [
    "MSG_DEFS",
    "TOPIC_GRINDER_BUS_VOLTAGE",
    "TOPIC_GRINDER_DISC_LIFT",
    "TOPIC_GRINDER_DISC_RPM",
    "TOPIC_GRINDER_LEFT_CURRENT",
    "TOPIC_GRINDER_LEFT_FAULT",
    "TOPIC_GRINDER_LEFT_SPEED",
    "TOPIC_GRINDER_LEFT_VOLTAGE",
    "TOPIC_GRINDER_LIGHT",
    "TOPIC_GRINDER_RESET",
    "TOPIC_GRINDER_RIGHT_CURRENT",
    "TOPIC_GRINDER_RIGHT_FAULT",
    "TOPIC_GRINDER_RIGHT_SPEED",
    "TOPIC_GRINDER_RIGHT_VOLTAGE",
    "TOPIC_GRINDER_VFD_CURRENT",
    "TOPIC_VFD_BUS_VOLTAGE",
    "TOPIC_VFD_CURRENT",
    "TOPIC_VFD_RUN_SPEED",
    "TOPIC_VFD_STATUS",
    "register",
]
