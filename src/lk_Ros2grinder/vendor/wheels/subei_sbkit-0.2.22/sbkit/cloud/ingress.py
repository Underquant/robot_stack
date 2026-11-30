"""RRPC downlink parsing, content routing and response publication."""

from __future__ import annotations

import asyncio

from ..common import log
from ..commonIot import (
    MqttCommandKind,
    MqttErrorCode,
    MqttProtocolError,
    RrpcRequestProcessor,
    RrpcTopics,
    classify_mqtt_command,
    publish_raw,
)
from ..ros import config as ros_config
from .actions import (
    ACTION_ACTIONS,
    CONTROL_ACTIONS,
    action_error,
    handle_action_command,
    handle_control_command,
)
from .capabilities import PROTOCOL_TYPES, handle_type_command
from .dedup import request_dedup
from .dispatch import handle_robot_command
from .firmware import is_upgrading

_processor = RrpcRequestProcessor(request_dedup)


async def dispatch_by_content(payload: dict, topic: str) -> dict:
    route = classify_mqtt_command(payload, PROTOCOL_TYPES)
    if route.kind is MqttCommandKind.PROTOCOL:
        return await handle_type_command(payload, topic)

    action = route.action
    if route.kind is MqttCommandKind.ACTION:
        if action != "firmware" and is_upgrading():
            return action_error(
                action,
                route.cmd,
                MqttErrorCode.GATE_REJECTED,
                "设备正在固件升级，本次指令被拒绝"
                "（升级期仅受理 firmware/*）",
            )
        if action in CONTROL_ACTIONS:
            return handle_control_command(payload, topic)
        if action in ACTION_ACTIONS:
            return handle_action_command(payload, topic)
        return await handle_robot_command(action, payload, topic)

    if route.kind is MqttCommandKind.UNKNOWN_TYPE:
        return await handle_type_command(payload, topic)

    return action_error(
        "unknown",
        "",
        MqttErrorCode.INVALID_REQUEST,
        "缺少 type（协议指令）或 action（机器人指令）",
    )


def handle_mqtt_message(topic: str, payload_str: str) -> None:
    if not payload_str:
        return

    topics = RrpcTopics(ros_config.DEVICE_NO)
    try:
        processed = asyncio.run(
            _processor.process_async(
                topic,
                payload_str,
                topics,
                lambda request: dispatch_by_content(request.payload, topic),
            )
        )
    except MqttProtocolError as exc:
        log("mqtt", "WARN", f"RRPC 协议错误 [{topic}]: {exc}")
        return

    if processed.duplicate:
        log(
            "mqtt",
            "RX",
            f"重复投递 msg_id={processed.request.msg_id}，回上次结果（不重复执行）",
            level="INFO",
        )
    else:
        log("mqtt", "RX", f"[{topic}] {payload_str[:200]}", level="INFO")

    publish_raw(
        processed.request.response_topic(topics),
        processed.response,
        qos=1,
    )


__all__ = ["dispatch_by_content", "handle_mqtt_message"]
