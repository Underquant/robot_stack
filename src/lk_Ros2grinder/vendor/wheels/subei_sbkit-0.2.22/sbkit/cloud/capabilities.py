"""Type-based RRPC commands and subscribeList capability response."""

from __future__ import annotations

import inspect

from ..common import log
from ..commonIot import (
    MqttCommandCapability,
    MqttMessageType,
    MqttPublishCapability,
    MqttResponse,
    MqttSubscriptionCapability,
    RrpcTopics,
    build_subscribe_list_data,
)
from ..ros import config as ros_config
from .alert import clear_history
from .context import op_log, op_log_error
from .registry import get, names

BUILTIN_TYPES = frozenset({
    MqttMessageType.SUBSCRIBE_LIST,
    MqttMessageType.ALARM_CLEAR,
})
PROTOCOL_TYPES = MqttMessageType.values()
DELEGATED_TYPES = frozenset(
    message_type.lower()
    for message_type in PROTOCOL_TYPES
    if message_type not in BUILTIN_TYPES
)


def _subscribe_list_response() -> dict:
    topics = RrpcTopics(ros_config.DEVICE_NO)
    commands = [
        MqttCommandCapability(
            match=(
                "type=configRead/configWrite/dataRead/dataUpdate/"
                "subscribeList/alarmClear"
            ),
            description=(
                "协议指令 — configRead(读配置)/configWrite(写配置)/"
                "dataRead(读状态)/dataUpdate(更新)/subscribeList(查订阅)/"
                "alarmClear(清报警)"
            ),
            example='{"type":"configRead"}',
        ),
        MqttCommandCapability(
            match="action=move/stop/lift",
            description="运动控制 — move(移动)/stop(停止)/lift(升降平台)",
            example='{"action":"move","linear_x":0.5,"angular_z":0.0}',
        ),
        MqttCommandCapability(
            match="action=nav/loc",
            description="动作指令 — nav(导航)/loc(定位)",
            example='{"action":"nav","cmd":"nav_goto","x":1.0,"y":2.0}',
        ),
        *[
            MqttCommandCapability(
                match=f"action={name}",
                description=(
                    "已注册的 action — 由上层工程经 registry.register 提供"
                ),
                example=f'{{"action":"{name}"}}',
            )
            for name in names()
        ],
    ]
    subscribes = [
        MqttSubscriptionCapability(
            topic=topics.request("{msg_id}"),
            description=(
                "唯一指令入口 — 全部指令都从本 topic 下发，"
                "由报文内容分派（见 commands）"
            ),
            example='{"type":"dataRead"}',
        ),
    ]
    publishes = [
        MqttPublishCapability(
            topic=topics.response("{msg_id}"),
            description=(
                "唯一上行出口 — 指令响应与主动推送共用此 topic，"
                "平台按报文内容区分：协议指令响应回与请求同名的 type"
                "（configRead/configWrite/dataRead/dataUpdate/"
                "subscribeList/alarmClear），action 类指令回裸结果、无 type；"
                "推送一律带 type：status(状态)/online(上线·下线)/"
                "taskResult(任务终态)/alertReport(告警即时)/"
                "mapEvent(建图结束)/mapArchiveDone(地图存档结束)"
            ),
            trigger=(
                "收到对应 rrpc/request 后同步回复；status 按心跳节拍推送；"
                "online 每次（重）连、下线为 online=false；taskResult 任务终态；"
                "alertReport 告警产生 / 恢复即时推送（见 08-告警）；"
                "mapEvent·mapArchiveDone 由 slam 建图 / 存档导出触发"
                "（地图文件本体走 HTTPS 直传，不经 MQTT），见 04-地图与建图。"
                "运行日志不经本通道，走 HTTPS 上报（见 10-HTTP接口）"
            ),
        ),
    ]
    return MqttResponse.success(
        MqttMessageType.SUBSCRIBE_LIST,
        build_subscribe_list_data(
            topics,
            commands=commands,
            subscribes=subscribes,
            publishes=publishes,
        ),
    )


async def handle_type_command(payload: dict, topic: str) -> dict:
    raw_type = payload.get("type", "")
    command_type = str(raw_type).strip().lower()

    if command_type in DELEGATED_TYPES:
        handler = get(command_type)
        if handler is None:
            log(
                "mqtt",
                "WARN",
                f"未注册的指令类型：{raw_type}；已注册 {names()}",
            )
            return MqttResponse.failure(
                raw_type or "unknown",
                f"未注册的指令类型: {raw_type}",
            )
        result = handler(payload, topic)
        if inspect.isawaitable(result):
            return await result
        return result

    if command_type == MqttMessageType.SUBSCRIBE_LIST.lower():
        return _subscribe_list_response()

    if command_type == MqttMessageType.ALARM_CLEAR.lower():
        try:
            removed = clear_history()
            log("mqtt", "ALARM", f"报警记录已清空（{removed} 条历史记录）")
            op_log(
                "ALARM_CLEAR",
                "mqtt",
                f"报警记录已清空（{removed} 条历史记录）",
            )
            return MqttResponse.success(
                MqttMessageType.ALARM_CLEAR,
                {"message": "报警记录已清空"},
            )
        except Exception as exc:
            log("mqtt", "ERROR", f"alarmClear 失败: {exc}")
            op_log_error("mqtt", f"清空报警失败: {exc}", "ALARM_CLEAR")
            return MqttResponse.failure(
                MqttMessageType.ALARM_CLEAR,
                f"清空报警失败: {exc}",
            )

    log("mqtt", "WARN", f"未知指令类型: {raw_type}")
    op_log_error("mqtt", f"未知指令类型: {raw_type}", "UNKNOWN_CMD")
    return MqttResponse.failure(
        raw_type or "unknown",
        f"未知指令类型: {raw_type}",
    )


__all__ = [
    "BUILTIN_TYPES",
    "DELEGATED_TYPES",
    "PROTOCOL_TYPES",
    "handle_type_command",
]
