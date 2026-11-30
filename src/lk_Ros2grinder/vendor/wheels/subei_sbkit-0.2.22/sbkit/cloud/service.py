"""MQTT service lifecycle and wiring."""

from __future__ import annotations

import time

from ..common import log
from ..commonIot import (
    MqttSettings,
    RrpcTopics,
    init_mqtt,
    is_connected,
    set_connect_callback,
    set_message_callback,
    stop_mqtt,
    subscribe_raw,
)
from ..ros import APP_VERSION
from ..ros import config as ros_config
from . import outbox
from .context import (
    op_log,
    set_lidar_apply,
    set_operation_log,
)
from .firmware import reconcile_on_boot
from .ingress import handle_mqtt_message
from .push_util import set_envelope_context
from .status import publish_online_notice

_running = False


def settings_from_config() -> MqttSettings:
    return MqttSettings(
        host=ros_config.MQTT_HOST,
        port=ros_config.MQTT_PORT,
        username=ros_config.MQTT_USERNAME,
        password=ros_config.MQTT_PASSWORD,
        topic_prefix=ros_config.MQTT_TOPIC_PREFIX,
        device_no=ros_config.DEVICE_NO,
        robot_name=ros_config.ROBOT_NAME,
        robot_type=ros_config.ROBOT_TYPE,
    )


def _on_mqtt_connected() -> None:
    topics = RrpcTopics(ros_config.DEVICE_NO)
    request_subscription = topics.request_subscription
    subscribe_raw(request_subscription, qos=1)
    log("mqtt", "SUB", f"已订阅 {request_subscription}")

    try:
        reconcile_on_boot()
    except Exception as exc:
        log("mqtt", "ERROR", f"固件升级会话对齐失败: {exc}")
    try:
        outbox.flush()
    except Exception as exc:
        log("mqtt", "ERROR", f"离线补发启动失败: {exc}")

    publish_online_notice()
    op_log("CONNECT", "mqtt", "MQTT 已连接，指令订阅完成")


def start_mqtt_service(
    *,
    settings: MqttSettings | None = None,
    operation_log=None,
    lidar_apply=None,
) -> bool:
    global _running

    if _running:
        log("mqtt", "START", "MQTT 服务已在运行")
        return False
    if operation_log is not None:
        set_operation_log(operation_log)
    if lidar_apply is not None:
        set_lidar_apply(lidar_apply)

    config = settings or settings_from_config()
    set_envelope_context(
        device_no=config.device_no,
        robot_name=config.robot_name,
        app_version=APP_VERSION,
        topic_prefix=config.topic_prefix,
    )
    set_message_callback(handle_mqtt_message)
    set_connect_callback(_on_mqtt_connected)

    if not init_mqtt(config):
        log("mqtt", "ERROR", "MQTT 初始化失败，服务未启动")
        return False
    _running = True
    log("mqtt", "START", "MQTT 服务已启动")
    return True


def stop_mqtt_service(reason: str = "shutdown") -> None:
    global _running

    if _running and is_connected():
        try:
            publish_online_notice(online=False, reason=reason)
            time.sleep(0.2)
        except Exception as exc:
            log("mqtt", "WARN", f"优雅下线通知发送失败: {exc}")
    _running = False
    stop_mqtt()
    log("mqtt", "STOP", "MQTT 服务已停止")


__all__ = [
    "set_lidar_apply",
    "set_operation_log",
    "settings_from_config",
    "start_mqtt_service",
    "stop_mqtt_service",
]
