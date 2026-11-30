"""MQTT publish, subscribe and convenient outbound payload helpers."""

from __future__ import annotations

import json

import paho.mqtt.client as mqtt

from ..common import log
from . import mqtt_state as state
from .mqtt_protocol_codec import build_mqtt_envelope
from .mqtt_protocol_types import MqttIdentity, MqttPushType
from .mqtt_topics import (
    MqttTopicError,
    validate_mqtt_topic,
    validate_mqtt_topic_filter,
)


def _subscribe_topic(
    full_topic: str,
    qos: int,
    *,
    force: bool = False,
) -> bool:
    try:
        validate_mqtt_topic_filter(full_topic)
    except MqttTopicError as exc:
        with state.client_lock:
            state.count_locked("subscribe_failed")
        log("mqtt", "WARN", f"订阅 topic 非法 [{full_topic}]: {exc}")
        return False
    if qos not in (0, 1, 2):
        with state.client_lock:
            state.count_locked("subscribe_failed")
        log("mqtt", "WARN", f"订阅参数非法 [{full_topic}] qos={qos}")
        return False
    with state.client_lock:
        client = state.client
        if client is None:
            state.count_locked("subscribe_failed")
            return False
        if (
            not force
            and state.connected
            and state.subscriptions.contains(full_topic, qos)
        ):
            return True
    try:
        result, _mid = client.subscribe(full_topic, qos=qos)
    except Exception as exc:
        with state.client_lock:
            state.count_locked("subscribe_failed")
        log("mqtt", "ERROR", f"订阅异常 [{full_topic}]: {exc}")
        return False
    if result != mqtt.MQTT_ERR_SUCCESS:
        with state.client_lock:
            state.count_locked("subscribe_failed")
        log("mqtt", "WARN", f"订阅失败 [{full_topic}] rc={result}")
        return False
    with state.client_lock:
        if state.client is not client:
            return False
        state.subscriptions.add(full_topic, qos)
        state.count_locked("subscribe_ok")
    log("mqtt", "SUB", f"已订阅 [{full_topic}] qos={qos}")
    return True


def subscribe_raw(full_topic: str, qos: int = 1) -> bool:
    return _subscribe_topic(full_topic, qos)


def _publish_topic(full_topic: str, payload: dict, qos: int) -> bool:
    try:
        validate_mqtt_topic(full_topic)
    except MqttTopicError as exc:
        with state.client_lock:
            state.count_locked("publish_failed")
        log("mqtt", "WARN", f"发布 topic 非法 [{full_topic}]: {exc}")
        return False
    if qos not in (0, 1, 2):
        with state.client_lock:
            state.count_locked("publish_failed")
        log("mqtt", "WARN", f"发布参数非法 [{full_topic}] qos={qos}")
        return False
    try:
        message = json.dumps(payload, ensure_ascii=False, default=str)
    except Exception as exc:
        with state.client_lock:
            state.count_locked("publish_failed")
        log("mqtt", "ERROR", f"报文序列化失败 [{full_topic}]: {exc}")
        return False

    with state.client_lock:
        client = state.client
        if not state.connected or client is None:
            state.count_locked("publish_failed")
            return False
    try:
        info = client.publish(full_topic, message, qos=qos)
    except Exception as exc:
        with state.client_lock:
            state.count_locked("publish_failed")
        log("mqtt", "ERROR", f"发布失败 [{full_topic}]: {exc}")
        return False
    ok = info.rc == mqtt.MQTT_ERR_SUCCESS
    with state.client_lock:
        if state.client is not client:
            return False
        state.count_locked("publish_ok" if ok else "publish_failed")
    log(
        "mqtt",
        "TX",
        f"[{full_topic}] 发布成功"
        if ok
        else f"[{full_topic}] 发布失败(rc={info.rc})",
        file=False,
    )
    return ok


def publish_raw(full_topic: str, payload: dict, qos: int = 1) -> bool:
    return _publish_topic(full_topic, payload, qos)


def publish_push(payload: dict, qos: int = 1) -> bool:
    msg_id = state.gen_push_msg_id()
    return publish_raw(state.response_topic(msg_id), payload, qos=qos)


def subscribe(topic_suffix: str, qos: int = 1) -> bool:
    with state.client_lock:
        prefix = state.mqtt_topic_prefix
    topic = f"{prefix}/{topic_suffix.lstrip('/')}"
    return _subscribe_topic(topic, qos)


def publish(topic_suffix: str, payload: dict, qos: int = 1) -> bool:
    with state.client_lock:
        prefix = state.mqtt_topic_prefix
    topic = f"{prefix}/{topic_suffix.lstrip('/')}"
    return _publish_topic(topic, payload, qos)


def publish_status(status_data: dict) -> bool:
    device_no, robot_name, robot_type = state.identity_snapshot()
    payload = build_mqtt_envelope(
        {"type": MqttPushType.STATUS, "data": status_data},
        MqttIdentity(device_no, robot_name, robot_type),
    )
    return publish_push(payload, qos=1)


def publish_online(reason: str = "") -> bool:
    device_no, robot_name, robot_type = state.identity_snapshot()
    payload = {"type": MqttPushType.ONLINE, "online": not reason}
    if reason:
        payload["reason"] = reason
    envelope = build_mqtt_envelope(
        payload,
        MqttIdentity(device_no, robot_name, robot_type),
    )
    return publish_push(envelope, qos=1)


__all__ = [
    "_publish_topic",
    "_subscribe_topic",
    "publish",
    "publish_online",
    "publish_push",
    "publish_raw",
    "publish_status",
    "subscribe",
    "subscribe_raw",
]
