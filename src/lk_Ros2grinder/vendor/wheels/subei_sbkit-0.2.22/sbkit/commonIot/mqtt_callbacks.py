"""Paho callbacks and connection-state transitions."""

from __future__ import annotations

import time

import paho.mqtt.client as mqtt

from ..common import log, log_exception
from . import mqtt_state as state


def _mark_online() -> tuple[bool, float]:
    with state.client_lock:
        state.connected = True
        state.connect_time = time.time()
        was_offline = state.offline
        downtime = (
            state.connect_time - state.offline_since
            if state.offline_since > 0
            else 0.0
        )
        state.offline = False
        state.offline_since = 0.0
        state.fail_count = 0
        state.last_error = ""
        state.count_locked("connect")
        if was_offline and downtime > 0:
            state.count_locked("reconnect")
        return was_offline, downtime


def _mark_offline(reason: str) -> None:
    with state.client_lock:
        state.connected = False
        state.fail_count += 1
        state.last_error = reason
        state.count_locked("disconnect")
        now = time.time()
        should_log = False
        retry_log = False
        if not state.offline:
            state.offline = True
            state.offline_since = now
            state.last_offline_log_t = now
            should_log = True
        elif (
            now - state.last_offline_log_t
            >= state.offline_log_interval
        ):
            state.last_offline_log_t = now
            retry_log = True
        fail_count = state.fail_count
        config = state.mqtt_config
        backoff_min = (
            config.reconnect_min_delay if config is not None else state.backoff_min
        )
        backoff_max = (
            config.reconnect_max_delay if config is not None else state.backoff_max
        )
    if should_log:
        log(
            "mqtt",
            "OFFLINE",
            f"MQTT 离线: {reason}；云端不可达，"
            f"按指数退避重连 {backoff_min}s→{backoff_max}s"
            "（本地功能不受影响）",
            level="WARN",
        )
    elif retry_log:
        log(
            "mqtt",
            "OFFLINE",
            f"MQTT 仍离线(第 {fail_count} 次失败): {reason}",
            level="WARN",
            console=False,
        )


def _fire_connect_callback() -> None:
    with state.callback_lock:
        callback = state.connect_callback
    if callback is None:
        return
    try:
        callback()
    except Exception as exc:
        log_exception("mqtt", exc, "连接回调异常")


def _resubscribe() -> None:
    from .mqtt_publish import _subscribe_topic

    subscriptions = state.subscriptions.items()
    if not subscriptions:
        return
    for subscription in subscriptions:
        _subscribe_topic(
            subscription.topic_filter,
            subscription.qos,
            force=True,
        )
    log("mqtt", "SUB", f"重连补订阅 {len(subscriptions)} 个 topic")


def reason_code_value(reason_code) -> int:
    if reason_code is None:
        return 0
    if isinstance(reason_code, int):
        return reason_code
    value = getattr(reason_code, "value", None)
    if isinstance(value, int):
        return value
    try:
        return int(reason_code)
    except (TypeError, ValueError):
        return 1 if getattr(reason_code, "is_failure", True) else 0


def on_connect(client, userdata, flags, rc, properties=None):
    if not state.client_is_current(client):
        return
    reason_code = reason_code_value(rc)
    if reason_code == 0:
        was_offline, downtime = _mark_online()
        if was_offline and downtime > 0:
            log("mqtt", "CONNECT", f"重连成功（离线 {downtime:.0f}s）")
        else:
            log("mqtt", "CONNECT", "已连接云端")
        _resubscribe()
        _fire_connect_callback()
    else:
        _mark_offline(f"CONNACK rc={reason_code}")


def on_disconnect(client, userdata, *args):
    if not state.client_is_current(client):
        return
    reason_code = reason_code_value(
        args[-2] if len(args) >= 2 else args[0]
    )
    if reason_code == 0:
        with state.client_lock:
            state.connected = False
            state.count_locked("disconnect")
            if not state.offline:
                state.offline = True
                state.offline_since = time.time()
        log("mqtt", "DISCONNECT", "已断开")
    else:
        _mark_offline(f"连接断开 rc={reason_code}")


def on_log(client, userdata, level, buf):
    if not state.client_is_current(client):
        return
    if level not in (mqtt.MQTT_LOG_WARNING, mqtt.MQTT_LOG_ERR):
        return
    with state.client_lock:
        if state.offline:
            now = time.time()
            if now - state.last_offline_log_t < state.offline_log_interval:
                return
            state.last_offline_log_t = now
    log("mqtt", "WARN", f"[paho] {buf}")


def on_message(client, userdata, msg):
    if not state.client_is_current(client):
        return
    with state.callback_lock:
        callback = state.message_callback
    with state.client_lock:
        state.count_locked("received")
    if callback is not None:
        try:
            payload = msg.payload.decode("utf-8", errors="replace")
            callback(msg.topic, payload)
        except Exception as exc:
            log_exception("mqtt", exc, "消息回调异常")


def set_connect_callback(callback) -> None:
    with state.callback_lock:
        state.connect_callback = callback


def set_message_callback(callback) -> None:
    with state.callback_lock:
        state.message_callback = callback


__all__ = [
    "_fire_connect_callback",
    "_mark_offline",
    "_mark_online",
    "_resubscribe",
    "on_connect",
    "on_disconnect",
    "on_log",
    "on_message",
    "reason_code_value",
    "set_connect_callback",
    "set_message_callback",
]
