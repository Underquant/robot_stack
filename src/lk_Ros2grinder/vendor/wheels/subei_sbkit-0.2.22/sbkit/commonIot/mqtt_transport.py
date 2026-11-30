"""MQTT connection lifecycle, identity and device-number reconnection."""

from __future__ import annotations

import json
import threading
import time
from dataclasses import replace

import paho.mqtt.client as mqtt

from ..common import log
from . import mqtt_callbacks as callbacks
from . import mqtt_state as state
from .device_no import generate_device_no
from .mqtt_protocol_codec import mqtt_iso_time
from .mqtt_settings import MqttSettings


def util_iso_time(ts: float | None = None) -> str:
    return mqtt_iso_time(ts)


def init_mqtt(settings: MqttSettings) -> bool:
    """Initialize and asynchronously connect the process-wide MQTT client."""

    with state.client_lock:
        if state.client is not None:
            return True

        state.mqtt_host = settings.host
        state.mqtt_port = int(settings.port)
        state.mqtt_username = settings.username
        state.mqtt_password = settings.password
        state.mqtt_topic_prefix = settings.topic_prefix
        state.device_no = settings.device_no or generate_device_no()
        state.robot_name = settings.robot_name
        state.robot_type = settings.robot_type
        state.mqtt_config = replace(settings)

        try:
            state.mqtt_client_id = (
                settings.client_id
                or f"sb_{state.device_no}_{int(time.time())}"
            )
            options = {
                "client_id": state.mqtt_client_id,
                "clean_session": settings.clean_session,
            }
            callback_api = getattr(mqtt, "CallbackAPIVersion", None)
            if callback_api is not None:
                options["callback_api_version"] = callback_api.VERSION2
            client = mqtt.Client(**options)
            state.client = client
            client.on_connect = callbacks.on_connect
            client.on_disconnect = callbacks.on_disconnect
            client.on_message = callbacks.on_message
            try:
                client.on_log = callbacks.on_log
            except AttributeError:
                pass

            if state.mqtt_username:
                client.username_pw_set(
                    state.mqtt_username,
                    state.mqtt_password,
                )
            if settings.use_tls:
                client.tls_set(
                    ca_certs=settings.ca_certs or None,
                    certfile=settings.certfile or None,
                    keyfile=settings.keyfile or None,
                )
                client.tls_insecure_set(settings.tls_insecure)
            if settings.will_topic:
                will_payload = settings.will_payload
                if not isinstance(will_payload, str):
                    will_payload = json.dumps(
                        will_payload,
                        ensure_ascii=False,
                        default=str,
                    )
                client.will_set(
                    settings.will_topic,
                    will_payload,
                    qos=settings.will_qos,
                    retain=settings.will_retain,
                )

            client.reconnect_delay_set(
                min_delay=settings.reconnect_min_delay,
                max_delay=settings.reconnect_max_delay,
            )
            client.connect_async(
                state.mqtt_host,
                state.mqtt_port,
                keepalive=settings.keepalive,
            )
            client.loop_start()

            state.connected = False
            state.offline = True
            state.offline_since = 0.0
            state.fail_count = 0
            state.last_error = ""
            log(
                "mqtt",
                "START",
                "正在连接云端 ...（断线退避 "
                f"{settings.reconnect_min_delay}s→"
                f"{settings.reconnect_max_delay}s）",
            )
            return True
        except Exception as exc:
            log("mqtt", "ERROR", f"MQTT 初始化失败: {exc}")
            state.client = None
            return False


def stop_mqtt() -> None:
    with state.client_lock:
        client = state.client
        if client is None:
            return
        state.client = None
        state.connected = False
        state.offline = True
        state.offline_since = 0.0
        state.count_locked("disconnect")

    try:
        client.disconnect()
        client.loop_stop()
    except Exception:
        pass
    log("mqtt", "STOP", "MQTT 已断开")


def set_robot_name(name: str) -> None:
    with state.client_lock:
        state.robot_name = name
        if state.mqtt_config is not None:
            state.mqtt_config = replace(state.mqtt_config, robot_name=name)


def set_robot_type(robot_type: str) -> None:
    with state.client_lock:
        state.robot_type = robot_type
        if state.mqtt_config is not None:
            state.mqtt_config = replace(
                state.mqtt_config,
                robot_type=robot_type,
            )


def is_connected() -> bool:
    with state.client_lock:
        return state.connected


def is_offline() -> bool:
    with state.client_lock:
        return state.offline


def get_link_status() -> dict:
    with state.client_lock:
        now = time.time()
        config = state.mqtt_config
        return {
            "device_no": state.device_no,
            "topic_prefix": state.mqtt_topic_prefix,
            "client_id": state.mqtt_client_id,
            "connected": state.connected,
            "offline": state.offline,
            "host": state.mqtt_host,
            "port": state.mqtt_port,
            "connect_time": state.connect_time,
            "offline_since": state.offline_since,
            "offline_seconds": (
                round(now - state.offline_since, 1)
                if state.offline and state.offline_since
                else 0.0
            ),
            "fail_count": state.fail_count,
            "last_error": state.last_error,
            "backoff": {
                "min": (
                    config.reconnect_min_delay
                    if config is not None
                    else state.backoff_min
                ),
                "max": (
                    config.reconnect_max_delay
                    if config is not None
                    else state.backoff_max
                ),
            },
            "keepalive": int(config.keepalive) if config else 60,
            "clean_session": bool(config.clean_session) if config else True,
            "tls": bool(config and config.use_tls),
            "subscriptions": list(state.subscriptions.filters()),
            "counters": dict(state.counters),
        }


def set_device_no(
    device_no: str,
    reconnect_delay_s: float = 2.0,
) -> None:
    normalized = str(device_no or "").strip()
    if not normalized:
        log("mqtt", "WARN", "忽略空设备编号")
        return
    with state.client_lock:
        state.device_no = normalized
        state.mqtt_topic_prefix = f"robot/{normalized}"
        if state.mqtt_config is not None:
            state.mqtt_config = replace(
                state.mqtt_config,
                device_no=normalized,
                topic_prefix=state.mqtt_topic_prefix,
            )
        state.subscriptions.clear()
        state.device_change_generation += 1
        generation = state.device_change_generation
    threading.Thread(
        target=_reconnect_later,
        args=(reconnect_delay_s, generation),
        name="mqtt-device-no-reconnect",
        daemon=True,
    ).start()


def _reconnect_later(delay_s: float, generation: int) -> None:
    time.sleep(max(0.0, float(delay_s)))
    try:
        with state.client_lock:
            if generation != state.device_change_generation:
                return
            if state.mqtt_config is not None:
                settings = replace(
                    state.mqtt_config,
                    host=state.mqtt_host,
                    port=state.mqtt_port,
                    username=state.mqtt_username,
                    password=state.mqtt_password,
                    topic_prefix=state.mqtt_topic_prefix,
                    device_no=state.device_no,
                    robot_name=state.robot_name,
                    robot_type=state.robot_type,
                )
            else:
                settings = MqttSettings(
                    host=state.mqtt_host,
                    port=state.mqtt_port,
                    username=state.mqtt_username,
                    password=state.mqtt_password,
                    topic_prefix=state.mqtt_topic_prefix,
                    device_no=state.device_no,
                    robot_name=state.robot_name,
                    robot_type=state.robot_type,
                )
        stop_mqtt()
        if not init_mqtt(settings):
            log("mqtt", "ERROR", "按新设备编号重连失败")
    except Exception as exc:
        log("mqtt", "ERROR", f"按新编号重连失败: {exc}")


__all__ = [
    "_reconnect_later",
    "get_link_status",
    "init_mqtt",
    "is_connected",
    "is_offline",
    "set_device_no",
    "set_robot_name",
    "set_robot_type",
    "stop_mqtt",
    "util_iso_time",
]
