"""传输层抽象：MQTT 只是一个实现，后续可替换为 WebSocket / gRPC / 厂商 IoT SDK。"""
import json
import logging
from abc import ABC, abstractmethod
from typing import Callable

log = logging.getLogger('cloud_transport')


class Transport(ABC):
    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def publish(self, channel: str, payload: dict, qos: int = 0, retain: bool = False) -> None: ...

    @abstractmethod
    def subscribe(self, channel: str, cb: Callable[[str, dict], None], qos: int = 1) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    connected: bool = False


class MqttTransport(Transport):
    def __init__(self, host, port=1883, client_id='robot', username='', password='', tls=False,
                 keepalive=30, will_topic='', will_payload=None):
        import paho.mqtt.client as mqtt
        self._mqtt = mqtt
        try:  # paho-mqtt 2.x
            self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=client_id, clean_session=False)
        except AttributeError:  # 1.x（Ubuntu 22.04 apt 版本）
            self.c = mqtt.Client(client_id=client_id, clean_session=False)
        if username:
            self.c.username_pw_set(username, password)
        if tls:
            self.c.tls_set()
        if will_topic:
            self.c.will_set(will_topic, json.dumps(will_payload or {}), qos=1, retain=True)
        self.host, self.port, self.keepalive = host, port, keepalive
        self.subs = {}
        self.c.on_connect = self._on_connect
        self.c.on_disconnect = lambda *a: setattr(self, 'connected', False)
        self.c.on_message = self._on_message
        self.c.reconnect_delay_set(1, 30)

    def _on_connect(self, c, u, flags, rc):
        self.connected = rc == 0
        log.info('mqtt connected rc=%s', rc)
        for t, (_, q) in self.subs.items():
            c.subscribe(t, q)

    def _on_message(self, c, u, msg):
        try:
            payload = json.loads(msg.payload.decode() or '{}')
        except ValueError:
            log.warning('bad json on %s', msg.topic)
            return
        for pattern, (cb, _) in self.subs.items():
            if self._mqtt.topic_matches_sub(pattern, msg.topic):
                cb(msg.topic, payload)

    def connect(self):
        self.c.connect_async(self.host, self.port, self.keepalive)
        self.c.loop_start()

    def publish(self, channel, payload, qos=0, retain=False):
        self.c.publish(channel, json.dumps(payload, separators=(',', ':')), qos=qos, retain=retain)

    def subscribe(self, channel, cb, qos=1):
        self.subs[channel] = (cb, qos)
        if self.connected:
            self.c.subscribe(channel, qos)

    def close(self):
        self.c.loop_stop()
        self.c.disconnect()


class LoopbackTransport(Transport):
    """单元测试/离线仿真用。"""
    def __init__(self):
        self.sent, self.subs, self.connected = [], {}, True

    def connect(self):
        pass

    def publish(self, channel, payload, qos=0, retain=False):
        self.sent.append((channel, payload))

    def subscribe(self, channel, cb, qos=1):
        self.subs[channel] = cb

    def inject(self, channel, payload):
        self.subs[channel](channel, payload)

    def close(self):
        pass
