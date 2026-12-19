"""MQTT 客户端封装：连接 / 订阅 / 发布 / 断线重连 / 连续失败放弃。

基于 paho-mqtt 2.x，懒导入以便缺依赖时优雅降级。

断线重连策略：
  - 正常断线由 paho 的 loop_start 后台线程自动重连。
  - 连续 connect 失败达到 MAX_CONNECT_FAILURES（默认 3）次后，
    触发 on_give_up 回调（业务侧可发一次停止指令），然后停止 paho 自动重连，
    不再尝试。
"""
import json
import time

# 连续连接失败多少次后放弃重连
MAX_CONNECT_FAILURES = 3


def _gen_client_id() -> str:
    """兜底随机 client_id（优先使用 protocol.CLIENT_ID）。"""
    from . import protocol
    return protocol.CLIENT_ID


class MqttClient:
    """最小封装：连接、订阅、发布、断线重连、连续失败放弃。"""

    def __init__(self, on_message=None, client_id=None, client=None,
                 on_give_up=None, max_connect_failures=MAX_CONNECT_FAILURES):
        import paho.mqtt.client as mqtt

        self._mqtt = mqtt
        self._client = client or mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id or _gen_client_id(),
            clean_session=True,
        )
        self._connected = False
        self._topic_filters = []
        self._on_message_cb = on_message
        # 连续失败放弃重连：回调 + 阈值 + 计数
        self._on_give_up = on_give_up
        self._max_connect_failures = max_connect_failures
        self._connect_fail_count = 0
        self._gave_up = False

    def _configure(self, host, port, username, password, keepalive):
        self._client.username_pw_set(username, password)
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        # paho 的 on_message 回调是 (client, userdata, msg)；
        # 业务侧 on_message 约定为 (topic, payload)，这里做适配
        self._client.on_message = self._adapt_on_message
        self._host, self._port, self._keepalive = host, port, keepalive

    def _adapt_on_message(self, client, userdata, msg):
        payload = msg.payload.decode("utf-8", errors="replace")
        if self._on_message_cb is not None:
            self._on_message_cb(msg.topic, payload)
        else:
            self._default_on_message(client, userdata, msg)

    # ---------- 内部回调 ----------
    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code == 0:
            self._connected = True
            self._connect_fail_count = 0   # 连上后清零失败计数
            print(f"[已连接] {self._host}:{self._port}")
            for tf in self._topic_filters:
                client.subscribe(tf, qos=1)
                print(f"[已订阅] {tf}")
        else:
            self._connected = False
            if self._gave_up:
                # 已放弃重连，忽略后续失败（loop_stop 后一般不会再进这里）
                return
            self._connect_fail_count += 1
            print(f"[连接失败] reason_code={reason_code} "
                  f"({self._connect_fail_count}/{self._max_connect_failures})")
            if self._connect_fail_count >= self._max_connect_failures:
                self._give_up()

    def _on_disconnect(self, client, userdata, flags, reason_code, properties=None):
        self._connected = False
        print(f"[已断开] reason_code={reason_code}")
        # paho loop_start 会在断开后自动尝试重连；
        # 重连失败的累计计数由 _on_connect 的失败分支负责（reason_code != 0）。
        # 这里无需额外处理：若达到阈值，_on_connect 里会触发 _give_up。

    def _give_up(self):
        """连续多次连接失败：发一次停止指令回调，然后彻底停止重连。"""
        if self._gave_up:
            return
        self._gave_up = True
        print(f"[放弃重连] 连续 {self._connect_fail_count} 次连接失败，停止尝试")
        # 1) 先触发业务侧回调（发停止指令，形式任意）
        if self._on_give_up is not None:
            try:
                self._on_give_up(self._connect_fail_count)
            except Exception as e:
                print(f"[放弃重连] 停止指令回调异常: {e}")
        # 2) 停止 paho 后台线程，不再自动重连
        try:
            self._client.loop_stop()
        except Exception:
            pass

    @staticmethod
    def _default_on_message(client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
            payload = json.dumps(payload, ensure_ascii=False, indent=2)
        except Exception:
            payload = msg.payload.decode("utf-8", errors="replace")
        print(f"\n[收到消息] topic={msg.topic} qos={msg.qos}")
        print(payload)

    # ---------- 公开方法 ----------
    def connect(self, host, port, username, password, keepalive=60):
        self._configure(host, port, username, password, keepalive)
        print(f"[连接中] {host}:{port} ...")
        self._client.connect_async(host, port, keepalive)
        self._client.loop_start()  # 后台线程，自动重连
        deadline = time.time() + 10
        while time.time() < deadline and not self._connected:
            time.sleep(0.1)
        return self._connected

    def is_connected(self) -> bool:
        return self._connected

    def subscribe(self, topic_filter: str, qos=1):
        self._topic_filters.append(topic_filter)
        if self._connected:
            self._client.subscribe(topic_filter, qos=qos)
            print(f"[已订阅] {topic_filter}")

    def publish(self, topic: str, payload, qos=1, retain=False) -> bool:
        if isinstance(payload, (dict, list)):
            payload = json.dumps(payload, ensure_ascii=False)
        info = self._client.publish(topic, str(payload), qos=qos, retain=retain)
        # 注意：不能在 paho 的网络循环线程里 wait_for_publish（会死锁）。
        # loop_start 后台线程下 publish 本身即异步投递，返回 MQTTMessageInfo。
        if info.rc == self._mqtt.MQTT_ERR_SUCCESS:
            print(f"[已发布] topic={topic}")
            print(f"         payload={payload}")
            return True
        print(f"[发布失败] rc={info.rc} topic={topic}")
        return False

    def disconnect(self):
        self._client.loop_stop()
        self._client.disconnect()
