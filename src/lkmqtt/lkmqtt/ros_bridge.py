"""ROS 2 桥接模块：MQTT <-> ROS 双向转发。

依赖 ROS 2 Humble 环境（rclpy）。先 source /opt/ros/humble/setup.bash。

转发规则由 bridge.json 配置：
- mqtt_to_ros：收到 MQTT 消息 -> 发布到 ROS 话题
- ros_to_mqtt：订阅 ROS 话题 -> 发布到 MQTT 主题
"""
import json
import threading
from typing import Any, Callable

# ROS 依赖在函数内导入，未装 ROS 也能导入本模块做纯 MQTT 用
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    _HAS_ROS = True
except Exception:
    rclpy = None
    Node = object
    _HAS_ROS = False


# 消息类型注册表：映射 ros_type 字符串 -> 构造/序列化/反序列化函数
def _str_to_msg(s: str):
    m = String()
    m.data = s
    return m


def _msg_to_str(m) -> str:
    return getattr(m, "data", str(m))


TYPE_REGISTRY = {
    "std_msgs/msg/String": (_str_to_msg, _msg_to_str),
}


class RosBridge:
    """一个 ROS 节点，内嵌 MQTT 客户端，按 bridge.json 双向转发。"""

    def __init__(self, mqtt_client, bridge_conf: dict, node_name: str = "lkmqtt_receiver"):
        self.mqtt = mqtt_client
        self.conf = bridge_conf
        self._node = None
        self._spinner = None

        if not _HAS_ROS:
            print("[警告] 未检测到 rclpy，ROS 桥接不可用。请先 source /opt/ros/humble/setup.bash")
            return

        rclpy.init(args=None)
        self._node = Node(node_name)

        self._mqtt_to_ros_rules = bridge_conf.get("mqtt_to_ros", [])
        self._ros_to_mqtt_rules = bridge_conf.get("ros_to_mqtt", [])

        # ROS 侧订阅 -> 转发到 MQTT
        self._ros_subs = []
        for rule in self._ros_to_mqtt_rules:
            ros_type = rule.get("ros_type", "std_msgs/msg/String")
            deser = TYPE_REGISTRY.get(ros_type, (None, None))[1]
            if deser is None:
                print(f"[警告] 未注册的 ros_type: {ros_type}，跳过 {rule.get('ros_topic')}")
                continue
            sub = self._node.create_subscription(
                String, rule["ros_topic"],
                self._make_ros_cb(rule["mqtt_topic"], deser), 10)
            self._ros_subs.append(sub)
            print(f"[ROS->MQTT] {rule['ros_topic']} -> {rule['mqtt_topic']}")

        # MQTT 侧 -> 发布到 ROS
        self._ros_pubs = {}
        for rule in self._mqtt_to_ros_rules:
            ros_type = rule.get("ros_type", "std_msgs/msg/String")
            ser = TYPE_REGISTRY.get(ros_type, (None, None))[0]
            if ser is None:
                print(f"[警告] 未注册的 ros_type: {ros_type}，跳过 {rule.get('ros_topic')}")
                continue
            self._ros_pubs[rule["mqtt_topic"]] = (
                self._node.create_publisher(String, rule["ros_topic"], 10), ser)
            print(f"[MQTT->ROS] {rule['mqtt_topic']} -> {rule['ros_topic']}")

        self._spinner = threading.Thread(target=rclpy.spin, args=(self._node,), daemon=True)
        self._spinner.start()

    # ---------- ROS -> MQTT ----------
    def _make_ros_cb(self, mqtt_topic: str, deser: Callable):
        def _cb(msg):
            payload = deser(msg)
            try:
                payload = json.loads(payload)
            except Exception:
                pass
            if self.mqtt and self.mqtt.is_connected():
                self.mqtt.publish(mqtt_topic, payload)
        return _cb

    # ---------- MQTT -> ROS ----------
    def on_mqtt_message(self, topic: str, payload: Any):
        """由 MQTT 客户端回调调用：按匹配规则发布到 ROS。"""
        for rule in self._mqtt_to_ros_rules:
            if _topic_matches(rule["mqtt_topic"], topic):
                entry = self._ros_pubs.get(rule["mqtt_topic"])
                if not entry:
                    continue
                pub, ser = entry
                if isinstance(payload, (dict, list)):
                    payload = json.dumps(payload, ensure_ascii=False)
                pub.publish(ser(str(payload)))
                print(f"[转发到ROS] {topic} -> {rule['ros_topic']}")
                return

    def shutdown(self):
        if self._node is not None:
            self._node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


def _topic_matches(pattern: str, topic: str) -> bool:
    """简单 MQTT 主题通配匹配（支持 + 和 #）。"""
    pp = pattern.strip("/").split("/")
    tt = topic.strip("/").split("/")
    for i, p in enumerate(pp):
        if p == "#":
            return True
        if i >= len(tt):
            return False
        if p == "+":
            continue
        if p != tt[i]:
            return False
    return len(pp) == len(tt)
