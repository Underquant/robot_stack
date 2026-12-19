"""机器人端 MQTT 收发统一节点 —— 订阅下行 + 回执 + 下发 ROS + Action + 状态上报。

一个 rclpy 节点常驻，单进程同时承担全部职责（原 mqtt_bridge_node + mqtt_receiver_node 合并）：

  1. MQTT 平台收发（后台线程）
     - 订阅 /sys/{deviceNo}/rrpc/request/+，dispatch 解析下行指令
     - 回执到 rrpc/response/{msgId} + robot/{no}/resp
  2. 控制指令下发 ROS 话题
     - move / stop / lift -> /cmd_vel_manual (geometry_msgs/Twist)
     - nav / loc          -> /nav_goal       (geometry_msgs/PoseStamped)
  3. 启动/停止类指令走 ROS2 Action（0x1xxx cmd_id 协议，见 robot_actions）
  4. 位姿采集 + 周期状态上报（robot/{no}/status，对齐 sb status 心跳）
  5. ROS 双向桥接（按 bridge.json 规则转发）

用法：
    ros2 run lkmqtt mqtt_receiver_node
    或一键脚本：./start.sh
"""
import json
import os
import threading
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String

from . import protocol
from . import ros_config
from .client import MqttClient
from . import dispatcher
from . import robot_actions
from .topic_pub import TopicPublisher
from .pose_collector import PoseCollector
from .robot_state import robot_state
from .status_builder import build_status_data

# 下发 ROS 话题（对齐 sb robot_msg.py）
TOPIC_CMD_VEL_MANUAL = "/cmd_vel_manual"   # 手动速度指令 geometry_msgs/Twist
TOPIC_NAV_GOAL = "/nav_goal"               # 导航目标 geometry_msgs/PoseStamped


class MqttReceiverNode(Node):
    """机器人端 MQTT 收发统一节点（订阅 + 发布 + 下发 + Action + 状态上报）。"""

    def __init__(self):
        super().__init__("lkmqtt_receiver")

        # ---------- 参数（device_no 是 15 位数字串，必须显式声明为 STRING） ----------
        self.declare_parameter(
            "device_no", protocol.DEVICE_NO,
            descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter(
            "broker_host", protocol.BROKER_HOST,
            descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter(
            "broker_port", int(protocol.BROKER_PORT),
            descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER))
        self.declare_parameter("username", protocol.BROKER_USERNAME)
        self.declare_parameter("password", protocol.BROKER_PASSWORD)
        self.declare_parameter("client_id", protocol.CLIENT_ID + "_recv")
        self.declare_parameter("bridge_config", "")
        self.declare_parameter("status_interval", 0.5)   # 状态上报周期（秒），0 关闭

        # 读取时统一 str() 兜底：防止命令行 -p device_no:=纯数字 被推断成 int
        self.device_no = str(self.get_parameter("device_no").value)
        self.host = str(self.get_parameter("broker_host").value)
        self.port = int(self.get_parameter("broker_port").value)
        self.username = str(self.get_parameter("username").value)
        self.password = str(self.get_parameter("password").value)
        self.client_id = str(self.get_parameter("client_id").value)

        # ---------- ROS 发布器（控制指令下发） ----------
        self._cmd_vel_pub = self.create_publisher(Twist, TOPIC_CMD_VEL_MANUAL, 10)
        self._nav_goal_pub = self.create_publisher(PoseStamped, TOPIC_NAV_GOAL, 10)
        self._topic_pub = TopicPublisher(self)

        # 把 dispatcher 的控制/导航处理器接到本节点（真下发）
        dispatcher.set_twist_publisher(self)
        dispatcher.set_topic_publisher(self._topic_pub)

        # 绑定 Action 后端：slam/loc/nav/region 走 ROS2 Action Server（cmd_id 协议）
        robot_actions.bind_node(self)
        dispatcher.set_action_backend(robot_actions)

        # ---------- MQTT 客户端（后台线程） ----------
        # 连续连接失败达到阈值（默认 3 次）时，会回调 _on_mqtt_give_up 发一次停止指令，
        # 然后停止自动重连。
        self._mqtt = MqttClient(on_message=self._on_mqtt_message,
                                client_id=self.client_id,
                                on_give_up=self._on_mqtt_give_up)
        ok = self._mqtt.connect(self.host, self.port, self.username, self.password)
        if not ok:
            self.get_logger().warn("MQTT 连接失败，paho 会自动重连（连续失败将发停止指令并放弃）")

        # 订阅下行指令（protocol.SUBSCRIBE_FILTERS，默认精确到本机 DEVICE_NO）
        for tf in protocol.SUBSCRIBE_FILTERS:
            self._mqtt.subscribe(tf, qos=protocol.QOS)
            self.get_logger().info(f"订阅指令入口: {tf}")

        # ---------- ROS 双向桥接 ----------
        self._mqtt_to_ros_rules = []
        self._setup_ros_bridge()

        # ---------- 位姿采集 + 周期状态上报 ----------
        self._msg_seq = 0
        self._msg_seq_lock = threading.Lock()
        self._pose_collector = PoseCollector(node=self)
        robot_state.attach(self)
        self._confidence_watchdog = self.create_timer(
            2.0, robot_state.check_confidence_timeout)

        status_interval = float(self.get_parameter("status_interval").value)
        if status_interval > 0:
            self._status_timer = self.create_timer(
                status_interval, self._publish_status_loop)
            self.get_logger().info(f"位姿/状态上报周期: {status_interval}s")
        else:
            self._status_timer = None
            self.get_logger().info("状态上报已关闭 (status_interval=0)")

        # ---------- HTTP 日志上报（读日志文件 -> HTTP 批量上报，不走 MQTT） ----------
        # 由 PLATFORM_HTTP_HOST 环境变量控制：留空则自动关闭（内部 _http_ready 拦截）。
        try:
            from . import log_upload
            log_upload.start_log_upload()
            self.get_logger().info(
                f"HTTP 日志上报已接入 (host={log_upload.PLATFORM_HTTP_HOST or '(关闭)'})")
        except Exception as e:
            self.get_logger().warn(f"HTTP 日志上报启动失败: {e}")

        self.get_logger().info(
            f"lkmqtt 收发节点已启动 device_no={self.device_no} "
            f"broker={self.host}:{self.port} 下发话题={TOPIC_CMD_VEL_MANUAL}")

    # ---------- dispatcher 注入接口：TwistPublisher 兼容 ----------
    def set_twist(self, linear_x, linear_y, angular_z) -> bool:
        """dispatcher 调用：下发速度到 /cmd_vel_manual。返回是否受理。"""
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.angular.z = float(angular_z)
        self._cmd_vel_pub.publish(twist)
        self.get_logger().info(
            f"[下发] /cmd_vel_manual linear.x={linear_x} angular.z={angular_z}")
        return True

    def stop_manual_control(self, reason: str = "manual_stop"):
        """dispatcher 调用：停止。"""
        twist = Twist()  # 全零
        self._cmd_vel_pub.publish(twist)
        self.get_logger().info(f"[下发] /cmd_vel_manual 停止 reason={reason}")

    def _on_mqtt_give_up(self, fail_count: int):
        """MQTT 连续连接失败（默认 3 次）后的回调：发一次车机停止信号。

        此时 broker 已不可达，无法靠平台下发停止，只能本地直接发一个字符型
        话题（/robot_stop，std_msgs/String），由车机端订阅后自行处理整机停止。
        """
        self.get_logger().error(
            f"MQTT 连续 {fail_count} 次连接失败，下发车机停止指令并停止重连")
        self._topic_pub.publish_string(
            ros_config.TOPIC_ROBOT_STOP, f"mqtt_lost:{fail_count}")

    def _set_nav_goal(self, x: float, y: float, yaw=None):
        """下发导航目标到 /nav_goal。"""
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        if yaw is not None:
            import math
            goal.pose.orientation.z = math.sin(float(yaw) / 2.0)
            goal.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self._nav_goal_pub.publish(goal)
        self.get_logger().info(f"[下发] /nav_goal x={x} y={y} yaw={yaw}")

    # ---------- ROS 双向桥接（bridge.json） ----------
    def _load_bridge_config(self) -> dict:
        cfg_path = self.get_parameter("bridge_config").value
        cfg_path = cfg_path or os.environ.get("MQTT_BRIDGE_CONFIG")
        if not cfg_path:
            local = os.path.join(os.getcwd(), "bridge.json")
            if os.path.exists(local):
                cfg_path = local
        if not cfg_path:
            pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            candidate = os.path.join(pkg_dir, "bridge.json")
            if os.path.exists(candidate):
                cfg_path = candidate
        if cfg_path and os.path.exists(cfg_path):
            try:
                with open(cfg_path, "r", encoding="utf-8") as f:
                    conf = json.load(f)
                self.get_logger().info(f"已加载桥接规则: {cfg_path}")
                return conf
            except Exception as e:
                self.get_logger().warn(f"桥接规则加载失败({cfg_path}): {e}")
        return {}

    def _setup_ros_bridge(self):
        from .ros_bridge import TYPE_REGISTRY

        conf = self._load_bridge_config()
        ros_to_mqtt = conf.get("ros_to_mqtt", [])
        mqtt_to_ros = conf.get("mqtt_to_ros", [])

        # ROS -> MQTT
        for rule in ros_to_mqtt:
            ros_topic = rule.get("ros_topic")
            mqtt_topic = rule.get("mqtt_topic")
            ros_type = rule.get("ros_type", "std_msgs/msg/String")
            if not ros_topic or not mqtt_topic:
                continue
            deser = TYPE_REGISTRY.get(ros_type, (None, None))[1]
            if deser is None:
                self.get_logger().warn(f"未注册的 ros_type: {ros_type}，跳过 {ros_topic}")
                continue
            self.create_subscription(
                String, ros_topic, self._make_ros_cb(mqtt_topic, deser), 10)
            self.get_logger().info(f"[ROS->MQTT] {ros_topic} -> {mqtt_topic}")

        # MQTT -> ROS
        for rule in mqtt_to_ros:
            ros_topic = rule.get("ros_topic")
            mqtt_pattern = rule.get("mqtt_topic")
            if not ros_topic or not mqtt_pattern:
                continue
            ros_type = rule.get("ros_type", "std_msgs/msg/String")
            ser = TYPE_REGISTRY.get(ros_type, (None, None))[0]
            if ser is None:
                self.get_logger().warn(f"未注册的 ros_type: {ros_type}，跳过 {ros_topic}")
                continue
            self._mqtt_to_ros_rules.append({
                "mqtt_pattern": mqtt_pattern,
                "ros_topic": ros_topic,
                "ser": ser,
                "publisher": self.create_publisher(String, ros_topic, 10),
            })
            self.get_logger().info(f"[MQTT->ROS] {mqtt_pattern} -> {ros_topic}")

    def _make_ros_cb(self, mqtt_topic: str, deser):
        def cb(msg):
            data = deser(msg)
            self._mqtt.publish(mqtt_topic, data)
            self.get_logger().info(f"[ROS->MQTT] {mqtt_topic} <= {data}")
        return cb

    # ---------- 周期状态上报 ----------
    def _next_msg_id(self) -> int:
        with self._msg_seq_lock:
            self._msg_seq += 1
            return self._msg_seq

    def _publish_status_loop(self):
        if not self._mqtt.is_connected():
            return
        snap = self._pose_collector.snapshot()
        data = build_status_data(pose=snap)
        msg_id = self._next_msg_id()
        envelope = {
            "type": "status",
            "msg_id": msg_id,
            "timestamp": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
            "data": data,
        }
        self._mqtt.publish(protocol.rrpc_response_topic(self.device_no, msg_id), envelope)
        self._mqtt.publish(protocol.robot_status_topic(self.device_no), envelope)

    # ---------- MQTT 下行处理 ----------
    def _on_mqtt_message(self, topic: str, raw: str):
        self.get_logger().info(f"[收到下行] topic={topic}")
        self.get_logger().info(f"[收到下行] raw={raw}")

        # 解析 + 回执
        ack = dispatcher.dispatch(topic, raw)

        # 控制/导航指令真正下发 ROS（move/stop/lift 已在 dispatch 内处理，这里补 nav）
        try:
            payload = json.loads(raw)
        except Exception:
            payload = None
        if isinstance(payload, dict):
            action = str(payload.get("action", "")).strip().lower()
            cmd = str(payload.get("cmd", "")).strip().lower()
            if action == "nav" and cmd == "nav_goto":
                try:
                    x = float(payload.get("x", 0.0))
                    y = float(payload.get("y", 0.0))
                    yaw = payload.get("yaw")
                    yaw = None if yaw is None else float(yaw)
                    self._set_nav_goal(x, y, yaw)
                except (TypeError, ValueError):
                    pass
            elif action == "nav" and cmd == "nav_stop":
                self.stop_manual_control(reason="nav_stop")

        # MQTT -> ROS 桥接转发
        for rule in self._mqtt_to_ros_rules:
            if _topic_matches(rule["mqtt_pattern"], topic):
                msg = rule["ser"](raw)
                rule["publisher"].publish(msg)
                self.get_logger().info(f"[MQTT->ROS] {rule['ros_topic']} <= {raw}")

        # 回执
        if ack is not None:
            parts = topic.strip("/").split("/")
            device_no = parts[1] if len(parts) > 1 else self.device_no
            msg_id = parts[-1] if len(parts) > 1 else "reply"
            resp_topic = protocol.rrpc_response_topic(device_no, msg_id)
            self._mqtt.publish(resp_topic, ack)
            self._mqtt.publish(protocol.robot_resp_topic(device_no), ack)
            self.get_logger().info(
                f"[回执] -> {resp_topic} 内容={json.dumps(ack, ensure_ascii=False)}")

    def spin(self):
        """阻塞运行（MultiThreadedExecutor 支持 MQTT 后台线程 + ROS 回调）。"""
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(self)
        try:
            executor.spin()
        finally:
            executor.shutdown()
            self._mqtt.disconnect()


def _topic_matches(pattern: str, topic: str) -> bool:
    """MQTT 通配符匹配：# 多段、+ 单段。"""
    if pattern == topic:
        return True
    pp = pattern.split("/")
    tp = topic.split("/")
    for i, p in enumerate(pp):
        if p == "#":
            return True
        if i >= len(tp):
            return False
        if p == "+":
            continue
        if p != tp[i]:
            return False
    return len(pp) == len(tp)


def main(args=None):
    rclpy.init(args=args)
    node = MqttReceiverNode()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
