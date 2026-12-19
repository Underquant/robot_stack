"""话题直发封装 —— 数据下发走 ROS2 Topic。

底盘速度 / 导航目标 / 初始位姿 / 作业状态 / 辅助开关 / 变频器控制等，
用 ros_config 里的话题名 + 消息类型，动态创建发布器。

用法（在 ROS 节点里）：
    from .topic_pub import TopicPublisher
    pub = TopicPublisher(node)
    pub.publish_twist(0.3, 0.0, 0.1)            # 底盘速度 -> /cmd_vel_manual
    pub.publish_string("/job_state", "running")  # 字符串话题
"""
import json
import importlib

from . import ros_config


def _import_msg_class(path: str):
    """从 "geometry_msgs.msg.Twist" 导入消息类。"""
    module_path, cls_name = path.rsplit(".", 1)
    module = importlib.import_module(module_path)
    return getattr(module, cls_name)


class TopicPublisher:
    """话题发布器封装 —— 按话题名动态创建发布器并缓存。"""

    def __init__(self, node):
        self._node = node
        self._pubs = {}      # topic -> publisher
        self._msg_cls = {}   # topic -> 消息类

    def _msg_class_for(self, topic: str):
        if topic not in self._msg_cls:
            path = ros_config.TOPIC_MSG_TYPES.get(topic)
            if not path:
                raise KeyError(f"话题 {topic} 未在 ros_config.TOPIC_MSG_TYPES 登记消息类型")
            self._msg_cls[topic] = _import_msg_class(path)
        return self._msg_cls[topic]

    def _publisher_for(self, topic: str):
        if topic not in self._pubs:
            msg_cls = self._msg_class_for(topic)
            self._pubs[topic] = self._node.create_publisher(msg_cls, topic, 10)
        return self._pubs[topic]

    # ---------- 底盘速度 ----------
    def publish_twist(self, linear_x: float, linear_y: float, angular_z: float):
        """发速度到 /cmd_vel_manual（geometry_msgs/Twist）。"""
        if ros_config.SIMULATION_MODE:
            print(f"[模拟] twist linear.x={linear_x} angular.z={angular_z}")
            return
        twist = self._msg_class_for(ros_config.TOPIC_CMD_VEL_MANUAL)()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.angular.z = float(angular_z)
        self._publisher_for(ros_config.TOPIC_CMD_VEL_MANUAL).publish(twist)

    def publish_stop(self):
        """发全零速度（停止）。"""
        self.publish_twist(0.0, 0.0, 0.0)

    # ---------- 导航目标 ----------
    def publish_nav_goal(self, x: float, y: float, yaw=None, frame_id: str = "map"):
        """发导航目标到 /nav_goal（geometry_msgs/PoseStamped）。"""
        if ros_config.SIMULATION_MODE:
            print(f"[模拟] nav_goal x={x} y={y} yaw={yaw}")
            return
        goal = self._msg_class_for(ros_config.TOPIC_NAV_GOAL)()
        goal.header.frame_id = frame_id
        goal.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        if yaw is not None:
            import math
            goal.pose.orientation.z = math.sin(float(yaw) / 2.0)
            goal.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self._publisher_for(ros_config.TOPIC_NAV_GOAL).publish(goal)

    # ---------- 字符串话题（JSON 数据下发）----------
    def publish_string(self, topic: str, text: str):
        """发字符串到任意已登记话题（std_msgs/String）。"""
        if ros_config.SIMULATION_MODE:
            print(f"[模拟] {topic} = {text}")
            return
        msg = self._msg_class_for(topic)()
        msg.data = str(text)
        self._publisher_for(topic).publish(msg)

    def publish_json(self, topic: str, data):
        """发 JSON 数据到任意已登记字符串话题。"""
        self.publish_string(topic, json.dumps(data, ensure_ascii=False))
