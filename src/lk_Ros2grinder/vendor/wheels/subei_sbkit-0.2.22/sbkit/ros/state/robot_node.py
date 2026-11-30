"""
Node Holder — 轻量的 ROS 节点注册中心
用于解耦 actions/ 和 core/，消除循环依赖

模式：Registry/Holder
- core/ros_twist 在初始化时注册 twist_publisher
- actions/ 通过本模块获取 twist_publisher，不再直接引用 core/
"""

import threading


class NodeHolder:
    """ROS 节点持有者 — 线程安全的单例"""

    def __init__(self):
        self._lock = threading.RLock()
        self._twist_publisher = None

    def set(self, twist_publisher):
        """注册 twist_publisher 实例"""
        with self._lock:
            self._twist_publisher = twist_publisher

    def get(self):
        """获取 twist_publisher 实例"""
        with self._lock:
            return self._twist_publisher

    def clear(self):
        """清除注册（用于清理/重启）"""
        with self._lock:
            self._twist_publisher = None


node_holder = NodeHolder()