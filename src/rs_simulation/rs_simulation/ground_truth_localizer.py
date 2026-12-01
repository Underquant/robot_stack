"""仿真直通真值定位：跳过 FAST-LIO + KISS-Matcher/small_gicp 重定位整条链路，
直接用 Gazebo 的 /ground_truth/odom 当作 map 系位姿，发布与 relocalization.cpp
完全一致的对外接口（/global_pose、map->odom TF、/localization/ready、
/localization/state、/localization/status），这样 coverage_node、
mission_manager、rs_app_bridge 等下游节点不用关心当前走的是真实定位链路还是
仿真直通模式。

背景（见《系统运行逻辑复盘.md》第四节）：仿真里 Gazebo 点云的噪声特性和真实
Livox 点云差异大，KISS-Matcher 全局初始化在仿真点云上经常收不到足够内点，
反复重定位失败。这一轮的目标是把 App 接口跑通，不是验证定位算法鲁棒性，所以
直接吃真值更划算——等接口联调完、真要测试定位算法本身时，再切回
sim_lio.py + relocalization 的真实链路（它本身就带了 yaw_drift_per_m /
pos_drift_per_m 的漂移模拟，用于那项测试）。

只在 use_sim_time:=true 且显式要求（ground_truth_localization:=true）时启用，
不会影响实车路径；实车路径完全不引用本文件。

用法（替代 relocalization 节点，不需要 lio_bridge/FAST-LIO/KISS-Matcher）：
  ros2 run rs_simulation ground_truth_localizer --ros-args -p use_sim_time:=true

可选参数：
  pos_noise_std    (m)   给 x/y 叠加的高斯噪声标准差，默认 0（纯真值，方便联调）
  yaw_noise_std    (rad) 给 yaw 叠加的高斯噪声标准差，默认 0
  confidence       (0~100) 固定置信度，默认 97（落在 90~100 区间，呼应真实定位
                    的换算范围，但不依赖任何点云匹配——仿真直通模式没有 overlap
                    可算，直接给一个区间内的固定值，state 恒为 TRACKING）
  publish_rate      (Hz)  发布频率，默认跟 /ground_truth/odom 一致（不限频）
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from rs_interfaces.msg import LocalizationStatus


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_of(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class GroundTruthLocalizer(Node):
    def __init__(self):
        super().__init__('ground_truth_localizer')
        self.declare_parameter('pos_noise_std', 0.0)
        self.declare_parameter('yaw_noise_std', 0.0)
        self.declare_parameter('confidence', 97.0)
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_topic', 'ground_truth/odom')
        pos_std = float(self.get_parameter('pos_noise_std').value)
        yaw_std = float(self.get_parameter('yaw_noise_std').value)
        self.confidence = float(self.get_parameter('confidence').value)
        if not (90.0 <= self.confidence <= 100.0):
            self.get_logger().warning(
                f'confidence={self.confidence} 超出产品约定的 90~100 区间，已钳制')
            self.confidence = min(100.0, max(90.0, self.confidence))
        self.base_frame = self.get_parameter('base_frame').value
        self._pos_std, self._yaw_std = pos_std, yaw_std
        self._rng = np.random.default_rng()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.broadcaster = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseStamped, 'global_pose', 10)
        self.ready_pub = self.create_publisher(Bool, 'localization/ready', latched)
        self.state_pub = self.create_publisher(String, 'localization/state', latched)
        self.status_pub = self.create_publisher(LocalizationStatus, 'localization/status', latched)

        self._ready = False
        self._got_first = False
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._on_odom, 50)
        self.get_logger().warning(
            '仿真直通真值定位已启用：/global_pose 直接来自 Gazebo 真值（可选叠加噪声），'
            '不经过 FAST-LIO / KISS-Matcher / small_gicp。仅用于 App 接口联调，'
            '不代表真实定位算法的表现。')

    def _set_ready(self, ready):
        if self._ready == ready:
            return
        self._ready = ready
        self.ready_pub.publish(Bool(data=ready))

    def _publish_state(self, state):
        self.state_pub.publish(String(data=state))

    def _on_odom(self, msg: Odometry):
        if not self._got_first:
            self._got_first = True
            self._publish_state('TRACKING')
            self._set_ready(True)

        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        x, y, yaw = p.x, p.y, yaw_of(q)
        if self._pos_std > 0.0:
            x += float(self._rng.normal(0.0, self._pos_std))
            y += float(self._rng.normal(0.0, self._pos_std))
        if self._yaw_std > 0.0:
            yaw += float(self._rng.normal(0.0, self._yaw_std))

        stamp = msg.header.stamp
        qz, qw = quat_of(yaw)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, 0.0
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self.pose_pub.publish(pose)

        # map->odom：仿真直通模式下 odom 系直接等于 map 系（跳过 lio_bridge 的 odom 累积），
        # 这里把 map->odom 设为单位阵，odom->base 交给下游（若没有别的节点发，TF 树在
        # odom 这一跳会缺失——仿真直通模式的使用前提是关掉 lio_bridge/relocalization，
        # 由本节点同时承担 map->odom 和 odom->base_footprint 两段）。
        now = self.get_clock().now().to_msg()
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = stamp
        t_map_odom.header.frame_id = 'map'
        t_map_odom.child_frame_id = 'odom'
        t_map_odom.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(t_map_odom)

        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = stamp
        t_odom_base.header.frame_id = 'odom'
        t_odom_base.child_frame_id = self.base_frame
        t_odom_base.transform.translation.x = x
        t_odom_base.transform.translation.y = y
        t_odom_base.transform.rotation.z = qz
        t_odom_base.transform.rotation.w = qw
        self.broadcaster.sendTransform(t_odom_base)

        status = LocalizationStatus()
        status.header.stamp = now
        status.header.frame_id = 'map'
        status.state = 'TRACKING'
        status.ready = True
        status.confidence = self.confidence
        status.overlap = 1.0 if self._pos_std == 0.0 and self._yaw_std == 0.0 else 0.95
        status.source = 'sim_ground_truth'
        self.status_pub.publish(status)


def main():
    rclpy.init()
    node = GroundTruthLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
