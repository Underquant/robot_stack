"""仿真 LIO 后端：用 Gazebo 里程计 + 仿真点云，输出与 FAST-LIO 完全相同的接口
（/Odometry: camera_init->body(imu_link)，/cloud_registered: camera_init 系），lio_adapter 与下游无需修改。
可加入噪声/漂移以测试全局定位纠偏。"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from tf2_ros import Buffer, TransformListener


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def T_of(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(q)
    T[:3, 3] = p
    return T


class SimLio(Node):
    def __init__(self):
        super().__init__('sim_lio')
        self.declare_parameters('', [('yaw_drift_per_m', 0.002), ('pos_drift_per_m', 0.005)])
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.T_b_imu = self.T_imu_lidar = None
        self.T0_inv = None
        self.drift = np.eye(4)
        self.last_xy = None
        self.T_w_imu = None
        self.odom_pub = self.create_publisher(Odometry, 'Odometry', 50)
        self.cloud_pub = self.create_publisher(PointCloud2, 'cloud_registered', qos_profile_sensor_data)
        self.create_subscription(Odometry, 'sim/odom', self.on_odom, 50)
        self.create_subscription(PointCloud2, 'livox/points', self.on_cloud, qos_profile_sensor_data)

    def ext(self):
        if self.T_b_imu is not None:
            return True
        try:
            a = self.buf.lookup_transform('base_footprint', 'imu_link', rclpy.time.Time())
            b = self.buf.lookup_transform('imu_link', 'livox_frame', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return False
        tf = lambda t: T_of([t.translation.x, t.translation.y, t.translation.z],  # noqa: E731
                            [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
        self.T_b_imu, self.T_imu_lidar = tf(a.transform), tf(b.transform)
        return True

    def on_odom(self, m):
        if not self.ext():
            return
        p, q = m.pose.pose.position, m.pose.pose.orientation
        T_o_b = T_of([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
        if self.last_xy is not None:  # 注入随里程增长的漂移
            d = np.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
            a = d * self.get_parameter('yaw_drift_per_m').value
            D = np.eye(4)
            D[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
            D[0, 3] = d * self.get_parameter('pos_drift_per_m').value
            self.drift = self.drift @ D
        self.last_xy = (p.x, p.y)
        T_o_imu = self.drift @ T_o_b @ self.T_b_imu
        if self.T0_inv is None:
            self.T0_inv = np.linalg.inv(T_o_imu)
        self.T_w_imu = self.T0_inv @ T_o_imu  # camera_init = 初始 IMU 位姿
        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id, o.child_frame_id = 'camera_init', 'body'
        t = self.T_w_imu[:3, 3]
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, t)
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = map(float, R_to_quat(self.T_w_imu[:3, :3]))
        R = self.T_w_imu[:3, :3]  # twist：转为世界系线速度，与 FAST-LIO 一致
        v = R @ np.array([m.twist.twist.linear.x, 0, 0])
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, v)
        o.twist.twist.angular.z = m.twist.twist.angular.z
        self.odom_pub.publish(o)

    def on_cloud(self, m):
        if not self.ext() or self.T_w_imu is None:
            return
        # Fortress gpu_lidar 点云含 intensity/ring 等不同类型字段，read_points_numpy 不支持，取结构化数组
        arr = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(arr) == 0:
            return
        pts = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float64)
        pts = pts[np.isfinite(pts).all(1) & (np.linalg.norm(pts, axis=1) < 39.5)]
        T = self.T_w_imu @ self.T_imu_lidar
        pts = (T[:3, :3] @ pts.T).T + T[:3, 3]
        h = m.header
        h.frame_id = 'camera_init'
        self.cloud_pub.publish(pc2.create_cloud_xyz32(h, pts.astype(np.float32)))


def main():
    rclpy.init()
    rclpy.spin(SimLio())
    rclpy.try_shutdown()
