"""Grinder-specific ROS subscriptions and callbacks for ``TwistPublisher``."""

from __future__ import annotations

import json
import time

from ....common import log
from ...state.robot_msg import (
    TOPIC_FULL_PATH,
    TOPIC_JOINT_STATES,
    TOPIC_JOB_STATE,
    TOPIC_LIGHTNING_CONF,
    TOPIC_OBSTACLE_STATUS,
    TOPIC_RESUME_PATH,
    TOPIC_SEGMENT_LABELS,
    TOPIC_SEGMENT_PROGRESS,
    TOPIC_WHEEL_RPM,
    robot_msg,
)
from ...state.robot_state import robot_state
from . import topics
from .topics import (
    TOPIC_GRINDER_BUS_VOLTAGE,
    TOPIC_GRINDER_DISC_RPM,
    TOPIC_GRINDER_LEFT_CURRENT,
    TOPIC_GRINDER_LEFT_FAULT,
    TOPIC_GRINDER_LEFT_SPEED,
    TOPIC_GRINDER_LEFT_VOLTAGE,
    TOPIC_GRINDER_RIGHT_CURRENT,
    TOPIC_GRINDER_RIGHT_FAULT,
    TOPIC_GRINDER_RIGHT_SPEED,
    TOPIC_GRINDER_RIGHT_VOLTAGE,
    TOPIC_GRINDER_VFD_CURRENT,
    TOPIC_VFD_BUS_VOLTAGE,
    TOPIC_VFD_CURRENT,
)

topics.register()


class GrinderBridgeMixin:
    """Mixin used by the generic TwistPublisher when the vendor is installed."""

    def _init_grinder_subscriptions(self, qos):
        """Subscribe to grinder work-state and hardware feedback topics."""

        from std_msgs.msg import Float32, String

        try:
            self._sub_confidence = self.create_subscription(
                Float32, TOPIC_LIGHTNING_CONF, self._grinder_confidence_cb, qos)
            self._dynamic_subscriptions[TOPIC_LIGHTNING_CONF] = self._sub_confidence
            log("grinder", "SUB", "订阅成功 /lightning/confidence (std_msgs/Float32)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /lightning/confidence 失败: {e}")

        try:
            self._sub_segment = self.create_subscription(
                String, TOPIC_SEGMENT_PROGRESS, self._grinder_segment_cb, qos)
            self._dynamic_subscriptions[TOPIC_SEGMENT_PROGRESS] = self._sub_segment
            log("grinder", "SUB", "订阅成功 /segment_progress (std_msgs/String)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /segment_progress 失败: {e}")

        try:
            self._sub_obstacle = self.create_subscription(
                String, TOPIC_OBSTACLE_STATUS, self._grinder_obstacle_cb, qos)
            self._dynamic_subscriptions[TOPIC_OBSTACLE_STATUS] = self._sub_obstacle
            robot_msg.set_subscribed(TOPIC_OBSTACLE_STATUS, True)
            log("grinder", "SUB", "订阅成功 /obstacle_status (std_msgs/String JSON)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /obstacle_status 失败: {e}")

        try:
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )

            job_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
            )
            self._sub_job_state = self.create_subscription(
                String, TOPIC_JOB_STATE, self._grinder_job_state_cb, job_qos)
            self._dynamic_subscriptions[TOPIC_JOB_STATE] = self._sub_job_state
            robot_msg.set_subscribed(TOPIC_JOB_STATE, True)
            log("grinder", "SUB", "订阅成功 /job_state (std_msgs/String, TRANSIENT_LOCAL)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /job_state 失败: {e}")

        for topic, type_str in (
            (TOPIC_VFD_BUS_VOLTAGE, "std_msgs/Float32"),
            (TOPIC_VFD_CURRENT, "std_msgs/Float32"),
        ):
            try:
                self._ensure_dynamic_subscription(topic, type_str)
            except Exception:
                pass

        for topic in (
            TOPIC_GRINDER_LEFT_SPEED,
            TOPIC_GRINDER_RIGHT_SPEED,
            TOPIC_GRINDER_LEFT_FAULT,
            TOPIC_GRINDER_RIGHT_FAULT,
        ):
            try:
                from std_msgs.msg import Int16

                sub = self.create_subscription(
                    Int16,
                    topic,
                    lambda msg, current=topic: self._grinder_motor_cb(current, msg),
                    qos,
                )
                self._dynamic_subscriptions[topic] = sub
                robot_msg.set_subscribed(topic, True)
                log("grinder", "SUB", f"订阅成功 {topic} (std_msgs/Int16)")
            except Exception as e:
                log("grinder", "WARN", f"订阅 {topic} 失败: {e}")

        for topic in (
            TOPIC_GRINDER_LEFT_VOLTAGE,
            TOPIC_GRINDER_RIGHT_VOLTAGE,
            TOPIC_GRINDER_LEFT_CURRENT,
            TOPIC_GRINDER_RIGHT_CURRENT,
            TOPIC_GRINDER_BUS_VOLTAGE,
            TOPIC_GRINDER_VFD_CURRENT,
            TOPIC_GRINDER_DISC_RPM,
        ):
            try:
                from std_msgs.msg import Int16

                sub = self.create_subscription(
                    Int16,
                    topic,
                    lambda msg, current=topic: self._grinder_electrical_cb(current, msg),
                    qos,
                )
                self._dynamic_subscriptions[topic] = sub
                robot_msg.set_subscribed(topic, True)
                log("grinder", "SUB", f"订阅成功 {topic} (std_msgs/Int16)")
            except Exception as e:
                log("grinder", "WARN", f"订阅 {topic} 失败: {e}")

        try:
            from std_msgs.msg import Float32MultiArray

            self._sub_wheel_rpm = self.create_subscription(
                Float32MultiArray, TOPIC_WHEEL_RPM, self._grinder_wheel_rpm_cb, qos)
            self._dynamic_subscriptions[TOPIC_WHEEL_RPM] = self._sub_wheel_rpm
            log("grinder", "SUB", "订阅成功 /wheel_rpm (std_msgs/Float32MultiArray 左右轮速)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /wheel_rpm 失败: {e}")

        try:
            from sensor_msgs.msg import JointState

            self._sub_joint_states = self.create_subscription(
                JointState, TOPIC_JOINT_STATES, self._grinder_joint_states_cb, qos)
            self._dynamic_subscriptions[TOPIC_JOINT_STATES] = self._sub_joint_states
            robot_msg.set_subscribed(TOPIC_JOINT_STATES, True)
            log("grinder", "SUB", "订阅成功 /joint_states (sensor_msgs/JointState)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /joint_states 失败: {e}")

        try:
            from visualization_msgs.msg import Marker

            self._sub_full_path = self.create_subscription(
                Marker, TOPIC_FULL_PATH, self._grinder_full_path_cb, qos)
            self._dynamic_subscriptions[TOPIC_FULL_PATH] = self._sub_full_path
            log("grinder", "SUB", "订阅成功 /full_path (visualization_msgs/Marker)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /full_path 失败（visualization_msgs 可能未安装）: {e}")

        try:
            from visualization_msgs.msg import MarkerArray

            self._sub_seg_labels = self.create_subscription(
                MarkerArray, TOPIC_SEGMENT_LABELS, self._grinder_segment_labels_cb, qos)
            self._dynamic_subscriptions[TOPIC_SEGMENT_LABELS] = self._sub_seg_labels
            log("grinder", "SUB", "订阅成功 /segment_labels (visualization_msgs/MarkerArray)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /segment_labels 失败（visualization_msgs 可能未安装）: {e}")

        try:
            from nav_msgs.msg import Path
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

            resume_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._sub_resume_path = self.create_subscription(
                Path, TOPIC_RESUME_PATH, self._grinder_resume_path_cb, resume_qos)
            self._dynamic_subscriptions[TOPIC_RESUME_PATH] = self._sub_resume_path
            log("grinder", "SUB", "订阅成功 /resume_path (nav_msgs/Path, RELIABLE+TRANSIENT_LOCAL)")
        except Exception as e:
            log("grinder", "WARN", f"订阅 /resume_path 失败: {e}")

        try:
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )
            from sensor_msgs.msg import LaserScan
            from std_msgs.msg import Int8

            live_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
            )
            self._sub_wall_scan = self.create_subscription(
                LaserScan,
                "/wall_scan_display",
                self._grinder_wall_scan_cb,
                live_qos,
            )
            self._dynamic_subscriptions["/wall_scan_display"] = self._sub_wall_scan
            self._sub_loc_status = self.create_subscription(
                Int8,
                "/lightning/loc_status",
                self._grinder_loc_status_cb,
                live_qos,
            )
            self._dynamic_subscriptions["/lightning/loc_status"] = self._sub_loc_status
            log(
                "grinder",
                "SUB",
                "订阅成功 /wall_scan_display + /lightning/loc_status",
            )
        except Exception as e:
            log("grinder", "WARN", f"订阅扫描/定位状态失败: {e}")

    def _grinder_confidence_cb(self, msg):
        raw = float(msg.data)
        self._last_confidence_msg_t = time.time()
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_LIGHTNING_CONF] = raw
        try:
            robot_state.set_ndt_confidence(raw)
        except Exception:
            pass
        robot_msg.on_message(TOPIC_LIGHTNING_CONF)
        now = time.time()
        if not hasattr(self, "_last_conf_log") or now - self._last_conf_log > 5.0:
            self._last_conf_log = now
            log(
                "grinder",
                "NDT",
                f"score={raw:.3f} damped={robot_state.ndt_confidence_raw:.3f}",
            )

    def _grinder_wall_scan_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        payload = {
            "angle_min": float(msg.angle_min),
            "angle_increment": float(msg.angle_increment),
            "range_min": float(msg.range_min),
            "range_max": float(msg.range_max),
            "ranges": [float(value) for value in msg.ranges],
            "stamp": float(stamp),
            "received_at": time.monotonic(),
        }
        with self._latest_msgs_lock:
            self._latest_msgs["/wall_scan_display"] = payload

    def _grinder_loc_status_cb(self, msg):
        try:
            robot_state.set_loc_status(int(msg.data))
        except Exception:
            pass

    def _grinder_segment_cb(self, msg):
        text = "" if msg.data is None else str(msg.data)
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_SEGMENT_PROGRESS] = text
        try:
            robot_state.segment_progress = text
        except Exception:
            pass
        robot_msg.on_message(TOPIC_SEGMENT_PROGRESS)
        log("grinder", "SEG", text)

    def _grinder_job_state_cb(self, msg):
        value = str(msg.data or "").strip().lower()
        if value not in ("idle", "ready", "running", "paused"):
            return
        try:
            robot_state.job_state = value
        except Exception:
            pass
        robot_msg.on_message(TOPIC_JOB_STATE)
        log("grinder", "JOB", f"作业状态: {value}")

    def _grinder_obstacle_cb(self, msg):
        try:
            data = json.loads(msg.data or "{}")
        except Exception:
            return
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_OBSTACLE_STATUS] = data
        try:
            robot_state.set_obstacle_status(
                bool(data.get("obstacle_detected", False)),
                float(data.get("obstacle_distance", 0.0)),
            )
        except Exception:
            pass
        mode = str(data.get("obstacle_mode", "")).strip().lower()
        if mode in ("stop", "off"):
            try:
                if robot_state.obstacle_mode != mode:
                    robot_state.obstacle_mode = mode
            except Exception:
                pass
        robot_msg.on_message(TOPIC_OBSTACLE_STATUS)
        source_ok = bool(data.get("obstacle_source_ok", True))
        if getattr(self, "_obs_src_ok", None) != source_ok:
            self._obs_src_ok = source_ok
            log(
                "grinder",
                "OBSTACLE",
                "感知源(/tracked_humans)已恢复"
                if source_ok
                else "感知源(/tracked_humans)断流: 已 fail-safe 停障, "
                "感知恢复前不放行; obstacle_distance 为断流前旧值",
            )
        if data.get("obstacle_detected"):
            log(
                "grinder",
                "OBSTACLE",
                f"停障 距离={data.get('obstacle_distance')}m "
                f"模式={data.get('obstacle_mode')}",
            )

    def _grinder_full_path_cb(self, msg):
        try:
            points = [(point.x, point.y) for point in msg.points]
        except Exception:
            points = []
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_FULL_PATH] = points
        try:
            robot_state.set_full_path(points)
        except Exception:
            pass
        robot_msg.on_message(TOPIC_FULL_PATH)
        if points:
            log(
                "grinder",
                "FULL_PATH",
                f"{len(points)} 点，起点=({points[0][0]:.2f},{points[0][1]:.2f})",
            )

    def _grinder_segment_labels_cb(self, msg):
        try:
            labels = [
                (marker.id, marker.pose.position.x, marker.pose.position.y)
                for marker in msg.markers
            ]
        except Exception:
            labels = []
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_SEGMENT_LABELS] = labels
        try:
            robot_state.set_segment_labels(labels)
        except Exception:
            pass
        robot_msg.on_message(TOPIC_SEGMENT_LABELS)
        if labels:
            log("grinder", "SEG_LABELS", f"{len(labels)} 段标签")

    def _grinder_resume_path_cb(self, msg):
        try:
            points = [
                (pose.pose.position.x, pose.pose.position.y)
                for pose in msg.poses
            ]
        except Exception:
            points = []
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_RESUME_PATH] = points
        robot_msg.on_message(TOPIC_RESUME_PATH)
        if points:
            log(
                "grinder",
                "RESUME_PATH",
                f"{len(points)} 点，起点=({points[0][0]:.2f},{points[0][1]:.2f})",
            )

    def _grinder_wheel_rpm_cb(self, msg):
        self._last_wheel_rpm_time = time.time()
        try:
            data = list(getattr(msg, "data", []) or [])
            left = float(data[0]) if len(data) >= 1 else 0.0
            right = float(data[1]) if len(data) >= 2 else 0.0
        except Exception:
            left, right = 0.0, 0.0
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_WHEEL_RPM] = [left, right]
        try:
            robot_state.set_wheel_rpm(left, right)
        except Exception:
            pass
        robot_msg.on_message(TOPIC_WHEEL_RPM)

    def _grinder_joint_states_cb(self, msg):
        try:
            names = list(getattr(msg, "name", []) or [])
            velocities = list(getattr(msg, "velocity", []) or [])
        except Exception:
            names, velocities = [], []
        rpm_by_joint = {}
        left = right = None
        for name, velocity in zip(names, velocities):
            try:
                rpm = float(velocity) * 9.549296585513721
            except Exception:
                rpm = 0.0
            rpm_by_joint[str(name)] = round(rpm, 1)
            lowered = str(name).lower()
            if "wheel" in lowered or "joint" in lowered or "drive" in lowered:
                if left is None and ("left" in lowered or lowered.startswith("l")):
                    left = rpm
                elif right is None and (
                    "right" in lowered or lowered.startswith("r")
                ):
                    right = rpm
        with self._latest_msgs_lock:
            self._latest_msgs[TOPIC_JOINT_STATES] = {
                "rpm": rpm_by_joint,
                "velocity": [round(float(value), 4) for value in velocities],
            }
        robot_msg.on_message(TOPIC_JOINT_STATES)
        if (
            left is not None
            and right is not None
            and time.time() - self._last_wheel_rpm_time > 2.0
        ):
            try:
                robot_state.set_wheel_rpm(left, right)
            except Exception:
                pass

    def _grinder_motor_cb(self, topic, msg):
        try:
            raw = int(getattr(msg, "data", 0))
        except Exception:
            raw = 0
        with self._latest_msgs_lock:
            self._latest_msgs[topic] = raw
        try:
            if topic == TOPIC_GRINDER_LEFT_SPEED:
                robot_state.grinder_left_speed = float(raw)
            elif topic == TOPIC_GRINDER_RIGHT_SPEED:
                robot_state.grinder_right_speed = float(raw)
            elif topic == TOPIC_GRINDER_LEFT_FAULT:
                robot_state.grinder_left_fault = int(raw)
            elif topic == TOPIC_GRINDER_RIGHT_FAULT:
                robot_state.grinder_right_fault = int(raw)
        except Exception:
            pass
        robot_msg.on_message(topic)

    def _grinder_electrical_cb(self, topic, msg):
        try:
            raw = float(int(getattr(msg, "data", 0)))
        except Exception:
            raw = 0.0
        with self._latest_msgs_lock:
            self._latest_msgs[topic] = raw
        try:
            if topic == TOPIC_GRINDER_LEFT_VOLTAGE:
                robot_state.grinder_left_voltage = raw
            elif topic == TOPIC_GRINDER_RIGHT_VOLTAGE:
                robot_state.grinder_right_voltage = raw
            elif topic == TOPIC_GRINDER_LEFT_CURRENT:
                robot_state.grinder_left_current = raw
            elif topic == TOPIC_GRINDER_RIGHT_CURRENT:
                robot_state.grinder_right_current = raw
            elif topic == TOPIC_GRINDER_BUS_VOLTAGE:
                robot_state.grinder_bus_voltage = raw
                if raw > 0:
                    robot_state.vfd_bus_voltage = raw
            elif topic == TOPIC_GRINDER_VFD_CURRENT:
                robot_state.grinder_vfd_current = raw
                if raw > 0:
                    robot_state.vfd_current = raw
            elif topic == TOPIC_GRINDER_DISC_RPM:
                robot_state.grinder_disc_rpm = raw
        except Exception:
            pass
        robot_msg.on_message(topic)


__all__ = ["GrinderBridgeMixin"]
