# -*- coding: utf-8 -*-
"""无状态路径数学工具。

只包含可复用的纯函数, 不依赖 ROS、节点状态、参数服务器或 I/O。使用静态方法
作为命名空间, 调用方不需要实例化。
"""

import math


class PathUtils:
    """路径几何与控制曲线工具。"""

    @staticmethod
    def norm_angle(angle):
        """把角度规整到 (-pi, pi]。"""
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def line_projection(p0, p1, x, y):
        """点 (x, y) 在直线 p0→p1 上的沿程投影与横向偏差。

        ``s`` 是不夹到线段内的沿程位置: 投影落在 p1 外侧时会大于线段长度。
        ``cross > 0`` 表示点在 p0→p1 方向左侧。
        返回 ``(seg_len, s, cross)``; 退化线段的分母用 1e-6 兜底。
        """
        dx_l = p1[0] - p0[0]
        dy_l = p1[1] - p0[1]
        seg_len = math.hypot(dx_l, dy_l)
        den = max(seg_len, 1e-6)
        dx_r = x - p0[0]
        dy_r = y - p0[1]
        return (seg_len,
                (dx_r * dx_l + dy_r * dy_l) / den,
                -(dx_r * dy_l - dy_r * dx_l) / den)

    @staticmethod
    def segment_end_speed_scale(remaining, decel_dist, min_scale):
        """返回段尾线性降速系数。

        ``decel_dist`` 外为 1.0, 到终点线性降到 ``min_scale``。
        ``decel_dist <= 0``、输入非有限或 ``remaining`` 非有限时返回 1.0。
        """
        if decel_dist <= 0.0 or not math.isfinite(decel_dist):
            return 1.0
        if not math.isfinite(remaining):
            return 1.0
        floor = max(0.0, min(1.0, float(min_scale)))
        ratio = max(0.0, min(1.0, float(remaining) / float(decel_dist)))
        return floor + (1.0 - floor) * ratio

    @staticmethod
    def compensate_pose_lag(x, y, yaw, linear, angular, age_s,
                            max_age_s=0.60, max_distance_m=0.12):
        """Advance a stale body pose to now using fresh chassis velocity.

        The localization TF can be older than the output publication time.
        This helper performs a bounded constant-twist extrapolation so line
        and endpoint geometry use the estimated current pose.  The distance
        cap prevents a stale timestamp or wheel-feedback fault from creating
        a large fictitious motion.
        """
        values = (x, y, yaw, linear, angular, age_s,
                  max_age_s, max_distance_m)
        try:
            values = tuple(float(v) for v in values)
        except (TypeError, ValueError):
            return float(x), float(y), float(yaw), 0.0
        if not all(math.isfinite(v) for v in values):
            return float(x), float(y), float(yaw), 0.0

        px, py, pyaw, v, w, age, max_age, max_dist = values
        age = min(max(0.0, age), max(0.0, max_age))
        if age <= 1e-6:
            return px, py, pyaw, 0.0

        distance = abs(v) * age
        max_dist = max(0.0, max_dist)
        if max_dist > 0.0 and distance > max_dist:
            age = max_dist / max(abs(v), 1e-6)
            distance = max_dist
        if distance <= 1e-9:
            return px, py, pyaw, 0.0

        # Midpoint heading is a second-order approximation of the constant
        # linear/angular twist over the extrapolated interval.
        yaw_mid = pyaw + 0.5 * w * age
        nx = px + v * math.cos(yaw_mid) * age
        ny = py + v * math.sin(yaw_mid) * age
        nyaw = PathUtils.norm_angle(pyaw + w * age)
        return nx, ny, nyaw, distance

    @staticmethod
    def turn_angular_speed(max_angular, min_angular, taper_rad, error_rad):
        """Linearly taper turn speed as heading error approaches zero."""
        maximum = max(0.0, abs(float(max_angular)))
        minimum = min(maximum, max(0.0, abs(float(min_angular))))
        taper = abs(float(taper_rad))
        error = abs(float(error_rad))
        if maximum <= 0.0:
            return 0.0
        if taper <= 0.0 or not math.isfinite(taper):
            return maximum
        ratio = min(1.0, error / taper)
        return minimum + (maximum - minimum) * ratio

    @staticmethod
    def turn_adjust_budget(cross_error, segment_length,
                           configured_m=1.20, max_adjust_rad=0.10,
                           terminal_reserve_m=0.20):
        """Return the distance needed to close a post-turn lateral error.

        TURN_ADJUST follows a line rotated by at most ``max_adjust_rad``.
        Its lateral closing rate is therefore ``sin(adjust_angle)``.
        ``configured_m`` is a safety maximum, not a minimum travel distance.
        The returned travel also leaves room at the segment end to rotate
        back to the row heading and finish the normal terminal approach.
        """
        try:
            cross = abs(float(cross_error))
            seg_len = max(0.0, float(segment_length))
            configured = max(0.0, float(configured_m))
            angle = abs(float(max_adjust_rad))
            reserve = max(0.0, float(terminal_reserve_m))
        except (TypeError, ValueError):
            return 1.20
        if not all(map(math.isfinite,
                       (cross, seg_len, configured, angle, reserve))):
            return 1.20

        # Leaving at least 10 cm gives the terminal controller a point for
        # TURN_ADJUST -> line rotation -> FOLLOW, even on very short legs.
        reserve = min(reserve, max(0.0, seg_len - 0.10))
        available = max(0.10, seg_len - reserve)
        limit = min(configured, available)
        if cross <= 0.0 or angle <= 1e-6 or seg_len <= 1e-6:
            return limit

        required = cross / math.sin(angle) + 0.20
        return min(max(0.0, required), limit)
