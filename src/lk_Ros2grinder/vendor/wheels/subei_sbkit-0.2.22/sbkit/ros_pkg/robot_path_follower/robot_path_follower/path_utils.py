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
