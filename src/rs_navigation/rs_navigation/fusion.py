"""控制用位姿融合（纯 Python）：最近一次全局位姿 ⊕ 之后的轮速里程计增量。

全局位姿（/global_pose，~10 Hz，有配准延迟）提供绝对位置；轮速里程计（/wheel/odom，50 Hz）提供高频相对运动。
锚点：收到全局位姿时，取同一时间戳的轮速位姿配对；之后用轮速增量外推到“现在”。
"""
import math
from collections import deque


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class PoseFusion:
    def __init__(self, max_pair_dt=0.1, history=200):
        self.max_pair_dt = max_pair_dt
        self.wheel = deque(maxlen=history)    # (t, x, y, yaw, v, w)
        self.anchor = None                    # (global, wheel)
        self.global_pose = None
        self.global_t = None

    def add_wheel(self, t, x, y, yaw, v, w):
        self.wheel.append((t, x, y, yaw, v, w))

    def add_global(self, t, x, y, yaw):
        self.global_pose, self.global_t = (x, y, yaw), t
        w = self._wheel_at(t)
        self.anchor = ((x, y, yaw), w) if w is not None else None

    def _wheel_at(self, t):
        if not self.wheel:
            return None
        best = min(self.wheel, key=lambda s: abs(s[0] - t))
        return best[1:4] if abs(best[0] - t) <= self.max_pair_dt else None

    @property
    def velocity(self):
        return (self.wheel[-1][4], self.wheel[-1][5]) if self.wheel else (0.0, 0.0)

    @property
    def wheel_time(self):
        return self.wheel[-1][0] if self.wheel else None

    def pose(self):
        """返回 (x, y, yaw, source)。source: fused | global | None。"""
        if self.anchor is not None and self.wheel:
            (gx, gy, gyaw), (ax, ay, ayaw) = self.anchor
            _, wx, wy, wyaw, _, _ = self.wheel[-1]
            c, s = math.cos(-ayaw), math.sin(-ayaw)
            dx, dy = c * (wx - ax) - s * (wy - ay), s * (wx - ax) + c * (wy - ay)
            c2, s2 = math.cos(gyaw), math.sin(gyaw)
            return gx + c2 * dx - s2 * dy, gy + s2 * dx + c2 * dy, wrap(gyaw + wrap(wyaw - ayaw)), 'fused'
        if self.global_pose is not None:
            return (*self.global_pose, 'global')
        return None
