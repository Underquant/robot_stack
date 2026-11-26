"""一维“静止→静止”运动曲线：S 型（限加加速度 jerk）或梯形（jerk_max <= 0）。

用于直线段（距离 m）和原地旋转（角度 rad）。负距离按绝对值规划后取反。
曲线保证起止速度、加速度都为 0（S 型）→ 行末平滑停车，原地转向不冲击。
"""
import math
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class _Seg:
    t0: float
    dur: float
    p0: float
    v0: float
    a0: float
    j: float


class MotionProfile:
    def __init__(self, distance: float, v_max: float, a_max: float, j_max: float = 0.0):
        self.sign = 1.0 if distance >= 0.0 else -1.0
        self.distance = abs(float(distance))
        self.v_max = max(float(v_max), 1e-6)
        self.a_max = max(float(a_max), 1e-6)
        self.j_max = float(j_max)
        self.s_curve = self.j_max > 0.0
        self.segs: List[_Seg] = []
        self.v_peak = 0.0
        self._build()

    # 加速段：给定峰值速度 v，返回 (实际最大加速度, 加加速段时长, 加速段总时长, 加速段距离)
    def _accel_phase(self, v):
        if self.s_curve:
            a = min(self.a_max, math.sqrt(v * self.j_max))
            tj = a / self.j_max
        else:
            a, tj = self.a_max, 0.0
        ta = v / a + tj
        return a, tj, ta, v * ta / 2.0

    def _build(self):
        D = self.distance
        if D < 1e-9:
            self.duration = 0.0
            return
        v = self.v_max
        if 2.0 * self._accel_phase(v)[3] > D:          # 到不了 v_max：二分求峰值速度
            lo, hi = 0.0, v
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                if 2.0 * self._accel_phase(mid)[3] > D:
                    hi = mid
                else:
                    lo = mid
            v = lo
        self.v_peak = v
        a, tj, ta, da = self._accel_phase(v)
        tv = max(0.0, (D - 2.0 * da) / max(v, 1e-9))
        if self.s_curve:
            tc = max(0.0, ta - 2.0 * tj)
            plan = [(tj, 0.0, +self.j_max), (tc, a, 0.0), (tj, a, -self.j_max), (tv, 0.0, 0.0),
                    (tj, 0.0, -self.j_max), (tc, -a, 0.0), (tj, -a, +self.j_max)]
        else:
            plan = [(ta, a, 0.0), (tv, 0.0, 0.0), (ta, -a, 0.0)]
        t = p = vel = 0.0
        for dur, a0, j in plan:
            if dur <= 1e-12:
                continue
            self.segs.append(_Seg(t, dur, p, vel, a0, j))
            p, vel = self._eval(p, vel, a0, j, dur)[:2]
            t += dur
        self.duration = t

    @staticmethod
    def _eval(p0, v0, a0, j, dt) -> Tuple[float, float, float]:
        p = p0 + v0 * dt + a0 * dt * dt / 2.0 + j * dt ** 3 / 6.0
        v = v0 + a0 * dt + j * dt * dt / 2.0
        a = a0 + j * dt
        return p, v, a

    def sample(self, t: float) -> Tuple[float, float, float]:
        """返回 (位置, 速度, 加速度)，已带符号。t >= duration 时停在终点。"""
        if not self.segs or t >= self.duration:
            return self.sign * self.distance, 0.0, 0.0
        if t <= 0.0:
            return 0.0, 0.0, 0.0
        seg = self.segs[-1]
        for s in self.segs:
            if t < s.t0 + s.dur:
                seg = s
                break
        p, v, a = self._eval(seg.p0, seg.v0, seg.a0, seg.j, t - seg.t0)
        p = min(max(p, 0.0), self.distance)
        return self.sign * p, self.sign * max(v, 0.0), self.sign * a
