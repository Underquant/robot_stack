"""2026-11-29 架构调整后的控制测试：恒定速度直行/原地旋转 + 横向控制器贴线。

旧版测试覆盖的 S 型轨迹 / 速度环 PI 已随同一套代码删除，不再适用。
"""
import math

import numpy as np

from rs_navigation.control import BLOCKED, DONE, LateralParams, MotionParams, SegmentController


def sim(ctrl, start, pose0, dt=0.02, steps=8000, block_at=None):
    """简化仿真：恒速阶跃当作电机瞬间执行，无延迟/无一阶滞后（与新架构假设一致）。"""
    x, y, th = pose0
    start(ctrl, th)
    hist = []
    for _ in range(steps):
        v, w, st = ctrl.update((x, y, th), 0.0, 0.0, dt, meas_ok=False)
        if block_at is not None and x >= block_at:
            v = min(v, 0.0)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        hist.append((x, y, th))
        if st != 'running':
            return st, np.array(hist)
    return 'timeout', np.array(hist)


def test_line_converges_and_finishes():
    for kind in ('pid', 'lqr', 'mpc'):
        c = SegmentController(MotionParams(v_cmd=0.1, lateral_kind=kind, lateral=LateralParams()))
        st, h = sim(c, lambda c_, th: c_.start_line((0, 0), (2, 0)), (0, 0.05, 0.0))
        assert st == DONE, f'{kind}: 未完成 ({st})'
        assert h[:, 0].max() - 2.0 < 0.05, f'{kind}: 行驶距离偏差过大'
        assert abs(h[-1, 1]) < 0.01, f'{kind}: 终点横向误差过大 {h[-1, 1]}'


def test_turn_bang_bang_within_tolerance():
    c = SegmentController(MotionParams(w_cmd=0.2, yaw_tol=0.02))
    for ang in (math.pi / 2, -math.pi / 2, math.radians(179)):
        st, h = sim(c, lambda c_, th: c_.start_turn(th, ang), (0, 0, 0))
        assert st == DONE
        err = abs((ang - h[-1, 2] + math.pi) % (2 * math.pi) - math.pi)
        assert err < 0.025, f'{ang}: 未落在容差内 {err}'


def test_turn_p_mode_within_tolerance():
    c = SegmentController(MotionParams(w_cmd=0.3, kp_turn=2.0, yaw_tol=0.02))
    st, h = sim(c, lambda c_, th: c_.start_turn(th, math.pi / 2), (0, 0, 0))
    assert st == DONE
    err = abs(math.pi / 2 - h[-1, 2])
    assert err < 0.025


def test_blocked_detected():
    c = SegmentController(MotionParams(v_cmd=0.5, stall_time=1.0))
    st, _ = sim(c, lambda c_, th: c_.start_line((0, 0), (5, 0)), (0, 0, 0), block_at=1.0)
    assert st == BLOCKED
