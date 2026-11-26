import math

import numpy as np

from rs_navigation.control import BLOCKED, DONE, MotionParams, MotionProfile, SegmentController


def sim(ctrl, start, pose0, delay=0.1, tau=0.12, dt=0.02, steps=5000, block_at=None):
    x, y, th = pose0
    v = w = 0.0
    buf = []
    start(ctrl, th)
    hist = []
    for _ in range(steps):
        buf.append((x, y, th))
        px, py, pth = buf[max(0, len(buf) - 1 - int(delay / dt))]
        vc, wc, st = ctrl.update((px, py, pth), v, w, dt)
        v += (vc - v) * dt / tau
        w += (wc - w) * dt / tau
        if block_at is not None and x >= block_at:
            v = min(v, 0.0)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        hist.append((x, y, th))
        if st != 'running':
            return st, np.array(hist)
    return 'timeout', np.array(hist)


def test_profile_rest_to_rest():
    for d in (0.05, 0.5, 5.0, -1.2):
        for j in (0.0, 1.5):
            pr = MotionProfile(d, 0.8, 0.5, j)
            assert abs(pr.sample(pr.duration + 1)[0] - d) < 1e-6
            vs = [abs(pr.sample(t)[1]) for t in np.linspace(0, pr.duration, 300)]
            assert max(vs) <= 0.8 + 1e-6 and vs[-1] < 1e-3


def test_line_no_overshoot():
    c = SegmentController(MotionParams(v_max=0.8, w_max=0.8))
    st, h = sim(c, lambda c_, th: c_.start_line((0, 0), (5, 0)), (0, 0.05, 0.05))
    assert st == DONE
    assert h[:, 0].max() - 5.0 < 0.03
    assert abs(h[-1, 1]) < 0.01


def test_turn_no_overshoot():
    c = SegmentController(MotionParams(v_max=0.8, w_max=0.8))
    for ang in (math.pi / 2, -math.pi / 2, math.radians(179)):
        st, h = sim(c, lambda c_, th: c_.start_turn(th, ang), (0, 0, 0))
        assert st == DONE
        over = (h[:, 2].max() - ang) if ang > 0 else (ang - h[:, 2].min())
        assert math.degrees(over) < 1.5


def test_blocked_detected():
    c = SegmentController(MotionParams(v_max=0.5, stall_time=1.0))
    st, _ = sim(c, lambda c_, th: c_.start_line((0, 0), (5, 0)), (0, 0, 0), block_at=1.0)
    assert st == BLOCKED
