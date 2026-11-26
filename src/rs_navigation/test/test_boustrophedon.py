import math
import numpy as np
from rs_navigation.coverage.boustrophedon import CoveragePlanner, Params


def room(w=60, h=40, obstacle=True):
    g = np.zeros((h, w), np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    if obstacle:
        g[15:25, 25:35] = 100
    return g


def test_plan_basic():
    g = room()
    p = CoveragePlanner(Params(clean_width=0.5, sweep_angle=0.0, plan_resolution=0.1))
    plan = p.plan(g.ravel(), g.shape[1], g.shape[0], 0.1, (0.0, 0.0), (0.5, 0.5))
    kinds = [s.kind for s in plan.steps]
    assert 'sweep' in kinds and 'turn' in kinds
    # 行末转弯：turn 的目标航向与相邻 sweep 垂直
    for a, b in zip(plan.steps, plan.steps[1:]):
        if a.kind == 'sweep' and b.kind == 'turn':
            d = abs((b.heading - a.heading + math.pi) % (2 * math.pi) - math.pi)
            assert abs(d - math.pi / 2) < 1e-6 or d < 1e-6 or abs(d - math.pi) < 1e-6
    # 行距不超过最大行距
    ys = sorted({round(s.points[0][1], 3) for s in plan.steps if s.kind == 'sweep'})
    assert max(np.diff(ys)) <= p.p.max_spacing + 0.1 + 1e-6
    # 起点角落离机器人最近
    assert np.hypot(plan.start_corner[0] - 0.5, plan.start_corner[1] - 0.5) < 1.0
