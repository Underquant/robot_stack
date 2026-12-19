"""轻量 variant 几何规划单测（纯 numpy，无 ROS 依赖）。

覆盖：8 种弓字起点角/方向、全覆盖、旋转矩形、边框起线、补扫、降级、避障检测接口、
以及「规划速度远快于旧规划器」这一本次改动的核心目标。
"""
import math
import time

import numpy as np

from rs_navigation.planning.variant_planner import (
    _even_positions, _line_clear, adjust_blocked_rows, all_variants,
    detect_blocked_rows, order_region_points, plan_variant, seg_range_to_steps,
    segment_start_labels, variant_family, variant_metadata,
)
from rs_navigation.coverage.boustrophedon import Step
from rs_navigation.coverage.region_geom import as_oriented_rect
from rs_navigation.coverage.runner import CoverageRunner

REGION = [(0, 0), (10, 8), (10, 0), (0, 8)]   # 乱序输入：右下 / 左下在中间
W = 1.55
HALF = W / 2
# 端点到框边（2026-12-15）：行走轴落在框边(0/10)，推进轴内缩半个工作宽。
# 横向 v0~3 行走轴=x、推进轴=y；纵向 v4~7 反之。
CORNER_XY = {0: (0.0, HALF), 1: (10.0, HALF),
             2: (10.0, 8 - HALF), 3: (0.0, 8 - HALF),
             4: (HALF, 0.0), 5: (10 - HALF, 0.0),
             6: (10 - HALF, 8.0), 7: (HALF, 8.0)}


def test_order_region_points():
    pts = order_region_points(REGION)
    assert pts == [(0.0, 0.0), (10.0, 0.0), (10.0, 8.0), (0.0, 8.0)]
    # 乱序输入下 u 轴仍落在真实边上，包围盒不放大
    rect = as_oriented_rect(pts)
    assert abs(rect.size[0] - 10.0) < 1e-6 and abs(rect.size[1] - 8.0) < 1e-6


def test_variant_metadata_24():
    mv = all_variants()
    assert len(mv) == 24
    assert mv[0]['name'] == '左下·横向弓字'
    assert mv[23]['family'] == 'staggered'
    # 默认引擎 full：24 方案全部真正实现；lite 回退引擎仅 0~7 弓字。
    assert sum(1 for m in mv if m['implemented']) == 24
    assert mv[8]['implemented'] is True
    mv_lite = all_variants('lite')
    assert sum(1 for m in mv_lite if m['implemented']) == 8
    assert mv_lite[8]['implemented'] is False
    assert variant_metadata(0)['recommended'] is True
    assert variant_family(20) == ('staggered', 'vertical', 0)   # v<20 横、v>=20 纵
    assert variant_family(16) == ('staggered', 'horizontal', 0)


def test_eight_variants_start_corner():
    """首行起点：行走轴顶到框边、推进轴内缩半个工作宽（横纵两轴映射不同）。"""
    for v in range(8):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1)
        sx, sy = plan.start_corner
        ex, ey = CORNER_XY[v]
        assert math.hypot(sx - ex, sy - ey) < 1e-6, f'v{v} start {(sx, sy)} != {(ex, ey)}'
        assert plan.stats['corner'] == v % 4
        assert plan.stats['family'] == 'boustrophedon'
        assert plan.stats['direction'] == ('horizontal' if v < 4 else 'vertical')


def test_eight_variants_full_coverage():
    """每条 sweep 行都在框内，行数合理，覆盖面积接近区域面积。"""
    for v in range(8):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1)
        sweeps = [s for s in plan.steps if s.kind == 'sweep']
        assert len(sweeps) >= 5
        for s in sweeps:
            for x, y in s.points:
                assert -1e-6 <= x <= 10 + 1e-6 and -1e-6 <= y <= 8 + 1e-6
        assert plan.stats['coverage_m2'] >= plan.stats['region_area_m2'] * 0.95


def test_snake_direction_alternates():
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    sweeps = [s for s in plan.steps if s.kind == 'sweep']
    for a, b in zip(sweeps, sweeps[1:]):
        # 相邻行方向相反（蛇形）：两个 heading 相差约 π
        d = abs((b.heading - a.heading + math.pi) % (2 * math.pi) - math.pi)
        assert abs(d - math.pi) < 1e-6


def test_rotated_region_rows_parallel_to_edges():
    c, s = math.cos(0.4), math.sin(0.4)
    rot = [(x * c - y * s, x * s + y * c) for x, y in
           [(0, 0), (10, 0), (10, 8), (0, 8)]]
    plan = plan_variant(rot, variant=0, working_width=W, overlap=0.1)
    sweeps = [st for st in plan.steps if st.kind == 'sweep']
    heading_deg = math.degrees(sweeps[0].heading) % 180
    assert abs(heading_deg - 22.9) < 0.5     # 与区域长边平行，不斜穿边界
    assert abs(plan.stats['coverage_m2'] / plan.stats['region_area_m2'] - 1.0) < 0.06


def test_edge_sweep_first_and_last_rows_hug_frame_no_ring():
    """贴边补扫（2026-12-15 用户明确语义）：首行贴框下边、末行贴框上边，
    其余依次均分；全程一条弓字，不再横扫完再在两边竖向补扫（无独立闭合环）。

    横向 v0：未开时首末行内缩半宽（磨盘压线，y=HALF / 8-HALF）；开启后首行
    直接落 y=0、末行落 y=8。纵向 v4 同理落在 x=0 / x=10。
    """
    base = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    es = plan_variant(REGION, variant=0, working_width=W, overlap=0.1, edge_sweep=True)
    bs = [s for s in base.steps if s.kind == 'sweep']
    es_rows = [s for s in es.steps if s.kind == 'sweep']
    assert abs(bs[0].points[0][1] - HALF) < 1e-6
    assert abs(bs[-1].points[0][1] - (8 - HALF)) < 1e-6
    assert abs(es_rows[0].points[0][1]) < 1e-6            # 首行贴下框边
    assert abs(es_rows[-1].points[0][1] - 8.0) < 1e-6     # 末行贴上框边
    # 所有行仍是横向（首末点同 y）——没有两边竖向补扫
    for s in es_rows:
        assert abs(s.points[0][1] - s.points[-1][1]) < 1e-6
    # steps 全是 sweep 与 2 点 transit（行间连接），没有 4 点闭合环
    for s in es.steps:
        if s.kind == 'transit':
            assert len(s.points) == 2

    # 纵向方案：首末行落在左右框边
    ev = plan_variant(REGION, variant=4, working_width=W, overlap=0.1, edge_sweep=True)
    vrows = [s for s in ev.steps if s.kind == 'sweep']
    assert abs(vrows[0].points[0][0]) < 1e-6
    assert abs(vrows[-1].points[0][0] - 10.0) < 1e-6
    for s in vrows:
        assert abs(s.points[0][0] - s.points[-1][0]) < 1e-6


def test_detour_points_confined_to_region():
    """用户 2026-12-15：避障绕行限定在框里面，折线顶点（含 A* 兜底）不得飞出框。

    用贴框障碍诱导侧移往外走、横贯墙诱导 A* 大走廊；无论 edge_sweep 与否，
    所有 Step 顶点必须落在区域矩形内（含边界）。
    """
    rect = as_oriented_rect(order_region_points(REGION))
    masks = [
        _pillar_mask(x0=3.0, x1=7.0, y0=0.0, y1=1.6),     # 贴下框边
        _pillar_mask(x0=0.0, x1=10.0, y0=3.0, y1=5.0),     # 横贯墙 → A* 兜底
    ]
    for mask in masks:
        for es in (False, True):
            plan = plan_variant(REGION, 0, W, 0.1, edge_sweep=es,
                                block_mask=mask, map_origin=(0, 0),
                                map_resolution=RES, avoid_obstacles=True)
            for s in plan.steps:
                for x, y in s.points:
                    a, b = rect.to_local(float(x), float(y))
                    assert rect.a_min - 1e-6 <= a <= rect.a_max + 1e-6, \
                        f'es={es} 顶点 x 出框: {(x, y)}'
                    assert rect.b_min - 1e-6 <= b <= rect.b_max + 1e-6, \
                        f'es={es} 顶点 y 出框: {(x, y)}'


def test_degraded_variants():
    for v in (8, 12, 16, 20, 23):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1)
        assert plan.stats['effective_variant'] == v % 8
        assert plan.stats['degraded_from'] == v
        assert plan.stats['sweep_rows'] > 0


RES = 0.05


def _pillar_mask(x0=4.0, x1=6.0, y0=3.0, y1=5.0):
    """世界坐标矩形障碍 → bool mask[row, col]，row 沿 +y（不翻转）。"""
    m = np.zeros((int(8 / RES), int(10 / RES)), dtype=bool)
    m[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True
    return m


def _segments(plan):
    return [(s.kind, a, b) for s in plan.steps
            for a, b in zip(s.points[:-1], s.points[1:])]


def test_obstacle_detection_interface():
    mask = _pillar_mask()
    assert detect_blocked_rows([], None, (0, 0), RES) == []
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    blocked = detect_blocked_rows(plan.steps, mask, (0, 0), RES)
    assert 0 < len(blocked) < len([s for s in plan.steps if s.kind == 'sweep'])
    # 无障碍时第一步纯几何路径不变
    assert detect_blocked_rows(plan.steps, np.zeros_like(mask), (0, 0), RES) == []


def test_line_clear_row_col_not_flipped():
    """row 沿世界 +y：世界 (5,4) 应命中障碍，镜像点 (5,4) 的 y 反转到 4 也命中。"""
    mask = _pillar_mask()
    # 障碍 y∈[3,5]：世界 y=4 命中，y=6 不命中
    assert not _line_clear((4.5, 4.0), (5.5, 4.0), mask, (0, 0), RES)
    assert _line_clear((4.5, 6.0), (5.5, 6.0), mask, (0, 0), RES)
    # 地图外视为障碍
    assert not _line_clear((10.5, 1.0), (10.6, 1.0), mask, (0, 0), RES)


def test_detour_keeps_endpoints_and_other_rows():
    """被挡行绕行后首尾点不变，未被挡的行完全不动。"""
    base = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    mask = _pillar_mask()
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1,
                        block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                        avoid_obstacles=True)

    assert plan.stats['detoured_rows'] > 0
    bs = [s for s in base.steps if s.kind == 'sweep']
    ps = [s for s in plan.steps if s.kind == 'sweep']
    # 整体首尾点严格不变（前后 transit 衔接 / 断点续作不受影响）
    assert np.allclose(bs[0].points[0], ps[0].points[0])
    assert np.allclose(bs[-1].points[-1], ps[-1].points[-1])
    # 未受影响的行：其几何端点在结果里仍然存在
    for st in bs:
        if not _line_clear(st.points[0], st.points[-1], mask, (0, 0), RES):
            continue
        assert any(np.allclose(st.points[0], q.points[0]) and
                   np.allclose(st.points[-1], q.points[-1]) for q in ps)


def test_detour_no_segment_crosses_obstacle():
    """绕行后所有段都不得穿过障碍（这是阶段3的底线）。"""
    mask = _pillar_mask()
    for v in range(8):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1,
                            block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                            avoid_obstacles=True)
        for _kind, a, b in _segments(plan):
            assert _line_clear(a, b, mask, (0, 0), RES), f'v{v} 段穿障: {a}->{b}'


def test_detour_generate_transit_fold():
    """绕行折线必须是 transit（runner 对 sweep 只取首尾、对 transit 逐点走）。"""
    mask = _pillar_mask()
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1,
                        block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                        avoid_obstacles=True)
    folds = [s for s in plan.steps if s.kind == 'transit' and len(s.points) > 2]
    assert len(folds) >= 1
    for f in folds:
        assert len(f.points) == 4          # 切入 → 侧移 → 平行 → 侧移回
        # 侧移段应垂直于原行走向（矩形绕行）：平行段与首尾段同向
        assert np.allclose(f.points[0][1], f.points[-1][1])   # 横向行：cut-in/out 同 y


def test_detour_disabled_keeps_pure_geometry():
    """avoid_obstacles=False 时即使给了掩码也不绕行（可回滚开关）。"""
    mask = _pillar_mask()
    base = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    same = plan_variant(REGION, variant=0, working_width=W, overlap=0.1,
                        block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                        avoid_obstacles=False)
    assert [s.points.tolist() for s in base.steps] == [s.points.tolist() for s in same.steps]


def test_detour_full_row_blocked_uses_local_astar():
    """整行被横墙挡住时，局部 A* 应从墙上方/下方绕过去，且折线不穿障。"""
    mask = _pillar_mask(x0=0.0, x1=10.0, y0=3.0, y1=5.0)   # 横贯整幅的墙
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1,
                        block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                        avoid_obstacles=True)
    assert plan.stats.get('detoured_rows', 0) > 0   # 矩形侧移失败 → A* 兜底
    assert plan.stats.get('kept_rows', 0) == 0
    detours = [s for s in plan.steps if s.kind == 'transit' and len(s.points) > 2]
    assert detours, '应输出局部绕行折线'
    def blocked(p):
        row, col = int(round(float(p[1]) / RES)), int(round(float(p[0]) / RES))
        if not (0 <= row < mask.shape[0] and 0 <= col < mask.shape[1]):
            return True
        return bool(mask[row, col])

    for step in detours:
        for p, q in zip(step.points[:-1], step.points[1:]):
            # 端点本身压在障碍上时，进/出端点的那一小段无法避免穿过障碍格；
            # 其余折线段必须全程不穿障。
            if blocked(p) or blocked(q):
                continue
            assert _line_clear(p, q, mask, (0, 0), RES)


def test_planning_is_fast():
    """核心目标：秒级 → 毫秒级。100 次规划（含避障）应在 1.0s 内。"""
    mask = _pillar_mask()
    t0 = time.perf_counter()
    for _ in range(100):
        plan_variant(REGION, variant=0, working_width=W, overlap=0.1, robot_xy=(-1, -1))
    dt = time.perf_counter() - t0
    assert dt < 0.5, f'纯几何 100 次规划耗时 {dt:.3f}s，未达到毫秒级'
    t0 = time.perf_counter()
    for _ in range(100):
        plan_variant(REGION, variant=0, working_width=W, overlap=0.1,
                     block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                     avoid_obstacles=True)
    dt = time.perf_counter() - t0
    assert dt < 1.0, f'避障 100 次规划耗时 {dt:.3f}s，未达到毫秒级'


# ------------------------------------------------------------------ 段范围 / 进段
def _seg_plan(with_obstacle=False, robot=True):
    kw = dict(working_width=W, overlap=0.1,
              robot_xy=(-1, -1) if robot else None)
    if with_obstacle:
        kw.update(block_mask=_pillar_mask(), map_origin=(0, 0),
                  map_resolution=RES, avoid_obstacles=True)
    return plan_variant(REGION, 0, **kw)


def test_segments_are_steps_excluding_approach():
    """段号 = step 级（sweep/transit 都算）：无障碍 12 step，进段不算 → 段 0~10。

    对齐参考项目 segment_planner：进段（当前位置→首行）不编号；seg_from=N 直接映射
    step=1+N（进段后第 N 段），App 选段即选起点。
    """
    p = _seg_plan()
    assert [s.kind for s in p.steps[:3]] == ['transit', 'sweep', 'transit']
    assert seg_range_to_steps(p, 0) == (1, 11)       # 第0段=step1 首行
    assert seg_range_to_steps(p, 2) == (3, 11)       # 第2段=step3（换行 transit 也算段）
    assert seg_range_to_steps(p, 1, 3) == (2, 4)     # 选段区间=step 区间
    assert seg_range_to_steps(p, 99) == (11, 11)     # clamp 到末段


def test_seg_range_maps_detour_steps_one_to_one():
    """避障拆步后段号仍是 step 级：每个 sweep/transit 一段，选段落在对应 step。"""
    p = _seg_plan(with_obstacle=True)
    assert len(p.steps) == 16
    assert seg_range_to_steps(p, 0)[0] == 1         # 进段不算，第0段=step1
    assert seg_range_to_steps(p, 3)[0] == 4         # 第N段=step 1+N
    assert seg_range_to_steps(p, 5, 7) == (6, 8)


def test_segment_start_labels_one_per_step_midpoint():
    """App 段标签：每段（sweep/transit）一个、进段不算、坐标取段中点、编号连续。"""
    p = _seg_plan()
    labels = segment_start_labels(p)
    lead = 1                                        # robot_xy 生成的进段
    assert len(labels) == len(p.steps) - lead == 11
    assert [row[0] for row in labels] == list(range(11))
    for seg, step in enumerate(p.steps[lead:]):
        pts = step.points
        mid = [(float(pts[0][0]) + float(pts[-1][0])) / 2.0,
               (float(pts[0][1]) + float(pts[-1][1])) / 2.0]
        assert labels[seg][1:] == [round(mid[0], 4), round(mid[1], 4)]
    # 段 1 是换行 transit，也必须有标签（旧口径会漏掉）
    assert labels[1][1:] != labels[0][1:]


def test_segment_start_labels_fallback_without_step_kind():
    """旧 Plan 的 step 无 kind 属性：lead=0，全部 step 按中点编号。"""
    class _Step:
        def __init__(self, pts):
            self.points = np.asarray(pts, float)
    class _OldPlan:
        steps = [_Step([[0., 0.], [2., 0.]]),
                 _Step([[1., 2.], [9., 2.]]),
                 _Step([[9., 4.], [1., 4.]])]
    assert segment_start_labels(_OldPlan()) == [
        [0, 1.0, 0.0], [1, 5.0, 2.0], [2, 5.0, 4.0]]


def test_seg_range_fallback_without_step_kind():
    """旧 CoveragePlanner step 无 kind → lead=0，段号即 step 索引（回滚兼容）。"""
    class _Step:
        points = np.array([[0., 0.], [1., 1.]])
    class _OldPlan:
        steps = [_Step()] * 4
    assert seg_range_to_steps(_OldPlan(), 2, -1) == (2, 3)
    assert seg_range_to_steps(_OldPlan(), 1, 2) == (1, 2)


def test_all_detoured_rows_still_have_segments():
    """整行被障碍占满时首尾直行被 trim，只剩 4 点绕行 transit：
    段表仍要把每行算一段（App 总段数不能报 0），plan_variant 也不能 IndexError。
    2026-12-15 用户 PGM 的区域 ii 全行被挡时实测触发过该 bug。"""
    from rs_navigation.planning.variant_planner import _segment_spans

    def fold(y):
        return Step('transit', np.array([[0, y], [0, y + .2],
                                          [10, y + .2], [10, y]], float), 0.0)

    def link(a, b):
        return Step('transit', np.array([a, b], float), 0.0)

    steps = []
    ys = [0.0, 2.0, 4.0, 6.0]
    for i, y in enumerate(ys):
        if i:
            steps.append(link((10, ys[i - 1]), (0, y)))
        steps.append(fold(y))
    spans = _segment_spans(steps)
    assert len(spans) == 4
    for lo, hi in spans:
        assert len(steps[lo].points) == 4   # 每段始于一条完整绕行折线


def _two_rows():
    return [Step('sweep', np.array([[0., 0.], [10., 0.]]), 0.0),
            Step('transit', np.array([[10., 0.], [10., 2.]]), math.pi / 2),
            Step('sweep', np.array([[10., 2.], [0., 2.]]), math.pi)]


def test_runner_approach_precedes_work_without_advancing_idx():
    """从中间段起步：先 plan[approach] → 进段折线 → 才走作业 step，全程 idx 不动。"""
    steps = _two_rows()
    r = CoverageRunner(steps, lambda a, b: None, idx=2, idx_to=-1,
                       approach=((8., 2.), 0.0))
    assert r.idx == 2
    act = r.next_action()
    assert act[0] == 'plan' and act[3] == 'approach' and r.idx == 2
    # 全局规划返回折线：展开成进段动作，idx 仍不动
    r.on_result(True, path=np.array([[2., 0.], [5., 1.], [8., 2.]]))
    seen = []
    while r.approach is not None or r.approach_queue:
        a = r.next_action()
        assert a is not None
        seen.append(a[0])
        r.on_result(True)
        assert r.idx == 2, '进段动作不得推进作业 step'
    assert seen == ['turn', 'line', 'turn', 'line']
    # 进段走完才轮到作业 step
    assert r.next_action()[0] == 'turn'
    r.on_result(True)
    a = r.next_action()
    assert a[0] == 'line' and a[3] == 'sweep'
    r.on_result(True)
    assert r.idx == 3


def test_runner_without_approach_starts_at_step():
    steps = _two_rows()
    r = CoverageRunner(steps, lambda a, b: None, idx=2, idx_to=-1)
    a = r.next_action()
    assert a[0] == 'turn' and abs(a[1] - math.pi) < 1e-9
    assert r.approach is None


def test_runner_approach_failure_falls_through():
    """进段规划失败 → 放弃进段继续作业，不把作业卡死。"""
    steps = _two_rows()
    r = CoverageRunner(steps, lambda a, b: None, idx=2, idx_to=-1,
                       approach=((8., 2.), 0.0))
    act = r.next_action()
    assert act[3] == 'approach'
    r.on_result(False)
    assert r.approach is None
    assert r.next_action()[0] == 'turn' and r.idx == 2


# ------------------------------------------------------------------ 2026-12-15 现场反馈回归
def test_row_endpoints_reach_frame_edges():
    """端点到框边：即使无障碍，作业行两端也要顶到区域边界（行走轴不内缩）。"""
    for v in (0, 1, 2, 3):
        p = plan_variant(REGION, v, W, 0.1)
        sw = [s for s in p.steps if s.kind == 'sweep']
        # 横向行：x 端点必须是 0 和 10（框边），只有 y（推进轴）内缩半宽
        for s in sw:
            xs = sorted([s.points[0][0], s.points[-1][0]])
            assert abs(xs[0]) < 1e-6 and abs(xs[1] - 10.0) < 1e-6, f'v{v} 行端点未到框边: {xs}'
    for v in (4, 5, 6, 7):
        p = plan_variant(REGION, v, W, 0.1)
        sw = [s for s in p.steps if s.kind == 'sweep']
        for s in sw:
            ys = sorted([s.points[0][1], s.points[-1][1]])
            assert abs(ys[0]) < 1e-6 and abs(ys[1] - 8.0) < 1e-6, f'v{v} 行端点未到框边: {ys}'


def test_line_clear_clamps_frame_edge():
    """框边贴地图边界（col==width）时按边缘格取值，不再误判成障碍。"""
    mask = np.zeros((int(8 / RES), int(10 / RES)), dtype=bool)
    # 行端点 x=10 恰是地图右边界（col=200 越界 1 格）→ 按 col=199 判，仍应可通
    assert _line_clear((9.0, 1.0), (10.0, 1.0), mask, (0, 0), RES)
    # 真正跑到地图外很远（x=12）仍判不通，避免绕行飞出地图
    assert not _line_clear((9.0, 1.0), (12.0, 1.0), mask, (0, 0), RES)


def test_detour_with_frame_edge_obstacle():
    """障碍贴框下边、行端点正好在地图边界时，仍能绕行且不产生碎段/穿障。"""
    REG = [(0, 0), (10, 8), (10, 0), (0, 8)]
    mask = _pillar_mask(x0=3.0, x1=7.0, y0=0.0, y1=1.6)  # 障碍贴下边、占中间
    plan = plan_variant(REG, 0, W, 0.1, block_mask=mask,
                        map_origin=(0, 0), map_resolution=RES, avoid_obstacles=True)
    assert plan.stats['sweep_rows'] >= 4
    # 不产生几厘米的 sweep 碎段
    tiny = [s for s in plan.steps if s.kind == 'sweep' and
            np.linalg.norm(s.points[-1] - s.points[0]) < 0.3]
    assert not tiny, f'出现 sweep 碎段: {[s.points.tolist() for s in tiny]}'
    # 所有段不穿障
    for _kind, a, b in _segments(plan):
        assert _line_clear(a, b, mask, (0, 0), RES), f'段穿障: {a}->{b}'


def test_selected_segment_start_is_segment_start_point():
    """需求：选定第 N 段开始 = 把该段起点设为作业起点（seg_from 与段标签同口径）。

    seg_range_to_steps(p, N)[0] 必须正好落在「段 N 那条 step」上；该 step 的起点
    即 App 要走的起点，cmd_start 据此规划进段。进段（steps[0]）不占段号。
    """
    p = _seg_plan()
    lead = 1                                            # 当前位置→首行 进段
    labels = segment_start_labels(p)
    for seg in range(len(labels)):
        idx, _ = seg_range_to_steps(p, seg)
        assert idx == lead + seg                        # 段号直映射 step
        step = p.steps[idx]
        # 段标签的中点应落在该 step 首末点之间（即标签与起点同属一段）
        mid = [(float(step.points[0][0]) + float(step.points[-1][0])) / 2.0,
               (float(step.points[0][1]) + float(step.points[-1][1])) / 2.0]
        assert labels[seg][1:] == [round(mid[0], 4), round(mid[1], 4)]
    # 换行 transit（段1）也能被选为起点，不只在 sweep 上
    assert p.steps[seg_range_to_steps(p, 1)[0]].kind == 'transit'
