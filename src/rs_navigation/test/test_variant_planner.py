"""轻量 variant 几何规划单测（纯 numpy，无 ROS 依赖）。

覆盖：8 种弓字起点角/方向、全覆盖、旋转矩形、边框起线、补扫、降级、避障检测接口、
以及「规划速度远快于旧规划器」这一本次改动的核心目标。
"""
import math
import time

import numpy as np

from rs_navigation.planning.variant_planner import (
    _even_positions, all_variants, detect_blocked_rows, order_region_points,
    plan_variant, variant_family, variant_metadata,
)
from rs_navigation.coverage.region_geom import as_oriented_rect

REGION = [(0, 0), (10, 8), (10, 0), (0, 8)]   # 乱序输入：右下 / 左下在中间
W = 1.55
HALF = W / 2
CORNER_XY = {0: (HALF, HALF), 1: (10 - HALF, HALF),
             2: (10 - HALF, 8 - HALF), 3: (HALF, 8 - HALF)}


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
    assert sum(1 for m in mv if m['implemented']) == 8       # 本次实现 0~7
    assert mv[8]['implemented'] is False
    assert variant_metadata(0)['recommended'] is True
    assert variant_family(20) == ('staggered', 'vertical', 0)   # v<20 横、v>=20 纵
    assert variant_family(16) == ('staggered', 'horizontal', 0)


def test_eight_variants_start_corner():
    """首行起点内缩半个工作宽、落在对应角（横纵两轴映射不同，曾出过错）。"""
    for v in range(8):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1)
        sx, sy = plan.start_corner
        ex, ey = CORNER_XY[v % 4]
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


def test_edge_sweep_adds_rows():
    base = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    es = plan_variant(REGION, variant=0, working_width=W, overlap=0.1, edge_sweep=True)
    assert es.stats['sweep_rows'] > base.stats['sweep_rows']


def test_degraded_variants():
    for v in (8, 12, 16, 20, 23):
        plan = plan_variant(REGION, variant=v, working_width=W, overlap=0.1)
        assert plan.stats['effective_variant'] == v % 8
        assert plan.stats['degraded_from'] == v
        assert plan.stats['sweep_rows'] > 0


def test_obstacle_detection_interface():
    mask = np.zeros((160, 200), dtype=bool)
    mask[60:100, 80:120] = True                       # 世界 (4,3)~(6,5) 附近，res=0.05
    assert detect_blocked_rows([], None, (0, 0), 0.05) == []
    plan = plan_variant(REGION, variant=0, working_width=W, overlap=0.1)
    blocked = detect_blocked_rows(plan.steps, mask, (0, 0), 0.05)
    assert 0 < len(blocked) < len([s for s in plan.steps if s.kind == 'sweep'])
    # 无障碍时第一步纯几何路径不变
    assert detect_blocked_rows(plan.steps, np.zeros_like(mask), (0, 0), 0.05) == []


def test_planning_is_fast():
    """核心目标：秒级 → 毫秒级。100 次规划应在 0.5s 内（<5ms/次）。"""
    t0 = time.perf_counter()
    for _ in range(100):
        plan_variant(REGION, variant=0, working_width=W, overlap=0.1, robot_xy=(-1, -1))
    dt = time.perf_counter() - t0
    assert dt < 0.5, f'100 次规划耗时 {dt:.3f}s，未达到毫秒级'
