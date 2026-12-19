"""完整 24 方案规划引擎（full_core）适配层单测，纯 numpy 无 ROS 依赖。

覆盖：
  - 24 方案全部真正实现（family/direction 正确，无降级）；
  - plan_by_engine 按配置分发，full/lite 签名一致，未知值安全回退；
  - 内核路径忠实转成 Plan/Step（首尾衔接、段表、heading）；
  - 避障：内核口径下不穿障、不越界；
  - 掩码坐标口径（本栈 +y → 内核顶部行）翻转正确；
  - 进段由内核规划并保留折线；
  - App 元数据 implemented 随引擎变化；
  - 与本栈 Plan/Step 接口完全兼容（runner/viz 可直接消费）。
"""
import math

import numpy as np
import pytest

from rs_navigation.coverage.boustrophedon import Plan, Step
from rs_navigation.coverage.runner import CoverageRunner
from rs_navigation.planning import (
    ENGINE_FULL, ENGINE_LITE, all_variants, normalize_engine, plan_by_engine,
    plan_full, plan_variant, seg_range_to_steps, segment_start_labels,
    set_active_engine, variant_family,
)
from rs_navigation.planning.full_core.plan_detour import _line_is_clear

RES = 0.05
REGION = [(0, 0), (10, 8), (10, 0), (0, 8)]  # 乱序（对角），验证入口归一
W = 1.55


def _pillar(x0=4.0, x1=6.0, y0=3.0, y1=5.0):
    """本栈口径 bool mask[row,col]，row 沿 +y。"""
    m = np.zeros((int(8 / RES), int(10 / RES)), dtype=bool)
    m[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True
    return m


def _segs(plan):
    return [(a, b) for s in plan.steps for a, b in zip(s.points[:-1], s.points[1:])]


# ---------------------------------------------------------------- 引擎分发
def test_normalize_engine():
    assert normalize_engine('full') == ENGINE_FULL
    assert normalize_engine('LITE') == ENGINE_LITE
    assert normalize_engine('') == ENGINE_FULL
    assert normalize_engine('nonsense') == ENGINE_FULL
    assert normalize_engine(None) == ENGINE_FULL


def test_dispatch_same_interface():
    """两个引擎入参/返回结构一致，config 一行切换。"""
    kw = dict(variant=0, working_width=W, overlap=0.1, edge_sweep=False)
    a = plan_by_engine(ENGINE_FULL, REGION, **kw)
    b = plan_by_engine(ENGINE_LITE, REGION, **kw)
    assert isinstance(a, Plan) and isinstance(b, Plan)
    assert a.stats['engine'] == 'full'
    assert not b.stats.get('engine')
    # lite 的 robot_width 参数被忽略，不报错
    plan_variant(REGION, variant=0, robot_width=1.8)


def test_all_24_variants_implemented_in_full():
    metas = all_variants(ENGINE_FULL)
    assert len(metas) == 24
    assert all(m['implemented'] for m in metas)
    assert all(m['engine'] == 'full' for m in metas)
    # lite 下 8~23 降级桩
    metas_lite = all_variants(ENGINE_LITE)
    assert sum(1 for m in metas_lite if m['implemented']) == 8
    assert metas_lite[8]['implemented'] is False


def test_metadata_follows_active_engine(monkeypatch):
    set_active_engine(ENGINE_LITE)
    assert all_variants()[16]['implemented'] is False
    set_active_engine(ENGINE_FULL)
    assert all_variants()[16]['implemented'] is True
    set_active_engine(ENGINE_FULL)  # 复位


# ---------------------------------------------------------------- 24 方案
@pytest.mark.parametrize('v', range(24))
def test_full_variant_runs(v):
    p = plan_full(REGION, variant=v, working_width=W, overlap=0.1, edge_sweep=False)
    assert p.stats['variant'] == v
    assert p.stats['effective_variant'] == v        # 无降级
    assert 'degraded_from' not in p.stats
    assert len(p.steps) >= 4
    assert 1 <= len(p.segment_spans) <= len(p.steps)
    assert math.isfinite(p.stats['sweep_length_m'])


def test_family_semantics_across_24():
    for v in range(8):
        assert variant_family(v)[0] == 'boustrophedon'
    for v in range(8, 16):
        assert variant_family(v)[0] == 'spiral'
    for v in range(16, 24):
        assert variant_family(v)[0] == 'staggered'
    p = plan_full(REGION, variant=20, working_width=W, overlap=0.1)
    assert p.stats['family'] == 'staggered'
    assert p.stats['direction'] == 'vertical'


def test_spiral_differs_from_boustrophedon():
    """螺旋与弓字是两条不同路径，不是同一几何换名字。"""
    a = plan_full(REGION, variant=0, working_width=W, overlap=0.1)
    b = plan_full(REGION, variant=8, working_width=W, overlap=0.1)
    pa = np.vstack([s.points for s in a.steps])
    pb = np.vstack([s.points for s in b.steps])
    assert pa.shape != pb.shape or not np.allclose(pa, pb)


def test_edge_sweep_full_changes_first_row():
    """贴边语义：开启后首行贴框（margin=0），几何与关闭时不同。"""
    off = plan_full(REGION, variant=0, working_width=W, overlap=0.1, edge_sweep=False)
    on = plan_full(REGION, variant=0, working_width=W, overlap=0.1, edge_sweep=True)
    assert on.stats['edge_sweep'] is True
    assert off.stats['edge_sweep'] is False
    # 贴边开启推进轴首行更靠近框边（y 更小）：取各自第一条 sweep 行的 y
    off_y = min(float(s.points[0][1]) for s in off.steps if s.kind == 'sweep')
    on_y = min(float(s.points[0][1]) for s in on.steps if s.kind == 'sweep')
    assert on_y < off_y


# ---------------------------------------------------------------- 避障与口径
@pytest.mark.parametrize('v', list(range(24)))
def test_avoid_obstacles_no_cross_no_out(v):
    """内核口径下所有段不穿障，所有顶点不越界。"""
    mask = _pillar()
    core_mask = np.flipud(mask).copy()          # 内核 row0 顶部
    p = plan_full(REGION, variant=v, working_width=W, overlap=0.1,
                  block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                  avoid_obstacles=True)
    for a, b in _segs(p):
        assert _line_is_clear(a, b, core_mask, (0, 0), RES), f'v{v} 穿障: {a}->{b}'
    for s in p.steps:
        for x, y in s.points:
            assert -1e-6 <= x <= 10 + 1e-6 and -1e-6 <= y <= 8 + 1e-6, \
                f'v{v} 越界: {(x, y)}'


def test_mask_flip_orientation():
    """障碍在 (+x,+y) 某处 → 内核掩码 flipud 后该障碍落在对应顶部行。"""
    mask = _pillar(x0=4, x1=6, y0=6, y1=7)     # 靠上（+y）
    core_mask = np.flipud(mask)
    # 本栈 row=int(y/res) 命中；内核 row=h-1-int(y/res) 命中
    assert mask[int(6.5 / RES), int(5 / RES)]
    h = mask.shape[0]
    assert core_mask[h - 1 - int(6.5 / RES), int(5 / RES)]


def test_avoid_disabled_ignores_mask():
    mask = _pillar()
    base = plan_full(REGION, variant=0, working_width=W, overlap=0.1)
    same = plan_full(REGION, variant=0, working_width=W, overlap=0.1,
                     block_mask=mask, map_origin=(0, 0), map_resolution=RES,
                     avoid_obstacles=False)
    assert [s.points.tolist() for s in base.steps] == [s.points.tolist() for s in same.steps]


# ---------------------------------------------------------------- 进段与接口兼容
def test_approach_from_robot_pose():
    p = plan_full(REGION, variant=0, working_width=W, overlap=0.1,
                  robot_xy=(-1.0, -1.0))
    assert p.steps[0].kind == 'transit'
    assert np.allclose(p.steps[0].points[0], (-1.0, -1.0))
    # 进段末点严格等于下一作业段起点（无断点）
    assert np.allclose(p.steps[0].points[-1], p.steps[1].points[0])


def test_plan_step_compatible_with_runner():
    """full 输出的 Plan/Step 能被现有 runner 直接消费（接口对齐）。"""
    p = plan_full(REGION, variant=0, working_width=W, overlap=0.1)
    assert all(isinstance(s, Step) for s in p.steps)
    assert all(s.points.ndim == 2 and s.points.shape[1] == 2 for s in p.steps)
    runner = CoverageRunner(p.steps, lambda a, b: None)
    act = runner.next_action()
    assert act is not None and act[0] in ('turn', 'line', 'plan')
    # 段号映射可用
    i0, i1 = seg_range_to_steps(p, 0)
    assert 0 <= i0 <= i1 < len(p.steps)


def test_full_engine_rows_are_separate_segments():
    """回归（2026-12-19）：full 内核把弓字换行也输出成一条直线，其长度≈行距。
    旧版只用长度判 sweep/transit，spacing=1.26 时换行段(1.26m) ≥ min_row_m(1.18m)
    被误判成 sweep，三行并成一段 → App 只画一个段开始标记。修复后用方向夹角识别换行。
    段口径（2026-12-19 与参考项目对齐）：每段（sweep/transit）单独编号、进段不算，
    标签取段中点。
    """
    region = [(1.54, 1.19), (6.46, 1.19), (6.46, 4.08), (1.54, 4.08)]
    p = plan_full(region, variant=3, working_width=1.26, overlap=0.0,
                  edge_sweep=False, robot_xy=(2.0, 1.5))
    kinds = [s.kind for s in p.steps]
    # 换行段必须被切成 transit（至少 2 个），不能全是 sweep
    assert kinds.count('transit') >= 2, f'换行段被误判成 sweep: {kinds}'
    # App 段标签：sweep/transit 都编号，进段（steps[0] 的 transit）不算，编号连续
    labels = segment_start_labels(p)
    lead = 1 if p.steps[0].kind == 'transit' else 0   # robot_xy 生成的进段
    assert len(labels) == len(p.steps) - lead
    assert [row[0] for row in labels] == list(range(len(labels)))
    # 标签坐标 = 对应 step 首末点中点
    for seg, step in enumerate(p.steps[lead:]):
        pts = step.points
        mid = [(float(pts[0][0]) + float(pts[-1][0])) / 2.0,
               (float(pts[0][1]) + float(pts[-1][1])) / 2.0]
        assert labels[seg][1:] == [round(mid[0], 4), round(mid[1], 4)]


def test_small_region_rejected():
    with pytest.raises(ValueError):
        plan_full([(0, 0), (0.1, 0), (0.1, 0.1), (0, 0.1)], variant=0)
