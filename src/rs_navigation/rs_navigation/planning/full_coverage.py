"""车机完整覆盖算法的适配层（24 方案：弓字 / 螺旋 / 错位光栅 + A* 避障 + 进段）。

来源
    planning/full_core/  从 coverage_planner_ws.zip 原样移植的内核（无 ROS 依赖）。
    内核本身暴露 CoveragePlanner.plan(PlanRequest) -> PlanResult，输出世界坐标拐点列表；
    本栈执行层（coverage/runner.py、ros/viz.py）消费的是 coverage.boustrophedon.Plan
    （steps: List[Step(kind, points, heading)]）。本模块负责两者之间的适配，使
    coverage_node 可以像调用 plan_variant 一样调用 plan_full，接口与 App 完全不变。

坐标口径对齐（最容易出错处）
    本栈 block_mask[row, col]：row 沿世界 +y，origin 是格 (0,0) 的世界左下角。
    内核 occ_map[row, col]  ：row 0 是图像顶部（世界 y 最大），
                              world_to_px: row = height-1-(wy-oy)/res。
    两者相差一次上下翻转 —— 传入内核前必须 np.flipud(block_mask)。

障碍膨胀口径
    本栈在 coverage_node 已按现场口径膨胀好 block_mask（avoid_dilate），
    这里通过 planner.preinflated_mask 直接复用，避免内核二次膨胀糊死窄通道。

edge_sweep 语义（2026-12-15 用户拍板，与本栈轻量版一致）
    True  = 弓字首末行贴框、全程一条路径，不追加独立闭合环 → 内核 region_edge_margin=0；
    False = 磨盘边缘压框线（内缩半个工作宽）→ 内核默认 region_edge_margin=-1。
    内核自带的闭合补扫环（_gen_edge_sweep）语义不同，这里不启用。

variant 语义（与 App / GrinderUtils / 轻量版 variant_metadata 完全一致）
    0~7   弓字（起点角 × 横/纵）    8~15  螺旋（外→内 / 内→外）
    16~23 错位交错光栅（横/纵，行距减半）
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from ..coverage.boustrophedon import Plan, Step
from . import full_core
from .variant_planner import order_region_points, variant_family

Point = Tuple[float, float]


def _steps_from_core_path(path: Sequence[Sequence[float]],
                          approach: Sequence[Sequence[float]],
                          min_row_m: float) -> Tuple[List[Step], List[Tuple[int, int]]]:
    """内核拐点路径 → (Step 列表, 作业行段表)。

    内核输出的是避障裁剪后的最终拐点，相邻两点之间是一段要走的直线。
    按段长把「作业行」（长段）判为 sweep、「换行连接」（短段）判为 transit，
    与轻量版 runner/viz/段号口径保持一致：
      - sweep  → runner 走首尾直线，BLOCKED 时找回归点绕行；
      - transit → runner 逐点走折线（换行 / 进段 / 绕行段）。

    段表（segment_spans，App「第 N 段 = 第 N 条作业行」）：
      - 连续 sweep（含其后的 >2 点绕行折线）算一条作业行；
      - 2 点 transit（换行）结束当前行；首个进段并入第 0 行，不单独编号。
    """
    pts = [np.asarray(p, float) for p in path]
    steps: List[Step] = []

    # 进段：内核 approach 是避障后的折线，整体作为第一步 transit（逐点走）。
    if approach and len(approach) >= 2:
        ap = np.asarray(approach, float)
        steps.append(Step('transit', ap,
                          math.atan2(float(ap[-1][1] - ap[0][1]),
                                     float(ap[-1][0] - ap[0][0]))))

    # kind 判定不能只看段长：内核把弓字换行段也输出为一条直线，其长度≈行距，
    # 与 min_row_m 阈值接近甚至更大（2026-12-19 现场 spacing=1.26 时行距段=1.26m、
    # min_row_m=1.185m），纯长度判定会把「sweep→换行→sweep」全判成 sweep，
    # 三段被并成一段 → 段数 1、App 只画一个段开始标记（观感=不显示段）。
    # 换行段与作业行垂直：用与前一条作业行的方向夹角（≥~45°）识别换行，可靠得多。
    prev_sweep_dir = None
    for a, b in zip(pts[:-1], pts[1:]):
        d = float(np.linalg.norm(b - a))
        if d < 1e-4:
            continue
        seg_dir = (b - a) / d
        is_turn = False
        if prev_sweep_dir is not None:
            # |cos|<0.7 ≈ 夹角>45°：与上一条作业行明显不同向 → 换行/横向连接。
            if abs(float(np.dot(seg_dir, prev_sweep_dir))) < 0.7:
                is_turn = True
        # 明显短段（远小于行距）无论方向都算 transit（换行/绕行短接）。
        kind = 'transit' if (is_turn or d < min_row_m * 0.55) else 'sweep'
        if kind == 'sweep':
            prev_sweep_dir = seg_dir
        steps.append(Step(kind, np.vstack([a, b]),
                          math.atan2(float(b[1] - a[1]), float(b[0] - a[0]))))

    # 段表：用与轻量版 _segment_spans 相同的归类规则，但显式识别进段步（第一步且为 transit）。
    spans: List[Tuple[int, int]] = []
    start = end = None
    pending_lead = None
    for i, s in enumerate(steps):
        if s.kind in ('sweep', 'lateral'):
            if start is None:
                start = pending_lead if pending_lead is not None else i
                pending_lead = None
            end = i
        elif s.kind == 'transit' and len(s.points) > 2:
            if start is None:
                start = i
            end = i
        elif s.kind == 'transit':                 # 2 点：换行 / 进段
            if start is not None:
                spans.append((start, end))
                start = end = None
            elif not spans:
                pending_lead = i
    if start is not None:
        spans.append((start, end))
    return steps, spans


def _occ_from_block_mask(block_mask: Optional[np.ndarray], region_points,
                         origin: Point, resolution: float) -> np.ndarray:
    """本栈障碍掩码 → 内核 occ_map（int8，第 0 行为图像顶部）。

    block_mask 为 None（不避障）时构造一张覆盖区域外接框的全空闲图。
    """
    res = max(1e-6, float(resolution))
    pts = [(float(p[0]), float(p[1])) for p in region_points]
    if block_mask is not None:
        occ = np.where(np.asarray(block_mask, dtype=bool), 100, 0).astype(np.int8)
        return np.flipud(occ).copy()              # row 沿 +y → row 0 在顶部

    # 无掩码：给一张刚好覆盖区域（外扩 1m）的全空闲图，保证 region mask 有形状可用。
    if pts:
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x0, x1 = min(xs) - 1.0, max(xs) + 1.0
        y0, y1 = min(ys) - 1.0, max(ys) + 1.0
    else:
        x0, x1, y0, y1 = origin[0], origin[0] + 10.0, origin[1], origin[1] + 10.0
    w = max(4, int(math.ceil((x1 - origin[0]) / res)) + 2)
    h = max(4, int(math.ceil((y1 - origin[1]) / res)) + 2)
    return np.zeros((h, w), dtype=np.int8)


def plan_full(region_points: Sequence[Sequence[float]], variant: int = 0,
              working_width: float = 1.55, overlap: float = 0.10,
              edge_sweep: bool = False, robot_xy: Optional[Point] = None,
              edge_inset: float = 0.0,
              block_mask: Optional[np.ndarray] = None,
              map_origin: Point = (0.0, 0.0), map_resolution: float = 0.05,
              avoid_obstacles: bool = False,
              robot_width: float = 1.0) -> Plan:
    """与 plan_variant 同签名的完整算法入口，返回本栈 Plan。

    参数口径与 planning.plan_variant 一致，coverage_node 可按配置无缝切换。
    working_width 是清扫宽度（磨盘直径量级），内核的行距 = working_width*(1-overlap)。
    """
    pts = order_region_points(region_points)
    if len(pts) < 3:
        raise ValueError('完整算法需要至少 3 个区域顶点')
    rect_like = pts
    # 区域边长（世界坐标外接，仅用于判定作业行最小长度）
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    span = min(max(xs) - min(xs), max(ys) - min(ys))
    if span < 0.2:
        raise ValueError(f'区域过小：短边 {span:.2f}m')

    v = int(variant) % 24
    family, direction, corner = variant_family(v)
    spacing = max(0.05, float(working_width) * (1.0 - float(overlap)))

    # avoid_obstacles=False 时彻底忽略 mask（与轻量版语义一致，可回滚对照）。
    effective_mask = block_mask if avoid_obstacles else None
    occ = _occ_from_block_mask(effective_mask, pts, map_origin, map_resolution)
    planner = full_core.CoveragePlanner()
    planner.set_map(occ, list(map_origin), float(map_resolution))
    if effective_mask is not None:
        # 本栈已膨胀好的掩码：翻转后直接复用，跳过内核二次膨胀。
        planner.preinflated_mask = np.flipud(np.asarray(effective_mask, dtype=bool)).copy()

    # 贴边语义：True→首末行贴框（margin=0）；False→内缩半宽（内核默认 -1）。
    # 内核闭合补扫环语义不同，这里不启用，保持本栈「全程一条弓字」约定。
    if edge_inset > 0.0:
        margin = float(edge_inset)
    else:
        margin = 0.0 if edge_sweep else -1.0

    req = full_core.PlanRequest(
        region=pts, variant=v, edge_sweep=False,
        working_width=spacing, robot_width=max(0.02, float(robot_width)),
        start_pose=tuple(robot_xy) if robot_xy is not None else None,
        region_edge_margin=margin,
        short_run_ratio=1.0, detour_merge_tol_m=0.10, path_point_density=0.1,
    )
    result = planner.plan(req)
    if not result.success or len(result.path) < 2:
        raise ValueError(f'完整算法规划失败 (variant={v}): {result.message}')

    path = result.path
    # 作业行最小长度：明显短于区域短边的段判为换行连接。
    min_row_m = max(0.5, span * 0.30)
    steps, spans = _steps_from_core_path(path, result.approach, min_row_m)
    if not spans:
        # 螺旋内圈可能出现全部短段，退化为「整条路径一段」，保证段号不为 0。
        spans = [(0, len(steps) - 1)] if steps else []

    sweep_steps = [s for s in steps if s.kind == 'sweep']
    sweep_len = float(sum(np.linalg.norm(s.points[-1] - s.points[0])
                          for s in sweep_steps))
    region_area = abs(result.region_area_m2)
    stats = {
        'variant': v,
        'effective_variant': v,                  # 24 方案全部真正实现，无降级
        'variant_name': f'v{v}·{family}·{direction}',
        'family': family,
        'direction': direction,
        'corner': corner,
        'edge_sweep': bool(edge_sweep),
        'sweep_rows': len(spans),
        'sweep_length_m': round(sweep_len, 2),
        'coverage_m2': round(min(sweep_len * spacing, region_area) if region_area > 0 else sweep_len * spacing, 2),
        'region_area_m2': round(region_area, 2),
        'spacing_m': round(spacing, 3),
        'steps': len(steps),
        'segment_count': len(spans),
        'engine': 'full',
        'core_length_m': result.length_m,
        'core_elapsed_s': result.elapsed_s,
    }
    if result.trim_report:
        stats['trim_report'] = result.trim_report

    first = np.asarray(path[0], float)
    last = np.asarray(path[-1], float)
    plan = Plan(steps=steps, angle_deg=float(v),
                start_corner=(float(first[0]), float(first[1])),
                end_corner=(float(last[0]), float(last[1])),
                stats=stats)
    plan.segment_spans = spans
    return plan
