"""按 variant 指定起点与方向的轻量覆盖规划（纯几何，毫秒级，无 A*/无避障搜索）。

设计动机（2026-12-14）
    旧的 CoveragePlanner（coverage/boustrophedon.py）对每张图做：栅格腐蚀 →
    连通域 → 行分解 → 每单元 4 种走法枚举 → 逐段 A*+shortcut → 贪心排序。
    规划一张常规图要数秒。2026-12-14 曾整包移植 sbRosPackage 的 plan_detour/
    plan_grid/plan_geometry（7585 行 A* 绕障/自交修复），被回退（commit 7e53645
    "no use"）——重，且与本栈的栅格/坐标系口径不一致。

    本模块按用户定下的两步法走：
      第一步（本文件）：机械式几何全覆盖。以框选矩形自身坐标系为准，把**边框**
        作为第一道作业线，后续行按固定行距依次向内推进，保证整个框选区域被覆盖。
        variant 只指定「从哪个角起、沿横还是纵」——纯顶点运算，无栅格、无搜索，
        微秒级。8 种弓字（0~7）= 4 起点角 × 2 方向，与 App/参考项目语义一致。
      第二步（留接口）：若存在障碍物，detect_blocked_rows 找出受影响的作业行，
        adjust_blocked_rows 只改这些行（当前为直通占位，后续按障碍位置局部改线）。
        其余行不动——这就是「先几何全覆盖、再局部调整」的快路径。

variant 语义（与 App GrinderUtils / 参考 segment_planner 一致，后端取值 0~23）
    v % 4 = 起点角：0 左下  1 右下  2 右上  3 左上（区域自身坐标系）
    v < 4  横向弓字（行沿区域 u 轴）    v in [4,8) 纵向弓字（行沿 v 轴）
    本次仅实现 0~7 弓字；8~23（螺旋/错位光栅）plan() 会降级到 v%8 的弓字并在
    stats 标注 degraded_from，接口元数据 variant_metadata() 仍返回完整的 24 项
    供 App 展示——避免 App 点了之后规划直接失败。

坐标系
    输入 region_points 是世界坐标（米）的 4 个顶点，任意点序。先按质心极角归一
    成环绕序，再用 region_geom.as_oriented_rect 得到区域自身 (u, v) 轴，所有几何
    在局部 (a, b) 里生成，最后 rect.to_world() 转回世界坐标。行与区域边平行，
    不会斜穿旋转后的区域边界。

输出
    与 coverage/boustrophedon.Plan / Step 完全兼容（viz.py、runner.py、coverage_node
    直接消费）：每作业行一个 sweep Step，行与行之间的短连接并入 transit/treat as
    lateral；heading 为段的绝对航向。
"""
from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import numpy as np

# 复用现有数据类，保证 viz.py / runner.py / coverage_node 零改动消费。
# boustrophedon 与 region_geom 都是纯 numpy 模块，无 ROS 依赖。
from ..coverage.boustrophedon import Plan, Step
from ..coverage.region_geom import OrientedRect, as_oriented_rect

Point = Tuple[float, float]

CORNER_NAMES = ('左下', '右下', '右上', '左上')
RECOMMENDED_VARIANTS = (0, 2, 8, 16)
# 本次实现的族：0~7 弓字；8~23 降级映射到 v % 8（见 _effective_variant）。
_IMPLEMENTED = 8


# ---------------------------------------------------------------- 方案元数据
def variant_family(variant: int) -> tuple[str, str, int]:
    """variant → (family, direction, corner_index)。family 供 App 展示。"""
    v = int(variant) % 24
    corner = v % 4
    if v < 8:
        return 'boustrophedon', ('horizontal' if v < 4 else 'vertical'), corner
    if v < 16:
        return 'spiral', ('outer_to_inner' if v < 12 else 'inner_to_outer'), corner
    return 'staggered', ('horizontal' if v < 20 else 'vertical'), corner


def variant_name(variant: int) -> str:
    family, direction, corner = variant_family(variant)
    if family == 'boustrophedon':
        kind = '横向弓字' if direction == 'horizontal' else '纵向弓字'
    elif family == 'spiral':
        kind = '外圈→内圈螺旋' if direction == 'outer_to_inner' else '内圈→外圈螺旋'
    else:
        kind = '横向错位光栅' if direction == 'horizontal' else '纵向错位光栅'
    return f'{CORNER_NAMES[corner]}·{kind}'


def variant_metadata(variant: int) -> dict:
    """单个方案的元数据（App /path/variants、/variant-info 用）。"""
    v = int(variant) % 24
    family, direction, corner = variant_family(v)
    return {
        'variant': v,
        'name': variant_name(v),
        'family': family,
        'direction': direction,
        'start_corner': corner,
        'start_corner_name': CORNER_NAMES[corner],
        'recommended': v in RECOMMENDED_VARIANTS,
        'supports_edge_sweep': True,
        # App 可据此提示「本方案当前按弓字生成」，不误导用户以为螺旋已实现。
        'implemented': v < _IMPLEMENTED,
    }


def all_variants() -> List[dict]:
    return [variant_metadata(v) for v in range(24)]


def _effective_variant(v: int) -> int:
    """本次只实现 0~7；其余降级到同起点角的弓字。返回 (eff_variant)。"""
    v = int(v) % 24
    return v if v < _IMPLEMENTED else v % _IMPLEMENTED


# ---------------------------------------------------------------- 区域点序
def order_region_points(points: Sequence[Sequence[float]]) -> List[Point]:
    """任意点序的矩形顶点 → 环绕序（绕质心极角升序，逆时针）。

    App 框选下发的 4 顶点不保证相邻依次排列，实测会拿到对角乱序。region_geom
    .oriented_rect_from_points 用 p0→p1 当 u 轴，乱序会把 u 轴取成对角线、包围盒
    放大 40%+，路径跑出框选区。这里在入口统一排序，u 轴落在真实边上。
    """
    pts = [(float(p[0]), float(p[1])) for p in (points or [])]
    if len(pts) < 4:
        return pts
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    return sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))


# ---------------------------------------------------------------- 几何生成
def _even_positions(lo: float, hi: float, spacing: float) -> List[float]:
    """在 [lo, hi] 上生成首个贴 lo、末个贴 hi、行距 ≤ spacing 的位置序列。

    「以边框作为第一道作业线」：首行落在 lo（区域这条边内缩半工作宽后），
    末行落在 hi（对边内缩半工作宽后），中间等分，保证行距不超过 spacing，
    从而整条带被磨盘覆盖无漏。span 不足一行时只给起点。
    """
    span = hi - lo
    if span <= 1e-6:
        return [lo]
    n = int(math.ceil(span / spacing - 1e-9)) + 1
    if n <= 1:
        return [lo]
    step = span / (n - 1)
    return [lo + i * step for i in range(n)]


def _build_rows_local(rect: OrientedRect, corner: int, horizontal: bool,
                      working_width: float, overlap: float,
                      edge_inset: float) -> List[Tuple[Point, Point]]:
    """在区域局部 (a,b) 坐标生成作业行首尾点列。

    返回 [(start_local, end_local), ...]，顺序即作业顺序（从起点角那一行开始）。
    """
    half = max(0.01, working_width) / 2.0
    spacing = max(0.05, working_width * (1.0 - overlap))

    a0, a1 = rect.a_min, rect.a_max
    b0, b1 = rect.b_min, rect.b_max

    if horizontal:
        # 行沿 a 走，内缩半宽让磨盘边缘正好压到左右两条边。
        walk_lo, walk_hi = a0 + half, a1 - half
        adv_lo, adv_hi = b0 + half, b1 - half
        if walk_hi <= walk_lo:            # 区域比工作宽还窄：走中线
            walk_lo = walk_hi = (a0 + a1) / 2.0
    else:
        walk_lo, walk_hi = b0 + half, b1 - half
        adv_lo, adv_hi = a0 + half, a1 - half
        if walk_hi <= walk_lo:
            walk_lo = walk_hi = (b0 + b1) / 2.0

    advs = _even_positions(adv_lo, adv_hi, spacing)
    # 起点角 corner 在局部坐标：0 左下(a_lo,b_lo) 1 右下(a_hi,b_lo)
    # 2 右上(a_hi,b_hi) 3 左上(a_lo,b_hi)。「首行贴推进轴的高位还是低位」与
    # 「首行沿行走轴往哪走」在横/纵两种方向上对应的角不同，必须分轴判断：
    #   横向 walk=a adv=b → adv 高位是角 2/3，walk 高位是角 1/2
    #   纵向 walk=b adv=a → adv 高位是角 1/2，walk 高位是角 2/3
    if horizontal:
        start_at_high = corner in (2, 3)
        first_dir = -1 if corner in (1, 2) else 1
    else:
        start_at_high = corner in (1, 2)
        first_dir = -1 if corner in (2, 3) else 1
    if start_at_high:                     # 从对边起步 → 推进序列反向
        advs = advs[::-1]

    rows: List[Tuple[Point, Point]] = []
    direction = first_dir
    for adv in advs:
        if direction > 0:
            p0 = (walk_lo, adv) if horizontal else (adv, walk_lo)
            p1 = (walk_hi, adv) if horizontal else (adv, walk_hi)
        else:
            p0 = (walk_hi, adv) if horizontal else (adv, walk_hi)
            p1 = (walk_lo, adv) if horizontal else (adv, walk_lo)
        rows.append((p0, p1))
        direction = -direction
    return rows


# ---------------------------------------------------------------- 贴边补扫
def _edge_sweep_local(rect: OrientedRect, corner: int,
                      working_width: float) -> List[Tuple[Point, Point]]:
    """沿区域四边内缩半工作宽的闭合一圈，补齐方形角/端边缺口。

    corner 决定从哪个角起、绕行方向；返回 4 条首尾相接的行。
    """
    half = max(0.01, working_width) / 2.0
    a0, a1 = rect.a_min + half, rect.a_max - half
    b0, b1 = rect.b_min + half, rect.b_max - half
    if a1 <= a0 or b1 <= b0:
        return []
    # 环绕序（局部左下→右下→右上→左上→左下），按起点角旋转起点。
    ring = [(a0, b0), (a1, b0), (a1, b1), (a0, b1)]
    ring = [ring[(corner + k) % 4] for k in range(4)] + [ring[corner]]
    return list(zip(ring[:-1], ring[1:]))


# ---------------------------------------------------------------- 避障接口（第二步）
def detect_blocked_rows(steps: Sequence[Step], block_mask: np.ndarray,
                        origin: Point, resolution: float) -> List[int]:
    """检测哪些 sweep 作业行穿过障碍，返回受影响的 step 索引。

    block_mask: bool[y, x]，True=不可走；origin=(x0,y0) 是格 (0,0) 左下角世界坐标；
    resolution: 米/格。只在障碍掩码非空时有效——掩码全 False 时直接返回空列表，
    第一步「机械全覆盖」路径不做任何改动。

    这是第二步「根据障碍位置调整受影响线路」的入口：只有返回的这些行需要在
    adjust_blocked_rows 里局部改线，其余行保持几何覆盖不变。
    """
    if block_mask is None or not bool(np.any(block_mask)):
        return []
    h, w = block_mask.shape
    ox, oy = float(origin[0]), float(origin[1])
    res = float(resolution)
    blocked: List[int] = []
    for i, st in enumerate(steps):
        if st.kind != 'sweep':
            continue
        a, b = st.points[0], st.points[-1]
        n = max(2, int(math.ceil(float(np.linalg.norm(b - a)) / (res * 0.5))) + 1)
        for t in np.linspace(0.0, 1.0, n):
            x = float(a[0] + (b[0] - a[0]) * t)
            y = float(a[1] + (b[1] - a[1]) * t)
            col = int(math.floor((x - ox) / res))
            row = int(h - 1 - math.floor((y - oy) / res))
            if 0 <= col < w and 0 <= row < h and block_mask[row, col]:
                blocked.append(i)
                break
    return blocked


def adjust_blocked_rows(steps: List[Step], blocked_idx: Sequence[int],
                        block_mask: np.ndarray, origin: Point,
                        resolution: float, working_width: float) -> List[Step]:
    """第二步扩展点：只调整被障碍穿过的作业行，其余行不动。

    当前为直通占位——保留完整签名，后续按障碍位置做「局部截断 + 侧边绕行 +
    回归原行」时，只在本函数内实现，第一步的几何全覆盖逻辑不受影响。

    现场执行层（runner）已有兜底：sweep 行被挡会经 find_rejoin + Nav2 规划绕行，
    所以即使这里直通，作业仍能完成，只是绕行不如规划期局部改线平顺。
    """
    # TODO(step2): 对 blocked_idx 中每行，按 block_mask 里障碍的世界位置，把该行
    # 拆成「障碍前段 → 侧边绕行 transit → 障碍后段」，并保持磨盘覆盖不漏。
    return steps


# ---------------------------------------------------------------- 主入口
def plan_variant(region_points: Sequence[Sequence[float]], variant: int = 0,
                 working_width: float = 1.55, overlap: float = 0.10,
                 edge_sweep: bool = False, robot_xy: Point | None = None,
                 edge_inset: float = 0.0,
                 block_mask: np.ndarray | None = None,
                 map_origin: Point = (0.0, 0.0), map_resolution: float = 0.05,
                 avoid_obstacles: bool = False) -> Plan:
    """区域 + variant → 覆盖 Plan（纯几何，毫秒级）。

    Args:
        region_points: 世界坐标 4 顶点（任意点序）。
        variant: 0~23；本次 8~23 降级到 v%8 弓字（stats 标注 degraded_from）。
        working_width: 有效清扫宽度 m（磨盘直径量级）。
        overlap: 相邻行重叠比例（行距 = working_width·(1-overlap)）。
        edge_sweep: 是否追加贴边补扫一圈。
        robot_xy: 机器人位置，用于生成进入首行的 transit 段（None 则不生成）。
        edge_inset: 额外的区域边界内缩 m（>0 时磨盘中心再往里收）。
        block_mask/map_origin/map_resolution: 障碍掩码（第二步用，avoid_obstacles=True 才生效）。
        avoid_obstacles: False=第一步纯几何；True=启用 detect/adjust（当前 adjust 直通）。

    Returns:
        与 boustrophedon.Plan 兼容的 Plan。
    """
    v = int(variant) % 24
    eff = _effective_variant(v)
    family, direction, corner = variant_family(eff)
    horizontal = (direction == 'horizontal')

    pts = order_region_points(region_points)
    if len(pts) < 4:
        raise ValueError('区域需要至少 4 个顶点')
    rect = as_oriented_rect(pts)
    au, av = rect.size
    if au < 0.2 or av < 0.2:
        raise ValueError(f'区域过小：{au:.2f}m x {av:.2f}m')

    # edge_inset：把矩形自身范围再内缩一圈（用于边界不安全时保守规划）。
    if edge_inset > 0.0:
        rect = OrientedRect(rect.origin, rect.u, rect.v,
                            rect.a_min + edge_inset, rect.a_max - edge_inset,
                            rect.b_min + edge_inset, rect.b_max - edge_inset)

    rows = _build_rows_local(rect, corner, horizontal, working_width, overlap,
                             edge_inset)
    if edge_sweep:
        rows = rows + _edge_sweep_local(rect, corner, working_width)

    # 局部 → 世界 + 生成 Step
    steps: List[Step] = []
    world_rows: List[Tuple[np.ndarray, np.ndarray]] = []
    for (sa, sb), (ea, eb) in rows:
        w0 = np.asarray(rect.to_world(sa, sb), float)
        w1 = np.asarray(rect.to_world(ea, eb), float)
        if float(np.linalg.norm(w1 - w0)) < 1e-4:
            continue
        world_rows.append((w0, w1))

    if not world_rows:
        raise ValueError(f'路径生成失败 (variant={v})：区域内无可布行')

    def _heading(a: np.ndarray, b: np.ndarray) -> float:
        return math.atan2(float(b[1] - a[1]), float(b[0] - a[0]))

    # 进段：机器人 → 第一行起点（transit，逐段对正+直行；折线末点严格等于首行起点）
    if robot_xy is not None:
        rp = np.asarray(robot_xy, float)
        first = world_rows[0][0]
        if float(np.linalg.norm(first - rp)) > 1e-3:
            steps.append(Step('transit', np.vstack([rp, first]),
                              _heading(rp, first)))

    # 作业行 + 行间连接。行末到下一段行首是一段短折线，作为 transit 的一部分并入
    # 下一 sweep 前的连接点；runner 对 transit 用 _path_actions 逐段走，末点严格
    # 等于下一 sweep 起点，消除端点断点。
    pending: List[np.ndarray] = []
    for i, (w0, w1) in enumerate(world_rows):
        if i > 0:
            prev_end = world_rows[i - 1][1]
            # 换行连接：从上一行末到本行首，若与上一行末点不同则记为 transit。
            conn = np.vstack([prev_end, w0])
            if float(np.linalg.norm(w1 - prev_end)) > 1e-4:
                steps.append(Step('transit', conn, _heading(prev_end, w0)))
        steps.append(Step('sweep', np.vstack([w0, w1]), _heading(w0, w1)))

    # 第二步可选：只改受障碍影响的行。
    if avoid_obstacles and block_mask is not None:
        blocked = detect_blocked_rows(steps, block_mask, map_origin, map_resolution)
        if blocked:
            steps = adjust_blocked_rows(steps, blocked, block_mask, map_origin,
                                        map_resolution, working_width)

    # 统计
    sweep_steps = [s for s in steps if s.kind == 'sweep']
    sweep_len = float(sum(np.linalg.norm(s.points[-1] - s.points[0])
                          for s in sweep_steps))
    stats = {
        'variant': v,
        'effective_variant': eff,
        'variant_name': variant_name(v),
        'family': family,
        'direction': direction,
        'corner': corner,
        'edge_sweep': bool(edge_sweep),
        'sweep_rows': len(sweep_steps),
        'sweep_length_m': round(sweep_len, 2),
        'coverage_m2': round(sweep_len * working_width, 2),
        'region_area_m2': round(au * av, 2),
        'spacing_m': round(working_width * (1.0 - overlap), 3),
        'steps': len(steps),
    }
    if eff != v:
        stats['degraded_from'] = v
        stats['degraded_reason'] = '本次仅实现 variant 0~7 弓字，其余降级到同起点角弓字'

    first = sweep_steps[0].points[0]
    last = sweep_steps[-1].points[-1]
    return Plan(steps=steps, angle_deg=float(v),
                start_corner=(float(first[0]), float(first[1])),
                end_corner=(float(last[0]), float(last[1])),
                stats=stats)
