"""按 variant 指定起点与方向的轻量覆盖规划（纯几何，毫秒级，无 A*）。

设计动机（2026-12-14）
    旧的 CoveragePlanner（coverage/boustrophedon.py）对每张图做：栅格腐蚀 →
    连通域 → 行分解 → 每单元 4 种走法枚举 → 逐段 A*+shortcut → 贪心排序。
    规划一张常规图要数秒。2026-12-14 曾整包移植 sbRosPackage 的 plan_detour/
    plan_grid/plan_geometry（7585 行 A* 绕障/自交修复），被回退（commit 7e53645
    "no use"）——重，且与本栈的栅格/坐标系口径不一致。

    本模块按用户定下的两步法走：
      第一步：机械式几何全覆盖。以框选矩形自身坐标系为准，把**边框**作为第一道
        作业线，后续行按固定行距依次向内推进，保证整个框选区域被覆盖。variant
        只指定「从哪个角起、沿横还是纵」——纯顶点运算，无栅格、无搜索，微秒级。
      第二步：若存在障碍物，detect_blocked_rows 找出受影响的行，
        adjust_blocked_rows 只改这些行（矩形侧边绕行 + 有界局部 A* 兜底），
        其余行不动。绕不过去的行保留原样，交回执行层 runner 兜底。所有绕行
        折线的顶点都约束在 App 框选矩形内（region_rect），不飞出框外。

    贴边补扫（edge_sweep）语义（2026-12-15 用户明确）：不是「横扫完再在两边竖向
      补扫」，而是弓字本身首行贴着框边走、其余依次排列、末行行距不够时也落在框上
      ——全程一条弓字型路径，没有额外的闭合补扫环。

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
    障碍掩码 block_mask[row, col] 的 row 沿世界 +y（与 GridView/Grid 一致，
    origin 是格 (0,0) 的世界左下角），不翻转。

输出
    与 coverage/boustrophedon.Plan / Step 完全兼容（viz.py、runner.py、coverage_node
    直接消费）：作业行是 sweep Step，行间连接/避障绕行是 transit Step；heading 为
    段的绝对航向。runner 对 sweep 只取首尾两点、对 transit 逐点走折线——所以绕行
    折线必须放在 transit 里，不能塞进 sweep 的中间点。
"""
from __future__ import annotations

import heapq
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


def variant_metadata(variant: int, engine: str | None = None) -> dict:
    """单个方案的元数据（App /path/variants、/variant-info 用）。

    implemented 反映「当前引擎是否真正实现了该方案」：
      - full（默认）：24 方案全部真正实现（车机完整算法）；
      - lite：仅 0~7 弓字，8~23 降级到弓字（保留作回退对照）。
    App 侧字段结构与取值语义不变，只是完整引擎下 8~23 不再是降级桩。
    """
    v = int(variant) % 24
    family, direction, corner = variant_family(v)
    if engine is None:
        # 默认跟随当前生效引擎，避免 App 在完整算法下仍显示「未实现」。
        try:
            from . import normalize_engine
            engine = normalize_engine(_active_engine[0])
        except Exception:  # noqa: BLE001   （单测直接 import 本模块时的兜底）
            engine = 'full'
    implemented = True if str(engine).lower() != 'lite' else (v < _IMPLEMENTED)
    return {
        'variant': v,
        'name': variant_name(v),
        'family': family,
        'direction': direction,
        'start_corner': corner,
        'start_corner_name': CORNER_NAMES[corner],
        'recommended': v in RECOMMENDED_VARIANTS,
        'supports_edge_sweep': True,
        'implemented': implemented,
        'engine': 'lite' if str(engine).lower() == 'lite' else 'full',
    }


# 当前生效引擎（由 coverage_node 启动时设置），仅影响元数据的 implemented 提示。
_active_engine = ['full']


def set_active_engine(engine: str) -> None:
    _active_engine[0] = engine


def all_variants(engine: str | None = None) -> List[dict]:
    return [variant_metadata(v, engine) for v in range(24)]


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
                      edge_inset: float,
                      edge_sweep: bool = False) -> List[Tuple[Point, Point]]:
    """在区域局部 (a,b) 坐标生成作业行首尾点列。

    返回 [(start_local, end_local), ...]，顺序即作业顺序（从起点角那一行开始）。

    edge_sweep（贴边补扫，2026-12-15 用户明确语义）：不是「横扫完再在两边竖向
    补扫」，而是弓字本身的第一行贴着框边走、其余依次排列、最后一行行距不够时也
    落在框上。故开启时把推进轴的首末行直接压到框边（lo/hi），_even_positions 会
    把行距均分到 ≤ spacing，末行自然落在对侧框边——全程仍是一条弓字，无额外环。
    关闭时维持磨盘边缘压框线（内缩半宽）的保守口径。
    """
    half = max(0.01, working_width) / 2.0
    spacing = max(0.05, working_width * (1.0 - overlap))

    a0, a1 = rect.a_min, rect.a_max
    b0, b1 = rect.b_min, rect.b_max

    # 端点到框边（用户 2026-12-15 明确要求）：行走轴首尾直接落在框的两条边上，
    # 不再内缩半宽——即使那里没有障碍，作业线也要顶到边框，收掉两端漏磨。
    # 推进轴（行与行的排布方向）默认内缩半宽（磨盘边缘压框线）；edge_sweep 开启
    # 时改为直接压到框边（首末行贴框）。二者口径不同，不要混用。
    if horizontal:
        walk_lo, walk_hi = a0, a1
        # 贴边补扫：首末行压到框边；否则磨盘边缘压框线（内缩半宽）。
        adv_lo, adv_hi = (b0, b1) if edge_sweep else (b0 + half, b1 - half)
    else:
        walk_lo, walk_hi = b0, b1
        adv_lo, adv_hi = (a0, a1) if edge_sweep else (a0 + half, a1 - half)
    if walk_hi <= walk_lo:                # 退化保护（正常区域不会走到）
        walk_lo = walk_hi = (a0 + a1) / 2.0 if horizontal else (b0 + b1) / 2.0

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


# ---------------------------------------------------------------- 避障基础（视线检查）
def _cell_of(x: float, y: float, origin: Point, res: float) -> tuple[int, int]:
    """世界 (x,y) → (col, row)。row 沿世界 +y，与 GridView/Grid 口径一致（不翻转）。"""
    return int(math.floor((x - origin[0]) / res)), int(math.floor((y - origin[1]) / res))


def _blocked_at(x: float, y: float, mask: np.ndarray, origin: Point,
                res: float) -> bool:
    """点是否落在障碍上。地图外按最近边界格取值（clamp），不再一律判障碍。

    2026-12-15：作业行端点现在贴到框边（用户要求），框边可能正好压在地图边界
    （如 x==width → col==w）。此前地图外一律 True 会让框边端点被当成障碍，
    导致所有贴边行的绕行切入点判失败、整行保留（现场"不能识别障碍"）。
    框本身在地图内，按边缘格取值即可正确判断该点是否真被障碍占据。
    """
    col, row = _cell_of(x, y, origin, res)
    h, w = mask.shape
    # 框边贴地图边界时端点恰好落在 col==w / row==h（越界 1 格内），按边缘格取值；
    # 真正跑到地图外很远处仍判障碍，避免绕行折线飞出地图。
    if col < -1 or col > w or row < -1 or row > h:
        return True
    return bool(mask[min(max(row, 0), h - 1), min(max(col, 0), w - 1)])


def _line_clear(a, b, mask: np.ndarray, origin: Point, res: float) -> bool:
    """线段是否全程不穿障碍（半格步长采样，numpy 向量化，含首尾端点）。"""
    ax, ay = float(a[0]), float(a[1])
    dx, dy = float(b[0]) - ax, float(b[1]) - ay
    dist = math.hypot(dx, dy)
    n = max(2, int(math.ceil(dist / (res * 0.5))) + 1)
    t = np.linspace(0.0, 1.0, n)
    cols = np.floor((ax + dx * t - origin[0]) / res).astype(int)
    rows = np.floor((ay + dy * t - origin[1]) / res).astype(int)
    h, w = mask.shape
    # 越界 1 格内（贴框边）按边缘格 clamp；超出很远的段仍判不通
    if np.any((cols < -1) | (cols > w) | (rows < -1) | (rows > h)):
        return False
    cols = np.clip(cols, 0, w - 1)
    rows = np.clip(rows, 0, h - 1)
    return not bool(mask[rows, cols].any())


def _point_in_rect(p, rect: OrientedRect | None, tol: float = 1e-6) -> bool:
    """世界点是否落在区域框内（含边界）。rect=None 表示不限制。

    2026-12-15 用户要求「规划避障要限定在框里面」：绕行折线不得飞出 App 框选
    矩形。矩形是凸集，两端点在框内即可保证中间直线段也在框内。
    """
    if rect is None:
        return True
    a, b = rect.to_local(float(p[0]), float(p[1]))
    return (rect.a_min - tol <= a <= rect.a_max + tol and
            rect.b_min - tol <= b <= rect.b_max + tol)


def _detour_one_row_rect(st: Step, mask: np.ndarray, origin: Point, res: float,
                         working_width: float,
                         region_rect: OrientedRect | None = None) -> list[Step] | None:
    """矩形侧移快路径：把被挡行改造成「sweep前段 → transit矩形绕行 → sweep后段」。

    纯几何、无 A*。针对现场反馈（2026-12-15）两处修复：
      1. 侧移距离自适应：不再固定 0.75~2.0×W，按障碍纵深逐格试探取最小可通侧移，
         障碍比磨盘宽时也能绕开；
      2. 碎段合并：障碍贴端点时直接从行首/行尾走侧道，不留下几厘米的 sweep 碎段。

    任何连接段穿障 → 整行保留原样（交回 runner 兜底），绝不输出穿障路径。
    返回的 Step 首尾点严格等于原行首尾，前后衔接/断点续作不受影响。
    """
    a = np.asarray(st.points[0], float)
    b = np.asarray(st.points[-1], float)
    v = b - a
    length = float(np.linalg.norm(v))
    if length < 1e-6:
        return None
    u = v / length
    normal = np.array([-u[1], u[0]])          # 左侧法向（右侧取负）
    half = max(0.05, working_width) / 2.0

    n = max(2, int(math.ceil(length / (res * 0.5))) + 1)
    ts = np.linspace(0.0, 1.0, n)
    cols = np.floor((a[0] + v[0] * ts - origin[0]) / res).astype(int)
    rows = np.floor((a[1] + v[1] * ts - origin[1]) / res).astype(int)
    h, w = mask.shape
    # 行端点贴框边可能越界 1 格 → clamp；这段是区域内部的行，不会远离地图
    cols = np.clip(cols, 0, w - 1)
    rows = np.clip(rows, 0, h - 1)
    flags = mask[rows, cols]

    # 连续障碍区间（采样下标）
    intervals: List[tuple[int, int]] = []
    i = 0
    while i < n:
        if flags[i]:
            j = i
            while j + 1 < n and flags[j + 1]:
                j += 1
            intervals.append((i, j))
            i = j + 1
        else:
            i += 1
    if not intervals:
        return None

    # 切入余量 ≥ 半个工作宽 + 2 格，保证 p_in/out 落在膨胀区之外
    pad = max(2, int(math.ceil(half / (res * 0.5))))
    # 侧移上限 3×工作宽；每格递增取最小可通距离
    max_shift = max(half * 2.0, working_width * 3.0)
    n_shift = max(2, int(math.ceil(max_shift / res)))

    folds: List[np.ndarray] = []
    trim_start = trim_end = False
    for seg_i, (i0, i1) in enumerate(intervals):
        ci, co = max(0, i0 - pad), min(n - 1, i1 + pad)
        p_in, p_out = a + v * ts[ci], a + v * ts[co]
        d_in = float(np.linalg.norm(p_in - a))
        d_out = float(np.linalg.norm(b - p_out))
        front_short = (seg_i == 0 and i0 <= pad and d_in < half)
        back_short = (seg_i == len(intervals) - 1 and i1 >= n - 1 - pad and d_out < half)
        if front_short:
            p_in, trim_start = a, True
        if back_short:
            p_out, trim_end = b, True
        if not front_short and not back_short and \
           (_blocked_at(p_in[0], p_in[1], mask, origin, res) or
            _blocked_at(p_out[0], p_out[1], mask, origin, res)):
            return None

        chosen = None
        for side in (1.0, -1.0):                     # 先左后右
            for k in range(1, n_shift + 1):
                off = min(max_shift, k * res)
                d = normal * (side * off)
                q1, q2 = p_in + d, p_out + d
                # 绕行侧道必须全程留在框内（凸矩形：两端在内即整段在内）。
                if not (_point_in_rect(q1, region_rect) and
                        _point_in_rect(q2, region_rect)):
                    continue
                # 先查与障碍平行的侧道中线：它最可能因侧移不足而穿障，绝大多数
                # 试探在这里就失败，省掉两段短切入/切出的视线检查（纯提速，语义不变）。
                if _line_clear(q1, q2, mask, origin, res) and \
                   _line_clear(p_in, q1, mask, origin, res) and \
                   _line_clear(q2, p_out, mask, origin, res):
                    chosen = np.array([p_in, q1, q2, p_out])
                    break
            if chosen is not None:
                break
        if chosen is None:
            return None                             # 这段障碍绕不过 → 整行保留原样
        folds.append(chosen)

    # 拼装：行首 →(直行)→ cut-in →(绕行)→ cut-out → … → 行尾；每段直行都要校验
    out: List[np.ndarray] = []
    prev = a
    for seg_i, fold in enumerate(folds):
        is_first = (seg_i == 0)
        skip_front = is_first and trim_start and np.linalg.norm(fold[0] - prev) > 1e-4
        if not skip_front and np.linalg.norm(fold[0] - prev) > 1e-4:
            if not _line_clear(prev, fold[0], mask, origin, res):
                return None
            out.append(np.array([prev, fold[0]]))
        out.append(fold)
        prev = fold[-1]
    is_last = (len(folds) > 0 and seg_i == len(folds) - 1)
    skip_back = is_last and trim_end and np.linalg.norm(b - prev) > 1e-4
    if not skip_back and np.linalg.norm(b - prev) > 1e-4:
        if not _line_clear(prev, b, mask, origin, res):
            return None
        out.append(np.array([prev, b]))

    def heading(p, q):
        return math.atan2(float(q[1] - p[1]), float(q[0] - p[0]))

    steps: List[Step] = []
    for seg in out:
        kind = 'transit' if len(seg) > 2 else 'sweep'   # 四折点=绕行；两点=直行作业
        steps.append(Step(kind, seg, heading(seg[0], seg[-1])))
    return steps


def _astar_detour(st: Step, mask: np.ndarray, origin: Point, res: float,
                  working_width: float,
                  region_rect: OrientedRect | None = None) -> list[Step] | None:
    """矩形侧移绕不过时的局部 A* 兜底（只在被挡的那一小片栅格里搜）。

    2026-12-15 实车地图复现：大块障碍会占满整条作业行，矩形侧移找不到
    p_in/p_out 两个自由切入点，导致 detoured_rows=0、kept_rows=6——现场看到
    的就是"规划不识别障碍，路径直接穿过去"。这里在原行两侧各开 8m 走廊，
    用 0.15m 粗栅格跑 8 邻域 A*，再用 0.05m 细栅格视线检查拉直，折线作为该行
    的 transit 输出（>2 点，_segment_spans 仍归为同一作业行）。

    只在被挡行上跑、栅格范围有界：实车地图 10 行全量含避障约 0.7s（与未绕行
    的 0.7s 同量级），不回退到原来的全局慢规划。
    """
    a = np.asarray(st.points[0], float)
    b = np.asarray(st.points[-1], float)
    h, w = mask.shape
    c0 = (a[0] - origin[0]) / res
    r0 = (a[1] - origin[1]) / res
    c1 = (b[0] - origin[0]) / res
    r1 = (b[1] - origin[1]) / res
    # A* 用 0.15m 粗栅格（可按 res 自动取整）；覆盖率仍由细栅格 _line_clear 校验，
    # 但搜索格数减少 9 倍——大障碍地图上规划耗时从 2s 级压回 0.3s 级。
    factor = max(1, int(round(0.15 / res)))
    margin_cells = int(math.ceil(max(8.0, working_width * 4.0) / res))
    xlo, xhi = max(0, int(math.floor(min(c0, c1))) - margin_cells), min(w - 1, int(math.ceil(max(c0, c1))) + margin_cells)
    ylo, yhi = max(0, int(math.floor(min(r0, r1))) - margin_cells), min(h - 1, int(math.ceil(max(r0, r1))) + margin_cells)
    xhi = xlo + ((xhi - xlo + 1) // factor) * factor - 1
    yhi = ylo + ((yhi - ylo + 1) // factor) * factor - 1
    if xhi <= xlo or yhi <= ylo:
        return None

    fine = mask[ylo:yhi + 1, xlo:xhi + 1]
    sub = fine.reshape(fine.shape[0] // factor, factor,
                       fine.shape[1] // factor, factor).max(axis=(1, 3))
    ch, cw = sub.shape
    # 框内约束：每个粗格中心是否落在区域框内（凸矩形，含边界）。A* 只允许在
    # 框内扩展、切入点也必须整块在框内，避免 8m 走廊把绕行折线甩出 App 框。
    if region_rect is not None:
        gcols = xlo + (np.arange(cw) + 0.5) * factor
        grows = ylo + (np.arange(ch) + 0.5) * factor
        gx = origin[0] + gcols[None, :] * res
        gy = origin[1] + grows[:, None] * res
        in_rect = np.asarray(region_rect.contains_mask(gx, gy))
        # 框外的粗格直接并入障碍掩码：A* 扩展、3x3 切入点、拉直视线三处共用一张
        # blocked 表，绕行折线（含其凸包直线段）因此整体留在框内。
        sub = sub | (~in_rect)
    # 粗格中心的世界坐标（返回时用）
    def world_of(col: int, row: int) -> np.ndarray:
        return np.array([origin[0] + (xlo + (col + 0.5) * factor) * res,
                         origin[1] + (ylo + (row + 0.5) * factor) * res])

    def nearest_free(col: int, row: int) -> tuple[int, int] | None:
        """端点附近找「周围也有余量」的自由格（粗格口径，半径 2m）。

        实车地图上端点常正好压在膨胀障碍边缘，最近自由格是孤岛（四邻全挡），
        从它出发 A* 必然失败。要求 3x3 邻域全空，才能找到连得出去的切入点。
        """
        lc, lr = int(round((col - xlo) / factor)), int(round((row - ylo) / factor))
        best = None
        best_d = None
        for dr in range(-20, 21):
            for dc in range(-20, 21):
                rr, cc = lr + dr, lc + dc
                if not (1 <= rr < ch - 1 and 1 <= cc < cw - 1):
                    continue
                if sub[rr - 1:rr + 2, cc - 1:cc + 2].any():
                    continue
                d = max(abs(dr), abs(dc))
                if best_d is None or d < best_d:
                    best_d, best = d, (cc, rr)
        return best

    start = nearest_free(c0, r0)
    goal = nearest_free(c1, r1)
    if start is None or goal is None:
        return None

    def key(cell):
        return cell[1] * cw + cell[0]

    sk, gk = key(start), key(goal)
    open_heap = [(0.0, sk)]
    g_score = {sk: 0.0}
    came: dict[int, int] = {}
    closed = set()
    neigh = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
             (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    max_expand = 40000
    expanded = 0
    while open_heap and expanded < max_expand:
        _, cur = heapq.heappop(open_heap)
        if cur == gk:
            break
        if cur in closed:
            continue
        closed.add(cur)
        expanded += 1
        cy, cx = cur // cw, cur % cw
        for dx, dy, cost in neigh:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < cw and 0 <= ny < ch) or sub[ny, nx]:
                continue
            # 斜穿两个障碍角会擦碰，禁止“切角”
            if dx and dy and (sub[cy, nx] or sub[ny, cx]):
                continue
            nk = ny * cw + nx
            if nk in closed:
                continue
            ng = g_score[cur] + cost
            if ng >= g_score.get(nk, math.inf):
                continue
            came[nk] = cur
            g_score[nk] = ng
            hcost = math.hypot(nx - goal[0], ny - goal[1])
            heapq.heappush(open_heap, (ng + hcost, nk))
    if gk not in came and gk != sk:
        return None

    chain = [gk]
    while chain[-1] != sk:
        prev = came.get(chain[-1])
        if prev is None:
            return None
        chain.append(prev)
    chain.reverse()
    raw = [world_of(k % cw, k // cw) for k in chain]

    # 端点严格对齐原行（段号/断点续作依赖首尾点不变）
    path = [a] + raw + [b]
    # 贪心拉直：只保留视线可通的拐点，减少执行层的转向次数
    simple = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not _line_clear(path[i], path[j], mask, origin, res):
            j -= 1
        simple.append(path[j])
        i = j
    if len(simple) < 3:
        return None
    pts = np.vstack(simple)
    heading = math.atan2(float(b[1] - a[1]), float(b[0] - a[0]))
    # 整条折线作为 transit：runner 逐点走、末点即下一行起点；>2 点不会
    # 被 _segment_spans 误判为换行，整行仍是一个作业段。
    return [Step('transit', pts, heading)]


def _detour_one_row(st: Step, mask: np.ndarray, origin: Point, res: float,
                    working_width: float,
                    reason_out: list[str] | None = None,
                    region_rect: OrientedRect | None = None) -> list[Step] | None:
    """先走矩形侧移快路径；失败时对这一行做有界局部 A*。

    两条路径都受 region_rect 约束：绕行折线的每个顶点必须落在 App 框内。
    """
    steps = _detour_one_row_rect(st, mask, origin, res, working_width, region_rect)
    if steps:
        return steps
    steps = _astar_detour(st, mask, origin, res, working_width, region_rect)
    if steps:
        return steps
    if reason_out is not None:
        reason_out.append('矩形侧移与局部A*均无通路')
    return None


def detect_blocked_rows(steps: Sequence[Step], block_mask: np.ndarray,
                        origin: Point, resolution: float) -> List[int]:
    """检测哪些 sweep 作业行穿过障碍，返回受影响的 step 索引。

    block_mask: bool[row, col]，True=不可走；origin=(x0,y0) 是格 (0,0) 世界坐标；
    resolution 米/格。row 沿世界 +y（与 GridView/Grid 一致，不翻转）。掩码全 False
    时返回空列表——第一步「机械全覆盖」路径不做任何改动。
    """
    if block_mask is None or not bool(np.any(block_mask)):
        return []
    blocked: List[int] = []
    for i, st in enumerate(steps):
        if st.kind != 'sweep':
            continue
        a, b = st.points[0], st.points[-1]
        if not _line_clear(a, b, block_mask, origin, resolution):
            blocked.append(i)
    return blocked


def adjust_blocked_rows(steps: List[Step], blocked_idx: Sequence[int],
                        block_mask: np.ndarray, origin: Point,
                        resolution: float, working_width: float,
                        region_rect: OrientedRect | None = None) -> tuple[List[Step], dict]:
    """只调整被障碍穿过的作业行，其余行不动。

    每条受影响的行尝试矩形侧边绕行：拆成 sweep前段 + transit绕行 + sweep后段，
    首尾点严格不变（前后衔接/断点续作不受影响）。绕不过去的行保留原样，由执行层
    runner 的 find_rejoin + Nav2 兜底——绝不输出穿障路径。

    Returns:
        (new_steps, stats)：stats 含 detoured_rows / kept_rows 供诊断。
    """
    stats = {'detoured_rows': 0, 'kept_rows': 0, 'detour_fail_rows': []}
    if block_mask is None or not bool(np.any(block_mask)):
        return list(steps), stats
    idx_set = set(int(i) for i in blocked_idx)
    out: List[Step] = []
    for i, st in enumerate(steps):
        if i not in idx_set or st.kind != 'sweep':
            out.append(st)
            continue
        reasons: list[str] = []
        detoured = _detour_one_row(st, block_mask, origin, resolution, working_width,
                                   reasons, region_rect)
        if detoured is None:
            out.append(st)
            stats['kept_rows'] += 1
            stats['detour_fail_rows'].append(f'step{i}: {"；".join(reasons) or "未知原因"}')
        else:
            out.extend(detoured)
            stats['detoured_rows'] += 1
    return out, stats


# ---------------------------------------------------------------- 主入口
def _segment_spans(steps: Sequence[Step]) -> List[Tuple[int, int]]:
    """把 steps 归成「作业行」段表：每段 = (首 step 索引, 末 step 索引) 闭区间。

    这是 App「确定开始」对话框 seg_from/seg_to 的编号口径：一条弓字作业行 = 一段，
    避障把它拆成 sweep→绕行transit→sweep 时三者仍归同一行，用户选「第 N 段」直观
    就是第 N 条作业线，不会随避障拆步漂移。

    归类规则：
      - sweep / lateral 属于当前行；
      - >2 点的 transit（避障绕行折线）属于当前行；
      - 2 点的 transit（换行；或 robot_xy 生成的初始进段）结束当前行。若当前还没
        开行，则是进段，不并入段表——与参考项目「进段只用于执行、不进段表」一致。
    """
    spans: List[Tuple[int, int]] = []
    start = end = None
    pending_lead = None
    for i, s in enumerate(steps):
        if s.kind in ('sweep', 'lateral'):
            if start is None:
                # 开行前若有一个 2 点 transit，是规划期生成的「当前位置→首行」进段，
                # 归到第 0 段：否则 seg_from=0 会跳过它，车斜插上线（参考项目：进段
                # 是第 0 段作业的一部分，不单独编号）。
                start = pending_lead if pending_lead is not None else i
                pending_lead = None
            end = i
        elif s.kind == 'transit' and len(s.points) > 2:
            # 绕行折线：跟在 sweep 后属于当前行；若整行都被障碍占满，首尾直行段
            # 被 trim 掉后会只剩这条 4 点折线——它本身就是完整作业行，也要单独成段，
            # 否则「总段数」会报 0（2026-12-15 PGM 复现）。
            if start is None:
                start = i
            end = i
        elif s.kind == 'transit':          # 2 点：换行 / 初始进段
            if start is not None:
                spans.append((start, end))
                start = end = None
            elif not spans:
                pending_lead = i            # 首个 transit = 初始进段
    if start is not None:
        spans.append((start, end))
    return spans


def segment_start_labels(plan) -> List[List[float]]:
    """App 段号标签 [[段号,x,y], ...]：每条作业行的**首点**。

    与 segment_spans / seg_from 同一口径：避障把一条行拆成 sweep→绕行→sweep 时仍
    只出一个标签；首个「当前位置→首行」进段 transit 不单独编号，标签落在首行起点。
    旧 CoveragePlanner 没有 segment_spans 时退化为按 sweep step 编号，保证回滚路径
    也有标签可画（2026-12-19 App「段开始」不显示根因：接口一直回 []）。
    """
    steps = list(getattr(plan, 'steps', None) or [])
    if not steps:
        return []
    spans = getattr(plan, 'segment_spans', None) or []
    labels: List[List[float]] = []

    def add(seg: int, step) -> None:
        pts = getattr(step, 'points', None)
        if pts is None or len(pts) == 0:
            return
        x, y = pts[0][0], pts[0][1]
        labels.append([int(seg), round(float(x), 4), round(float(y), 4)])

    if spans:
        last = len(steps) - 1
        for seg, (lo, hi) in enumerate(spans):
            chosen = None
            # 先找本段第一条真正的作业线；进段/绕行 transit 不算段首。
            for i in range(max(0, int(lo)), min(int(hi), last) + 1):
                if steps[i].kind in ('sweep', 'lateral') and len(steps[i].points):
                    chosen = steps[i]
                    break
            if chosen is None:
                i = max(0, min(int(lo), last))
                chosen = steps[i]
            add(seg, chosen)
    else:
        seg = 0
        for step in steps:
            if step.kind in ('sweep', 'lateral'):
                add(seg, step)
                seg += 1
    return labels


def seg_range_to_steps(plan, seg_from: int, seg_to: int = -1) -> Tuple[int, int]:
    """App 段号（作业行，0-based）→ CoverageRunner 的 step 索引闭区间。

    seg_to < 0 = 到末尾。plan 无 segment_spans（旧 CoveragePlanner）时退化为
    「段号即 step 索引」，保持回滚路径兼容。
    """
    last = len(plan.steps) - 1
    spans = getattr(plan, 'segment_spans', None) or []
    f, t = int(seg_from), int(seg_to)
    if not spans:
        i0 = max(0, min(f, last))
        i1 = last if t < 0 else max(i0, min(t, last))
        return i0, i1
    n = len(spans)
    a = max(0, min(f, n - 1))
    b = n - 1 if t < 0 else max(a, min(t, n - 1))
    return spans[a][0], spans[b][1]


def plan_variant(region_points: Sequence[Sequence[float]], variant: int = 0,
                 working_width: float = 1.55, overlap: float = 0.10,
                 edge_sweep: bool = False, robot_xy: Point | None = None,
                 edge_inset: float = 0.0,
                 block_mask: np.ndarray | None = None,
                 map_origin: Point = (0.0, 0.0), map_resolution: float = 0.05,
                 avoid_obstacles: bool = False,
                 robot_width: float = 1.0) -> Plan:
    """区域 + variant → 覆盖 Plan（纯几何，毫秒级）。

    Args:
        region_points: 世界坐标 4 顶点（任意点序）。
        variant: 0~23；本次 8~23 降级到 v%8 弓字（stats 标注 degraded_from）。
        working_width: 有效清扫宽度 m（磨盘直径量级）。
        overlap: 相邻行重叠比例（行距 = working_width·(1-overlap)）。
        edge_sweep: 贴边补扫——弓字首行贴框、末行落框（行距不够也在对侧框边），
            全程一条弓字，不追加独立的四边补扫环。
        robot_xy: 机器人位置，用于生成进入首行的 transit 段（None 则不生成）。
        edge_inset: 额外的区域边界内缩 m（>0 时磨盘中心再往里收）。
        block_mask/map_origin/map_resolution: 障碍掩码（第二步用，avoid_obstacles=True 才生效）。
        avoid_obstacles: False=第一步纯几何；True=启用 detect/adjust 局部矩形绕行。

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

    # 贴边补扫并入弓字本身（_build_rows_local 的 edge_sweep）：首行贴框、末行落框，
    # 不再追加独立的四边补扫环——用户 2026-12-15 明确"贴边不是横扫完再两边竖向补扫"。
    rows = _build_rows_local(rect, corner, horizontal, working_width, overlap,
                             edge_inset, edge_sweep)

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

    # 作业行 + 行间连接。runner 对 transit 逐点走折线，末点严格等于下一 sweep 起点。
    for i, (w0, w1) in enumerate(world_rows):
        if i > 0:
            prev_end = world_rows[i - 1][1]
            conn = np.vstack([prev_end, w0])
            if float(np.linalg.norm(w1 - prev_end)) > 1e-4:
                steps.append(Step('transit', conn, _heading(prev_end, w0)))
        steps.append(Step('sweep', np.vstack([w0, w1]), _heading(w0, w1)))

    # 第二步：只改受障碍影响的行。
    avoid_stats: dict = {}
    if avoid_obstacles and block_mask is not None and bool(np.any(block_mask)):
        blocked = detect_blocked_rows(steps, block_mask, map_origin, map_resolution)
        if blocked:
            # region_rect 约束绕行折线顶点全部落在 App 框内，禁止侧移/A* 走廊
            # 把作业路径甩出框选区（用户 2026-12-15「避障限定在框里面」）。
            steps, avoid_stats = adjust_blocked_rows(
                steps, blocked, block_mask, map_origin, map_resolution,
                working_width, region_rect=rect)

    # 统计
    # 作业行段表先算：避障可能把整行拆成 4 点绕行 transit 而没有 2 点 sweep
    # （障碍占满整行时 trim_start/trim_end 会吃掉首尾直行段），此时 sweep_steps
    # 为空但作业行仍然存在，不能拿它当"有没有路径"的判据（2026-12-15 PGM 复现：
    # all rows detoured → sweep_steps=[] → 原代码 IndexError，cmd_plan 直接失败）。
    spans = _segment_spans(steps)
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
        'sweep_rows': len(spans) if not sweep_steps else len(sweep_steps),
        'sweep_length_m': round(sweep_len, 2),
        # 端点到框边后 sweep_len 含两端伸出框外的半宽，直接乘 working_width 会
        # 虚高（实测比率 1.16）；clamp 到区域面积，覆盖率不会超过 100%。
        'coverage_m2': round(min(sweep_len * working_width, au * av), 2),
        'region_area_m2': round(au * av, 2),
        'spacing_m': round(working_width * (1.0 - overlap), 3),
        'steps': len(steps),
    }
    if avoid_stats:
        stats['detoured_rows'] = avoid_stats.get('detoured_rows', 0)
        stats['kept_rows'] = avoid_stats.get('kept_rows', 0)
        stats['detour_fail_rows'] = avoid_stats.get('detour_fail_rows', [])
    if eff != v:
        stats['degraded_from'] = v
        stats['degraded_reason'] = '本次仅实现 variant 0~7 弓字，其余降级到同起点角弓字'

    # 首尾角点优先取真正的作业行端点；整行被绕行折线取代（无 sweep step）时
    # 退到 steps 的首尾，保证 cmd_plan 不会因为 Detail 全绕行而抛 IndexError。
    endpoints = sweep_steps or steps
    if not endpoints:
        raise ValueError(f'路径生成失败 (variant={v})：既无作业行也无绕行段')
    first = endpoints[0].points[0]
    last = endpoints[-1].points[-1]
    plan = Plan(steps=steps, angle_deg=float(v),
                start_corner=(float(first[0]), float(first[1])),
                end_corner=(float(last[0]), float(last[1])),
                stats=stats)
    # 作业行段表（App seg_from/seg_to 的编号口径），动态属性保持对旧 Plan 兼容。
    plan.segment_spans = spans
    stats['segment_count'] = len(spans)
    return plan
