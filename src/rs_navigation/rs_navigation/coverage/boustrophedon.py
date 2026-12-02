"""弓字形（Boustrophedon）全覆盖路径规划 —— 纯 numpy，无 ROS 依赖，可单测。

流程
  1. OccupancyGrid → 规划栅格（plan_resolution 降采样，任一子格非 free 即不可走）
  2. 腐蚀出两张可行域：drive（直线行驶，车体半宽+余量）、turn（原地旋转，外接圆半径+余量）
     只保留与机器人连通的区域
  3. 清扫方向：sweep_angle 指定，或自动搜索使行段数（=行末转弯数）最少的角度
  4. 在清扫坐标系中做 boustrophedon 单元分解（扫描线区间连通性变化处切分）
  5. 每个单元内按清扫宽度自适应行距（行数 = ceil(宽/最大行距)+1，均分，行距 ≤ 设定值）
  6. 行末直角转弯：停 → 原地转 90° → 直行一个行距 → 原地转 90°；
     转弯点必须落在 turn 可行域内，否则该处改为平滑转移（transit）
  7. 单元排序：从离机器人最近的区域角点开始，贪心选下一单元入口，最远角点所在单元最后
  8. 单元间、起点到首行：A* + 拉直（平滑转移，不要求直角）
"""
import heapq
import math
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from .region_geom import OrientedRect, as_oriented_rect


@dataclass
class Params:
    clean_width: float = 0.50        # 清扫宽度 m（刷盘/吸扒有效宽度）
    overlap: float = 0.10            # 相邻行重叠比例
    adaptive_spacing: bool = True    # True：单元内均分行距（≤ 最大行距）；False：固定行距
    sweep_angle: float = float('nan')  # 清扫方向（度，map 系）；NaN = 自动
    angle_step: float = 5.0          # 自动搜索角度步长（度）
    # 车体轮廓（base_footprint 系，x 向前），与 Nav2 footprint 一致；旋转中心 = 驱动轮轴中点
    footprint: tuple = (0.10, 0.195, 0.10, -0.195, -0.32, -0.195, -0.32, 0.195)
    drive_margin: float = 0.15       # 直行：中心线离障碍 = 车体半宽 + drive_margin
    turn_margin: float = 0.12        # 原地旋转：旋转点离障碍 = 旋转外接圆半径 + turn_margin
    start_clearance: float = 0.9     # 起点离障碍最小距离 m：首行起点不贴墙/不进角落
    drive_clearance: float = -1.0    # >0 时覆盖自动值
    turn_clearance: float = -1.0     # >0 时覆盖自动值
    plan_resolution: float = 0.10    # 规划栅格 m
    min_row_length: float = 0.30     # 短于此长度的行段不单独清扫
    occupied_threshold: int = 50     # OccupancyGrid ≥ 此值为障碍
    unknown_is_free: bool = False

    def clearances(self):
        fp = np.asarray(self.footprint, float).reshape(-1, 2)
        half_w = float(np.abs(fp[:, 1]).max())
        r_rot = float(np.hypot(fp[:, 0], fp[:, 1]).max())
        drive = self.drive_clearance if self.drive_clearance > 0 else half_w + self.drive_margin
        turn = self.turn_clearance if self.turn_clearance > 0 else r_rot + self.turn_margin
        return drive, max(turn, drive)

    @property
    def max_spacing(self):
        return max(0.05, self.clean_width * (1.0 - self.overlap))


@dataclass
class Step:
    kind: str                         # transit | turn | sweep | lateral
    points: np.ndarray                # (N, 2) map 系
    heading: float = 0.0              # turn：目标绝对航向；其他：段末航向
    cell: int = -1


@dataclass
class Plan:
    steps: List[Step]
    angle_deg: float
    start_corner: Tuple[float, float]
    end_corner: Tuple[float, float]
    stats: dict = field(default_factory=dict)


# ----------------------------------------------------------------------------- grid utils
class Grid:
    """mask[iy, ix]，iy 向 +y。origin = 格 (0,0) 左下角世界坐标。"""

    def __init__(self, mask, res, origin):
        self.mask, self.res, self.origin = mask, float(res), np.asarray(origin, float)

    @property
    def shape(self):
        return self.mask.shape

    def to_world(self, ix, iy):
        return self.origin + (np.stack([ix, iy], -1) + 0.5) * self.res

    def to_cell(self, xy):
        c = np.floor((np.asarray(xy, float) - self.origin) / self.res).astype(int)
        return c[..., 0], c[..., 1]

    def inside(self, ix, iy):
        h, w = self.mask.shape
        return (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)


def grid_from_occupancy(data, width, height, resolution, origin_xy, p: Params, clearances=(0.0, 0.0)):
    """返回 (free, drive, turn) 三张规划栅格。腐蚀在地图原始分辨率上做（距离精确到半格），
    再降采样到 plan_resolution（子格全部满足才算满足）。"""
    d = np.asarray(data, dtype=np.int16).reshape(height, width)
    free = (d >= 0) & (d < p.occupied_threshold)
    if p.unknown_is_free:
        free |= d < 0
    f = max(1, int(round(p.plan_resolution / resolution)))
    h2, w2 = height // f, width // f

    def down(m):
        return m[:h2 * f, :w2 * f].reshape(h2, f, w2, f).all(axis=(1, 3))
    out = [down(free)]
    for c in clearances:
        r = int(math.ceil((c + 0.5 * resolution) / resolution - 1e-9)) if c > 0 else 0
        out.append(down(erode(free, r)))
    return [Grid(m, resolution * f, origin_xy) for m in out]


def erode(mask, radius_cells):
    if radius_cells <= 0:
        return mask.copy()
    r = int(radius_cells)
    h, w = mask.shape
    pad = np.pad(mask, r, constant_values=False)
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out &= pad[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def component(mask, seed):
    h, w = mask.shape
    out = np.zeros_like(mask)
    sx, sy = seed
    if not (0 <= sx < w and 0 <= sy < h) or not mask[sy, sx]:
        return out
    q = deque([(sx, sy)])
    out[sy, sx] = True
    while q:
        x, y = q.popleft()
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < w and 0 <= ny < h and mask[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                q.append((nx, ny))
    return out


def nearest_true(mask, ix, iy):
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    k = np.argmin((xs - ix) ** 2 + (ys - iy) ** 2)
    return int(xs[k]), int(ys[k])


def rot(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def runs(row):
    """一行布尔值中的 True 连续区间 [(i0, i1)]（含端点）。"""
    if not row.any():
        return []
    d = np.diff(np.r_[0, row.astype(np.int8), 0])
    starts, ends = np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1
    return list(zip(starts.tolist(), ends.tolist()))


class SweepFrame:
    """清扫坐标系：u 沿行方向，v 垂直于行。栅格 sm[j, i]。"""

    def __init__(self, world: Grid, theta, masks):
        self.theta, self.res = theta, world.res
        self.R = rot(theta)
        ys, xs = np.nonzero(masks[0])
        pts = world.to_world(xs, ys) @ self.R              # world → sweep: p' = R^T p
        lo, hi = pts.min(0) - world.res, pts.max(0) + world.res
        self.origin = lo
        nu, nv = np.ceil((hi - lo) / world.res).astype(int) + 1
        ii, jj = np.meshgrid(np.arange(nu), np.arange(nv))
        uv = lo + (np.stack([ii, jj], -1) + 0.5) * world.res
        xy = uv @ self.R.T
        cx, cy = world.to_cell(xy)
        ok = world.inside(cx, cy)
        cx, cy = np.clip(cx, 0, world.shape[1] - 1), np.clip(cy, 0, world.shape[0] - 1)
        self.masks = [ok & m[cy, cx] for m in masks]

    def to_world(self, i, j):
        uv = self.origin + (np.array([i, j], float) + 0.5) * self.res
        return uv @ self.R.T


# ----------------------------------------------------------------------------- decomposition
def decompose(mask, min_len_cells):
    cells, prev = [], []
    for j in range(mask.shape[0]):
        cur = [(a, b) for a, b in runs(mask[j]) if b - a + 1 >= min_len_cells]
        ovs = [[k for k, (p0, p1, _) in enumerate(prev) if p0 <= b and a <= p1] for a, b in cur]
        cnt = [0] * len(prev)
        for ov in ovs:
            for k in ov:
                cnt[k] += 1
        nxt = []
        for (a, b), ov in zip(cur, ovs):
            if len(ov) == 1 and cnt[ov[0]] == 1:
                cid = prev[ov[0]][2]
            else:
                cid = len(cells)
                cells.append({})
            cells[cid][j] = (a, b)
            nxt.append((a, b, cid))
        prev = nxt
    return [c for c in cells if c]


def row_lines(cell, res, p: Params):
    js = sorted(cell)
    j0, j1 = js[0], js[-1]
    ext = (j1 - j0) * res
    if ext < 1e-6:
        return [j0]
    n = int(math.ceil(ext / p.max_spacing - 1e-9)) + 1
    if p.adaptive_spacing:
        lines = np.round(np.linspace(j0, j1, n)).astype(int).tolist()
    else:
        step = p.max_spacing / res
        lines = np.round(np.arange(j0, j1 + 1e-9, step)).astype(int).tolist()
        if lines[-1] != j1:
            lines.append(j1)
    return sorted(set(lines))


def cell_route(cell, lines, asc, d0, turn, drive, min_len):
    """返回 (segs, links)。segs: [j, s, e, d]；links[k]: ('turn', i) | ('transit', None)。
    行端点（起点、终点、直角转弯点）全部落在旋转安全区 turn 内：车体可在该点原地旋转而不碰撞
    （非对称车体：车尾外伸 0.32 m，靠墙停车时只按车宽留余量会撞尾）。"""
    L = lines if asc else lines[::-1]
    rows = []
    for j in L:
        a, b = cell[j]
        t = np.flatnonzero(turn[j, a:b + 1])
        if len(t) == 0:
            continue                                   # 整行都不能原地旋转：并入相邻行覆盖
        ta, tb = a + int(t[0]), a + int(t[-1])
        if tb - ta + 1 < min_len:
            continue
        rows.append((j, ta, tb))
    segs, d = [], d0
    for j, ta, tb in rows:
        segs.append([j, ta, tb, d] if d > 0 else [j, tb, ta, d])
        d = -d
    links = []
    for k in range(len(segs) - 1):
        j, s, e, d = segs[k]
        j2, s2, e2, _ = segs[k + 1]
        lo_i, hi_i = max(min(s, e), min(s2, e2)), min(max(s, e), max(s2, e2))
        lo_j, hi_j = sorted((j, j2))
        found = None
        if lo_i <= hi_i:
            for c in (range(hi_i, lo_i - 1, -1) if d > 0 else range(lo_i, hi_i + 1)):
                if turn[j, c] and turn[j2, c] and drive[lo_j:hi_j + 1, c].all():
                    found = c
                    break
        if found is not None:
            segs[k][2] = found
            segs[k + 1][1] = found
            links.append(('turn', found))
        else:
            links.append(('transit', None))
    return segs, links


# ----------------------------------------------------------------------------- A*
def astar(mask, start, goal):
    h, w = mask.shape
    sx, sy = start
    gx, gy = goal
    if not (mask[sy, sx] and mask[gy, gx]):
        return None
    idx = lambda x, y: y * w + x  # noqa: E731
    g = {idx(sx, sy): 0.0}
    parent = {}
    pq = [(0.0, sx, sy)]
    nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
          (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    closed = set()
    while pq:
        _, x, y = heapq.heappop(pq)
        k = idx(x, y)
        if k in closed:
            continue
        closed.add(k)
        if (x, y) == (gx, gy):
            path = [(x, y)]
            while k in parent:
                k = parent[k]
                path.append((k % w, k // w))
            return path[::-1]
        for dx, dy, c in nb:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or not mask[ny, nx]:
                continue
            if dx and dy and not (mask[y, nx] and mask[ny, x]):
                continue
            nk = idx(nx, ny)
            ng = g[k] + c
            if ng < g.get(nk, 1e18):
                g[nk] = ng
                parent[nk] = k
                heapq.heappush(pq, (ng + math.hypot(gx - nx, gy - ny), nx, ny))
    return None


def line_free(mask, a, b):
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    xs = np.round(np.linspace(a[0], b[0], n)).astype(int)
    ys = np.round(np.linspace(a[1], b[1], n)).astype(int)
    return bool(mask[ys, xs].all())


def shortcut(mask, cells):
    out, i = [cells[0]], 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_free(mask, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


# ----------------------------------------------------------------------------- planner
class CoveragePlanner:
    def __init__(self, params: Params):
        self.p = params

    def _frame(self, world, drive, turn, theta):
        return SweepFrame(world, theta, [drive, turn])

    def _turn_count(self, sf):
        m = sf.masks[0]
        step = max(1, int(round(self.p.max_spacing / sf.res)))
        min_len = max(1, int(round(self.p.min_row_length / sf.res)))
        return sum(sum(1 for a, b in runs(m[j]) if b - a + 1 >= min_len) for j in range(0, m.shape[0], step))

    def choose_angle(self, world, drive, turn, oriented_rect=None):
        """清扫角度：显式 sweep_angle > 矩形自身朝向（u/v 轴二选一，转弯更少的那个）> 全角度自动搜索。

        oriented_rect 非 None 时（App 传了带朝向的矩形区域），默认贴着矩形的边清扫——
        这样行与矩形边平行，不会斜穿旋转后的区域边界（对齐 robot_actions/coverage_geom.py
        的设计原则：_region_axes 保证牛耕路径的行与区域自身边平行）。
        """
        if not math.isnan(self.p.sweep_angle):
            return math.radians(self.p.sweep_angle)
        if oriented_rect is not None:
            ang_u = oriented_rect.angle_rad
            ang_v = ang_u + math.pi / 2.0
            c_u = self._turn_count(self._frame(world, drive, turn, ang_u))
            c_v = self._turn_count(self._frame(world, drive, turn, ang_v))
            return ang_u if c_u <= c_v else ang_v
        best = None
        for deg in np.arange(0.0, 180.0, self.p.angle_step):
            c = self._turn_count(self._frame(world, drive, turn, math.radians(deg)))
            pen = c + 1e-3 * min(deg % 90, 90 - deg % 90)          # 平局时偏向与地图轴对齐
            if best is None or pen < best[0]:
                best = (pen, deg)
        return math.radians(best[1])

    def plan(self, occ_data, width, height, resolution, origin_xy, robot_xy,
             region=None, start_xy=None) -> Plan:
        """region: 清扫区域，只清扫区域内（区域边即清扫边界，行可走到边上）。支持两种格式：
             - 旧式 (x0, y0, x1, y1)：世界坐标轴对齐矩形（向后兼容，行为不变）；
             - 4 个顶点 [(x0,y0),(x1,y1),(x2,y2),(x3,y3)]：带朝向的矩形（App 框选后
               直接传顶点，顺序要求相邻点依次排列，顺时针或逆时针均可）。两种格式统一
               转换为 OrientedRect（见 region_geom.py），裁剪与清扫角度选择都在矩形
               自身的局部坐标系里做，不要求区域与世界坐标轴对齐。
           start_xy: 清扫起点参考（默认机器人位置），起点取离它最近的区域角点。"""
        p = self.p
        dc, tc = p.clearances()
        sc = max(p.start_clearance, tc)
        world, drive_g, turn_g, start_g = grid_from_occupancy(occ_data, width, height, resolution, origin_xy, p,
                                                              (dc, tc, sc))
        r = world.res
        drive, turn, startm = drive_g.mask, turn_g.mask, start_g.mask
        oriented_rect = None
        if region is not None:
            oriented_rect = as_oriented_rect(region)
            h_, w_ = world.shape
            cx = world.origin[0] + (np.arange(w_) + 0.5) * r
            cy = world.origin[1] + (np.arange(h_) + 0.5) * r
            cxx, cyy = np.meshgrid(cx, cy)
            rect = oriented_rect.contains_mask(cxx, cyy)
            if not (rect & drive).any():
                raise RuntimeError('selected region has no drivable area')
            drive &= rect
            turn &= rect
            startm &= rect
        ref = np.asarray(start_xy if start_xy is not None else robot_xy, float)
        rx, ry = world.to_cell(ref)
        seed = nearest_true(drive, int(rx), int(ry))
        if seed is None:
            raise RuntimeError('no drivable area after clearance erosion')
        drive = component(drive, seed)
        turn &= drive
        startm &= drive
        if not startm.any():
            startm = turn.copy()
        theta = self.choose_angle(world, drive, turn, oriented_rect)
        sf = SweepFrame(world, theta, [drive, turn, startm])
        sdrive, sturn, sstart = sf.masks
        min_len = max(1, int(round(p.min_row_length / r)))
        cells = decompose(sdrive, min_len)

        # 区域角点（清扫坐标系四个对角方向的极值点）
        jj, ii = np.nonzero(sstart if sstart.any() else sdrive)   # 起/终点角落取自起点安全区：离墙 ≥ start_clearance
        corners = []
        for du, dv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            k = int(np.argmax(du * ii + dv * jj))
            corners.append(sf.to_world(ii[k], jj[k]))
        robot = np.asarray(robot_xy, float)
        S = min(corners, key=lambda c: np.linalg.norm(c - ref))
        E = max(corners, key=lambda c: np.linalg.norm(c - S))

        # 每个单元 4 种走法
        routes = []
        for c in cells:
            lines = row_lines(c, r, p)
            opts = []
            for asc in (True, False):
                for d0 in (1, -1):
                    segs, links = cell_route(c, lines, asc, d0, sturn, sdrive, min_len)
                    if not segs:
                        continue
                    entry = sf.to_world(segs[0][1], segs[0][0])
                    exit_ = sf.to_world(segs[-1][2], segs[-1][0])
                    opts.append((segs, links, entry, exit_))
            if opts:
                routes.append(opts)
        cells = [None] * len(routes)

        # 单元排序：贪心；距最远角点最近的单元放最后
        remaining = set(range(len(cells)))
        last = min(remaining, key=lambda c: min(np.linalg.norm(o[3] - E) for o in routes[c])) if len(cells) > 1 else None
        order, pos = [], S
        while remaining:
            cand = [c for c in remaining if c != last] or [last]
            best = min(((np.linalg.norm(o[2] - pos), c, k) for c in cand for k, o in enumerate(routes[c])),
                       key=lambda t: t[0])
            _, c, k = best
            if c == last:            # 最后一个单元：在入口代价相近时优先让出口靠近 E
                k = min(range(len(routes[c])), key=lambda q: np.linalg.norm(routes[c][q][2] - pos) * 0.5
                        + np.linalg.norm(routes[c][q][3] - E))
            order.append((c, k))
            remaining.discard(c)
            pos = routes[c][k][3]

        # 首段不从墙角开始：首个单元里第一条“有起点安全点”的行作为首行，起点取该行上第一个安全点；
        # 之前的贴墙行放到本单元最后（由最后一行反向补扫），避免机器人在墙角起步/原地旋转
        start_xy = None
        if order:
            c0, k0 = order[0]
            segs0, links0, _, ex0 = routes[c0][k0]
            segs0 = [list(s_) for s_ in segs0]
            hit = None
            for q, (j, s, e, d) in enumerate(segs0):
                for i_ in range(s, e + d, d):
                    if sstart[j, i_]:
                        hit = (q, i_)
                        break
                if hit:
                    break
            if hit:
                q, i_ = hit
                j, s, e, d = segs0[q]
                if q == 0 and (e - i_) * d >= min_len:
                    segs0[0][1] = i_                      # 首行内移起点
                elif q > 0:
                    segs0 = segs0[q:] + segs0[:q][::-1]   # 从安全行开始，贴墙行最后补扫
                    links0 = (links0[q:] + [('transit', None)] * q)[:len(segs0) - 1]
                routes[c0][k0] = (segs0, links0, sf.to_world(segs0[0][1], segs0[0][0]),
                                  sf.to_world(segs0[-1][2], segs0[-1][0]))
            ent = routes[c0][k0][2]
            ex, ey = world.to_cell(ent)
            if not (world.inside(ex, ey) and startm[ey, ex]):
                qn = nearest_true(startm, int(ex), int(ey))
                start_xy = world.to_world(*qn) if qn else None

        steps: List[Step] = []

        def heading(a, b):
            return math.atan2(b[1] - a[1], b[0] - a[0])

        def add_transit(a_xy, b_xy, cell=-1):
            # 优先在旋转安全区内走：转移路径的拐点处控制器会原地转向，车尾外伸需要旋转余量
            path, mask = None, None
            for m_ in (turn, drive):
                ca = nearest_true(m_, *map(int, world.to_cell(a_xy)))
                cb = nearest_true(m_, *map(int, world.to_cell(b_xy)))
                if ca and cb:
                    path = astar(m_, ca, cb)
                    if path is not None:
                        mask = m_
                        break
            if path is None:
                raise RuntimeError(f'no transit path {a_xy} -> {b_xy}')
            path = shortcut(mask, path)
            pts = [np.asarray(a_xy)] + [world.to_world(x, y) for x, y in path[1:-1]] + [np.asarray(b_xy)]
            pts = np.array(pts)
            if len(pts) >= 2 and np.linalg.norm(pts[-1] - pts[0]) > 1e-3:
                steps.append(Step('transit', pts, heading(pts[-2], pts[-1]), cell))

        def add_line(kind, a, b, cell):
            if np.linalg.norm(b - a) < 1e-3:
                return
            h = heading(a, b)
            steps.append(Step('turn', np.array([a]), h, cell))
            steps.append(Step(kind, np.array([a, b]), h, cell))

        pos = robot
        if start_xy is not None:
            add_transit(pos, start_xy)
            pos = start_xy
        for c, k in order:
            segs, links, entry, _ = routes[c][k]
            add_transit(pos, entry, c)
            for q, (j, s, e, d) in enumerate(segs):
                a, b = sf.to_world(s, j), sf.to_world(e, j)
                add_line('sweep', a, b, c)
                if q < len(links):
                    kind, it = links[q]
                    j2, s2 = segs[q + 1][0], segs[q + 1][1]
                    if kind == 'turn':
                        add_line('lateral', sf.to_world(it, j), sf.to_world(it, j2), c)
                    else:
                        add_transit(b, sf.to_world(s2, j2), c)
            pos = sf.to_world(segs[-1][2], segs[-1][0])

        sweep_len = sum(np.linalg.norm(s.points[-1] - s.points[0]) for s in steps if s.kind == 'sweep')
        other = sum(float(np.linalg.norm(np.diff(s.points, axis=0), axis=1).sum())
                    for s in steps if s.kind in ('transit', 'lateral'))
        stats = dict(drive_clearance=round(dc, 3), turn_clearance=round(tc, 3), cells=len(cells), rows=sum(1 for s in steps if s.kind == 'sweep'),
                     right_turns=sum(1 for l_ in (routes[c][k][1] for c, k in order) for t in l_ if t[0] == 'turn') * 2,
                     sweep_length=round(float(sweep_len), 1), transit_length=round(other, 1),
                     covered_area=round(float(sweep_len) * p.clean_width, 1),
                     free_area=round(float(world.mask.sum()) * r * r, 1),
                     angle_deg=round(math.degrees(theta) % 180, 1), max_spacing=round(p.max_spacing, 3))
        first = next((s_.points[0] for s_ in steps if s_.kind == 'sweep'), S)
        return Plan(steps, math.degrees(theta), tuple(first), tuple(E), stats)
