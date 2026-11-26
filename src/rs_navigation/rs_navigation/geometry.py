"""栅格几何工具（纯 numpy）：代价地图视线检查、路径拉直、行上回归点搜索。"""
import numpy as np


class GridView:
    """OccupancyGrid 的只读视图。lethal: 代价 >= lethal 视为不可通行；unknown_ok: -1 是否可通行。"""

    def __init__(self, data, width, height, resolution, origin_xy, lethal=90, unknown_ok=False):
        self.d = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.w, self.h, self.res = width, height, float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.blocked = (self.d >= lethal) | ((self.d < 0) & (not unknown_ok))

    @classmethod
    def from_msg(cls, msg, lethal=90, unknown_ok=False):
        i = msg.info
        return cls(msg.data, i.width, i.height, i.resolution, (i.origin.position.x, i.origin.position.y),
                   lethal, unknown_ok)

    def cell(self, p):
        return int((p[0] - self.ox) / self.res), int((p[1] - self.oy) / self.res)

    def free(self, p):
        ix, iy = self.cell(p)
        return 0 <= ix < self.w and 0 <= iy < self.h and not self.blocked[iy, ix]

    def segment_free(self, a, b, step=None):
        a, b = np.asarray(a, float), np.asarray(b, float)
        step = step or self.res * 0.5
        n = max(2, int(np.linalg.norm(b - a) / step) + 1)
        return all(self.free(a + (b - a) * t) for t in np.linspace(0.0, 1.0, n))


def simplify_path(points, grid: GridView = None, min_seg=0.3):
    """把稠密路径拉直成尽量少的直线段：贪心取最远的“视线可达”点。无 grid 时只做共线压缩。"""
    pts = np.asarray(points, float)
    if len(pts) <= 2:
        return pts
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            if grid is None or grid.segment_free(pts[i], pts[j]):
                if grid is not None or _collinear(pts[i:j + 1]):
                    break
            j -= 1
        out.append(pts[j])
        i = j
    out = np.array(out)
    keep = [0]                       # 去掉过短的中间段
    for k in range(1, len(out) - 1):
        if np.linalg.norm(out[k] - out[keep[-1]]) >= min_seg:
            keep.append(k)
    keep.append(len(out) - 1)
    return out[keep]


def _collinear(seg, tol=0.02):
    a, b = seg[0], seg[-1]
    d = b - a
    L = np.linalg.norm(d)
    if L < 1e-9:
        return True
    n = np.array([-d[1], d[0]]) / L
    return np.abs((seg - a) @ n).max() < tol


def find_rejoin(a, b, robot_xy, grid: GridView, clear_after=0.8, start_offset=0.3, step=0.05):
    """沿 a→b 从机器人投影点之后找：先遇到被挡区域，再连续 clear_after 米空闲 → 返回该点。
    整行都空闲（例如是动态障碍已离开）→ 返回终点；被挡后到终点都没空闲 → None。"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-3:
        return None
    d = (b - a) / L
    s0 = float(np.clip((np.asarray(robot_xy, float) - a) @ d, 0.0, L)) if robot_xy is not None else 0.0
    seen, run = False, 0.0
    for s in np.arange(s0 + start_offset, L + 1e-9, step):
        p = a + d * s
        if not grid.free(p):
            seen, run = True, 0.0
        elif seen:
            run += step
            if run >= clear_after:
                return p
    return None if seen else b
