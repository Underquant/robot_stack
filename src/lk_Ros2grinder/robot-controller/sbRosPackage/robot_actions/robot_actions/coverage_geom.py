#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# 本文件由 segment_planner.py 拆出（2026-09-13）：覆盖路径的几何辅助。
# 原为模块级私有函数, 被 SegmentPlanner 调用; 逐行原样搬出, 逻辑未改:
#   _region_corners(原 _bbox_corners) / _quad_for_s_rote / _s_rote_world /
#   _gen_edge_sweep / _polygon_mask
# variant 0~23 的语义说明见 segment_planner.py 顶部注释。
import math
import numpy as np
from .plan_geometry import world_to_px


def _unit(dx, dy, fallback=(1.0, 0.0)):
    """向量 → 单位向量; 长度退化(≈0)时取 fallback"""
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return fallback
    return (dx / n, dy / n)


def _region_axes(points):
    """区域自身坐标轴 (u, v): u 沿首边 p0→p1, v 与 u 正交且指向 p2 一侧

    与 App 端区域编辑器同一约定(矩形旋转后这两个轴跟着一起转), 因此覆盖路径的行
    与区域的边保持平行。轴对齐矩形(含全图模式的空闲栅格包围盒)得到 u=(1,0)、
    v=(0,1), 与直接用世界坐标轴完全等价。
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) < 3:
        return (1.0, 0.0), (0.0, 1.0)
    p0, p1 = pts[0], pts[1]
    ux, uy = _unit(p1[0] - p0[0], p1[1] - p0[1])
    p2 = pts[2]
    vx, vy = -uy, ux
    if (p2[0] - p0[0]) * vx + (p2[1] - p0[1]) * vy < 0:
        vx, vy = -vx, -vy
    return (ux, uy), (vx, vy)


def _quad_axes(c4):
    """四角 [左下, 右下, 右上, 左上] → 自身坐标轴 (u, v) 单位向量"""
    cl, cr, _, tl = c4
    u = _unit(cr[0] - cl[0], cr[1] - cl[1])
    v = _unit(tl[0] - cl[0], tl[1] - cl[1])
    return u, v


def _region_corners(points):
    """区域多边形 → **区域自身坐标系**下的四角, 顺序固定 [左下, 右下, 右上, 左上]

    包围盒是"顺着区域自己的边"取的(见 _region_axes), 不是世界坐标轴对齐:
    矩形区域旋转后照样得到紧贴它的四角, 牛耕路径的行因此与矩形边平行, 不会斜穿区域。
    统一按包围盒生成还规避了 s_rote 只接受 4 顶点、且结果依赖传入顶点顺序的问题;
    轴对齐矩形(全图模式)结果与旧的世界轴包围盒逐位相同。
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    u, v = _region_axes(pts)
    p0 = pts[0]

    def proj(x, y):
        dx, dy = x - p0[0], y - p0[1]
        return dx * u[0] + dy * u[1], dx * v[0] + dy * v[1]

    # p0 在自身坐标系里就是原点, 因此以 0 起算
    a_min = a_max = b_min = b_max = 0.0
    for x, y in pts[1:]:
        a, b = proj(x, y)
        a_min, a_max = min(a_min, a), max(a_max, a)
        b_min, b_max = min(b_min, b), max(b_max, b)

    def world(a, b):
        return (p0[0] + a * u[0] + b * v[0], p0[1] + a * u[1] + b * v[1])

    return [world(a_min, b_min), world(a_max, b_min),
            world(a_max, b_max), world(a_min, b_max)]


def _pad_quad(c4, pad, corner=0):
    """四角沿自身两条边各向外平移 pad, 再把起点角旋到 index 0

    pad 取负即向**内**平移(贴边补扫用)。spiral 的外扩与 edge_sweep 的内缩共用它,
    保证两条路径都在区域自身坐标系里偏移, 旋转区域不会偏错方向。
    """
    u, v = _quad_axes(c4)
    cl, cr, tr, tl = c4
    pad_uu = (pad * u[0], pad * u[1])
    pad_vv = (pad * v[0], pad * v[1])
    padded = [
        (cl[0] - pad_uu[0] - pad_vv[0], cl[1] - pad_uu[1] - pad_vv[1]),
        (cr[0] + pad_uu[0] - pad_vv[0], cr[1] + pad_uu[1] - pad_vv[1]),
        (tr[0] + pad_uu[0] + pad_vv[0], tr[1] + pad_uu[1] + pad_vv[1]),
        (tl[0] - pad_uu[0] + pad_vv[0], tl[1] - pad_uu[1] + pad_vv[1]),
    ]
    return [padded[(corner + k) % 4] for k in range(4)]


def _quad_for_s_rote(c4, corner, horizontal):
    """重排包围盒四角: 使 s_rote 的起点(= p1, 实测) 为目标起点角,
    且基线边 p0→p1 为扫描方向(horizontal=True 取水平边, 否则取竖直边)"""
    cl, cr, tr, tl = c4
    if horizontal:
        return {0: [cr, cl, tl, tr], 1: [cl, cr, tr, tl],
                2: [tl, tr, cr, cl], 3: [tr, tl, cl, cr]}[corner]
    return {0: [tl, cl, cr, tr], 1: [tr, cr, cl, tl],
            2: [cr, tr, tl, cl], 3: [cl, tl, tr, cr]}[corner]


def _s_rote_world(transformer, quad, with_co, cover_width=None):
    """s_rote 生成弓字路径 → 回转/回平移为世界坐标

    with_co 是行距, cover_width 是磨盘实际宽度 (错位光栅两者不等)。
    """
    path, ang = transformer.s_rote(quad, with_co, cover_width=cover_width)
    if not path:
        return []
    dx = float(quad[0][0])
    dy = float(quad[0][1])
    ok = path[:-1] if len(path) % 2 else path
    fp = transformer.back_transform(ok, -ang)
    return [(ax + dx, ay + dy) for ax, ay in fp]


def collapse_short_connector_chains(path, long_run_min_m=3.0,
                                    max_chain_m=2.0):
    """把两条长作业行之间的短折线换行段折叠成一条直线。

    牛耕几何在行末会生成两段约 0.21m 的斜切段和一段约 0.7m 的直段。
    执行端目前按相邻点逐段发布，并会在每段重新停稳、原地转向，所以
    这个近似会被放大成多次停车和多次 45/90 度转向。

    只处理“长段 → 多个短段 → 长段”的稳定结构，并保留换行链首尾点。
    短链总长受限，因此不会合并绕障路径或螺旋内圈连接。
    """
    if not path or len(path) < 4:
        return list(path or [])
    pts = [(float(x), float(y)) for x, y in path]
    lengths = [
        math.hypot(pts[i + 1][0] - pts[i][0],
                   pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    ]
    if max(lengths, default=0.0) < long_run_min_m:
        return pts

    out = [pts[0]]
    i = 0
    while i < len(lengths):
        if lengths[i] >= long_run_min_m:
            out.append(pts[i + 1])
            i += 1
            continue

        j = i
        chain_len = 0.0
        while j < len(lengths) and lengths[j] < long_run_min_m:
            chain_len += lengths[j]
            j += 1

        between_long_runs = (
            i > 0
            and lengths[i - 1] >= long_run_min_m
            and j < len(lengths)
            and lengths[j] >= long_run_min_m
        )
        if between_long_runs and (j - i) >= 2 and chain_len <= max_chain_m:
            # 前一条长段已经把链首写进 out；这里直接接到链尾。
            out.append(pts[j])
        else:
            out.extend(pts[i + 1:j + 1])
        i = j

    dedup = [out[0]]
    for point in out[1:]:
        if math.hypot(point[0] - dedup[-1][0],
                      point[1] - dedup[-1][1]) > 1e-9:
            dedup.append(point)
    return dedup


def _gen_edge_sweep(polygon, working_width, corner=0):
    """贴边补扫: 沿区域四边向内偏移半磨盘宽, 顺时针闭合环绕一圈

    主路径(弓字/螺旋/错位)都是平行直线扫描, 圆形磨盘盖不到方形角; 弓字首末行
    端点之间的端边也会留缺口(长条区域尤甚)。主路径走完后补这一圈 —— 中心线走到
    内缩 w/2 处时磨盘外缘正好压在真实边界上, 把角落/端边扫掉。
    corner 为起点角 (0左下 1右下 2右上 3左上), 与主方案取同一个角。

    内缩方向取**区域自身坐标系**(见 _region_corners): 区域旋转后补扫圈跟着一起转,
    否则斜区域上这一圈会跑到区域外面去。
    """
    if not polygon or len(polygon) < 3:
        return []
    w = max(0.02, working_width or 2.0)
    half = w / 2.0
    c4 = _region_corners(polygon)
    cl, cr, tr, _ = c4
    if (math.hypot(cr[0] - cl[0], cr[1] - cl[1]) < 0.05 or
            math.hypot(tr[0] - cr[0], tr[1] - cr[1]) < 0.05):
        return []
    pts = _pad_quad(c4, -half, corner)   # 向内缩 w/2
    pts.append(pts[0])                   # 闭合回到起点
    return pts


def _polygon_mask(polygon, origin, resolution, shape):
    """框选多边形 → 栅格掩码 (True=多边形内), 索引与 obstacle_mask 完全一致

    覆盖路径按区域自身坐标系下的外接矩形生成(见 _region_corners), 斜带/L 形分区的四角会伸到分区外。
    这里把多边形按地图栅格光栅化, 供调用方把"区域外"并入障碍掩码做裁剪。

    采用奇偶扫描线填充(支持凹多边形): 逐行取格中心做水平射线,
    "格中心落在多边形内"才算区域内 —— 与 world_to_px 的 floor 归属语义、
    以及避障用的格中心判定口径统一, 避免出现"看着在区域边缘却被判越界"。

    只在多边形外接框覆盖的行列范围内计算, 大图(1769×1400)也只有几十毫秒。
    """
    height, width = int(shape[0]), int(shape[1])
    mask = np.zeros((height, width), dtype=bool)
    pts = [(float(p[0]), float(p[1])) for p in polygon]
    n = len(pts)
    if n < 3:
        return mask

    res = float(resolution)
    ox, oy = float(origin[0]), float(origin[1])
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]

    row_lo = max(0, world_to_px(ox, max(ys), origin, res, height)[1])
    row_hi = min(height - 1, world_to_px(ox, min(ys), origin, res, height)[1])
    col_lo = max(0, int(math.floor((min(xs) - ox) / res)) - 1)
    col_hi = min(width - 1, int(math.floor((max(xs) - ox) / res)) + 1)
    if row_hi < row_lo or col_hi < col_lo:
        return mask

    cols = np.arange(col_lo, col_hi + 1)
    x_centers = ox + (cols + 0.5) * res
    for row in range(row_lo, row_hi + 1):
        y_center = oy + (height - 1 - row - 0.5) * res
        inside = np.zeros(cols.size, dtype=bool)
        for i in range(n):
            xa, ya = pts[i - 1]
            xb, yb = pts[i]
            # 半开区间判交: 顶点恰好落在扫描线上时只计一次, 避免奇偶翻转错乱
            if (ya > y_center) != (yb > y_center):
                x_cross = xa + (y_center - ya) * (xb - xa) / (yb - ya)
                inside ^= x_centers >= x_cross
        if inside.any():
            mask[row, cols[inside]] = True

    # 不再向外膨胀: 路径点取格中心, 只保留"格中心落在多边形内"的格子, 输出路径
    # 就严格落在多边形内(此前膨胀 1 格是为了容忍压在边界上的采样点, 代价是路径
    # 最多外溢 1 格≈5cm; 现在靠连通域过滤 + 碎片段过滤已能稳定生成, 不需要它)。
    return mask

