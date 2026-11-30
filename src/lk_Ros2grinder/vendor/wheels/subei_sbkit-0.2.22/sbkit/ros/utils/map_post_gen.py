"""
建图完成后自动生成：地图信息 + 地图标点 + 地图区分

输出文件（三个独立 JSON）：
  - mapInfo.json   → 地图信息（含道路分析统计）
  - mapPoint.json  → 地图标点（定位点 + 语义标点）
  - mapArea.json   → 地图区分（基于道路结构的分区多边形）

流程：
  1. 读取 PGM + YAML 地图文件
  2. 连通域分析 → 提取主路（最大可行走区域）
  3. 距离变换 → 提取道路中线（每列距障碍最大的行）
  4. 沿中线均匀分布定位点 + 生成语义标点
  5. 基于道路结构生成分区多边形
  6. 写入 mapInfo.json + mapPoint.json + mapArea.json

调用方式：
  from sbkit.ros.utils.map_post_gen import run_post_gen
  run_post_gen(map_name, map_dir)
"""

import json
import math
import os
import random
import uuid
from collections import deque
from datetime import datetime

from ..config import MapAreasFileName, MapPointsFileName, MapPointType, MapAreaType, MapBoundaryFileName
from .map_converter import (PGM_OCCUPIED, is_free_px, parse_pgm,
                                       parse_map_yaml, pixel_to_world, world_to_pixel)
from ...common import log


# PGM 像素语义(0=障碍 / 205=未知 / 254=空闲)与全部判定收在 utils.map_converter
# 文件头的「PGM 像素语义」一节 —— 本模块原先另抄了一份常量与 _is_free，与缩略图、
# 占据栅格转换各说各话，现统一从那里取。


def _load_yaml_meta(map_dir: str, pgm_w: int = 0, pgm_h: int = 0) -> dict | None:
    """读取 map.yaml 返回元数据字典（分辨率/原点由 YAML 提供，宽高由 PGM 提供）"""
    yaml_path = os.path.join(map_dir, "map.yaml")
    if not os.path.isfile(yaml_path):
        log("post_gen", "SKIP", f"map.yaml 不存在: {yaml_path}")
        return None

    try:
        meta = parse_map_yaml(yaml_path)
    except Exception as e:
        log("post_gen", "ERROR", f"解析 map.yaml 失败: {e}")
        return None

    res = meta["resolution"]
    origin = meta["origin"]
    ox, oy = float(origin[0]), float(origin[1])

    # 宽高只认 PGM 解析值: parse_map_yaml 的返回里没有宽高(标准 map.yaml 也不含这两个
    # 字段), 无从"回退到 YAML 读取" —— 缺 PGM 尺寸即判无效
    if pgm_w <= 0 or pgm_h <= 0:
        log("post_gen", "SKIP", "地图尺寸无效（缺少 PGM 宽高）")
        return None
    w, h = pgm_w, pgm_h

    return {
        "width": w,
        "height": h,
        "resolution": res,
        "origin_x": ox,
        "origin_y": oy,
        "width_m": w * res,
        "height_m": h * res,
        "center_x": ox + w * res / 2,
        "center_y": oy + h * res / 2,
    }


def _load_pgm(map_dir: str) -> tuple | None:
    """加载 map.pgm 返回 (width, height, pixels_bytes)"""
    for name in ("map.pgm", "map_final.pgm"):
        path = os.path.join(map_dir, name)
        if os.path.isfile(path):
            with open(path, "rb") as f:
                return parse_pgm(f.read())
    log("post_gen", "SKIP", f"PGM 文件不存在: {map_dir}")
    return None


def _world_to_pixel_custom(wx: float, wy: float, meta: dict) -> tuple[int, int]:
    """世界坐标 → 像素坐标（meta 适配器）"""
    return world_to_pixel(wx, wy,
                          [meta["origin_x"], meta["origin_y"], 0.0],
                          meta["resolution"], meta["height"])


def _pixel_to_world_custom(col: int, row: int, meta: dict) -> tuple[float, float]:
    """像素坐标 → 世界坐标（meta 适配器）"""
    return pixel_to_world(col, row,
                          [meta["origin_x"], meta["origin_y"], 0.0],
                          meta["resolution"], meta["height"])


def _connected_components(w: int, h: int, pixels: bytes) -> list:
    """8-连通域分析，返回 [(size, [(col,row),...]), ...] 按大小降序"""
    visited = bytearray(w * h)
    dirs8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    components = []
    for r in range(h):
        for c in range(w):
            if is_free_px(pixels[r * w + c]) and not visited[r * w + c]:
                q = deque([(c, r)])
                visited[r * w + c] = 1
                pts = []
                while q:
                    cc, rr = q.popleft()
                    pts.append((cc, rr))
                    for dc, dr in dirs8:
                        nc, nr = cc + dc, rr + dr
                        if 0 <= nc < w and 0 <= nr < h and is_free_px(pixels[nr * w + nc]) and not visited[nr * w + nc]:
                            visited[nr * w + nc] = 1
                            q.append((nc, nr))
                components.append((len(pts), pts))
    components.sort(key=lambda x: -x[0])
    return components


def _distance_transform(w: int, h: int, pixels: bytes, free_set: set) -> list[int]:
    """4-方向 BFS 距离变换，返回 dist[] (曼哈顿距离到最近障碍)"""
    dist = [-1] * (w * h)
    q = deque()
    dirs4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    for r in range(h):
        for c in range(w):
            if not is_free_px(pixels[r * w + c]):
                dist[r * w + c] = 0
                q.append((c, r, 0))
    while q:
        c, r, d = q.popleft()
        for dc, dr in dirs4:
            nc, nr = c + dc, r + dr
            if 0 <= nc < w and 0 <= nr < h and dist[nr * w + nc] < 0 and is_free_px(pixels[nr * w + nc]):
                dist[nr * w + nc] = d + 1
                q.append((nc, nr, d + 1))
    return dist


def _extract_centerline(w: int, h: int, road_pixels: list, dist: list[int]) -> tuple:
    """提取道路中线：每列距障碍最大的像素行

    Returns:
        (midline_points, col_mid_row, col_max_dist, col_has_road, min_col, max_col)
        midline_points: [(col, row, dist_value), ...] 按列排序
    """
    col_mid_row = [-1] * w
    col_max_dist = [0] * w
    col_has_road = [False] * w
    for (c, r) in road_pixels:
        d = dist[r * w + c]
        if d > col_max_dist[c]:
            col_max_dist[c] = d
            col_mid_row[c] = r
        col_has_road[c] = True

    road_cols = [c for c in range(w) if col_has_road[c]]
    if not road_cols:
        return [], col_mid_row, col_max_dist, col_has_road, 0, 0

    min_col, max_col = min(road_cols), max(road_cols)

    # 构建中线点序列（去重相邻相同行）
    midline = []
    prev_row = -1
    for c in range(min_col, max_col + 1):
        if not col_has_road[c]:
            continue
        r = col_mid_row[c]
        if r < 0:
            continue
        if r != prev_row:
            midline.append((c, r, col_max_dist[c]))
            prev_row = r

    return midline, col_mid_row, col_max_dist, col_has_road, min_col, max_col


def _midline_arc_length(midline: list, res: float) -> list[float]:
    """计算中线累积弧长"""
    cum = [0.0]
    for i in range(1, len(midline)):
        c1, r1, _ = midline[i - 1]
        c2, r2, _ = midline[i]
        dx = (c2 - c1) * res
        dy = (r2 - r1) * res
        cum.append(cum[-1] + math.hypot(dx, dy))
    return cum


def _point_at_s(s: float, midline: list, cum_dist: list[float]):
    """沿中线取弧长 s 处的点 (col, row, dist_value)"""
    total = cum_dist[-1]
    s = max(0.0, min(total, s))
    lo, hi = 0, len(cum_dist) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if cum_dist[mid] <= s:
            lo = mid
        else:
            hi = mid - 1
    return midline[lo]


def _tangent_at_s(s: float, midline: list, cum_dist: list[float], res: float) -> float:
    """计算中线 s 处的切线方向（弧度，世界坐标系）"""
    total = cum_dist[-1]
    s = max(0.5, min(total - 0.5, s))
    c1, r1, _ = _point_at_s(s - 0.5, midline, cum_dist)
    c2, r2, _ = _point_at_s(s + 0.5, midline, cum_dist)
    dx = (c2 - c1) * res
    dy = -(r2 - r1) * res  # 图像 Y 向下 → 世界 Y 向上
    return math.atan2(dy, dx)


# ═══════════════════════════════════════════════════════════
#  地图信息 (Map Info)
# ═══════════════════════════════════════════════════════════

def _build_map_info(meta: dict, main_road_size: int, total_free: int,
                    obstacle_pixels: int,
                    midline_len: float, avg_width: float,
                    components: list) -> dict:
    """构建增强地图信息"""
    total_pixels = meta["width"] * meta["height"]
    free_ratio = total_free / total_pixels if total_pixels > 0 else 0
    road_ratio = main_road_size / total_free if total_free > 0 else 0

    return {
        "width": meta["width"],
        "height": meta["height"],
        "resolution": meta["resolution"],
        "origin_x": meta["origin_x"],
        "origin_y": meta["origin_y"],
        "width_m": round(meta["width_m"], 3),
        "height_m": round(meta["height_m"], 3),
        "center_x": round(meta["center_x"], 3),
        "center_y": round(meta["center_y"], 3),
        "total_pixels": total_pixels,
        "free_pixels": total_free,
        "free_ratio": round(free_ratio, 4),
        # 真障碍 = 像素 0 (trinary 口径, 与 map_store/segment_planner 的 occ==100 同源)。
        # 曾写作 total_pixels - total_free, 那等于把未知区(像素 205, 通常占绝大多数)
        # 一并算成障碍 —— 现场 90% 未知的图上会报出 150 倍于实际的障碍数。
        "obstacle_pixels": obstacle_pixels,
        "road_analysis": {
            "main_road_pixels": main_road_size,
            "main_road_ratio": round(road_ratio, 4),
            "centerline_length_m": round(midline_len, 2),
            "avg_road_width_m": round(avg_width, 2),
            "connected_components": len(components),
            "component_sizes": [s for s, _ in components[:5]],
        },
    }


# ═══════════════════════════════════════════════════════════
#  地图标点 (Loc Points + Landmarks)
# ═══════════════════════════════════════════════════════════

def _generate_loc_points(
    meta: dict, midline: list, cum_dist: list[float],
    col_mid_row: list, dist: list[int], w: int,
    num_points: int = 6, margin_m: float = 4.0
) -> list[dict]:
    """沿中线生成定位点（第1个为原点(0,0)，其余沿路中线均匀分布）

    Args:
        num_points: 总点数
        margin_m:   两端各留的余量（米）
    """
    if not midline:
        return []
    res = meta["resolution"]
    total_length = cum_dist[-1]

    # ── 第1个点：原点 (0,0) ──
    origin_theta = 0.0
    best_d2 = float("inf")
    best_s = 0.0
    for s, (c, r, d) in zip(cum_dist, midline):
        wx, wy = _pixel_to_world_custom(c, r, meta)
        d2 = wx * wx + wy * wy
        if d2 < best_d2:
            best_d2 = d2
            best_s = s
    if cum_dist:
        origin_theta = _tangent_at_s(best_s, midline, cum_dist, res)

    points = [{
        "id": 1, "name": "定位点1",
        "x": 0.0, "y": 0.0,
        "theta": round(origin_theta, 4),
        "theta_deg": round(math.degrees(origin_theta), 2),
        "description": "建图原点",
        "source": "origin",
    }]
    if num_points <= 1:
        return points

    # ── 剩余 num_points-1 个点沿路中线均匀分布 ──
    num_road = num_points - 1
    # 自适应 margin（短路按 6% 留边）
    margin_m = min(margin_m, total_length * 0.06)
    s_min = margin_m
    s_max = total_length - margin_m
    if s_max <= s_min:
        s_min = 0.0
        s_max = total_length

    effective = s_max - s_min
    spacing = effective / num_road if num_road > 0 else 0
    jitter_max = spacing * 0.20 if spacing > 0 else 0.0

    s_positions = []
    for i in range(num_road):
        if i == 0:
            s_positions.append(s_min)
        elif i == num_road - 1:
            s_positions.append(s_max)
        else:
            jitter = random.uniform(-jitter_max, jitter_max)
            s_positions.append(s_min + i * spacing + jitter)

    for i in range(1, num_road):
        s_positions[i] = max(s_positions[i], s_positions[i - 1] + 0.01)
    for i in range(num_road - 2, 0, -1):
        s_positions[i] = min(s_positions[i], s_positions[i + 1] - 0.01)

    for i in range(num_road):
        s = s_positions[i]
        c, r, d_val = _point_at_s(s, midline, cum_dist)
        wx, wy = _pixel_to_world_custom(c, r, meta)
        theta = _tangent_at_s(s, midline, cum_dist, res)
        road_width = d_val * res * 2
        points.append({
            "id": i + 2, "name": f"定位点{i + 2}",
            "x": round(wx, 3), "y": round(wy, 3),
            "theta": round(theta, 4), "theta_deg": round(math.degrees(theta), 2),
            "description": f"道路中线 (路宽约 {road_width:.1f}m, 沿中线 {s:.1f}m)",
            "source": "waypoint",
        })
    return points


def _generate_landmarks(
    meta: dict, midline: list, cum_dist: list[float],
    dist: list[int], w: int, h: int, road_set: set
) -> list[dict]:
    """基于道路结构生成语义标点

    策略：
      - 道路西端 → 充电点 (CHARGING)
      - 道路东端 → 卸货点 (DROPOFF)
      - 中段均匀分布 → 路点 (WAYPOINT)
      - 靠近原点/起点 → 取货点 (PICKUP)
    """
    if not midline:
        return []

    total = cum_dist[-1]
    res = meta["resolution"]
    now = int(datetime.now().timestamp())
    landmarks = []

    def _make(name: str, s: float, lm_type: int) -> dict:
        c, r, _ = _point_at_s(s, midline, cum_dist)
        wx, wy = _pixel_to_world_custom(c, r, meta)
        theta = _tangent_at_s(s, midline, cum_dist, res)
        return {
            "id": 0,  # will be set below
            "name": name,
            "map_name": "",
            "x": round(wx, 3),
            "y": round(wy, 3),
            "theta": round(theta, 4),
            "landmark_type": lm_type,
            "speed": 100,
            "priority": 1,
            "is_enabled": True,
            "params": "",
            "description": f"自动生成 - {name}",
            "created_at": now,
            "updated_at": now,
        }

    # 充电点 - 道路西端（0%~10% 随机）
    landmarks.append(_make("充电桩", total * random.uniform(0.01, 0.10), MapPointType.CHARGING))
    # 卸货点 - 道路东端（85%~99% 随机）
    landmarks.append(_make("卸货点", total * random.uniform(0.85, 0.99), MapPointType.DOCKING))
    # 取货点 - 靠近起点附近（10%~22% 随机）
    landmarks.append(_make("取货点", total * random.uniform(0.10, 0.22), MapPointType.SHELF))
    # 中段 1 个路点
    landmarks.append(_make("路点1", total * random.uniform(0.40, 0.60), MapPointType.POI))

    # 设置 ID
    for idx, lm in enumerate(landmarks):
        lm["id"] = idx + 1
        lm["map_name"] = ""

    return landmarks


# ═══════════════════════════════════════════════════════════
#  地图区分 (Area Segmentation)
# ═══════════════════════════════════════════════════════════

def _generate_areas(
    meta: dict, midline: list, cum_dist: list[float],
    dist: list[int], w: int, h: int,
    pixels: bytes = None,
) -> list[dict]:
    """基于道路结构生成分区多边形

    策略:
      - 工作区：覆盖主路中段及两侧若干米
      - 充电区：道路西端附近
      - 停车区：道路东端附近
    """
    if not midline:
        return []

    total = cum_dist[-1]
    res = meta["resolution"]

    def _square_at_s(s: float, side_m: float) -> list[list[float]]:
        """在道路中线 s 处生成一个轴对齐正方形（边平行于地图 X/Y 轴）

        Args:
            s: 沿中线的距离 (m)
            side_m: 正方形边长 (m)

        Returns:
            [[x1,y1], [x2,y2], [x3,y3], [x4,y4]] 顺时针 4 个顶点
        """
        half = side_m / 2.0
        c, r, _ = _point_at_s(s, midline, cum_dist)
        wx, wy = _pixel_to_world_custom(c, r, meta)

        # 轴对齐正方形：左下 → 右下 → 右上 → 左上
        return [
            [round(wx - half, 3), round(wy - half, 3)],
            [round(wx + half, 3), round(wy - half, 3)],
            [round(wx + half, 3), round(wy + half, 3)],
            [round(wx - half, 3), round(wy + half, 3)],
        ]

    areas = []

    # 充电区：西端附近（2%~12% 随机），4m × 4m 正方形
    charge_pts = _square_at_s(total * random.uniform(0.02, 0.12), 4.0)
    areas.append({
        "id": str(uuid.uuid4()),
        "name": "充电区",
        "type": MapAreaType.CHARGING,
        "points": charge_pts,
        "visible": True,
        "description": "主路西端充电区域",
    })

    # 工作区：道路中段（38%~62% 随机），6m × 6m 正方形
    working_pts = _square_at_s(total * random.uniform(0.38, 0.62), 6.0)
    areas.append({
        "id": str(uuid.uuid4()),
        "name": "工作区",
        "type": MapAreaType.WORKING,
        "points": working_pts,
        "visible": True,
        "description": "主路中段工作区域",
    })

    # 停车区：东端附近（85%~98% 随机），4m × 4m 正方形
    park_pts = _square_at_s(total * random.uniform(0.85, 0.98), 4.0)
    areas.append({
        "id": str(uuid.uuid4()),
        "name": "停车区",
        "type": MapAreaType.PARKING,
        "points": park_pts,
        "visible": True,
        "description": "主路东端停车区域",
    })

    # 可行走区域验证（确保多边形顶点在可行走区内）
    if pixels is not None:
        for area in areas:
            area["points"] = _snap_polygon_points(area["points"], w, h, pixels, meta)

    return areas


# ═══════════════════════════════════════════════════════════
#  可行走区域验证
# ═══════════════════════════════════════════════════════════

def _nearest_free_pixel(col, row, w, h, pixels, max_radius, visited, tag):
    """BFS 找距 (col, row) 最近的可行走像素, 返回 ((col, row) 或 None, 新 tag)

    8 邻域展开, 搜索半径上限 max_radius(像素)。原先这段在 _snap_polygon_points 与
    _snap_to_walkable 里各写了一遍(逐字相同), 两处判据一旦分叉, 同一个点会因
    "多边形顶点"还是"标点"的身份被吸到不同位置。

    visited + tag 是"可复用访问标记"参数组: 只看当前位置是否等于 tag 来判"走过",
    于是同一块缓冲可以在多个查询间复用, 不必逐次把 w*h 清零 (1769x1400 图清零一次
    2.5MB, 而一条多边形/一批标点可能有几十个查询)。

    tag 由本函数递增并回传 —— 每次查询必须用一个与缓冲里所有残留标记都不同的值。
    早先的写法是调用方在 1↔2 之间来回轮换, 这只有在"上一次查询覆盖了上上次的全部标记"
    时才成立; 而一次 BFS 只碰自己的邻域, 上上次的标记会留到本次, 于是 tag 刚好相撞时
    那些格子被误判成"走过", 搜索被截断、返回的点与逐次新建 visited 的旧实现不一致。
    bytearray 单元只能放 0~255, 计满就整块清零、从 1 重新计数。
    """
    tag += 1
    if tag > 255:
        visited[:] = b"\x00" * len(visited)
        tag = 1
    vi = row * w + col
    if 0 <= vi < len(visited):
        visited[vi] = tag
    q = deque()
    q.append((col, row, 0))
    dirs8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    while q:
        c, r, d = q.popleft()
        if d > max_radius:
            continue
        for dc, dr in dirs8:
            nc, nr = c + dc, r + dr
            if nc < 0 or nc >= w or nr < 0 or nr >= h:
                continue
            nvi = nr * w + nc
            if visited[nvi] == tag:
                continue
            visited[nvi] = tag
            if is_free_px(pixels[nvi]):
                return (nc, nr), tag
            q.append((nc, nr, d + 1))
    return None, tag


def _snap_polygon_points(
    poly_points: list[list[float]], w: int, h: int, pixels: bytes, meta: dict,
    max_radius: int = 300
) -> list[list[float]]:
    """将多边形顶点列表中的非可行走点修正到最近可行走位置

    Args:
        poly_points: 多边形顶点列表 [[x, y], ...]
        w, h, pixels: PGM 地图数据
        meta: 地图元数据

    Returns:
        修正后的多边形顶点列表
    """
    if not poly_points:
        return poly_points

    snapped = []
    # 访问标记缓冲: 整批顶点共用一块, 靠递增 tag 代替逐点清零 (见 _nearest_free_pixel)
    visited = bytearray(w * h)
    tag = 0
    for pt in poly_points:
        wx, wy = pt[0], pt[1]
        col, row = _world_to_pixel_custom(wx, wy, meta)

        # 已在可行走区域 → 跳过
        if 0 <= col < w and 0 <= row < h and is_free_px(pixels[row * w + col]):
            snapped.append(pt)
            continue

        # tag 由 _nearest_free_pixel 递增/回传, 保证每次查询的标记值唯一
        nearest, tag = _nearest_free_pixel(col, row, w, h, pixels, max_radius, visited, tag)

        if nearest:
            nc, nr = nearest
            new_wx, new_wy = _pixel_to_world_custom(nc, nr, meta)
            orig_dist = math.hypot(wx - new_wx, wy - new_wy)
            log("post_gen", "SNAP", f"  多边形顶点 ({wx:.2f},{wy:.2f}) 修正到 "
                                    f"({new_wx:.2f},{new_wy:.2f}), 移动 {orig_dist:.2f}m")
            snapped.append([round(new_wx, 3), round(new_wy, 3)])
        else:
            # 未找到可行走点，保留原值
            snapped.append(pt)

    return snapped


def _snap_to_walkable(
    points: list[dict], w: int, h: int, pixels: bytes, meta: dict,
    max_radius: int = 300
) -> tuple[list[dict], int]:
    """将所有标点修正到可行走像素上

    Args:
        points:    标点列表，每个元素须含 'x', 'y' 字段
        w, h, pixels: PGM 地图数据
        meta:      地图元数据
        max_radius: BFS 最大搜索半径（像素）

    Returns:
        (修正后的标点列表, 修正数量)
    """
    if not points:
        return points, 0

    fixed = 0
    # 访问标记缓冲: 整批标点共用一块, 靠递增 tag 代替逐点清零 (见 _nearest_free_pixel)
    visited = bytearray(w * h)
    tag = 0
    for p in points:
        # 原点固定不修正
        if p.get("source") == "origin":
            continue
        col, row = _world_to_pixel_custom(p["x"], p["y"], meta)

        # 检查是否已在可行走区域
        if 0 <= col < w and 0 <= row < h and is_free_px(pixels[row * w + col]):
            continue

        # tag 由 _nearest_free_pixel 递增/回传, 保证每次查询的标记值唯一
        nearest, tag = _nearest_free_pixel(col, row, w, h, pixels, max_radius, visited, tag)

        if nearest:
            nc, nr = nearest
            orig_x, orig_y = _pixel_to_world_custom(col, row, meta)
            new_wx, new_wy = _pixel_to_world_custom(nc, nr, meta)
            p["x"] = round(new_wx, 3)
            p["y"] = round(new_wy, 3)
            move_dist = math.hypot(new_wx - orig_x, new_wy - orig_y)
            log("post_gen", "SNAP", f"  点 '{p.get('name','')}' 从 ({orig_x:.2f},{orig_y:.2f}) "
                                    f"修正到 ({new_wx:.2f},{new_wy:.2f}), 移动 {move_dist:.2f}m")
            fixed += 1

    return points, fixed


# ═══════════════════════════════════════════════════════════
#  主入口

def run_post_gen(map_name: str, map_dir: str, num_loc_points: int = 1,
                 generate_points: bool = True, generate_areas: bool = True):
    """建图完成后自动生成地图信息 + 标点 + 区分

    Args:
        map_name: 地图名称（如 "map_2607030001"）
        map_dir:  地图目录路径
        num_loc_points: 定位点数量
        generate_points: 是否生成 map_points.json（定位点+语义标点），默认 True
        generate_areas:  是否生成 map_areas.json（分区），默认 True
    """
    log("post_gen", "START",
        f"map={map_name}, dir={map_dir}, gen_points={generate_points}, gen_areas={generate_areas}")

    # 1. 先加载 PGM 获取宽高，再加载 YAML 获取分辨率/原点
    pgm_data = _load_pgm(map_dir)
    if pgm_data is None:
        log("post_gen", "FAIL", "无法加载 PGM 地图")
        return False

    w, h, pixels = pgm_data

    meta = _load_yaml_meta(map_dir, w, h)
    if meta is None:
        log("post_gen", "FAIL", "无法加载地图元数据")
        return False

    res = meta["resolution"]

    # 2. 连通域分析 - 找主路
    components = _connected_components(w, h, pixels)
    if not components:
        log("post_gen", "FAIL", "未找到可行走区域")
        return False

    main_road_size, main_road_pixels = components[0]
    main_road_set = set(main_road_pixels)
    total_free = sum(s for s, _ in components)

    log("post_gen", "ROAD", f"主路 {main_road_size} 像素, 可行走总计 {total_free} 像素, "
                            f"连通域 {len(components)} 个")

    # 3. 距离变换
    dist = _distance_transform(w, h, pixels, main_road_set)

    # 4. 提取中线
    midline, col_mid_row, col_max_dist, col_has_road, min_col, max_col = \
        _extract_centerline(w, h, main_road_pixels, dist)

    if not midline:
        log("post_gen", "FAIL", "无法提取道路中线")
        return False

    # 5. 计算弧长
    cum_dist = _midline_arc_length(midline, res)
    midline_len = cum_dist[-1] if cum_dist else 0.0

    # 平均路宽
    road_widths = [d * res * 2 for _, _, d in midline]
    avg_width = sum(road_widths) / len(road_widths) if road_widths else 2.0

    log("post_gen", "CENTER", f"中线长度={midline_len:.1f}m, "
                              f"均宽={avg_width:.1f}m, "
                              f"列范围={min_col}~{max_col}")

    now_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    # ── 6.1 地图信息 ──
    obstacle_pixels = pixels.count(PGM_OCCUPIED)  # 真障碍格数(像素 PGM_OCCUPIED=0), 与 is_free_px 的 trinary 口径配套
    map_info = _build_map_info(meta, main_road_size, total_free,
                               obstacle_pixels, midline_len, avg_width, components)

    # ── 6.2 定位点 ──
    if generate_points:
        margin_m = min(8.0, midline_len * 0.1)
        loc_points = _generate_loc_points(meta, midline, cum_dist,
                                          col_mid_row, dist, w,
                                          num_points=num_loc_points,
                                          margin_m=margin_m)
    else:
        loc_points = []

    # ── 6.3 语义标点 (Landmarks) ──
    if generate_points:
        landmarks = _generate_landmarks(meta, midline, cum_dist, dist, w, h, main_road_set)
    else:
        landmarks = []

    # ── 6.4 可行走区域验证（确保所有点在可通行区域） ──
    if loc_points or landmarks:
        loc_points, loc_fixed = _snap_to_walkable(loc_points, w, h, pixels, meta)
        landmarks, lm_fixed = _snap_to_walkable(landmarks, w, h, pixels, meta)
        if loc_fixed or lm_fixed:
            log("post_gen", "SNAP_OK", f"定位点修正 {loc_fixed} 个, 语义标点修正 {lm_fixed} 个")
    else:
        loc_fixed = lm_fixed = 0

    # ── 6.5 分区 ──
    if generate_areas:
        areas = _generate_areas(meta, midline, cum_dist, dist, w, h, pixels)
    else:
        areas = []

    # ══════════════════════════════════════════════════════
    #  1. 写入 mapPoint.json — 地图标点（定位点 + 语义标点）
    #     generate_points=False 时只写空结构，前端读取到空列表即可
    # ══════════════════════════════════════════════════════

    # 定位点在前（id 1~N），语义标点在后（id 从 N+1 开始）
    all_points = list(loc_points)
    for lm in landmarks:
        all_points.append({
            "id": lm["id"] + len(loc_points),
            "name": lm["name"],
            "x": lm["x"],
            "y": lm["y"],
            "theta": lm["theta"],
            "theta_deg": round(math.degrees(lm["theta"]), 2),
            "landmark_type": lm["landmark_type"],
            "speed": lm["speed"],
            "priority": lm["priority"],
            "is_enabled": lm["is_enabled"],
            "params": lm["params"],
            "description": lm["description"],
            "source": "auto_generated",
            "created_at": lm["created_at"],
            "updated_at": lm["updated_at"],
        })

    point_data = {
        "map_name": map_name,
        "create_time": now_str,
        "description": "地图标点（定位点 + 语义标点，自动生成）" if generate_points
                       else "空的地图标点文件（创建地图时未自动生成，用户可手动添加）",
        "map_info": {
            "width": meta["width"],
            "height": meta["height"],
            "resolution": meta["resolution"],
            "origin_x": meta["origin_x"],
            "origin_y": meta["origin_y"],
        },
        "loc_points": all_points,
    }

    point_path = os.path.join(map_dir, MapPointsFileName)
    with open(point_path, "w", encoding="utf-8") as f:
        json.dump(point_data, f, ensure_ascii=False, indent=2)
    if generate_points:
        log("post_gen", "POINT", f"已生成 {len(loc_points)} 个定位点 + "
                                 f"{len(landmarks)} 个语义标点: {point_path}")
    else:
        log("post_gen", "POINT", f"跳过自动生成标点，写入空结构（{len(all_points)} 个点）: {point_path}")

    # ══════════════════════════════════════════════════════
    #  3. 写入 mapArea.json — 地图区分
    #     generate_areas=False 时只写空结构
    # ══════════════════════════════════════════════════════

    area_data = {
        "map_name": map_name,
        "create_time": now_str,
        "description": "基于道路结构自动生成的分区" if generate_areas
                       else "空的分区文件（创建地图时未自动生成，用户可手动添加）",
        "map_info": {
            "width": meta["width"],
            "height": meta["height"],
            "resolution": meta["resolution"],
            "origin_x": meta["origin_x"],
            "origin_y": meta["origin_y"],
        },
        "areas": areas,
    }

    area_path = os.path.join(map_dir, MapAreasFileName)
    with open(area_path, "w", encoding="utf-8") as f:
        json.dump(area_data, f, ensure_ascii=False, indent=2)
    if generate_areas:
        log("post_gen", "AREA", f"已生成 {len(areas)} 个分区: {area_path}")
    else:
        log("post_gen", "AREA", f"跳过自动生成分区，写入空结构（{len(areas)} 个区）: {area_path}")

    # ── 摘要 ──
    summary = (
        f"\n{'=' * 50}\n"
        f"  地图后处理完成\n"
        f"  - mapInfo.json  → 地图信息（含道路分析）\n"
        f"  - mapPoint.json → {len(loc_points)} 个定位点 + {len(landmarks)} 个语义标点\n"
        f"  - mapArea.json  → {len(areas)} 个分区\n"
        f"  - 中线长度: {midline_len:.1f}m, 平均路宽: {avg_width:.1f}m\n"
        f"{'=' * 50}"
    )
    # ══════════════════════════════════════════════════════
    #  3. 写入 map_boundary.json — 地图信息 + 边界（合并）
    # ══════════════════════════════════════════════════════

    bw_m = meta["width_m"]
    bh_m = meta["height_m"]
    # 无独立边界检测: 四角由原点 + 宽高计算（探索区域矩形）
    bl_x, bl_y = meta["origin_x"], meta["origin_y"]
    br_x, br_y = bl_x + bw_m, bl_y
    tl_x, tl_y = bl_x, bl_y + bh_m
    tr_x, tr_y = bl_x + bw_m, bl_y + bh_m

    boundary_data = {
        "map_name": map_name,
        "create_time": now_str,
        "description": "地图信息与边界分析报告（自动生成）",
        "map_info": map_info,
        "dimensions": {
            "width_m": round(bw_m, 3),
            "height_m": round(bh_m, 3),
            "area_m2": round(bw_m * bh_m, 2),
            "notes": {
                "width_m": f"探索区域宽度（米）= {meta['width']}像素 × {meta['resolution']}米/像素",
                "height_m": f"探索区域高度（米）= {meta['height']}像素 × {meta['resolution']}米/像素",
                "area_m2": f"探索区域面积（平方米）= {round(bw_m, 2)} × {round(bh_m, 2)}"
            }
        },
        "boundary_corners": [
            {"position": "bottom_left", "position_cn": "左下角", "x": round(bl_x, 3), "y": round(bl_y, 3)},
            {"position": "bottom_right", "position_cn": "右下角", "x": round(br_x, 3), "y": round(br_y, 3)},
            {"position": "top_left", "position_cn": "左上角", "x": round(tl_x, 3), "y": round(tl_y, 3)},
            {"position": "top_right", "position_cn": "右上角", "x": round(tr_x, 3), "y": round(tr_y, 3)}
        ],
        "center_point": {
            "x": round(meta["center_x"], 3),
            "y": round(meta["center_y"], 3),
            "note": "探索区域几何中心坐标"
        },
        "start_pose": {
            "note": "机器人起始位置和朝向",
            "position": {"x": 0.0, "y": 0.0, "z": 0.0, "note": "X/Y/Z 三维坐标（米），Z为高度"},
            "orientation": {"qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0, "note": "四元数表示的朝向（用于3D旋转）"}
        },
        "point_cloud_files": [],
        "summary": {
            "total_area": f"{round(bw_m * bh_m, 2)} 平方米",
            "coverage": f"X轴范围: {round(bl_x, 2)} ~ {round(br_x, 2)}米, Y轴范围: {round(bl_y, 2)} ~ {round(tl_y, 2)}米",
            "main_zones": "包含工作区、充电区、停车区三个功能区域"
        }
    }

    boundary_path = os.path.join(map_dir, MapBoundaryFileName)
    with open(boundary_path, "w", encoding="utf-8") as f:
        json.dump(boundary_data, f, ensure_ascii=False, indent=2)
    log("post_gen", "BOUNDARY", f"已生成地图信息与边界文件: {boundary_path}")

    # ── 摘要 ──
    summary = (
        f"\n{'=' * 50}\n"
        f"  地图后处理完成\n"
        f"  - map_points.json     → {len(loc_points)} 个定位点 + {len(landmarks)} 个语义标点\n"
        f"  - map_areas.json      → {len(areas)} 个分区\n"
        f"  - map_boundary.json   → 地图信息 + 边界分析（合并）\n"
        f"  - 中线长度: {midline_len:.1f}m, 平均路宽: {avg_width:.1f}m\n"
        f"{'=' * 50}"
    )
    log("post_gen", "DONE", summary)
    return True


# ═══════════════════════════════════════════════════════════
#  命令行入口（独立测试用）
# ═══════════════════════════════════════════════════════════

if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("用法: python map_post_gen.py <map_dir> [num_points]")
        sys.exit(1)
    map_dir = sys.argv[1]
    map_name = os.path.basename(map_dir)
    num_pts = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    run_post_gen(map_name, map_dir, num_pts)
