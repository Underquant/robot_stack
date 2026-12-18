# -*- coding: utf-8 -*-
"""地图读取 (无 ROS 依赖)

来源:
  * robot_actions/map_store.py   load_occupancy / load_forbidden_mask / plan_mask / snap_rings
  * sbkit/ros/utils/map_converter.py   parse_pgm / pgm_to_occupancy (trinary 三值化口径)

占据栅格约定 (与原车机一致):
  occ_map: int8 [h, w], **第 0 行是图像顶部(世界 y 最大)**,
           0 = 空闲, 100 = 障碍, -1(255) = 未知
  origin:  [x, y] 米 (左下角), resolution: 米/格
"""
import json
import math
import os

import numpy as np
import yaml

from .plan_grid import inflate_mask
from .coverage_geom import _polygon_mask

PGM_OCCUPIED = 0       # trinary: 只有 0 是障碍
PGM_FREE_MIN = 250     # trinary: >=250 为空闲, 其余为未知

AREAS_FILENAME = "map_areas.json"
FORBIDDEN_TYPE = "FORBIDDEN"
FORBIDDEN_TYPE_INDEX = 1


def parse_pgm(pgm_bytes):
    """解析 P5 PGM → (w, h, pixels)。兼容注释行与宽高/maxval 同行写法。"""
    tokens = []
    pos = 0
    n = len(pgm_bytes)
    while len(tokens) < 4 and pos < n:
        c = pgm_bytes[pos:pos + 1]
        if c == b'#':
            while pos < n and pgm_bytes[pos:pos + 1] != b'\n':
                pos += 1
        elif c.isspace():
            pos += 1
        else:
            start = pos
            while pos < n and not pgm_bytes[pos:pos + 1].isspace():
                pos += 1
            tokens.append(pgm_bytes[start:pos].decode('ascii'))
    pos += 1  # maxval 后的单个空白
    if len(tokens) < 4 or tokens[0] != 'P5':
        raise ValueError("只支持二进制 P5 PGM")
    w, h = int(tokens[1]), int(tokens[2])
    return w, h, pgm_bytes[pos:pos + w * h]


def pgm_to_occupancy(img, meta):
    """灰度图 (uint8 [h,w]) → int8 占据栅格, 口径与原 pgm_to_occupancy 一致"""
    occ = np.full(img.shape, 255, dtype=np.uint8)
    if str(meta.get("mode", "trinary")).strip().lower() == "trinary":
        occ[img >= PGM_FREE_MIN] = 0
        occ[img == PGM_OCCUPIED] = 100
    else:
        norm = (255.0 - img.astype(np.float32)) / 255.0
        occ[norm <= float(meta.get("free_thresh", 0.196))] = 0
        hit = norm >= float(meta.get("occupied_thresh", 0.65))
        occ[hit] = np.minimum(100, np.round(norm[hit] * 100)).astype(np.uint8)
    return occ.view(np.int8)


def load_occupancy(pgm_path, yaml_path):
    """PGM + YAML → (occ_map, origin, resolution)"""
    if not os.path.exists(pgm_path):
        raise FileNotFoundError(f"地图文件不存在: {pgm_path}")
    if not os.path.exists(yaml_path):
        raise FileNotFoundError(f"YAML 文件不存在: {yaml_path}")
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    resolution = float(meta['resolution'])
    origin = [float(meta['origin'][0]), float(meta['origin'][1])]
    with open(pgm_path, 'rb') as f:
        w, h, pixels = parse_pgm(f.read())
    if len(pixels) < w * h:
        pixels = bytes(pixels) + b'\xff' * (w * h - len(pixels))
    img = np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(h, w)
    return pgm_to_occupancy(img, meta).copy(), origin, resolution


def occupancy_from_grid(data, width, height, occupied_thresh=65):
    """nav_msgs/OccupancyGrid.data (行优先, 第 0 行在底部) → 本模块约定的 occ_map

    >= occupied_thresh 判障碍, 0..free 判空闲(取 data==0... <occupied_thresh 且 >=0 均视为空闲),
    -1 判未知。行序翻转为"第 0 行在顶部"。
    """
    arr = np.asarray(data, dtype=np.int16).reshape(height, width)
    occ = np.full(arr.shape, -1, dtype=np.int8)
    occ[(arr >= 0) & (arr < occupied_thresh)] = 0
    occ[arr >= occupied_thresh] = 100
    return np.flipud(occ).copy()


def forbidden_polygons_from_areas_file(pgm_path):
    """读取与 map.pgm 同目录的 map_areas.json 里 type=FORBIDDEN 的多边形"""
    p = os.path.join(os.path.dirname(os.path.abspath(pgm_path)), AREAS_FILENAME)
    try:
        with open(p, 'r', encoding='utf-8') as f:
            data = json.load(f)
    except (OSError, ValueError):
        return []
    areas = data.get("areas") if isinstance(data, dict) else None
    if not isinstance(areas, list):
        return []
    polys = []
    for a in areas:
        if not isinstance(a, dict):
            continue
        t = a.get("type")
        if isinstance(t, (int, float)):
            hit = int(t) == FORBIDDEN_TYPE_INDEX
        else:
            hit = str(t or "").strip().upper() == FORBIDDEN_TYPE
        if not hit:
            continue
        pts = []
        try:
            pts = [(float(q[0]), float(q[1])) for q in (a.get("points") or [])]
        except Exception:
            pts = []
        if len(pts) >= 3:
            polys.append(pts)
    return polys


def forbidden_mask(polys, origin, resolution, shape):
    mask = None
    for pts in polys or []:
        if len(pts) < 3:
            continue
        m = _polygon_mask(pts, origin, resolution, shape)
        mask = m if mask is None else (mask | m)
    return mask


def plan_mask(base_obstacle_mask, robot_width, working_width, resolution):
    """规划掩码 = 膨胀(障碍 ∪ 禁区), 安全半径 r = max(车宽, 工作宽) * 0.8"""
    clearance_r = max(robot_width, working_width) * 0.8
    return clearance_r, inflate_mask(base_obstacle_mask, clearance_r, resolution)


def snap_rings(clearance_r, resolution):
    if not resolution:
        return 10
    return max(10, int(math.ceil(clearance_r / resolution)) + 2)
