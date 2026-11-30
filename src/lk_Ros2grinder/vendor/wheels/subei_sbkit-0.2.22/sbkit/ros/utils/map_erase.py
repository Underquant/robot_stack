# -*- coding: utf-8 -*-
"""地图擦除（PGM 写回）— 手动改图: 把形状内的障碍像素擦成空闲(254)

独立成模块原因: 改图是独立功能面，单独一个 .so 便于从 /map/erase 路由侧定位与回滚；
像素语义不在这里自定义，统一从 utils.map_converter 取（见该模块文件头
「PGM 像素语义」）—— 原先这里另抄了一份 254/205 字面量，与缩略图/占据栅格各说各话，
一旦分叉就会出现"App 上看着是墙、车机判成空闲"。

形状/坐标/备份语义与后端其余部分一致：

  shapes 元素（世界坐标, m）:
    {"type":"circle",  "x":..,  "y":..,  "radius":..}
    {"type":"rect",    "x0":.., "y0":.., "x1":.., "y1":..}
    {"type":"polygon", "points": [[x,y], ...]}
  可选 erase_unknown: true 时未知(205)一并擦成空闲(254)。
"""
import math
import os

from .map_converter import (PGM_FREE, PGM_OCCUPIED, PGM_UNKNOWN,
                                       is_free_px, is_obstacle_px,
                                       parse_map_yaml, parse_origin, parse_pgm)


def encode_pgm(w: int, h: int, pixels: bytes) -> bytes:
    """将像素数据(行优先, 灰度 0~255)构造成 P5 PGM 文件字节"""
    header = f"P5\n# sb map erase\n{w} {h}\n255\n".encode("ascii")
    return header + bytes(pixels)


def write_pgm(path: str, w: int, h: int, pixels: bytes) -> None:
    """将像素数据写为 P5 PGM 文件（覆盖写）"""
    with open(path, 'wb') as f:
        f.write(encode_pgm(w, h, pixels))


def _shape_in_world(shape: dict) -> str:
    """形状类型校验，返回 type；非法抛 ValueError"""
    stype = str(shape.get("type", "")).strip().lower()
    if stype not in ("circle", "rect", "polygon"):
        raise ValueError(f"不支持的形状类型: {shape.get('type')!r}")
    nums = []
    if stype == "circle":
        for k in ("x", "y", "radius"):
            nums.append(shape.get(k))
    elif stype == "rect":
        for k in ("x0", "y0", "x1", "y1"):
            nums.append(shape.get(k))
    else:
        pts = shape.get("points")
        if not isinstance(pts, list) or len(pts) < 3:
            raise ValueError("polygon 至少需要 3 个点")
        for p in pts:
            if not isinstance(p, (list, tuple)) or len(p) < 2:
                raise ValueError("polygon 点必须是 [x, y]")
            nums.extend([p[0], p[1]])
    for n in nums:
        try:
            if n is None or not math.isfinite(float(n)):
                raise ValueError("形状含非数值参数")
        except (TypeError, ValueError):
            raise ValueError("形状含非数值参数")
    return stype


def erase_map_pgm(map_dir: str, shapes: list, paint_rects: list = None,
                  erase_unknown: bool = False, backup: bool = True) -> dict:
    """在 <map_dir>/map.pgm 上做一次"擦除 + 反向设置障碍"改图

    - shapes 为擦除形状（世界坐标, m）: 把形状内的障碍像素(0)擦成空闲(254)；
      也可不传（留空 list）。
    - paint_rects 为矩形列表（世界坐标, m, 对角线两点即可）: 把矩形内原本
      "空闲(254)/未知(205, 需 erase_unknown)" 的像素反向涂成障碍(0)。
      反向涂障用于"设置障碍区"，与擦除可在同一次调用内混合（重叠处以后者为最终态）。

    Args:
        map_dir: 地图目录（内含 map.pgm + map.yaml）
        shapes:  擦除形状列表，元素:
                 {"type":"circle", "x":.., "y":.., "radius":..}
                 {"type":"rect", "x0":..,"y0":..,"x1":..,"y1":..}
                 {"type":"polygon", "points":[[x,y],...]}
        paint_rects: 涂障矩形列表，元素 {"x0":..,"y0":..,"x1":..,"y1":..}
        erase_unknown: 是否连同未知(205)一起处理（擦除时一并擦掉；涂障时把
                       未知也涂成障碍）
        backup: 写盘前备份 map.pgm → map.pgm.bak_<时间戳>

    Returns:
        {"erased": 擦除像素数, "painted": 涂障像素数, "width": w, "height": h,
         "backup": 备份文件名或 None, "shapes": 有效形状数, "paint_rects": 有效矩形数}
    """
    import shutil
    import time as _time

    shapes = shapes or []
    paint_rects = paint_rects or []
    if not isinstance(shapes, list) or not isinstance(paint_rects, list):
        raise ValueError("shapes / paint_rects 必须是列表")
    if not shapes and not paint_rects:
        raise ValueError("shapes 与 paint_rects 至少一项非空")
    # 先整体校验，避免改到一半抛错留下半擦除文件
    for shape in shapes:
        if not isinstance(shape, dict):
            raise ValueError("每个擦除形状必须是对象 {type, ...}")
        _shape_in_world(shape)
    for pr in paint_rects:
        if not isinstance(pr, dict):
            raise ValueError("每个涂障矩形必须是对象")
        for k in ("x0", "y0", "x1", "y1"):
            try:
                if pr.get(k) is None or not math.isfinite(float(pr.get(k))):
                    raise ValueError
            except (TypeError, ValueError):
                raise ValueError(f"涂障矩形缺少合法数值参数 {k}")

    yaml_path = os.path.join(map_dir, "map.yaml")
    pgm_path = os.path.join(map_dir, "map.pgm")
    if not os.path.isfile(yaml_path) or not os.path.isfile(pgm_path):
        raise FileNotFoundError(f"地图文件不完整: {map_dir}")

    meta = parse_map_yaml(yaml_path)
    res = float(meta.get("resolution", 0.0))
    origin = parse_origin(meta)
    if res <= 0:
        raise ValueError("map.yaml resolution 无效")

    with open(pgm_path, 'rb') as f:
        pgm_bytes = f.read()
    w, h, pixels = parse_pgm(pgm_bytes)
    if len(pixels) < w * h:
        raise ValueError(f"PGM 像素不完整: {len(pixels)} < {w}*{h}")

    data = bytearray(pixels[:w * h])
    ox, oy = origin[0], origin[1]

    def _col_in(x):
        return int(math.floor((x - ox) / res))

    def _row_in(y):
        # row=0 在图像顶行, wy 越大 row 越小 (world_to_pixel 语义)
        return int(math.floor((oy + (h - 1) * res - y) / res + 1e-6))

    erased = 0
    shape_ok = 0
    for shape in shapes:
        stype = _shape_in_world(shape)
        if stype == "circle":
            cx, cy, rad = (float(shape["x"]), float(shape["y"]), float(shape["radius"]))
            if rad <= 0:
                raise ValueError("circle radius 必须 > 0")
            c0, r0 = _col_in(cx - rad), _row_in(cy + rad)
            c1, r1 = _col_in(cx + rad) + 1, _row_in(cy - rad) + 1
            rpx2 = (rad / res) ** 2
            pcx = (cx - ox) / res
            pcy = (h - 1) - (cy - oy) / res  # 像素坐标(浮点, 行向下)
        elif stype == "rect":
            x0, y0, x1, y1 = (float(shape[k]) for k in ("x0", "y0", "x1", "y1"))
            if x1 < x0 or y1 < y0:
                x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
            c0, r0 = _col_in(x0), _row_in(y1)
            c1, r1 = _col_in(x1) + 1, _row_in(y0) + 1
        else:
            pts = [(float(p[0]), float(p[1])) for p in shape["points"]]
            poly_px = []
            for (px_, py_) in pts:
                poly_px.append((_col_in(px_), _row_in(py_)))
            xs = [p[0] for p in poly_px]
            ys = [p[1] for p in poly_px]
            c0, r0, c1, r1 = min(xs), min(ys), max(xs) + 1, max(ys) + 1

        c0 = max(0, min(c0, w - 1))
        c1 = max(1, min(c1, w))
        r0 = max(0, min(r0, h - 1))
        r1 = max(1, min(r1, h))
        if c1 <= c0 or r1 <= r0:
            continue

        def _hit(col, row):
            if stype == "circle":
                dc = col - pcx
                dr = row - pcy
                return dc * dc + dr * dr <= rpx2
            if stype == "rect":
                return True  # bbox 即矩形
            # polygon 射线法
            inside = False
            n = len(poly_px)
            j = n - 1
            for i in range(n):
                xi, yi = poly_px[i]
                xj, yj = poly_px[j]
                if (yi > row) != (yj > row) and \
                        col < (xj - xi) * (row - yi) / (yj - yi + 1e-12) + xi:
                    inside = not inside
                j = i
            return inside

        for row in range(r0, r1):
            base = row * w
            for col in range(c0, c1):
                if not _hit(col, row):
                    continue
                idx = base + col
                v = data[idx]
                if is_obstacle_px(v) or (erase_unknown and v == PGM_UNKNOWN):
                    data[idx] = PGM_FREE
                    erased += 1
        shape_ok += 1

    # 反向：把涂障矩形内的空闲(PGM_FREE)/未知(PGM_UNKNOWN,可选) 像素写成障碍(PGM_OCCUPIED)
    painted = 0
    pr_ok = 0
    for pr in paint_rects:
        x0, y0, x1, y1 = (float(pr[k]) for k in ("x0", "y0", "x1", "y1"))
        if x1 < x0 or y1 < y0:
            x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
        c0 = max(0, min(_col_in(x0), w - 1))
        c1 = max(1, min(_col_in(x1) + 1, w))
        r0 = max(0, min(_row_in(y1), h - 1))
        r1 = max(1, min(_row_in(y0) + 1, h))
        if c1 <= c0 or r1 <= r0:
            continue
        for row in range(r0, r1):
            base = row * w
            for col in range(c0, c1):
                idx = base + col
                v = data[idx]
                # is_free_px: >= 250 视为空闲(254 近白)；其它非 0/205 值不处理，保持安全
                if is_free_px(v) or (erase_unknown and v == PGM_UNKNOWN):
                    data[idx] = PGM_OCCUPIED
                    painted += 1
        pr_ok += 1

    if erased == 0 and painted == 0:
        return {"erased": 0, "painted": 0, "width": w, "height": h,
                "backup": None, "shapes": shape_ok, "paint_rects": pr_ok}

    bak_name = None
    if backup:
        bak_name = "map.pgm.bak_" + _time.strftime("%Y%m%d_%H%M%S")
        try:
            shutil.copyfile(pgm_path, os.path.join(map_dir, bak_name))
        except OSError as e:
            bak_name = None
            raise OSError(f"备份地图失败: {e}")

    write_pgm(pgm_path, w, h, bytes(data))
    return {"erased": erased, "painted": painted, "width": w, "height": h,
            "backup": bak_name, "shapes": shape_ok, "paint_rects": pr_ok}
