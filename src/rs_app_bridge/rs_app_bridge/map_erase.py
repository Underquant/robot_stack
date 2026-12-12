"""手动改图：在世界坐标系下擦除障碍 / 反向补障，写回地图 PGM。

协议对齐 robot-controller 的 sbkit.ros.utils.map_erase（api-usage.md §9.8）：
  shapes      擦除形状（世界坐标, m）
    {"type":"circle","x":..,"y":..,"radius":..}
    {"type":"rect","x0":..,"y0":..,"x1":..,"y1":..}
    {"type":"polygon","points":[[x,y], ...]}
  paint_rects 补障矩形（世界坐标, m，对角线两点即可）
  erase_unknown  是否一并处理未知格(205)

像素语义跟 grid_map.from_image / 参考实现保持一致：
  0=障碍、205=未知、>=250=空闲；擦除把障碍写成 254，补障把空闲写成 0。
其它灰度值一律不动，避免把未识别像素误判成墙。
坐标换算：row=0 是图像顶行，wy 越大 row 越小（与 /slam/map/nav 同一约定）。

写盘前备份原图，原子替换；成功后清掉地图栅格缓存，让下一次 /slam/map/nav
立刻拿到改后的栅格（_load_grid 是 lru_cache，不清会继续返回旧图）。
"""
import math
import os
import shutil
import time
from tempfile import NamedTemporaryFile

from PIL import Image

from . import map_store as ms

PGM_OCCUPIED = 0
PGM_UNKNOWN = 205
PGM_FREE = 254
PGM_FREE_MIN = 250


def _number(value):
    """数值校验：返回 float 或 None（None 表示非法）。"""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _validate(shapes, paint_rects):
    """整体校验，避免改到一半抛异常留下半擦除文件。返回规范化后的两份列表。"""
    if not isinstance(shapes, list) or not isinstance(paint_rects, list):
        raise ValueError('shapes / paint_rects 必须是列表')
    if not shapes and not paint_rects:
        raise ValueError('shapes 与 paint_rects 至少一项非空')

    out_shapes = []
    for shape in shapes:
        if not isinstance(shape, dict):
            raise ValueError('每个擦除形状必须是对象 {type, ...}')
        kind = str(shape.get('type', '')).strip().lower()
        if kind not in ('circle', 'rect', 'polygon'):
            raise ValueError(f"不支持的形状类型: {shape.get('type')!r}")
        if kind == 'circle':
            x, y, radius = (_number(shape.get(k)) for k in ('x', 'y', 'radius'))
            if None in (x, y, radius) or radius <= 0:
                raise ValueError('circle 需要有限的 x/y 且 radius > 0')
            out_shapes.append((kind, (x, y, radius)))
        elif kind == 'rect':
            vals = tuple(_number(shape.get(k)) for k in ('x0', 'y0', 'x1', 'y1'))
            if None in vals:
                raise ValueError('rect 需要有限的 x0/y0/x1/y1')
            x0, y0, x1, y1 = vals
            out_shapes.append((kind, (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))))
        else:
            pts = shape.get('points')
            if not isinstance(pts, list) or len(pts) < 3:
                raise ValueError('polygon 至少需要 3 个点')
            poly = []
            for pt in pts:
                if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                    raise ValueError('polygon 点必须是 [x, y]')
                x, y = _number(pt[0]), _number(pt[1])
                if x is None or y is None:
                    raise ValueError('polygon 点必须是有限数值')
                poly.append((x, y))
            out_shapes.append((kind, poly))

    out_rects = []
    for rect in paint_rects:
        if not isinstance(rect, dict):
            raise ValueError('每个补障矩形必须是对象')
        vals = tuple(_number(rect.get(k)) for k in ('x0', 'y0', 'x1', 'y1'))
        if None in vals:
            raise ValueError('补障矩形需要有限的 x0/y0/x1/y1')
        x0, y0, x1, y1 = vals
        out_rects.append((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
    return out_shapes, out_rects


def _inside_polygon(poly_px, col, row):
    """射线法判断像素中心是否落在多边形内。"""
    inside = False
    n = len(poly_px)
    j = n - 1
    for i in range(n):
        xi, yi = poly_px[i]
        xj, yj = poly_px[j]
        if (yi > row) != (yj > row) and col < (xj - xi) * (row - yi) / (yj - yi + 1e-12) + xi:
            inside = not inside
        j = i
    return inside


def _write_backup_and_pgm(image_path, data, width, height, backup=True):
    """备份原图 → 临时文件写新图 → os.replace 原子替换。"""
    bak_name = None
    directory = os.path.dirname(image_path)
    if backup:
        stamp = time.strftime('%Y%m%d_%H%M%S')
        bak_name = os.path.basename(image_path) + '.bak_' + stamp
        try:
            shutil.copyfile(image_path, os.path.join(directory, bak_name))
        except OSError as error:
            raise OSError(f'备份地图失败: {error}') from error

    tmp_path = None
    try:
        with NamedTemporaryFile(dir=directory, prefix='.map-erase-', suffix='.pgm',
                                delete=False) as stream:
            tmp_path = stream.name
        Image.frombytes('L', (width, height), bytes(data)).save(tmp_path, format='PPM')
        os.replace(tmp_path, image_path)
        tmp_path = None
    finally:
        if tmp_path and os.path.exists(tmp_path):
            os.unlink(tmp_path)
    return bak_name


def erase_map(name, shapes, paint_rects=None, erase_unknown=False, backup=True):
    """在指定地图上做一次擦除 + 补障。返回与参考实现同名的统计字段。"""
    if not ms.valid_name(name):
        raise ValueError('地图名称不合法')
    files = ms.files_of(name)
    if not os.path.isfile(files['yaml']) or not os.path.isfile(files['pgm']):
        raise FileNotFoundError(f'地图 {name} 缺少 map.pgm / map.yaml')

    shapes, rects = _validate(shapes or [], paint_rects or [])
    meta = ms.read_yaml(name)
    try:
        resolution = float(meta['resolution'])
        origin = meta['origin']
        ox, oy = float(origin[0]), float(origin[1])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'地图 resolution/origin 无效: {error}') from error
    if resolution <= 0:
        raise ValueError('地图 resolution 必须 > 0')

    image_path = ms.image_path(name, meta)
    with Image.open(image_path) as image:
        width, height = image.size
        data = bytearray(image.convert('L').tobytes())
    if len(data) < width * height:
        raise ValueError(f'PGM 像素不完整: {len(data)} < {width}*{height}')

    def _col(x):
        return int(math.floor((x - ox) / resolution))

    def _row(y):
        return int(math.floor((oy + (height - 1) * resolution - y) / resolution + 1e-6))

    def _bbox(c0, r0, c1, r1):
        c0 = max(0, min(c0, width - 1))
        c1 = max(1, min(c1, width))
        r0 = max(0, min(r0, height - 1))
        r1 = max(1, min(r1, height))
        return c0, r0, c1, r1

    erased = 0
    for kind, params in shapes:
        if kind == 'circle':
            cx, cy, radius = params
            c0, r0 = _col(cx - radius), _row(cy + radius)
            c1, r1 = _col(cx + radius) + 1, _row(cy - radius) + 1
            radius_px2 = (radius / resolution) ** 2
            pcx = (cx - ox) / resolution
            pcy = (height - 1) - (cy - oy) / resolution
        elif kind == 'rect':
            x0, y0, x1, y1 = params
            c0, r0, c1, r1 = _col(x0), _row(y1), _col(x1) + 1, _row(y0) + 1
        else:
            poly_px = [(_col(x), _row(y)) for x, y in params]
            c0 = min(p[0] for p in poly_px)
            r0 = min(p[1] for p in poly_px)
            c1 = max(p[0] for p in poly_px) + 1
            r1 = max(p[1] for p in poly_px) + 1

        c0, r0, c1, r1 = _bbox(c0, r0, c1, r1)
        if c1 <= c0 or r1 <= r0:
            continue
        for row in range(r0, r1):
            base = row * width
            for col in range(c0, c1):
                if kind == 'circle':
                    dc, dr = col - pcx, row - pcy
                    hit = dc * dc + dr * dr <= radius_px2
                elif kind == 'rect':
                    hit = True  # rect 的 bbox 就是矩形本身
                else:
                    hit = _inside_polygon(poly_px, col, row)
                if not hit:
                    continue
                idx = base + col
                value = data[idx]
                if value == PGM_OCCUPIED or (erase_unknown and value == PGM_UNKNOWN):
                    data[idx] = PGM_FREE
                    erased += 1

    painted = 0
    for x0, y0, x1, y1 in rects:
        c0, r0, c1, r1 = _bbox(_col(x0), _row(y1), _col(x1) + 1, _row(y0) + 1)
        if c1 <= c0 or r1 <= r0:
            continue
        for row in range(r0, r1):
            base = row * width
            for col in range(c0, c1):
                idx = base + col
                value = data[idx]
                if value >= PGM_FREE_MIN or (erase_unknown and value == PGM_UNKNOWN):
                    data[idx] = PGM_OCCUPIED
                    painted += 1

    result = {'erased': erased, 'painted': painted, 'width': width, 'height': height,
              'backup': None, 'shapes': len(shapes), 'paint_rects': len(rects)}
    if erased == 0 and painted == 0:
        return result
    result['backup'] = _write_backup_and_pgm(image_path, data, width, height, backup)
    # _load_grid 以 mtime 为缓存键，显式清一次保证 /slam/map/nav 立即看到新栅格。
    ms._load_grid.cache_clear()
    return result
