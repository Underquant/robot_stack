"""
PGM 地图转换工具
将 ROS map_server 保存的 .pgm + .yaml 转为前端可用的占据栅格格式

- PGM 像素 (0~255) → Occupancy (0=free, 1~100=occupied, 255=unknown)
- 支持 trinary / 标准阈值两种模式
"""

import base64
import glob
import json
import os
import struct
import zlib
import yaml
from typing import Optional, Tuple

from ...common import log, ok_result, err_result


_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ── 地图元数据缺省值（yaml 缺字段/解析失败时的统一回退，替代散落的字面量）──
DEFAULT_MAP_ORIGIN = [-18.4, -54.4, 0.0]
DEFAULT_MAP_RESOLUTION = 0.05

# ── PGM 像素语义（trinary 口径的唯一定义）──
#
# trinary 模式下 PGM 像素值自带语义，全仓只有 3 个写出值 + 1 条读判据：
#   0 = 障碍(黑)   205 = 未知(灰)   254 = 空闲(近白)
# 读空闲用 ">= 250" 而非 "== 254" —— 上游可能把空闲写成 250/251/254，这几档语义
# 相同；写出时一律写 PGM_FREE。
#
# 判定必须全链一致：历史上出现过"App 上看着是墙、车机判成空闲"直接穿障，起因就是
# 某一处写了 img < 50 而不是 == 0（见 robot_actions/map_store.py 文件头）。原先
# map_erase / map_post_gen 各抄了一份字面量，现统一从这里取。
#
# 注意："未知"故意没有判定函数 —— 两处语义本就不同：pgm_to_occupancy 把"既非 0 也
# 非空闲"全算未知，而 map_erase 只认正好 PGM_UNKNOWN、其余值一律不动以保安全。
# 合成一个函数必然改变其中一方的行为，故各自保留原写法。
PGM_OCCUPIED = 0
PGM_UNKNOWN = 205
PGM_FREE = 254
PGM_FREE_MIN = 250


def is_obstacle_px(v):
    """PGM 像素是否障碍（trinary：只有 0 是障碍）"""
    return v == PGM_OCCUPIED


def is_free_px(v):
    """PGM 像素是否空闲（trinary：>= PGM_FREE_MIN）"""
    return v >= PGM_FREE_MIN


def parse_origin(meta: dict, default: Optional[list] = None) -> list:
    """解析地图 yaml 的 origin 字段 → [x, y, theta]

    兼容 list（yaml.safe_load 产物）与字符串（手写行解析 "[-18.4, -54.4, 0.0]"）两种形态；
    字段缺失或解析失败时回退 default（缺省 DEFAULT_MAP_ORIGIN）。
    """
    fallback = list(default) if default is not None else list(DEFAULT_MAP_ORIGIN)
    raw = meta.get("origin") if isinstance(meta, dict) else None
    if isinstance(raw, str):
        try:
            raw = json.loads(raw.replace("'", '"'))
        except ValueError:
            return fallback
    if isinstance(raw, (list, tuple)) and len(raw) >= 2:
        try:
            return [float(raw[0]), float(raw[1]),
                    float(raw[2]) if len(raw) > 2 else 0.0]
        except (TypeError, ValueError):
            return fallback
    return fallback


def _get_default_maps_dir() -> str:
    """获取默认地图保存目录"""
    from ...common import get_config_path
    return get_config_path("dir_map", os.path.join(_PROJECT_ROOT, "maps"), "ROBOT_MAP_DIR")


def load_map_from_file(name: str = None, maps_dir: str = None) -> dict:
    """按名称（或按修改时间取最新）加载已保存的地图文件

    返回 YAML 元数据 + PGM base64，供调用方自行解析处理。
    """
    maps_dir = maps_dir or _get_default_maps_dir()
    if not os.path.isdir(maps_dir):
        return err_result(f"地图目录不存在: {maps_dir}")

    pgm_path = yaml_path = None

    if name:
        yaml_path = os.path.join(maps_dir, name, "map.yaml")
        pgm_path = os.path.join(maps_dir, name, "map.pgm")
        if not os.path.isfile(yaml_path) or not os.path.isfile(pgm_path):
            yaml_path = os.path.join(maps_dir, f"{name}.yaml")
            pgm_path = os.path.join(maps_dir, f"{name}.pgm")
    else:
        dirs = sorted(glob.glob(os.path.join(maps_dir, "map_*")), key=os.path.getmtime, reverse=True)
        for d in dirs:
            if os.path.isdir(d):
                yaml_path = os.path.join(d, "map.yaml")
                pgm_path = os.path.join(d, "map.pgm")
                if os.path.isfile(yaml_path) and os.path.isfile(pgm_path):
                    name = os.path.basename(d)
                    break
        if not yaml_path:
            yaml_files = sorted(glob.glob(os.path.join(maps_dir, "*.yaml")), key=os.path.getmtime, reverse=True)
            if yaml_files:
                yaml_path = yaml_files[0]
                pgm_path = yaml_path.replace(".yaml", ".pgm")
                name = os.path.splitext(os.path.basename(yaml_path))[0]

    if not yaml_path or not os.path.isfile(yaml_path) or not os.path.isfile(pgm_path):
        return err_result(f"地图文件不完整: {name or '未知'}")

    meta = parse_map_yaml(yaml_path)

    with open(pgm_path, 'rb') as f:
        raw = f.read()

    return ok_result({
        "name": name,
        "meta": meta,
        "pgm_base64": base64.b64encode(raw).decode('ascii'),
    })


def parse_pgm(pgm_bytes: bytes) -> tuple:
    """解析 PGM 二进制数据

    Args:
        pgm_bytes: 完整 PGM 文件字节（含头部）

    Returns:
        (width, height, pixel_data)  — pixel_data 为 bytes 类型
    """
    pos = 0
    # 跳过 magic number 行（P5 / P2）
    while pos < len(pgm_bytes) and pgm_bytes[pos:pos + 1] != b'\n':
        pos += 1
    pos += 1
    # 跳过注释行
    while pos < len(pgm_bytes) and pgm_bytes[pos:pos + 1] == b'#':
        while pos < len(pgm_bytes) and pgm_bytes[pos:pos + 1] != b'\n':
            pos += 1
        pos += 1
    # 读取宽高
    dim_str = b''
    while pos < len(pgm_bytes) and pgm_bytes[pos:pos + 1] != b'\n':
        dim_str += pgm_bytes[pos:pos + 1]
        pos += 1
    pos += 1
    dims = dim_str.decode().strip().split()
    w, h = int(dims[0]), int(dims[1])
    # 跳过 maxval 行
    while pos < len(pgm_bytes) and pgm_bytes[pos:pos + 1] != b'\n':
        pos += 1
    pos += 1
    pixels = pgm_bytes[pos:]
    return w, h, pixels


def pgm_to_occupancy(pixels: bytes, w: int, h: int, meta: dict) -> bytearray:
    """将 PGM 像素数据转为占据栅格

    Args:
        pixels: PGM 像素字节流（长度应 >= w*h）
        w, h  : 地图宽高（像素数）
        meta  : YAML 元数据字典，需要以下字段:
                - mode: "trinary" | 其他
                - occupied_thresh: float, 默认 0.65
                - free_thresh: float, 默认 0.196

    Returns:
        bytearray — 0=free, 1~100=occupied, 255=unknown
    """
    occ_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.196))
    pgm_mode = str(meta.get("mode", "trinary")).strip().lower()

    occ = bytearray()
    if pgm_mode == "trinary":
        # trinary 模式：PGM 像素值具有特定语义（见文件头「PGM 像素语义」）
        #   0   = 占据（黑）
        #   205 = 未知（灰）
        #   254 = 空闲（近白）
        for i in range(w * h):
            v = pixels[i] if i < len(pixels) else 255
            if is_obstacle_px(v):
                occ.append(100)   # 占据
            elif is_free_px(v):
                occ.append(0)     # 空闲
            else:
                occ.append(255)   # 未知
    else:
        # 标准模式：使用 free_thresh / occ_thresh 阈值判定
        for i in range(w * h):
            v = pixels[i] if i < len(pixels) else 255
            if v > 255:
                v = 255
            normalized = (255 - v) / 255.0
            if normalized >= occ_thresh:
                occ.append(min(100, round(normalized * 100)))
            elif normalized <= free_thresh:
                occ.append(0)
            else:
                occ.append(255)

    return occ


def encode_occupancy(occ: bytearray) -> str:
    """将占据栅格数据 base64 编码为字符串"""
    return base64.b64encode(bytes(occ)).decode('ascii')


def downsample_occupancy(occ, w, h, scale):
    # 注意: 不写类型注解 — Cython 编译会把 bytes 注解强类型化,
    # 实参 bytearray(pgm_to_occupancy 返回) 会被拒 TypeError
    """将占据栅格按 scale x scale 块降采样，保持 trinary 语义

    规则（保守）：
    - 块内含任意障碍(100)   → 100 障碍（不放过细障碍）
    - 块内含空闲(0) 无障碍  → 0   空闲
    - 其余                  → 255 未知

    Returns:
        (downsampled_bytes, new_w, new_h)  — new_w = w // scale, new_h = h // scale
    """
    if scale <= 1:
        return bytearray(occ), w, h
    nw = w // scale
    nh = h // scale
    if nw < 1 or nh < 1:
        return bytearray(occ), w, h
    out = bytearray()
    append = out.append
    for ry in range(nh):
        y0 = ry * scale
        y1 = y0 + scale
        for rx in range(nw):
            x0 = rx * scale
            occ_found = False
            free_found = False
            for y in range(y0, y1):
                row = occ[y * w + x0: y * w + x0 + scale]
                if 100 in row:
                    occ_found = True
                    break
                if 0 in row:
                    free_found = True
            if occ_found:
                append(100)
            elif free_found:
                append(0)
            else:
                append(255)
    return out, nw, nh


def fit_occupancy_size(occ, w, h, max_pixels=3_000_000):
    """若占据栅格面积超过 max_pixels，按比例降采样并返回 (occ, w, h, scale)

    用于限制 /map/nav 等接口的响应体积：4400x6510 的畸形地图 occ 达 28MB,
    base64 后 38MB 会导致 App 端 OutOfMemoryError。

    scale 采用向上取整并校验最终格数：直接 int(sqrt(...)) 截断会漏掉
    "降采样后仍超上限" 的尺寸（如 5000x5000 → scale=2 → 2500x2500=625 万）。
    """
    if w * h <= max_pixels:
        return occ, w, h, 1
    scale = max(2, int((w * h / max_pixels) ** 0.5))
    # 整除会丢边，必须按实际输出的 nw*nh 回验，直到真正压进预算
    while (w // scale) * (h // scale) > max_pixels:
        scale += 1
    return downsample_occupancy(occ, w, h, scale) + (scale,)


def parse_map_yaml(yaml_source) -> dict:
    """解析地图 YAML 文件

    Args:
        yaml_source: YAML 文件路径（str）或 YAML 字节数据（bytes）

    Returns:
        dict — 包含以下字段:
            - image: PGM 文件路径
            - resolution: 分辨率 (m/pixel)
            - origin: 原点坐标 [x, y, theta]
            - occupied_thresh: 占据阈值 (0~1)
            - free_thresh: 空闲阈值 (0~1)
            - mode: "trinary" | "scale" | "raw"
    """
    if isinstance(yaml_source, str):
        with open(yaml_source, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
    elif isinstance(yaml_source, bytes):
        data = yaml.safe_load(yaml_source.decode('utf-8'))
    else:
        data = {}

    meta = {
        "image": data.get("image", ""),
        "resolution": float(data.get("resolution", 0.05)),
        "origin": data.get("origin", [0.0, 0.0, 0.0]),
        "occupied_thresh": float(data.get("occupied_thresh", 0.65)),
        "free_thresh": float(data.get("free_thresh", 0.196)),
        "mode": str(data.get("mode", "trinary")).strip().lower(),
    }
    return meta


def pixel_to_world(col: int, row: int, origin: list, resolution: float, height: int) -> Tuple[float, float]:
    """像素坐标 → 世界坐标

    Args:
        col: 像素列坐标（X方向）
        row: 像素行坐标（Y方向，图像坐标系）
        origin: 原点坐标 [x, y, theta]，theta 通常为0
        resolution: 分辨率 (m/pixel)
        height: 地图高度（像素数）

    Returns:
        (wx, wy) — 世界坐标
    """
    ox, oy = origin[0], origin[1]
    wx = ox + col * resolution
    wy = oy + (height - 1 - row) * resolution
    return wx, wy


def world_to_pixel(wx: float, wy: float, origin: list, resolution: float, height: int) -> Tuple[int, int]:
    """世界坐标 → 像素坐标

    Args:
        wx: 世界X坐标
        wy: 世界Y坐标
        origin: 原点坐标 [x, y, theta]，theta 通常为0
        resolution: 分辨率 (m/pixel)
        height: 地图高度（像素数）

    Returns:
        (col, row) — 像素坐标
    """
    ox, oy = origin[0], origin[1]
    col = round((wx - ox) / resolution)
    row = round(height - 1 - (wy - oy) / resolution)
    return col, row


# ═══════════════════════════════════════════════════════════════
# 地图缩略图生成（纯 Python，无需 Pillow）
# ═══════════════════════════════════════════════════════════════

_THUMB_MAX_WIDTH = 200   # 缩略图最大宽度
_THUMB_FILENAME = "thumb.png"


def _png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    """构建一个 PNG chunk: length + type + data + CRC"""
    length = struct.pack(">I", len(data))
    crc = struct.pack(">I", zlib.crc32(chunk_type + data) & 0xFFFFFFFF)
    return length + chunk_type + data + crc


def generate_thumbnail(pgm_path: str, thumb_path: str = None) -> str | None:
    """将 PGM 地图文件转为 PNG 缩略图

    Args:
        pgm_path: PGM 文件路径
        thumb_path: 输出 PNG 路径。为 None 时自动放在 PGM 同目录下

    Returns:
        生成的缩略图绝对路径，失败返回 None
    """
    if not os.path.isfile(pgm_path):
        return None

    try:
        with open(pgm_path, 'rb') as f:
            pgm_bytes = f.read()

        w, h, pixels = parse_pgm(pgm_bytes)

        # 计算缩略图尺寸（保持宽高比）
        if w > _THUMB_MAX_WIDTH:
            thumb_w = _THUMB_MAX_WIDTH
            thumb_h = max(1, round(h * _THUMB_MAX_WIDTH / w))
        else:
            thumb_w, thumb_h = w, h

        # 像素映射：PGM 值 → 索引色（判定与 pgm_to_occupancy 同源，见文件头「PGM 像素语义」）
        #   0   → 0 (黑色)   = 障碍
        #   205 → 1 (灰色)   = 未知
        #   254 → 2 (白色)   = 空闲
        #   其他 → 1 (灰色)
        def _map_px(v):
            if is_obstacle_px(v):
                return 0
            elif is_free_px(v):
                return 2
            else:
                return 1

        # 降采样生成缩略图像素
        scale_x = w / thumb_w
        scale_y = h / thumb_h
        raw_data = bytearray()
        for ty in range(thumb_h):
            src_y = min(int(ty * scale_y), h - 1)
            for tx in range(thumb_w):
                src_x = min(int(tx * scale_x), w - 1)
                idx = src_y * w + src_x
                px = pixels[idx] if idx < len(pixels) else 255
                raw_data.append(_map_px(px))

        # 构建 PNG（索引色 8-bit）
        # PNG 签名
        signature = b'\x89PNG\r\n\x1a\n'

        # IHDR: 宽、高、位深(8)、色彩类型(3=索引)、压缩(0)、滤波(0)、交错(0)
        ihdr_data = struct.pack(">IIBBBBB", thumb_w, thumb_h, 8, 3, 0, 0, 0)

        # PLTE: 3 色调色板 (R,G,B 各 1 byte)
        #   0: 黑色   (障碍)
        #   1: 灰色   (未知)
        #   2: 白色   (空闲)
        palette = bytes([
            40, 40, 40,     # 索引 0: 深灰色（障碍）
            160, 160, 160,  # 索引 1: 中灰色（未知）
            240, 240, 240,  # 索引 2: 近白色（空闲）
        ])

        # IDAT: 滤波 + 压缩像素行
        filtered = bytearray()
        for ty in range(thumb_h):
            filtered.append(0)  # None filter
            start = ty * thumb_w
            filtered.extend(raw_data[start:start + thumb_w])
        compressed = zlib.compress(bytes(filtered))

        png_bytes = (
            signature +
            _png_chunk(b'IHDR', ihdr_data) +
            _png_chunk(b'PLTE', palette) +
            _png_chunk(b'IDAT', compressed) +
            _png_chunk(b'IEND', b'')
        )

        if thumb_path is None:
            thumb_path = os.path.join(os.path.dirname(pgm_path), _THUMB_FILENAME)

        with open(thumb_path, 'wb') as f:
            f.write(png_bytes)

        return thumb_path

    except Exception as e:
        log("thumbnail", "ERROR", f"生成缩略图失败: {e}")
        return None


def generate_all_thumbnails(maps_dir: str = None) -> int:
    """为 maps_dir 下所有已有地图生成缩略图

    Args:
        maps_dir: 地图保存目录

    Returns:
        生成的缩略图数量
    """
    from ...common import get_config_path

    if maps_dir is None:
        maps_dir = get_config_path("dir_map", os.path.join(_PROJECT_ROOT, "maps"), "ROBOT_MAP_DIR")

    if not os.path.isdir(maps_dir):
        return 0

    count = 0
    for entry in sorted(os.listdir(maps_dir)):
        map_dir = os.path.join(maps_dir, entry)
        if not os.path.isdir(map_dir):
            continue
        pgm_path = os.path.join(map_dir, "map.pgm")
        thumb_path = os.path.join(map_dir, _THUMB_FILENAME)
        if os.path.isfile(pgm_path):
            result = generate_thumbnail(pgm_path, thumb_path)
            if result:
                count += 1
                log("thumbnail", "INFO", f"生成缩略图: {entry}")

    return count
