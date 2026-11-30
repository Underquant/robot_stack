"""Build a compact 3D point-cloud preview from a saved PCL map."""

from __future__ import annotations

import struct
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


_MAGIC = b"SB3D"
_VERSION = 1
_HEADER = struct.Struct("<4sHHI7f")


def _lzf_decompress(data: bytes, expected_size: int) -> bytes:
    """Decode the LZF stream used by PCL binary_compressed PCD files."""
    out = bytearray(expected_size)
    src = 0
    dst = 0
    while src < len(data):
        ctrl = data[src]
        src += 1
        if ctrl < 32:
            length = ctrl + 1
            if src + length > len(data) or dst + length > expected_size:
                raise ValueError("invalid LZF literal")
            out[dst:dst + length] = data[src:src + length]
            src += length
            dst += length
            continue

        length = ctrl >> 5
        ref = dst - ((ctrl & 0x1F) << 8) - 1
        if length == 7:
            if src >= len(data):
                raise ValueError("truncated LZF length")
            length += data[src]
            src += 1
        if src >= len(data):
            raise ValueError("truncated LZF back-reference")
        ref -= data[src]
        src += 1
        length += 2
        if ref < 0 or dst + length > expected_size:
            raise ValueError("invalid LZF back-reference")
        for _ in range(length):
            out[dst] = out[ref]
            dst += 1
            ref += 1
    if dst != expected_size:
        raise ValueError(f"LZF output {dst} != expected {expected_size}")
    return bytes(out)


def _parse_pcd(path: Path) -> dict[str, np.ndarray]:
    raw = path.read_bytes()
    data_pos = raw.find(b"DATA ")
    if data_pos < 0:
        raise ValueError("PCD DATA header missing")
    line_end = raw.find(b"\n", data_pos)
    if line_end < 0:
        raise ValueError("PCD DATA header truncated")

    header: dict[str, str] = {}
    for line in raw[:line_end].decode("ascii", "replace").splitlines():
        text = line.strip()
        if not text or text.startswith("#"):
            continue
        key, _, value = text.partition(" ")
        header[key.upper()] = value.strip()

    fields = header["FIELDS"].split()
    sizes = [int(value) for value in header["SIZE"].split()]
    types = header["TYPE"].split()
    counts = [int(value) for value in header.get(
        "COUNT", " ".join(["1"] * len(fields))
    ).split()]
    points = int(header["POINTS"])
    payload = raw[line_end + 1:]
    mode = header["DATA"]

    dtype_map = {
        ("F", 4): "<f4",
        ("F", 8): "<f8",
        ("U", 1): "<u1",
        ("U", 2): "<u2",
        ("U", 4): "<u4",
        ("I", 1): "<i1",
        ("I", 2): "<i2",
        ("I", 4): "<i4",
    }
    field_dtypes = []
    for kind, size in zip(types, sizes):
        dtype = dtype_map.get((kind, size))
        if dtype is None:
            raise ValueError(f"unsupported PCD type {kind}{size}")
        field_dtypes.append(np.dtype(dtype))

    columns: dict[str, np.ndarray] = {}
    if mode == "binary_compressed":
        compressed_size, uncompressed_size = struct.unpack("<II", payload[:8])
        stream = _lzf_decompress(payload[8:8 + compressed_size], uncompressed_size)
        offset = 0
        for field, dtype, count in zip(fields, field_dtypes, counts):
            width = dtype.itemsize * count
            section = stream[offset:offset + points * width]
            if len(section) != points * width:
                raise ValueError(f"PCD field {field} truncated")
            values = np.frombuffer(section, dtype=dtype, count=points * count)
            columns[field] = values.reshape(points, count)[:, 0].copy()
            offset += points * width
    elif mode == "binary":
        dtype = np.dtype({
            "names": fields,
            "formats": [
                np.dtype((field_dtype, (count,)) if count > 1 else field_dtype)
                for field_dtype, count in zip(field_dtypes, counts)
            ],
            "offsets": np.cumsum([0] + [
                field_dtype.itemsize * count
                for field_dtype, count in zip(field_dtypes[:-1], counts[:-1])
            ]).tolist(),
            "itemsize": sum(
                field_dtype.itemsize * count
                for field_dtype, count in zip(field_dtypes, counts)
            ),
        })
        rows = np.frombuffer(payload, dtype=dtype, count=points)
        for field in fields:
            columns[field] = rows[field][:, 0].copy() if rows[field].ndim > 1 else rows[field].copy()
    elif mode == "ascii":
        values = np.loadtxt(
            payload.decode("ascii", "replace").splitlines(),
            dtype=np.float64,
            ndmin=2,
        )
        current = 0
        for field, count in zip(fields, counts):
            values_col = values[:, current]
            current += count
            columns[field] = values_col.copy()
    else:
        raise ValueError(f"unsupported PCD DATA mode {mode}")

    for required in ("x", "y", "z"):
        if required not in columns:
            raise ValueError(f"PCD missing field {required}")
    return columns


def build_map_pointcloud_preview(
    pcd_path: str | Path,
    *,
    voxel_size: float = 0.25,
    max_points: int = 90_000,
) -> bytes:
    """Voxel-downsample a PCD and encode the App's compact SB3D payload."""
    columns = _parse_pcd(Path(pcd_path))
    xyz = np.column_stack((columns["x"], columns["y"], columns["z"])).astype(
        np.float64, copy=False
    )
    valid = np.isfinite(xyz).all(axis=1)
    xyz = xyz[valid]
    if len(xyz) == 0:
        raise ValueError("PCD contains no finite XYZ points")

    minimum = xyz.min(axis=0)
    maximum = xyz.max(axis=0)
    stride = max(float(voxel_size), 0.05)
    selected = np.arange(len(xyz))
    for _ in range(8):
        keys = np.floor((xyz - minimum) / stride).astype(np.int64)
        _, selected = np.unique(keys, axis=0, return_index=True)
        if len(selected) <= max_points:
            break
        stride *= 1.15

    selected = np.sort(selected)
    points = xyz[selected].astype("<f4", copy=False)
    header = _HEADER.pack(
        _MAGIC,
        _VERSION,
        _HEADER.size,
        len(points),
        float(minimum[0]),
        float(minimum[1]),
        float(minimum[2]),
        float(maximum[0]),
        float(maximum[1]),
        float(maximum[2]),
        float(stride),
    )
    return header + points.tobytes(order="C")


def render_pointcloud_thumbnail(
    pcd_path: str | Path,
    output_path: str | Path,
    *,
    width: int = 640,
    height: int = 420,
) -> str:
    """Render a fixed oblique 3D thumbnail from a saved PCD."""
    payload = build_map_pointcloud_preview(
        pcd_path, voxel_size=0.32, max_points=55_000
    )
    _, _, _, count, min_x, min_y, min_z, max_x, max_y, max_z, _ = (
        _HEADER.unpack(payload[: _HEADER.size])
    )
    xyz = np.frombuffer(
        payload[_HEADER.size: _HEADER.size + count * 12],
        dtype="<f4",
    ).reshape(count, 3).astype(np.float64)

    center = np.array([
        (min_x + max_x) * 0.5,
        (min_y + max_y) * 0.5,
        (min_z + max_z) * 0.5,
    ])
    local = xyz - center
    yaw = np.deg2rad(-33.0)
    elevation = np.deg2rad(28.0)
    cy, sy = np.cos(yaw), np.sin(yaw)
    ce, se = np.cos(elevation), np.sin(elevation)
    xr = local[:, 0] * cy - local[:, 1] * sy
    yr = local[:, 0] * sy + local[:, 1] * cy
    screen_x = xr
    screen_y = -(local[:, 2] * ce + yr * se)

    span_x = max(float(np.ptp(screen_x)), 1e-3)
    span_y = max(float(np.ptp(screen_y)), 1e-3)
    scale = min((width - 36) / span_x, (height - 36) / span_y)
    px = np.rint((screen_x - np.min(screen_x)) * scale + 18).astype(np.int32)
    py = np.rint((screen_y - np.min(screen_y)) * scale + 18).astype(np.int32)

    image = Image.new("RGB", (width, height), (20, 25, 34))
    draw = ImageDraw.Draw(image)
    z_span = max(float(max_z - min_z), 1e-3)
    normalized = np.clip((local[:, 2] - (min_z - center[2])) / z_span, 0.0, 0.999)
    palette = [
        (91, 196, 255),
        (65, 210, 180),
        (105, 220, 125),
        (220, 210, 90),
        (255, 170, 70),
        (245, 105, 100),
        (220, 105, 210),
        (180, 155, 255),
    ]
    buckets = (normalized * len(palette)).astype(np.int32)
    for bucket, color in enumerate(palette):
        mask = buckets == bucket
        for x, y in zip(px[mask].tolist(), py[mask].tolist()):
            draw.point((x, y), fill=color)

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out, format="PNG", optimize=True)
    return str(out)
