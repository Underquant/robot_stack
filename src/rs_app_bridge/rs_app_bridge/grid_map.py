"""Android occupancy grid format shared by the live and saved map routes."""
import base64
import math

from PIL import Image

_MAX_CELLS = 2_000_000


def encode_grid(pixels, width, height, resolution, origin_x, origin_y):
    """Encode north-first rows: free=0, occupied=1..100, unknown=255."""
    if width <= 0 or height <= 0 or len(pixels) != width * height:
        raise ValueError('栅格地图尺寸不正确')
    if resolution <= 0 or not all(math.isfinite(v) for v in (resolution, origin_x, origin_y)):
        raise ValueError('栅格地图坐标或分辨率无效')
    if width * height > _MAX_CELLS:
        scale = max(2, math.ceil(math.sqrt(width * height / _MAX_CELLS)))
        while math.ceil(width / scale) * math.ceil(height / scale) > _MAX_CELLS:
            scale += 1
        pixels, sampled_width, sampled_height = _downsample(pixels, width, height, scale)
        origin_y += (height - 1 - (sampled_height - 1) * scale) * resolution
        resolution *= scale
        width, height = sampled_width, sampled_height
    return {
        'available': True, 'width': width, 'height': height, 'resolution': resolution,
        'origin_x': origin_x, 'origin_y': origin_y,
        'data': base64.b64encode(pixels).decode('ascii'),
    }


def _downsample(pixels, width, height, scale):
    """Keep occupied cells even when a wall is thinner than the sampling step."""
    # Transform to priorities so min() chooses occupied, then free, then unknown.
    priorities = pixels.translate(bytes([254, *range(99, -1, -1), *([255] * 155)]))
    reduced = bytearray()
    for y in range(0, height, scale):
        rows = [priorities[row * width:(row + 1) * width]
                for row in range(y, min(y + scale, height))]
        for x in range(0, width, scale):
            priority = min(min(row[x:x + scale]) for row in rows)
            if priority < 100:
                reduced.append(100 - priority)
            else:
                reduced.append(0 if priority == 254 else 255)
    return reduced, math.ceil(width / scale), math.ceil(height / scale)


def from_ros(message):
    info = message.info
    width, height = info.width, info.height
    pixels = message.data.tobytes()
    # ROS starts at the southwest cell. Android uses the same row order as PGM.
    north_first = b''.join(pixels[row * width:(row + 1) * width]
                           for row in range(height - 1, -1, -1))
    return encode_grid(north_first, width, height, info.resolution,
                       info.origin.position.x, info.origin.position.y)


def from_image(path, metadata):
    mode = metadata.get('mode', 'trinary')
    negate = bool(int(metadata.get('negate', 0)))
    occupied = float(metadata.get('occupied_thresh', 0.65))
    free = float(metadata.get('free_thresh', 0.196))
    lut = []
    for value in range(256):
        probability = (value if negate else 255 - value) / 255
        if mode == 'raw':
            cell = value if value <= 100 else 255
        elif mode == 'trinary' and not negate:
            # Nav2 and the legacy map converter use 0, 205 and near-white pixels.
            cell = 100 if value == 0 else (0 if value >= 250 else 255)
        elif probability >= occupied:
            cell = 100
        elif probability <= free:
            cell = 0
        elif mode == 'scale':
            cell = round(1 + 98 * (probability - free) / (occupied - free))
        else:
            cell = 255
        lut.append(cell)
    with Image.open(path) as image:
        pixels = image.convert('L').tobytes().translate(bytes(lut))
        width, height = image.size
    origin_x, origin_y, *_ = metadata['origin']
    return encode_grid(pixels, width, height, float(metadata['resolution']),
                       float(origin_x), float(origin_y))
