"""地图库：扫描 maps 目录，每张图一个子目录 maps/<name>/<name>.{pcd,pgm,yaml}
（lio_bridge 的 /save_map 就是这个结构）。当前选中的地图记在 maps/.selected。

目录：环境变量 RS_MAPS_DIR；未设置时与 robot.sh 保持一致——WS 环境变量/仓库根下的
maps（robot.sh 建图时 export.directory 就是 $WS/maps，两边必须同一个目录，
否则建完图列表里看不到）。
"""
import os
import shutil
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.parse import urlencode

_BAD_CHARS = set('/\\\0')


def _default_ws() -> str:
    if os.environ.get('WS'):
        return os.environ['WS']
    # .../src/rs_app_bridge/rs_app_bridge/map_store.py -> 仓库根（源码树运行）
    here = os.path.abspath(__file__)
    cand = os.path.abspath(os.path.join(os.path.dirname(here), '..', '..', '..'))
    if os.path.isfile(os.path.join(cand, 'scripts', 'robot.sh')):
        return cand
    return os.path.expanduser('~/robot_stack')


def maps_dir() -> str:
    d = os.environ.get('RS_MAPS_DIR') or os.path.join(_default_ws(), 'maps')
    os.makedirs(d, exist_ok=True)
    return d


def valid_name(name) -> bool:
    """只防路径穿越：非空、无路径分隔符/NUL、不是 . 或 ..、不以 . 开头（.selected 等内部文件）。"""
    return (isinstance(name, str) and bool(name.strip()) and name == name.strip()
            and not name.startswith('.') and not (set(name) & _BAD_CHARS))


def _dir(name):
    return os.path.join(maps_dir(), name)


def files_of(name):
    d = _dir(name)
    paths = {ext: os.path.join(d, f'{name}.{ext}') for ext in ('pcd', 'pgm', 'yaml')}
    for ext, named_path in paths.items():
        legacy_path = os.path.join(d, f'map.{ext}')
        if not os.path.isfile(named_path) and os.path.isfile(legacy_path):
            paths[ext] = legacy_path
    return paths


def exists(name) -> bool:
    return valid_name(name) and os.path.isdir(_dir(name))


def selected():
    p = os.path.join(maps_dir(), '.selected')
    try:
        n = open(p, encoding='utf-8').read().strip()
        return n if exists(n) else None
    except OSError:
        return None


def select(name):
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=maps_dir(), prefix='.selected-',
                            delete=False) as stream:
        stream.write(name)
    os.replace(stream.name, os.path.join(maps_dir(), '.selected'))


def list_maps():
    out = []
    root = maps_dir()
    sel = selected()
    for n in sorted(os.listdir(root), reverse=True):
        if n.startswith('.') or not os.path.isdir(os.path.join(root, n)):
            continue
        f = files_of(n)
        pcd = f['pcd']
        size = os.path.getsize(pcd) if os.path.isfile(pcd) else 0
        modified = os.path.getmtime(_dir(n))
        grid_info = {}
        try:
            from PIL import Image

            metadata = read_yaml(n)
            with Image.open(image_path(n, metadata)) as image:
                width, height = image.size
            resolution = float(metadata['resolution'])
            grid_info = {'width': width, 'height': height, 'resolution': resolution,
                         'width_m': width * resolution, 'height_m': height * resolution}
        except (OSError, KeyError, ValueError, TypeError):
            pass
        out.append({
            'name': n, 'has_pcd': os.path.isfile(pcd), 'has_nav': bool(grid_info),
            'size_mb': round(size / 1048576, 2), 'size': size, 'modified': modified,
            'modified_str': datetime.fromtimestamp(modified).strftime('%Y-%m-%d %H:%M:%S'),
            'thumbnail_url': '/api/v1/slam/map/thumbnail?' + urlencode({'name': n}),
            'selected': n == sel, **grid_info,
        })
    return out


def read_yaml(name):
    import yaml
    with open(files_of(name)['yaml'], encoding='utf-8') as f:
        try:
            metadata = yaml.safe_load(f)
        except yaml.YAMLError as error:
            raise ValueError('地图 YAML 无效') from error
    if not isinstance(metadata, dict):
        raise ValueError('地图 YAML 无效')
    return metadata


def image_path(name, metadata):
    directory = Path(_dir(name)).resolve()
    image = (directory / metadata['image']).resolve()
    if not image.is_relative_to(directory):
        raise ValueError('地图图像需要位于地图目录内')
    return image


def load_grid(name):
    map_yaml = Path(files_of(name)['yaml'])
    metadata = read_yaml(name)
    image = image_path(name, metadata)
    return _load_grid(name, map_yaml, map_yaml.stat().st_mtime_ns, image, image.stat().st_mtime_ns)


@lru_cache(maxsize=4)
def _load_grid(name, map_yaml, yaml_mtime, image, image_mtime):
    from .grid_map import from_image

    return {'name': name, **from_image(image, read_yaml(name))}


def pgm_to_png(name) -> bytes:
    from io import BytesIO
    from PIL import Image
    buf = BytesIO()
    with Image.open(image_path(name, read_yaml(name))) as image:
        image.save(buf, 'PNG')
    return buf.getvalue()


def delete(name):
    if selected() == name:
        try:
            os.remove(os.path.join(maps_dir(), '.selected'))
        except OSError:
            pass
    shutil.rmtree(_dir(name))


def rename(old, new):
    """目录名和内部同名文件一起改；yaml 里的 image 字段同步。"""
    od, nd = _dir(old), _dir(new)
    os.rename(od, nd)
    for ext in ('pcd', 'pgm', 'yaml'):
        s = os.path.join(nd, f'{old}.{ext}')
        if os.path.isfile(s):
            os.rename(s, os.path.join(nd, f'{new}.{ext}'))
    y = os.path.join(nd, f'{new}.yaml')
    if os.path.isfile(y):
        t = open(y, encoding='utf-8').read().replace(f'{old}.pgm', f'{new}.pgm')
        open(y, 'w', encoding='utf-8').write(t)
    if selected_raw() == old:
        select(new)


def selected_raw():
    try:
        return open(os.path.join(maps_dir(), '.selected'), encoding='utf-8').read().strip()
    except OSError:
        return None


# ── 分区 map_areas.json ──────────────────────────────────────────────
# 与 robot-controller/app/routes/mapArea.py 及车机 ROS 节点(segment_planner /
# nav_server)共用同一路径 <map_dir>/map_areas.json，后者按 mtime 热重载。
# 结构: {"map_name": name, "areas": [{id, name, type, points, visible}, ...]}
AREAS_FILENAME = 'map_areas.json'
_AREA_TYPES = {'FORBIDDEN', 'WORKING', 'CHARGING', 'PARKING', 'CUSTOM'}


def areas_file(name):
    return os.path.join(_dir(name), AREAS_FILENAME)


def load_areas(name):
    """读分区数据；文件缺失/损坏返回默认结构 {"map_name", "areas": []}。"""
    path = areas_file(name)
    try:
        with open(path, encoding='utf-8') as f:
            import json
            data = json.load(f)
    except (OSError, ValueError):
        return {'map_name': name, 'areas': []}
    if not isinstance(data, dict):
        return {'map_name': name, 'areas': []}
    if not isinstance(data.get('areas'), list):
        data['areas'] = []
    return data


def save_areas(name, data):
    """原子写分区数据（.tmp → os.replace），避免半截 JSON 被车机热重载读到。"""
    import json
    data['map_name'] = name
    path = areas_file(name)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=os.path.dirname(path),
                            prefix='.map_areas-', suffix='.tmp', delete=False) as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(stream.name, path)


def get_areas(name):
    return load_areas(name).get('areas', [])


def set_areas(name, areas):
    data = load_areas(name)
    data['areas'] = areas
    save_areas(name, data)
    return areas


def find_area(areas, area_id):
    for idx, area in enumerate(areas):
        if isinstance(area, dict) and area.get('id') == area_id:
            return idx, area
    return -1, None
