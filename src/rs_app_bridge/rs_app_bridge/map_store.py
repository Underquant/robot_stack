"""地图库：扫描 maps 目录，每张图一个子目录 maps/<name>/<name>.{pcd,pgm,yaml}
（lio_bridge 的 /save_map 就是这个结构）。当前选中的地图记在 maps/.selected。

目录：环境变量 RS_MAPS_DIR；未设置时与 robot.sh 保持一致——WS 环境变量/仓库根下的
maps（robot.sh 建图时 export.directory 就是 $WS/maps，两边必须同一个目录，
否则建完图列表里看不到）。
"""
import os
import shutil
import time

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
    return {ext: os.path.join(d, f'{name}.{ext}') for ext in ('pcd', 'pgm', 'yaml')}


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
    open(os.path.join(maps_dir(), '.selected'), 'w', encoding='utf-8').write(name)


def list_maps():
    out = []
    root = maps_dir()
    sel = selected()
    for n in sorted(os.listdir(root), reverse=True):
        if n.startswith('.') or not os.path.isdir(os.path.join(root, n)):
            continue
        f = files_of(n)
        pcd = f['pcd']
        out.append({
            'name': n,
            'has_pcd': os.path.isfile(pcd),
            'has_nav': os.path.isfile(f['pgm']) and os.path.isfile(f['yaml']),
            'size_mb': round(os.path.getsize(pcd) / 1048576, 2) if os.path.isfile(pcd) else 0,
            'modified': os.path.getmtime(_dir(n)),
            'selected': n == sel,
        })
    return out


def read_yaml(name):
    import yaml
    with open(files_of(name)['yaml'], encoding='utf-8') as f:
        return yaml.safe_load(f)


def pgm_to_png(name) -> bytes:
    from io import BytesIO
    from PIL import Image
    buf = BytesIO()
    Image.open(files_of(name)['pgm']).save(buf, 'PNG')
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
