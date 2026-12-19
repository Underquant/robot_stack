"""地图文件管理 —— 接口清单「地图文件」分组。

  GET    /api/v1/slam/maps                地图列表（含当前选中）
  GET    /api/v1/slam/map/detail?name=    地图元数据（分辨率/原点/尺寸）
  GET    /api/v1/slam/map/thumbnail?name= 缩略图 PNG
  GET    /api/v1/slam/map/nav?name=       Android JSON/Base64 占据栅格
  GET    /api/v1/slam/map/pointcloud?name= 点云 PCD 文件下载
  GET    /api/v1/slam/map/select?name=    选择地图（记录为当前地图，导航/定位启动时使用）
  POST   /api/v1/slam/map/select          同上（body {name}）
  PUT    /api/v1/slam/map/rename          {name, new_name}
  DELETE /api/v1/slam/map?name=           删除
  POST   /api/v1/slam/map/generate-all-thumbnails  逐张校验栅格可读

接口清单里 select 写的是 GET，这里 GET/POST 都收，哪种 App 都能调。
map/erase（手动改图）已按 api-usage.md §9.8 对接：世界坐标形状/补障矩形写到
地图 PGM，写盘前备份；auto-gen / add-start-end / boundary 与 landmarks
robot_stack 没有对应数据层，仍返回明确的 501，不装作成功。
"""
import asyncio
import os
import subprocess

from fastapi import APIRouter, Body
from fastapi.responses import FileResponse, JSONResponse, Response

from .. import job_control, map_erase, map_store as ms
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1')


def _err(msg, code=400):
    return JSONResponse(status_code=code, content=err_result(msg))


def _need(name):
    if not ms.valid_name(name):
        return _err('地图名称不合法')
    if not ms.exists(name):
        return _err(f'地图不存在: {name}', 404)
    return None


@router.get('/slam/maps')
async def list_maps():
    maps = await asyncio.to_thread(ms.list_maps)
    return ok_result({'maps': maps, 'count': len(maps), 'selected': ms.selected(), 'maps_dir': ms.maps_dir()})


@router.get('/slam/map/detail')
async def detail(name: str | None = None):
    name = name or ms.selected()
    bad = _need(name)
    if bad:
        return bad
    maps = await asyncio.to_thread(ms.list_maps)
    info = next((m for m in maps if m['name'] == name), {})
    meta = {}
    try:
        meta = ms.read_yaml(name)
    except Exception as e:  # noqa: BLE001
        info['yaml_error'] = str(e)
    return ok_result({
        **info, 'map_name': name, 'available': True, 'resolution': meta.get('resolution'),
        'origin': meta.get('origin'), 'boundary': None, 'loc_points': [], 'areas': [],
    })


async def _png(name):
    bad = _need(name)
    if bad:
        return bad
    try:
        data = await asyncio.to_thread(ms.pgm_to_png, name)
    except Exception as e:  # noqa: BLE001
        return _err(f'栅格图读取失败: {e}', 500)
    return Response(content=data, media_type='image/png')


@router.get('/slam/map/thumbnail')
async def thumbnail(name: str):
    return await _png(name)


@router.get('/slam/map/nav')
async def nav(name: str | None = None):
    if not name:
        name = ms.selected()
    if not name:
        maps = await asyncio.to_thread(ms.list_maps)
        name = next((entry['name'] for entry in maps if entry['has_nav']), None)
    if not name:
        return _err('没有可用的导航地图', 404)
    bad = _need(name)
    if bad:
        return bad
    try:
        grid = await asyncio.to_thread(ms.load_grid, name)
    except (OSError, ValueError, KeyError, TypeError) as error:
        return _err(f'栅格图读取失败: {error}', 422)
    return ok_result(grid)


@router.get('/slam/map/pointcloud')
async def pointcloud(name: str):
    bad = _need(name)
    if bad:
        return bad
    path = ms.files_of(name)['pcd']
    if not os.path.isfile(path):
        return _err('该地图没有 PCD 文件', 404)
    return FileResponse(path, filename=f'{name}.pcd')


async def _select(name):
    bad = _need(name)
    if bad:
        return bad
    if not os.path.isfile(ms.files_of(name)['pcd']):
        return _err('该地图没有 pcd 点云，无法用于定位')
    ms.select(name)
    # 切图 = 换一张作业现场：先同步停磨盘/作废预热、清 bridge 缓存，再让
    # coverage_node 后台覆盖 latched 的 DONE/进度/路径，避免 App 仍看到旧作业。
    cleared, clearing = job_control.clear_scene_and_schedule(ros_bridge.node)
    try:
        from . import ws
        asyncio.create_task(ws.broadcast_status())
    except Exception:  # noqa: BLE001 - 推送失败不影响切图
        pass
    return ok_result({'selected': name, 'name': name,
                      'cleared': cleared, 'clearing': clearing},
                     '已选择并清除上一张地图的作业现场；导航/定位栈启动'
                     '（/api/v1/system/start）时会使用该地图，已运行的栈需要重启才切换')


@router.get('/slam/map/select')
async def select_get(name: str):
    return await _select(name)


@router.post('/slam/map/select')
async def select_post(data: dict):
    return await _select(data.get('name') or data.get('map_name'))


@router.put('/slam/map/rename')
async def rename(old_name: str | None = None, new_name: str | None = None,
                 data: dict | None = Body(default=None)):
    old = old_name or (data or {}).get('name')
    new = new_name or (data or {}).get('new_name')
    bad = _need(old)
    if bad:
        return bad
    if not ms.valid_name(new):
        return _err('新名称不合法（仅限中英文/数字/下划线/横线/点）')
    if ms.exists(new):
        return _err('新名称已存在', 409)
    ms.rename(old, new)
    return ok_result({'name': new})


@router.delete('/slam/map')
async def delete(name: str):
    bad = _need(name)
    if bad:
        return bad
    # 与 /slam/map/erase 同一保护：建图/保存期间删图会和写盘、栅格缓存冲突。
    # 建图已结束（会话标记清除）后不拦，恢复导航常驻也不影响编辑地图。
    from . import mapping

    if mapping.is_mapping() or mapping.is_saving() or mapping.save_in_progress():
        return _err('机器人建图/保存地图中，请先停止后再删除地图', 409)
    from .system import running_modules
    if ms.selected() == name and {'lio', 'loc', 'nav'}.intersection(await asyncio.to_thread(running_modules)):
        # 当前地图被运行中的定位/导航栈占用时，不再直接拒绝：若还有别的地图，
        # 先把"当前选中"切到最新的一张再删。运行中的栈仍持有旧地图文件（启动时
        # 传入的 PCD/YAML 不会热切换），所以回包里提示需要重启栈才会用上新地图。
        others = [m for m in await asyncio.to_thread(ms.list_maps) if m['name'] != name]
        if not others:
            return _err('该地图正被运行中的栈使用，且没有其他地图可切换，请先停止再删除', 409)
        latest = max(others, key=lambda m: (m.get('modified') or 0, m['name']))['name']

        def _switch_then_delete():
            ms.select(latest)
            ms.delete(name)

        await asyncio.to_thread(_switch_then_delete)
        return ok_result({'selected': latest},
                         f'已切换到最新地图 {latest} 并删除 {name}；'
                         '运行中的定位/导航栈需重启后才会使用新地图')
    await asyncio.to_thread(ms.delete, name)
    return ok_result({}, '已删除')


@router.post('/slam/map/generate-all-thumbnails')
async def gen_thumbs():
    ok, bad = 0, []
    for m in ms.list_maps():
        try:
            await asyncio.to_thread(ms.pgm_to_png, m['name'])
            ok += 1
        except Exception as e:  # noqa: BLE001
            bad.append({'name': m['name'], 'error': str(e)})
    return ok_result({'ok': ok, 'failed': bad})


def _na(what):
    return _err(f'{what}：robot_stack 没有对应的数据层，未实现', 501)


@router.post('/slam/map/auto-gen')
async def auto_gen():
    return _na('地图自动生成')


@router.post('/slam/map/add-start-end')
async def add_start_end():
    return _na('添加起止点')


@router.post('/slam/map/erase')
async def erase(data: dict | None = Body(default=None)):
    """擦除障碍 / 反向补障（api-usage.md §9.8，坐标单位：世界坐标 m）。"""
    payload = data or {}
    name = payload.get('name') or payload.get('map_name') or ms.selected()
    if not name:
        return _err('未指定地图，请先选择地图')
    bad = _need(name)
    if bad:
        return bad

    shapes = payload.get('shapes') or []
    paint_rects = payload.get('paint_rects') or []
    if not isinstance(shapes, list) or not isinstance(paint_rects, list):
        return _err('shapes / paint_rects 必须是列表')
    if not shapes and not paint_rects:
        return _err('缺少擦除或涂障区域')
    erase_unknown = bool(payload.get('erase_unknown', False))

    # 2026-12-14：只在「真正在建图」或「正在保存地图」时拒绝改文件——这两种情况
    # 会和写盘/栅格缓存冲突。
    # 此前用 'nav' in running_modules() 判断导航中，但建图结束（/slam/stop?save=true）
    # 会自动拉起 nav 模块，导致建图完成后永远无法编辑地图（App 已结束建图仍被拒）。
    # nav 模块常驻不等于正在执行导航任务，不再作为拒绝条件。
    try:
        from . import mapping

        if mapping.is_mapping() or mapping.is_saving() or mapping.save_in_progress():
            return _err('机器人建图/保存地图中，请先停止后再编辑地图')
    except (OSError, subprocess.TimeoutExpired):
        pass

    try:
        result = await asyncio.to_thread(
            map_erase.erase_map, name, shapes, paint_rects, erase_unknown)
    except (ValueError, OSError) as error:
        return _err(f'改图失败: {error}')

    parts = []
    if result['erased']:
        parts.append(f"擦除 {result['erased']} 个像素")
    if result['painted']:
        parts.append(f"补障 {result['painted']} 个像素")
    summary = '、'.join(parts) if parts else '地图已更新（无实际变化）'
    return ok_result({**result, 'name': name}, summary)


@router.get('/slam/map/boundary')
async def boundary():
    return _na('地图边界')


@router.get('/map/landmarks')
@router.post('/map/landmarks')
@router.put('/map/landmarks')
@router.delete('/map/landmarks')
async def landmarks():
    return _na('标记点')


def _area_map_name(name=None, data=None):
    """map_name 取 query 或 body，缺省用当前选中地图。"""
    name = name or (data or {}).get('map_name') or (data or {}).get('map')
    return name or ms.selected()


def _area_bad(name):
    if not name:
        return _err('未指定地图名称（map_name）且无当前选中地图')
    return _need(name)


@router.get('/map/areas')
async def areas_list(map_name: str | None = None):
    bad = _area_bad(map_name)
    if bad:
        return bad
    return ok_result(ms.get_areas(map_name))


@router.post('/map/areas')
async def areas_create(map_name: str | None = None, data: dict = Body(default={})):
    bad = _area_bad(map_name)
    if bad:
        return bad
    name = str(data.get('name') or '').strip()
    if not name:
        return _err('分区名称不能为空')
    area_type = data.get('type') or 'CUSTOM'
    if area_type not in ms._AREA_TYPES:
        return _err(f'无效的分区类型: {area_type}')
    points = data.get('points', [])
    if not isinstance(points, list) or len(points) < 3:
        return _err('分区至少需要 3 个顶点')
    import uuid
    area = {
        'id': str(data.get('id') or uuid.uuid4()),
        'name': name,
        'type': area_type,
        'points': points,
        'visible': bool(data.get('visible', True)),
    }
    areas = ms.get_areas(map_name)
    areas.append(area)
    ms.set_areas(map_name, areas)
    return ok_result({'area': area})


@router.put('/map/areas')
async def areas_update(map_name: str | None = None, area_id: str | None = None,
                       data: dict = Body(default={})):
    bad = _area_bad(map_name)
    if bad:
        return bad
    area_id = area_id or data.get('id') or data.get('area_id')
    if not area_id:
        return _err('缺少分区 id')
    areas = ms.get_areas(map_name)
    idx, area = ms.find_area(areas, area_id)
    if area is None:
        return _err('分区不存在', 404)
    if 'name' in data:
        name = str(data.get('name') or '').strip()
        if not name:
            return _err('分区名称不能为空')
        area['name'] = name
    if 'type' in data:
        if data['type'] not in ms._AREA_TYPES:
            return _err(f"无效的分区类型: {data['type']}")
        area['type'] = data['type']
    if 'points' in data:
        points = data['points']
        if not isinstance(points, list) or len(points) < 3:
            return _err('分区至少需要 3 个顶点')
        area['points'] = points
    if 'visible' in data:
        area['visible'] = bool(data['visible'])
    areas[idx] = area
    ms.set_areas(map_name, areas)
    return ok_result({'area': area})


@router.delete('/map/areas')
async def areas_delete(map_name: str | None = None, area_id: str | None = None,
                       data: dict = Body(default={})):
    bad = _area_bad(map_name)
    if bad:
        return bad
    area_id = area_id or data.get('id') or data.get('area_id')
    if not area_id:
        return _err('缺少分区 id')
    areas = ms.get_areas(map_name)
    idx, _ = ms.find_area(areas, area_id)
    if idx < 0:
        return _err('分区不存在', 404)
    areas.pop(idx)
    ms.set_areas(map_name, areas)
    return ok_result({}, '分区已删除')


# App 按 api-usage.md 10.3/10.4 调 /map/areas/{id}（id 在路径上）；本模块原实现
# 只收 /map/areas?area_id=...，App 因此拿到 404。这里加路径参数形式的兼容入口，
# 两种形状共用同一处理逻辑，id 以路径为准。
@router.put('/map/areas/{area_id}')
async def areas_update_by_path(area_id: str, map_name: str | None = None,
                               data: dict = Body(default={})):
    return await areas_update(map_name=map_name, area_id=area_id, data=data)


@router.delete('/map/areas/{area_id}')
async def areas_delete_by_path(area_id: str, map_name: str | None = None,
                               data: dict = Body(default={})):
    return await areas_delete(map_name=map_name, area_id=area_id, data=data)
