"""Bridge the ROS occupancy grid and save service to the Android SLAM API."""
import asyncio
from pathlib import Path
from subprocess import TimeoutExpired

from fastapi import APIRouter, BackgroundTasks

from .. import map_store as ms
from ..grid_map import from_ros
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge
from . import system

router = APIRouter(prefix='/api/v1/slam')
_save_status = {}
_save_task = None


def _set_save_status(*, saving=False, map_name='', error=''):
    _save_status.update(saving=saving, saved=bool(map_name and not saving and not error),
                        failed=bool(error), map_name=map_name, error=error)


def clear_grid():
    ros_bridge.node.clear_grid()


def reset():
    clear_grid()
    _set_save_status()


def is_saving():
    return _save_task is not None and not _save_task.done()


_set_save_status()


@router.get('/status')
async def slam_status():
    active = 'lio_map' in await asyncio.to_thread(system.running_modules)
    online = ros_bridge.node.mapping_online()
    return ok_result({'available': True, 'is_mapping': active or online,
                      'server_online': online, 'map_save_path': ms.maps_dir()})


@router.post('/start')
async def slam_start():
    return await system.start({'mode': 'mapping'})


async def _save(name, stop_after):
    saved_name = ''
    try:
        ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'save_map', 60.0)
        if not ok:
            raise ValueError(message)
        path = Path(message).resolve()
        if path.parent.parent != Path(ms.maps_dir()).resolve() or not path.is_file():
            raise ValueError('ROS 保存目录与桥接的地图目录不一致')
        saved_name = path.parent.name
        if name and name != saved_name:
            if ms.exists(name):
                raise ValueError(f'地图 {name} 已存在，导出地图保存在 {saved_name}')
            ms.rename(saved_name, name)
            saved_name = name
        ms.select(saved_name)
        if stop_after:
            async with system._lock:
                code, output = await asyncio.to_thread(system._run, ['stop', 'lio_map'], 120)
                if code:
                    raise ValueError(output or '停止建图失败')
                clear_grid()
        _set_save_status(map_name=saved_name)
    except (OSError, ValueError, RuntimeError, TimeoutExpired) as error:
        _set_save_status(map_name=saved_name, error=str(error))


async def _queue_save(name, stop_after=False):
    global _save_task

    async with system._lock:
        if is_saving():
            return system._err('地图正在保存', 409)
        if name is not None and (not ms.valid_name(name) or ms.exists(name)):
            return system._err('地图名称无效或已存在')
        if stop_after and 'lio_map' not in await asyncio.to_thread(system.running_modules):
            return system._err('建图由外部 launch 管理，请在对应进程停止', 409)
        if not ros_bridge.node.mapping_online():
            return system._err('建图尚未就绪，/save_map 不可用', 409)
        _set_save_status(saving=True, map_name=name or '')
        _save_task = asyncio.create_task(_save(name, stop_after))
    return ok_result({'map_name': name or ''}, '已开始保存地图')


@router.post('/stop')
async def slam_stop(background_tasks: BackgroundTasks, save: bool = False):
    if save:
        return await _queue_save(None, stop_after=True)
    if (ros_bridge.node.mapping_online()
            and 'lio_map' not in await asyncio.to_thread(system.running_modules)):
        return system._err('建图由外部 launch 管理，请在对应进程停止', 409)
    # system.stop 首位是 FastAPI 注入的 BackgroundTasks，data 需关键字传入。
    return await system.stop(background_tasks, {'modules': ['lio_map']})


@router.post('/save')
async def slam_save(data: dict | None = None):
    return await _queue_save((data or {}).get('name') or (data or {}).get('map_name'))


@router.get('/save/status')
async def slam_save_status():
    return ok_result(dict(_save_status))


@router.get('/map')
async def slam_map():
    frame = ros_bridge.node.live_grid()
    if frame is None:
        return err_result('等待实时栅格地图', data={'available': False})
    try:
        return ok_result(await asyncio.to_thread(from_ros, frame[0]))
    except ValueError as error:
        return err_result(str(error), data={'available': False})
