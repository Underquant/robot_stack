"""进程管理：把 scripts/robot.sh 包成接口，系统启动由 robot.sh system 统一管理。

  GET  /api/v1/system/status                各模块 running/stopped（robot.sh status）
  POST /api/v1/system/start     {"mode": "navigation"|"mapping", "modules": [...]}
  POST /api/v1/system/stop      {"modules": [...]}   不带 = 全部停止
  POST /api/v1/system/restart   {"modules": [...]}
  GET  /api/v1/system/log?module=&lines=    读模块日志尾部

mode=navigation：机器人栈全套（tf chassis lidar lio loc safety nav app），
                 使用当前选中的地图（/api/v1/slam/map/select）作为 PCD/MAP_YAML。
mode=mapping   ：建图（tf chassis lidar lio_map safety）。建图和导航互斥——有对方模块在跑就拒绝，
                 这样不会出现两个 FAST-LIO 抢雷达端口、TF 打架（见 system_logic_review.md）。

停止接口不带 modules 时，会在 HTTP 响应发出后停止全部模块，包括本服务 bridge。
robot.sh 的位置：环境变量 RS_ROBOT_SH，默认 <仓库根>/scripts/robot.sh。
"""
import asyncio
import os
import re
import subprocess
from collections import deque
from pathlib import Path

from fastapi import APIRouter, BackgroundTasks
from fastapi.responses import JSONResponse

from .. import map_store as ms
from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/system')

NAV_MODULES = ['tf', 'sim', 'chassis', 'lidar', 'lio', 'loc', 'safety', 'nav', 'app']
MAP_MODULES = ['tf', 'sim', 'chassis', 'lidar', 'lio_map', 'safety']
KNOWN = {'tf', 'sim', 'chassis', 'lidar', 'lio', 'lio_map', 'loc', 'nav', 'safety', 'app', 'rviz'}
_lock = asyncio.Lock()


def robot_sh() -> str:
    p = os.environ.get('RS_ROBOT_SH')
    if p:
        return p
    ws = ms._default_ws()
    return str(Path(ws) / 'scripts' / 'robot.sh')


def _err(msg, code=400):
    return JSONResponse(status_code=code, content=err_result(msg))


def _run(args, timeout=240, extra_env=None, start_new_session=False):
    env = dict(os.environ)
    env.update(extra_env or {})
    env.setdefault('LOG_ROOT', os.environ.get('RS_LOG_ROOT', os.path.expanduser('~/robot_logs')))
    p = subprocess.run(['bash', robot_sh(), *args], capture_output=True, text=True,
                       timeout=timeout, env=env, start_new_session=start_new_session)
    output = (p.stdout + p.stderr)[-4000:]
    return p.returncode, re.sub(r'\x1b\[[0-9;]*m', '', output)


def running_modules():
    code, out = _run(['status', '--plain'], timeout=15)
    if code:
        raise OSError(out)
    return [module for module in out.splitlines() if module in KNOWN | {'bridge'}]


def _valid_modules(modules):
    return (isinstance(modules, list) and bool(modules)
            and all(isinstance(m, str) and m in KNOWN for m in modules))


@router.get('/status')
async def status():
    try:
        mods = await asyncio.to_thread(running_modules)
    except (OSError, subprocess.TimeoutExpired) as error:
        return _err(f'无法读取模块状态: {error}', 503)
    nav_on = any(m in mods for m in ('lio', 'loc', 'nav'))
    map_on = 'lio_map' in mods
    return ok_result({'running': mods, 'mode': 'mapping' if map_on else ('navigation' if nav_on else 'idle'),
                      'selected_map': ms.selected()})


def _conflict(modules):
    return 'lio_map' in modules and bool({'lio', 'loc', 'nav'}.intersection(modules))


async def _change(command, modules, timeout):
    if modules is not None and not _valid_modules(modules):
        return _err('modules 需要非空有效模块列表（不含 bridge）')
    async with _lock:
        from . import mapping

        try:
            cur = await asyncio.to_thread(running_modules)
        except (OSError, subprocess.TimeoutExpired) as error:
            return _err(f'无法读取模块状态: {error}', 503)
        if modules is None:
            modules = [m for m in reversed(cur) if m != 'bridge']
        modules = list(dict.fromkeys(modules))
        if not modules:
            return ok_result({}, '没有需要停止的模块')
        if ({'lio_map', 'lidar', 'tf'}.intersection(modules)
                and command != 'start' and mapping.is_saving()):
            return _err('地图正在保存', 409)
        if command != 'stop' and _conflict(set(modules) | set(cur)):
            return _err('建图与导航互斥，请先停止当前模式', 409)
        env = {}
        if 'loc' in modules and command != 'stop' and (command == 'restart' or 'loc' not in cur):
            name = ms.selected()
            if not name:
                return _err('还没选择地图，请先 /api/v1/slam/map/select')
            files = ms.files_of(name)
            if not all(os.path.isfile(files[k]) for k in ('pcd', 'yaml')):
                return _err('选中的地图需要 PCD 和 YAML')
            env = {'PCD': files['pcd'], 'MAP_YAML': files['yaml']}
        if 'lio_map' in modules and (command == 'restart' or (command == 'start' and 'lio_map' not in cur)):
            mapping.reset()
        try:
            code, out = await asyncio.to_thread(_run, [command, *modules], timeout, env)
        except subprocess.TimeoutExpired:
            return _err('操作超时，请用 /system/status 与 /system/log 查看', 504)
        if code != 0:
            return _err(out or f'{command} 失败', 409 if code == 3 else 500)
        if command == 'stop' and 'lio_map' in modules:
            mapping.clear_grid()
    key = {'start': 'started', 'stop': 'stopped', 'restart': 'restarted'}[command]
    return ok_result({key: modules, 'output': out})


@router.post('/start')
async def start(data: dict):
    modules = data.get('modules')
    if modules is None:
        modules = {'navigation': NAV_MODULES, 'mapping': MAP_MODULES}.get(str(data.get('mode')))
    if modules is None:
        return _err('需要有效的 mode 或 modules')
    return await _change('start', modules, 600)


@router.post('/stop')
async def stop(background_tasks: BackgroundTasks, data: dict | None = None):
    modules = (data or {}).get('modules')
    if modules is None or modules == [] or (isinstance(modules, list) and 'bridge' in modules):
        from . import mapping

        if mapping.is_saving():
            return _err('地图正在保存', 409)
        background_tasks.add_task(_stop_all_after_response)
        return ok_result({'stopping': 'all'}, '系统正在关闭，所有 ROS 模块与 App 服务将停止')
    return await _change('stop', modules, 360)


async def _stop_all_after_response():
    async with _lock:
        await asyncio.to_thread(_run, ['stop'], timeout=360, start_new_session=True)


@router.post('/restart')
async def restart(data: dict):
    return await _change('restart', data.get('modules') or [], 600)


@router.get('/log')
async def log(module: str, lines: int = 100):
    if module not in KNOWN | {'bridge'}:
        return _err('未知模块')
    root = os.environ.get('RS_LOG_ROOT', os.path.expanduser('~/robot_logs'))
    p = os.path.join(root, 'current', f'{module}.log')
    if not os.path.isfile(p):
        return _err('没有该模块日志', 404)
    def tail():
        with open(p, encoding='utf-8', errors='replace') as stream:
            return ''.join(deque(stream, maxlen=max(1, min(lines, 1000))))

    return ok_result({'module': module, 'log': await asyncio.to_thread(tail)})
