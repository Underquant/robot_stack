"""进程管理：把 scripts/robot.sh 包成接口，系统启动由 robot.sh system 统一管理。

  GET  /api/v1/system/status                各模块 running/stopped（robot.sh status）
  POST /api/v1/system/start     {"mode": "navigation"|"mapping", "modules": [...]}
  POST /api/v1/system/stop      {"modules": [...]}   不带 = 全部停止
  POST /api/v1/system/restart   {"modules": [...]}
  GET  /api/v1/system/log?module=&lines=    读模块日志尾部

mode=navigation：导航全栈 NAV_MODULES（含 lio/loc/nav），loc 用当前选中地图的 PCD/YAML。
                 lidar 也可单独启停；robot.sh 会按 ROS 节点名避免重复起第二份驱动。
mode=mapping   ：建图会话，交给 routes/mapping.py 的 begin()：停 loc/nav → 按规范名 lio 重启
                 清空上一轮点云 → 起 MAP_MODULES（tf/chassis/lidar/lio/safety，不含 loc/nav，
                 由 lio 直接发实时 /map）。结束/取消用 POST /slam/stop[?save=true] 或
                 /slam/cancel：有图时自动切回定位+导航（停 lio → 带 loc 重启 → 拉起 nav）。
别名约定       ：lio_map 是 lio 的历史别名。robot.sh 的 canon_mod() 让二者共用 pid/日志，
                 本模块用 canon()/canon_all() 在入口归一，上层只看到规范名 lio，
                 避免"建图用别名、导航用规范名"导致同一模块被当成两份、切不回导航。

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

NAV_MODULES = ['tf', 'chassis', 'lidar', 'lio', 'loc', 'safety', 'nav', 'app']
# 建图/导航统一用规范名 lio：robot.sh 里 lio 与 lio_map 共用同一 pid（canon_mod 归一），
# 不能再让建图用 lio_map、导航用 lio，否则切回导航时 stop/start 认不到同一份进程。
MAP_MODULES = ['tf', 'chassis', 'lidar', 'lio', 'safety']
KNOWN = {'tf', 'chassis', 'lidar', 'lio', 'lio_map', 'loc', 'nav', 'safety', 'app', 'rviz'}
_lock = asyncio.Lock()


def canon(module: str) -> str:
    """lio_map 是 lio 的历史别名，统一归一到规范名 lio。"""
    return 'lio' if module == 'lio_map' else module


def canon_all(modules):
    """去重并把 lio_map 归一为 lio，保持顺序。"""
    return list(dict.fromkeys(canon(m) for m in modules))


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
    # robot.sh 只报规范名 lio，但兼容旧版/外部仍报 lio_map 的情况：归一后去重，
    # 保证上层 begin()/_to_navigation() 只看到一份 lio。
    return list(dict.fromkeys(
        canon(module) for module in out.splitlines() if module in KNOWN | {'bridge'}))


def _valid_modules(modules):
    return (isinstance(modules, list) and bool(modules)
            and all(isinstance(m, str) and m in KNOWN for m in modules))


@router.get('/status')
async def status():
    try:
        mods = await asyncio.to_thread(running_modules)
    except (OSError, subprocess.TimeoutExpired) as error:
        return _err(f'无法读取模块状态: {error}', 503)
    from . import mapping

    nav_on = any(m in mods for m in ('lio', 'loc', 'nav'))
    mode = 'mapping' if mapping.is_mapping() else ('navigation' if nav_on else 'idle')
    return ok_result({'running': mods, 'mode': mode, 'selected_map': ms.selected()})


async def _change(command, modules, timeout, cur=None):
    if modules is not None and not _valid_modules(modules):
        return _err('modules 需要非空有效模块列表（不含 bridge）')
    async with _lock:
        from . import mapping

        if cur is None:
            try:
                cur = await asyncio.to_thread(running_modules)
            except (OSError, subprocess.TimeoutExpired) as error:
                return _err(f'无法读取模块状态: {error}', 503)
        if modules is None:
            modules = [m for m in reversed(cur) if m != 'bridge']
        modules = canon_all(modules)   # lio_map → lio，别把同一个 LIO 当两份启停
        if not modules:
            return ok_result({}, '没有需要停止的模块')
        if ({'lio', 'lio_map', 'lidar', 'tf'}.intersection(modules)
                and command != 'start' and mapping.is_saving()):
            return _err('地图正在保存', 409)
        env = {}
        # 仿真直通定位不需要先验点云；实车 relocalization 仍需选中地图的 PCD/YAML。
        simulation = os.environ.get('RS_SIMULATION', '').lower() in ('true', '1', 'yes')
        if ('loc' in modules and not simulation and command != 'stop'
                and (command == 'restart' or 'loc' not in cur)):
            name = ms.selected()
            if not name:
                return _err('还没选择地图，请先 /api/v1/slam/map/select')
            files = ms.files_of(name)
            if not all(os.path.isfile(files[k]) for k in ('pcd', 'yaml')):
                return _err('选中的地图需要 PCD 和 YAML')
            env = {'PCD': files['pcd'], 'MAP_YAML': files['yaml']}
        elif 'loc' in modules and simulation and command != 'stop' and not os.environ.get('MAP_YAML'):
            # 仿真有选中地图时把 YAML 传给 map_server，Nav2 静态层才有 /map。
            name = ms.selected()
            if name:
                files = ms.files_of(name)
                if os.path.isfile(files.get('yaml', '')):
                    env['MAP_YAML'] = files['yaml']
        if (command == 'start' and 'loc' in modules and 'loc' not in cur
                and {'lio', 'lio_map'}.intersection(cur)):
            # 从建图态切回导航：此时 lio 在发 /map、/global_pose 和 map->odom。
            # 必须先重启它，否则它和 map_server 会同时发 /map、和 relocalization 抢 map->odom。
            code, out = await asyncio.to_thread(_run, ['stop', 'lio'], timeout)
            if code:
                return _err(out or '重启 lio 失败', 500)
            cur = [m for m in cur if m not in ('lio', 'lio_map')]
        if ({'lio', 'lio_map'}.intersection(modules)
                and (command == 'restart' or not {'lio', 'lio_map'}.intersection(cur))):
            mapping.reset()
        try:
            code, out = await asyncio.to_thread(_run, [command, *modules], timeout, env)
        except subprocess.TimeoutExpired:
            return _err('操作超时，请用 /system/status 与 /system/log 查看', 504)
        if code != 0:
            return _err(out or f'{command} 失败', 409 if code == 3 else 500)
        if command == 'stop' and {'lio', 'lio_map'}.intersection(modules):
            mapping.clear_grid()
            mapping.clear_session()   # 建图栈都停了，别再让 App 显示"建图中"
        if command == 'start' and 'loc' in modules:
            # 起定位就意味着离开建图态（直接点"导航"而不走 /slam/stop 的情况）
            mapping.clear_session()
    key = {'start': 'started', 'stop': 'stopped', 'restart': 'restarted'}[command]
    return ok_result({key: modules, 'output': out})


@router.post('/start')
async def start(data: dict):
    modules = data.get('modules')
    if modules is None:
        mode = str(data.get('mode'))
        if mode == 'mapping':
            # 建图不是"把同一套全栈再 start 一遍"（那样只会打印"已在运行"），
            # 而是一次会清空 lio 累积点云、停掉旧图定位的会话，见 routes/mapping.py。
            from . import mapping

            return await mapping.begin()
        modules = NAV_MODULES if mode == 'navigation' else None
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
        from . import mapping

        mapping.clear_grid()
        mapping.clear_session()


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
