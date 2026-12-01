"""进程管理：把 scripts/robot.sh 包成接口，App 连上后可以直接拉起/停止各模块。

  GET  /api/v1/system/status                各模块 running/stopped（robot.sh status）
  POST /api/v1/system/start     {"mode": "navigation"|"mapping", "modules": [...]}
  POST /api/v1/system/stop      {"modules": [...]}   不带 = 全部停止
  POST /api/v1/system/restart   {"modules": [...]}
  GET  /api/v1/system/log?module=&lines=    读模块日志尾部

mode=navigation：机器人栈全套（tf chassis lidar lio loc safety nav app），
                 使用当前选中的地图（/api/v1/slam/map/select）作为 PCD/MAP_YAML。
mode=mapping   ：建图（tf lidar lio_map）。建图和导航互斥——有对方模块在跑就拒绝，
                 这样不会出现两个 FAST-LIO 抢雷达端口、TF 打架（见 system_logic_review.md）。

robot.sh 里 bridge 模块就是本服务自己：接口不会启停它，避免把自己停掉；
app 模块（mission_manager + coverage_node）可以正常启停。
robot.sh 的位置：环境变量 RS_ROBOT_SH，默认 <仓库根>/scripts/robot.sh。
"""
import asyncio
import os
import subprocess
from pathlib import Path

from fastapi import APIRouter
from fastapi.responses import JSONResponse

from .. import map_store as ms
from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/system')

NAV_MODULES = ['tf', 'chassis', 'lidar', 'lio', 'loc', 'safety', 'nav', 'app']
MAP_MODULES = ['tf', 'lidar', 'lio_map']
KNOWN = {'tf', 'chassis', 'lidar', 'lio', 'lio_map', 'loc', 'nav', 'safety', 'app', 'rviz'}
_lock = asyncio.Lock()


def robot_sh() -> str:
    p = os.environ.get('RS_ROBOT_SH')
    if p:
        return p
    ws = ms._default_ws()
    return str(Path(ws) / 'scripts' / 'robot.sh')


def _err(msg, code=400):
    return JSONResponse(status_code=code, content=err_result(msg))


def _run(args, timeout=240, extra_env=None):
    env = dict(os.environ)
    env.update(extra_env or {})
    p = subprocess.run(['bash', robot_sh(), *args], capture_output=True, text=True,
                       timeout=timeout, env=env)
    return p.returncode, (p.stdout + p.stderr)[-4000:]


def running_modules():
    try:
        _, out = _run(['status'], timeout=30)
    except Exception:  # noqa: BLE001
        return []
    mods = []
    for line in out.splitlines()[1:]:
        parts = line.split()
        if len(parts) >= 2 and parts[1] == 'running':
            mods.append(parts[0])
    return mods


@router.get('/status')
async def status():
    if not os.path.isfile(robot_sh()):
        return _err(f'找不到 robot.sh: {robot_sh()}（用环境变量 RS_ROBOT_SH 指定）', 500)
    mods = await asyncio.to_thread(running_modules)
    nav_on = any(m in mods for m in ('lio', 'loc', 'nav'))
    map_on = 'lio_map' in mods
    return ok_result({'running': mods, 'mode': 'mapping' if map_on else ('navigation' if nav_on else 'idle'),
                      'selected_map': ms.selected()})


@router.post('/start')
async def start(data: dict):
    mode = data.get('mode')
    modules = data.get('modules')
    if modules is None:
        if mode == 'navigation':
            modules = NAV_MODULES
        elif mode == 'mapping':
            modules = MAP_MODULES
        else:
            return _err("需要 mode: 'navigation'|'mapping'，或显式 modules 列表")
    bad = [m for m in modules if m not in KNOWN]
    if bad:
        return _err(f'未知模块: {bad}')
    env = {}
    if 'loc' in modules:
        sel = ms.selected()
        if not sel:
            return _err('还没选择地图，请先 /api/v1/slam/map/select')
        env['PCD'] = ms.files_of(sel)['pcd']
        env['MAP_YAML'] = ms.files_of(sel)['yaml']
    async with _lock:
        cur = await asyncio.to_thread(running_modules)
        if ('lio_map' in modules and any(m in cur for m in ('lio', 'loc', 'nav'))) or \
                (any(m in modules for m in ('lio', 'loc', 'nav')) and 'lio_map' in cur):
            return _err('建图与导航互斥：请先 /api/v1/system/stop 停掉对方', 409)
        real = [m for m in modules if not (m == 'app' and 'app' in cur)]
        try:
            code, out = await asyncio.to_thread(_run, ['start', *real], 600, env)
        except subprocess.TimeoutExpired:
            return _err('启动超时（等待定位就绪可能需要较长时间），请用 /system/status 与 /system/log 查看', 504)
    if code != 0:
        return _err(f'启动失败: {out}', 500)
    return ok_result({'started': real, 'output': out}, '已启动')


@router.post('/stop')
async def stop(data: dict | None = None):
    modules = (data or {}).get('modules')
    async with _lock:
        if modules is None:
            modules = [m for m in await asyncio.to_thread(running_modules) if m != 'bridge']
        if not modules:
            return ok_result({}, '没有需要停止的模块')
        if 'bridge' in modules:
            return _err('bridge 就是本接口服务自身，不能通过接口停止', 409)
        code, out = await asyncio.to_thread(_run, ['stop', *modules], 120)
    return ok_result({'stopped': modules, 'output': out}) if code == 0 else _err(out, 500)


@router.post('/restart')
async def restart(data: dict):
    modules = data.get('modules') or []
    if not modules or 'bridge' in modules:
        return _err('需要 modules，且不能包含 bridge（本服务自身）')
    async with _lock:
        code, out = await asyncio.to_thread(_run, ['restart', *modules], 600)
    return ok_result({'output': out}) if code == 0 else _err(out, 500)


@router.get('/log')
async def log(module: str, lines: int = 100):
    if module not in KNOWN | {'bridge'}:
        return _err('未知模块')
    root = os.environ.get('RS_LOG_ROOT', os.path.expanduser('~/robot_logs'))
    p = os.path.join(root, 'current', f'{module}.log')
    if not os.path.isfile(p):
        return _err('没有该模块日志', 404)
    with open(p, encoding='utf-8', errors='replace') as f:
        tail = f.readlines()[-max(1, min(lines, 1000)):]
    return ok_result({'module': module, 'log': ''.join(tail)})
