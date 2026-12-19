"""Bridge the ROS occupancy grid and save service to the Android SLAM API.

lio_map 只是 lio 的历史别名：robot.sh 的 canon_mod() 让二者共用同一份 pid/日志，
本模块与 system.py 统一用规范名 lio 启停。不要再按别名去找进程——否则建图/导航
切换会被 robot.sh 的"同一模块"保护跳过，lio 无法按导航配置重启，表现为
"启动建图提示同一模块 / 建图完成切不回导航"。

建图是一次"会话"，不是常驻状态：
  lio 一直以 mapping:=true 跑（建图能力常驻），但它的 FAST-LIO 体素地图、lio_bridge 的
  八叉树和轨迹全在进程内存里，只要不重启就会一直往上叠——上一轮建图/上一张图留下
  的点云会混进新图，App 里看到的 /map 还是 map_server 加载的旧栅格。所以：

  请求建图 POST /slam/start
      1) 停 loc（relocalization + map_server 挂着上一张图的 PCD/YAML）与 nav（Nav2 用旧静态图）
      2) 重启 lio：进程级清零，新图从空开始
      3) 写会话标记 $RS_LOG_ROOT/mapping.session（/slam/status、/mode、ws 都以它为准）
  结束建图 POST /slam/stop?save=true
      /save_map 导出 → 选中新图 → 重启 lio 让出 /map、loc 加载新图、恢复 nav
  取消建图 POST /slam/stop 或 /slam/cancel
      丢弃本次点云 → 同样的切回流程，loc 重新加载地图库里原来那张图

会话标记是文件而不是内存变量：bridge 重启后 App 仍然知道"在建图中"，robot.sh 停栈时
也会顺手删掉它。
"""
import asyncio
import json
import os
import uuid
from datetime import datetime
from pathlib import Path
from subprocess import TimeoutExpired

from fastapi import APIRouter
from fastapi.responses import JSONResponse

from .. import job_control, map_store as ms
from ..grid_map import from_ros
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge
from . import system

router = APIRouter(prefix='/api/v1/slam')
_save_status = {}
_save_task = None
_saving = False      # 只在真正调用 /save_map 期间为 True；切栈（重启 lio/loc）不算"保存中"

# 2026-12-19：建图会话状态机。/slam/start 受理即返回，后续由后台任务推进。
# STARTING/SAVING/RETURNING 也算“在建图”，这样看门狗和作业入口从请求受理那一刻
# 就被挡住，不会再出现“session 文件还没写、看门狗已经重启 lio”的竞态。
IDLE, STARTING, MAPPING, SAVING, RETURNING, FAILED = (
    'idle', 'starting', 'mapping', 'saving', 'returning', 'failed')
ACTIVE_STATES = {STARTING, MAPPING, SAVING, RETURNING}
_state = IDLE
_operation_id = ''
_error = ''
_begin_task = None


def _set_save_status(*, saving=False, map_name='', error='', warning=''):
    _save_status.update(saving=saving, saved=bool(map_name and not saving and not error),
                        failed=bool(error), map_name=map_name, error=error, warning=warning)


# ───────────────────────────────────────────────── 建图会话标记 ─────────────────────────────────────────────────
def session_path() -> str:
    root = os.environ.get('RS_LOG_ROOT') or os.path.expanduser('~/robot_logs')
    return os.path.join(root, 'mapping.session')


def _read_session() -> dict:
    try:
        with open(session_path(), encoding='utf-8') as stream:
            data = json.load(stream)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_session(prev, map_before=''):
    try:
        path = Path(session_path())
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({'started': datetime.now().isoformat(timespec='seconds'),
                                    'prev': list(prev), 'map_before': map_before or ''},
                                   ensure_ascii=False), encoding='utf-8')
    except OSError:
        pass


def clear_session():
    try:
        os.remove(session_path())
    except OSError:
        pass


def current_state() -> str:
    """会话状态；bridge 重启后靠 session 文件恢复“建图中”这一事实。"""
    if _state == IDLE and os.path.isfile(session_path()):
        return MAPPING
    return _state


def is_mapping() -> bool:
    """启动中/建图中/保存中/切回中都算在建图，供看门狗与作业入口一起挡住。"""
    return current_state() in ACTIVE_STATES


def is_transitioning() -> bool:
    """正在切栈（不是稳定建图态）：看门狗必须完全避开这些窗口。"""
    return current_state() in (STARTING, SAVING, RETURNING)


def _set_state(state, operation_id=None, error=''):
    global _state, _operation_id, _error
    _state = state
    if operation_id is not None:
        _operation_id = operation_id
    _error = error


def reset_session_state():
    """bridge 进程启动时重置内存态；session 文件仍在则 current_state() 会恢复为 MAPPING。"""
    global _state, _operation_id, _error, _begin_task
    task = _begin_task
    _begin_task = None
    if task is not None and not task.done():
        task.cancel()
    _state = IDLE
    _operation_id = ''
    _error = ''



# ───────────────────────────────────────────────── 栅格缓存 ─────────────────────────────────────────────────
def clear_grid():
    ros_bridge.node.clear_grid()


def reset():
    clear_grid()
    # 不能再清空保存状态：切回导航重启 lio 时 system._change 会走到这里，
    # 清掉刚保存成功的结果会让 App 在 /slam/save/status 上看到
    # saving=false/saved=false/map_name="" 的空窗。保存结果改由 begin() 在新一轮建图时清理。


def is_saving():
    """真正在写地图（system._change 用这个拦"保存中不许动 lio/lidar"）。"""
    return _saving


def save_in_progress():
    return _save_task is not None and not _save_task.done()


_set_save_status()


# ───────────────────────────────────────────────── 内部：robot.sh 调用 ─────────────────────────────────────────────────
async def _op(command, modules, timeout=600, cur=None):
    """调一次 robot.sh 的 start/stop/restart，失败时抛 RuntimeError（带 robot.sh 的报错）。

    cur 是本轮请求开头查到的运行模块列表；传下去可以让 _change 不再重复起
    `ros2 node list`（一次建图原来要查 3 次，每次 2~3s）。
    """
    result = await system._change(command, list(dict.fromkeys(modules)), timeout, cur=cur)
    if isinstance(result, JSONResponse):
        try:
            detail = json.loads(bytes(result.body).decode('utf-8')).get('message', '')
        except (ValueError, AttributeError):
            detail = ''
        raise RuntimeError(detail or f'{command} {modules} 失败')
    return result


async def _running():
    try:
        return await asyncio.to_thread(system.running_modules)
    except (OSError, TimeoutExpired):
        return []


# ───────────────────────────────────────────────── 开始建图 ─────────────────────────────────────────────────
async def _await_start_if_needed():
    """stop/save 紧跟 start 时，先等后台启动跑完，避免打到 STARTING 态被 409。"""
    global _begin_task
    task = _begin_task
    if task is not None and not task.done():
        await task
    if task is not None and task.done():
        _begin_task = None


async def _begin_task_run(op_id):
    """后台推进建图启动。HTTP 请求早已返回，这里只维护状态机。"""
    global _begin_task
    if _operation_id != op_id:
        return
    cur = await _running()          # 本轮请求唯一一次 ROS 图查询，后面复用
    mods = list(cur)
    prev = [m for m in ('nav', 'loc') if m in mods]
    map_before = ms.selected() or ''
    lio_was_running = 'lio' in mods
    try:
        if prev:
            # 先停 loc/nav：relocalization 的 PCD、map_server 的 YAML、Nav2 的静态图都是旧的
            await _op('stop', prev, 300, cur=cur)
            mods = [m for m in mods if m not in prev]
            cur = mods
        missing = [m for m in system.MAP_MODULES if m not in mods]
        if missing:
            await _op('start', missing, 600, cur=cur)   # 冷启动：缺的模块补起来（含全新 lio）
            mods = list(dict.fromkeys(mods + missing))
            cur = mods
        # 常驻 lio 必须重启才会丢掉累积的点云。导航切建图时 lio 本来就在跑 → restart；
        # 冷启动时 missing 里已含 lio，start 出来就是全新进程，不必再重启一次。
        if lio_was_running:
            await _op('restart', ['lio'], 600, cur=cur)
        clear_grid()
        _write_session(prev, map_before)
        _set_state(MAPPING, op_id)
    except RuntimeError as error:
        _set_state(FAILED, op_id, str(error))
    except asyncio.CancelledError:
        raise
    except Exception as error:      # noqa: BLE001 - 后台任务不能带崩 lifespan
        _set_state(FAILED, op_id, f'{error!r}')
    finally:
        if _operation_id == op_id:
            _begin_task = None


async def begin():
    """受理建图即返回；真正的停/启/重启放到后台任务，避免 App 15s 超时。"""
    global _begin_task
    state = current_state()
    if state != IDLE:
        return ok_result({'is_mapping': True, 'state': state, 'operation_id': _operation_id,
                          'started': _read_session().get('started', ''), 'error': _error},
                         '已在建图模式')
    op_id = uuid.uuid4().hex
    _set_save_status()          # 新一轮建图：清掉上一轮的保存结果，避免残留 saved=true
    # 建图前清掉上一轮作业现场：同步停磨盘/作废预热/清 bridge 缓存（HTTP 仍能快速返回），
    # coverage 侧的空路径/IDLE/0 由后台任务补发。不清的话 App 的 /region/current
    # 会继续显示上一轮 DONE/100%/旧路径（2026-12-19 日志）。
    cleared, clearing = job_control.clear_scene_and_schedule(ros_bridge.node)
    _set_state(STARTING, op_id)
    _begin_task = asyncio.create_task(_begin_task_run(op_id))
    try:
        from . import ws
        asyncio.create_task(ws.broadcast_status())
    except Exception:  # noqa: BLE001 - 推送失败不影响建图受理
        pass
    return ok_result({'is_mapping': True, 'state': STARTING, 'operation_id': op_id,
                      'stopped': [], 'cleared': cleared, 'clearing': clearing,
                      'selected_map': ms.selected()},
                     '建图已受理，正在启动（已清除上一轮作业现场）')


# ───────────────────────────────────────────────── 结束/取消：切回导航形态 ─────────────────────────────────────────────────
async def _to_navigation():
    """把栈从"建图"切回"定位 + 导航"。

    地图库里有图才起 loc；有图就把 nav 也拉起来（结束建图的目的就是能用这张新图导航，
    不依赖"建图前 nav 是否在跑"）。返回 (是否成功, 警告信息)。
    """
    _set_state(RETURNING)
    have_map = bool(ms.selected())
    try:
        if have_map:
            # 有图：_change 会先 stop 建图态的 lio，再按"带 loc"启动，让 lio 让出
            # /map 与 global_pose，交给 map_server/relocalization，随后再拉起 nav。
            await _op('start', ['lio', 'loc'], 600)
        else:
            # 没图（例如取消一轮尚未保存的建图）：也要重启 lio 丢掉本轮点云；
            # loc 会因无先验图被 robot.sh 跳过，直接 restart 即可。
            await _op('restart', ['lio'], 600)
    except RuntimeError as error:
        return False, str(error)
    finally:
        clear_grid()
        clear_session()
        _set_state(IDLE)
    warning = ''
    if have_map:
        await asyncio.sleep(2.0)   # 等 map_server 把 /map 发出来，Nav2 静态层才不至于超时
        try:
            await _op('start', ['nav'], 300)
        except RuntimeError as error:
            warning = f'定位已切回导航，但 nav 启动失败: {error}'
    return True, warning


# ───────────────────────────────────────────────── 路由 ─────────────────────────────────────────────────
@router.get('/status')
async def slam_status():
    # 建图能力常驻在 lio（mapping:=true），但"在建图"由会话标记决定，
    # 不能拿 /save_map 在不在线当判据——它导航时也在线。
    online = ros_bridge.node.mapping_online()
    session = _read_session()
    return ok_result({'available': True, 'is_mapping': is_mapping(), 'server_online': online,
                      'state': current_state(), 'operation_id': _operation_id,
                      'error': _error, 'stopped': session.get('prev', []),
                      'started': session.get('started', ''), 'map_save_path': ms.maps_dir()})


@router.post('/start')
async def slam_start():
    return await begin()


async def _save(name, stop_after):
    global _saving
    saved_name = ''
    try:
        _saving = True
        try:
            ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'save_map', 60.0)
        finally:
            _saving = False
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
        # lio 现在同时承担定位/导航输入，保存后不停止它；只清掉桥接侧的旧栅格缓存。
        clear_grid()
        # 带 stop_after 时不在这里报"已保存"：切回导航还要重启 lio/loc/nav，
        # App 看到 saved=true 就以为整个动作结束了，会在中途读到"还在建图"。
        if not stop_after:
            _set_save_status(map_name=saved_name)
    except (OSError, ValueError, RuntimeError, TimeoutExpired) as error:
        _set_save_status(map_name=saved_name, error=str(error))
        return
    if stop_after:
        # 让 saving=true 贯穿整个切导航窗口：App 轮询 /save/status 时
        # 应看到"仍在保存"，而不是 reset/重启期间短暂变成 false。
        _set_save_status(saving=True, map_name=saved_name)
        ok, detail = await _to_navigation()
        warning = detail if ok else f'地图已保存，但切回导航失败: {detail}'
        _set_save_status(map_name=saved_name, warning=warning)


async def _queue_save(name, stop_after=False):
    global _save_task

    # 紧跟 /slam/start 时必须等后台启动跑完；注意要在拿 system._lock 之前等，
    # 否则后台任务也持同一把锁会造成互等。
    await _await_start_if_needed()
    if current_state() != MAPPING:
        return system._err('当前不在建图模式，无法保存地图', 409)

    async with system._lock:
        if save_in_progress():
            return system._err('地图正在保存', 409)
        if name is not None and (not ms.valid_name(name) or ms.exists(name)):
            return system._err('地图名称无效或已存在')
        if stop_after and 'lio' not in await _running():
            return system._err('建图由外部 launch 管理（lio 不在 robot.sh 管理下），请在对应进程停止', 409)
        if not ros_bridge.node.mapping_online():
            return system._err('建图尚未就绪，/save_map 不可用', 409)
        _set_save_status(saving=True, map_name=name or '')
        _save_task = asyncio.create_task(_save(name, stop_after))
    return ok_result({'map_name': name or ''}, '已开始保存地图')


async def _cancel():
    if save_in_progress():
        return system._err('地图正在保存', 409)
    await _await_start_if_needed()
    if current_state() != MAPPING:
        return ok_result({'is_mapping': False}, '当前不在建图模式')
    ok, detail = await _to_navigation()
    if not ok:
        return system._err(f'取消建图失败: {detail}', 500)
    _set_save_status(warning=detail)
    return ok_result({'is_mapping': False, 'warning': detail}, '已取消建图，本次点云已丢弃')


@router.post('/stop')
async def slam_stop(save: bool = False, name: str | None = None):
    if save:
        return await _queue_save(name, stop_after=True)
    return await _cancel()


@router.post('/cancel')
async def slam_cancel():
    return await _cancel()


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
