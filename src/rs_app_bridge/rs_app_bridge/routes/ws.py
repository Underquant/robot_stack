"""/ws —— App 的 WebSocket 通道，协议与参考实现（lk_Ros2grinder robot-controller
routes/ws.py + ws_handlers.py + ws_responder.py）逐字对齐，App 端不用改。

连接流程：
  1. 连上后立刻推一帧全量状态   {"action":"ws_status", "isfull":true, ...}
  2. 再推一帧升级状态           {"action":"upgrade_status", "update":{...}}
  3. 之后每 0.5s 推一帧 ws_status（全量；App 按字段合并，全量也能正确显示）
  4. 同时接收 App 指令（JSON，带 action / request_id）：
       move        {"action":"move","linear_x":..,"linear_y":..,"angular_z":..}
                   -> {"action":"move","status":"moving","linear_x",..,"request_id"}
       stop        {"action":"stop","emergency":false}
                   -> {"action":"stop","status":"stopped","linear_x":0,"angular_z":0}
       lift        {"action":"lift","cmd":0|1|2}  -> 磨盘升降 /grinder/disc_lift
       status      {"action":"status"}            -> 立即回一帧 ws_status（带 request_id）
       select_map  {"action":"select_map","name":"xxx"}
     失败统一回 {"action":<action>,"status":"error","message":"..."}

ws_status 字段名/层级照抄参考实现 build_status_data()+update_status()，
数据来源换成 robot_stack 的话题；本栈没有的字段给安全默认值（见 _build_status）。
"""
import asyncio
import json
import math
import time

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from .. import job_control, map_store as ms
from ..msg_convert import localization_status_to_dict, pose_stamped_to_dict
from ..ros_bridge import ros_bridge
from . import mapping
from .chassis import (  # 与 HTTP /move 同一续发锁存（不在此限速）
    arm_manual_velocity, clear_manual_velocity, get_aux_state, get_vfd_state,
)
from .working import get_working_state

router = APIRouter()

PUSH_PERIOD = 0.5
_clients: set = set()
_started = time.time()


# ───────────────────────── 状态帧 ─────────────────────────
def _latest(key, max_age=5.0):
    try:
        v = ros_bridge.node.get_latest(key, max_age=max_age)
        return v[0] if v else None
    except Exception:
        return None


def _num(key, default=0):
    m = _latest(key)
    return getattr(m, 'data', default) if m is not None else default


_JOB_STATE = {'IDLE': 'idle', 'PLANNED': 'ready', 'RUNNING': 'running', 'PAUSED': 'paused',
              'DONE': 'idle', 'FAILED': 'idle'}
_LOC_STATE = {'TRACKING': 'healthy', 'INITIALIZING': 'initializing', 'LOST': 'lost'}
_LOC_STATUS = {'TRACKING': 2, 'INITIALIZING': 1, 'LOST': 4}


def _job_snapshot():
    """返回 (job_state, segment_progress)。

    /coverage/state 和 /job_state 都是 latched，且 coverage_node 只在**状态跳变时**
    发布一次：RUNNING 期间长时间没有新报文。早先这里用 max_age=5.0 读，作业跑过
    5 秒就被判成无状态→idle，App 的「结束作业」按钮按 WS 顶层 job_state 判定，
    于是提示"当前没有进行中的作业"。这两个话题必须按 latched 语义读缓存。
    """
    # 预热窗口覆盖：与 HTTP /region/current 同口径，立即报 running 让 App 切出
    # 「暂停」按钮；进度给空串，避免上一轮残留的 100% 被当成新一轮已完成。
    override = getattr(job_control, 'reported_job_state', lambda: None)()
    if override is not None:
        return override, ''

    node = ros_bridge.node
    try:
        js = node.get_latest('job_state', max_age=None)
    except Exception:
        js = None
    try:
        cov = node.get_latest('coverage/state', max_age=None)
    except Exception:
        cov = None
    try:
        prog = node.get_latest('segment_progress', max_age=None)
    except Exception:
        prog = None

    raw = (getattr(js[0], 'data', '') if js else '') or ''
    raw = str(raw).strip().lower()
    if not raw:
        raw = (getattr(cov[0], 'data', '') if cov else '') or ''
    state = _JOB_STATE.get(str(raw).upper(), raw or 'idle')
    if state not in ('idle', 'ready', 'running', 'paused'):
        state = 'idle'

    text = (getattr(prog[0], 'data', '') if prog else '') or ''
    # /segment_progress 不是 latched：新一轮刚起步时话题里可能还留着上一轮的 100%，
    # 其到达时间早于本次 job_state 跳变就丢掉，避免 App 误判"作业已完成"。
    if js and prog and prog[1] > js[1] and '100%' in text:
        text = ''
    return state, text


def _build_status() -> dict:
    pose_msg = _latest('global_pose', 2.0)
    pose = pose_stamped_to_dict(pose_msg) if pose_msg is not None else None
    loc_msg = _latest('localization/status')
    loc = localization_status_to_dict(loc_msg) if loc_msg is not None else {}
    loc_state = loc.get('state') or getattr(_latest('localization/state'), 'data', '') or ''
    conf = float(loc.get('confidence', 0.0) or 0.0)
    job_state, segment_progress = _job_snapshot()
    # 总段数 latched、规划完只发一次，不能按 5s 时效读（App 点「开始作业」时
    # 常已过去几十秒），否则弹窗「总段数」一直显示 "--"。
    _total_msg = _latest('segment_total', max_age=None)
    segment_total = max(0, int(getattr(_total_msg, 'data', 0) or 0))
    cov = getattr(_latest('coverage/state', max_age=None), 'data', '') or ''
    # 路径方案真实值：读 coverage_node 的 /coverage/variant_applied 回执，
    # 不再硬编码 1（否则 App 方案高亮与实际规划对不上号）。getattr 兜底兼容测试桩。
    _applied_variant = getattr(ros_bridge.node, 'applied_variant',
                               lambda: {'variant': 0, 'edge_sweep': False})()
    _variant = int(_applied_variant['variant'])
    _edge_sweep = bool(_applied_variant['edge_sweep'])
    mode = getattr(_latest('robot_mode'), 'data', '') or ''
    # 与参考实现 robot_state.begin_job() 同口径：作业期间顶层模式进 JOB，
    # App 状态栏不再显示"空闲"，手动/建图入口的门禁也跟着收紧。
    if job_state == 'running' and mode in ('', 'idle'):
        mode = 'job'
    nav_state = getattr(_latest('system/navigation_state'), 'data', '') or ''
    ch = _latest('chassis/state')

    try:
        nav_raw = ros_bridge.node.nav_status() or {}
    except Exception:
        nav_raw = {}
    nav_active = nav_raw.get('state') in ('sending', 'running', 'canceling')

    xy = {'x': pose['x'], 'y': pose['y'], 'yaw': pose['yaw'], 'yaw_deg': pose['yaw_deg']} \
        if pose else {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'yaw_deg': 0.0}
    server_online = ros_bridge.node.mapping_online()
    # "在建图"看会话标记，不看 /save_map 在不在线（导航时它也在线，会把 App 卡在建图页）
    is_mapping = mapping.is_mapping()
    sel = ms.selected() or ''
    estop = bool(getattr(ch, 'estop_pressed', False)) if ch is not None else False
    loc_ok = loc_state.upper() == 'TRACKING'

    # 灯光/磨盘是单向写寄存器，grinder_remote 没有回读指令值的话题；
    # App 的按钮回显只看 ws_status（api-usage.md §5.3/§13.4），所以这里取
    # HTTP 接口记录的同一次下发状态，保证 HTTP 与 WS 两个通道不打架。
    vfd_state = get_vfd_state()
    _working = get_working_state()
    disc_rpm = _num('grinder/disc_rpm')
    vfd_running = vfd_state['cmd'] == 'fwd' or disc_rpm > 0

    # 作业规划路径 / 作业选区：从 ROS 桥接的真实状态读取。
    # 这两项原先在下面被硬编码为 []：coverage_node 规划好的 coverage/path 没被订阅，
    # 而 App 的 AutoFragment.syncNavPath / MapManagerFragment.observeRegionPolygon
    # 只认 ws_status 的这两个字段，每 0.5s 的空帧会把刚画的选区抹掉、路径永远画不出。
    # 取不到（ROS 未启动 / 尚未规划 / 已清区）时安全降级为空，语义等价"无路径/无选区"。
    try:
        full_path_pts = ros_bridge.node.full_path_points()
    except Exception:
        full_path_pts = []
    try:
        region_polygon = ros_bridge.node.selected_region()
    except Exception:
        region_polygon = []
    try:
        segment_labels = ros_bridge.node.segment_labels()
    except Exception:
        segment_labels = []
    try:
        preheat = job_control.preheat_status()
    except Exception:
        preheat = {'pending': False, 'delay_s': 0.0, 'remaining_s': 0.0}

    data = {
        'linear_x': 0.0, 'angular_z': 0.0,
        'uptime': int(time.time() - _started),
        'message_count': 0,
        'client_count': len(_clients),
        'odom': {**xy, 'linear_actual': 0.0, 'angular_actual': 0.0, 'total_distance': 0.0},
        'map_pose': {**xy, 'available': pose is not None},
        'robot_mode': mode or ('mapping' if is_mapping else ('navigation' if nav_active else 'idle')),
        'robot_status': 'ok',
        'robot_status_reason': '',
        'motion_state': 'moving' if nav_active or job_state == 'running' else 'stopped',
        'robot_direction': '',
        'ros2': {'running': ros_bridge.node is not None},
        'nav': {
            'strategy': 'action', 'active': nav_active,
            'stage': nav_raw.get('state', 'idle'),
            'goal_x': nav_raw.get('goal_x', 0), 'goal_y': nav_raw.get('goal_y', 0),
            'distance': round(float(nav_raw.get('distance_remaining', 0.0)), 3),
            'obstacle_detected': False, 'obstacle_distance': 0, 'obstacle_direction': '',
            'progress': 100 if nav_raw.get('state') == 'succeeded' else 0,
            'action_stage': nav_raw.get('state', ''), 'message': nav_raw.get('message', ''),
        },
        'slam': {'available': True, 'is_mapping': is_mapping, 'server_online': server_online},
        'lift': {'state': 0},
        'chassis_fb': {
            'ctrl_fb': {'gear': 0, 'velocity': 0.0},
            'bms_fb': {'soc': int(getattr(ch, 'battery_percent', 0) or 0),
                       'voltage': float(getattr(ch, 'battery_voltage', 0.0) or 0.0),
                       'charging': False},
            'error_fb': {'error_fb_level': 1 if ch is not None and (ch.motor_fault or ch.error_code) else 0,
                         'error_code': int(getattr(ch, 'error_code', 0) or 0)},
        },
        'selected_map': sel,
        'selected_map_display_name': sel,
        # 建图时没有定位节点，别让 App 一直弹"请设置初始位姿"
        'origin_required': (not loc_ok) and not is_mapping,
        'estop_active': estop,
        'map_view_yaw_deg': 0.0,
        'vfd': {
            'disc_rpm': disc_rpm, 'run_speed_rpm': disc_rpm,
            'target_speed_rpm': vfd_state['target_rpm'], 'current_a': _num('grinder/vfd_current'),
            'bus_voltage_v': _num('grinder/bus_voltage'),
            'left_voltage_v': _num('grinder/left_voltage'), 'right_voltage_v': _num('grinder/right_voltage'),
            'left_current_a': _num('grinder/left_current'), 'right_current_a': _num('grinder/right_current'),
            'left_fault': _num('grinder/left_fault'), 'right_fault': _num('grinder/right_fault'),
            'cmd': vfd_state['cmd'], 'status': 'running' if vfd_running else 'stopped',
        },
        'wheel_rpm': [float(_num('grinder/left_speed')), float(_num('grinder/right_speed'))],
        'path_variant': _variant,
        'segment_progress': segment_progress,
        'segment_total': segment_total,
        'segment_labels': segment_labels,
        'job_state': job_state,
        # 8s 磨盘预热期间明确告诉 App「已受理、还在准备」，避免误判为无响应。
        'preheat': preheat,
        'preheat_pending': bool(preheat['pending']),
        'preheat_remaining_s': float(preheat['remaining_s']),
        'resume_pending': False,
        'localization': {'state': _LOC_STATE.get(loc_state.upper(), 'unknown'),
                         'source': loc.get('source', ''),
                         'loc_status': _LOC_STATUS.get(loc_state.upper(), 0)},
        'ndt_confidence': {'raw_score': round(conf, 3), 'confidence_percent': round(conf, 1),
                           'start_navigation_allowed': loc_ok},
        'grinder': {
            'path_variant': _variant, 'edge_sweep': _edge_sweep,
            # 作业速度/宽度回显 App 最近一次成功下发的 /working/params（默认 0.03/0.10）；
            # 旧版写死 0.0 会让 App 速度滑杆一进页面就归零。
            'working_width': _working['working_width'], 'robot_width': _working['robot_width'],
            'work_speed': _working['work_speed'], 'turn_speed': _working['turn_speed'],
            # 磨盘预热延时（秒）：开始作业后先转磨盘、再等这么久才让车动。
            # 用 .get 兜底：进程内若注入了旧版工作状态的测试桩，不该因缺键 500。
            'disc_start_delay': _working.get('disc_start_delay', 8.0),
            'obstacle_mode': 'stop', 'servo_mode': 'manual',
            'segment_progress': segment_progress, 'segment_total': segment_total,
            'job_state': job_state, 'resume_pending': False,
            'ndt_confidence_raw': round(conf, 3), 'ndt_confidence_percent': round(conf, 1),
            'start_navigation_allowed': loc_ok,
            'full_path_pts': full_path_pts, 'full_path_variant': _variant,
            'segment_labels': segment_labels, 'region_polygon': region_polygon,
            'preheat': preheat, 'preheat_pending': bool(preheat['pending']),
            'preheat_remaining_s': float(preheat['remaining_s']),
            'vfd_status': '', 'head_lift_state': 0, 'grinder_runtime_min': 0.0,
            'grinder_wear_pct': 0.0, 'pressure_level': 0, 'current_pressure': 0.0,
        },
        # api-usage.md §13.4：灯光状态在 aux.light，缺字段 App 会按 false 显示。
        'aux': get_aux_state(), 'io': {}, 'region_stats': {},
        'params_rev': 0,
        'safety_state': getattr(_latest('safety/state'), 'data', '') or '',
        'coverage_state': cov,
    }
    return _clean(data)


async def broadcast_status() -> None:
    """状态变更后立刻给所有 WS 客户端推一帧（HTTP 路由 fire-and-forget 调用）。"""
    if not _clients:
        return
    for c in list(_clients):
        try:
            await c.push_status(_build_status())
        except Exception:  # noqa: BLE001 - 单个客户端断开不能影响其它客户端/HTTP
            pass


def _clean(o):
    if isinstance(o, float):
        if math.isnan(o) or math.isinf(o):
            return None
        return round(o, 4)
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


# ───────────────────────── 回复工具（对齐 WsResponder） ─────────────────────────
class _Conn:
    def __init__(self, ws: WebSocket):
        self.ws = ws
        self.lock = asyncio.Lock()
        self.last_grid = None

    async def send(self, msg: dict):
        async with self.lock:
            await self.ws.send_text(json.dumps(msg, ensure_ascii=False))

    async def reply(self, action, status, data=None, request_id=None):
        msg = {'action': action, 'status': status}
        if data:
            msg.update(data)
        if request_id:
            msg['request_id'] = request_id
        await self.send(msg)

    async def ok(self, action, message='', data=None, request_id=None):
        payload = {'message': message} if message else {}
        payload.update(data or {})
        await self.reply(action, 'success', payload, request_id)

    async def err(self, action, message, request_id=None):
        await self.reply(action, 'error', {'message': message}, request_id)

    async def push_status(self, data):
        data['action'] = 'ws_status'
        frame = ros_bridge.node.live_grid()
        if frame is not None and frame[1] != self.last_grid:
            grid, sequence = frame
            self.last_grid = sequence
            info = grid.info
            # Android fetches /slam/map when a new full frame has no changed cells.
            data['map_diff'] = {
                'full': True, 'changed': [], 'seq': int(sequence * 1_000_000),
                'w': info.width, 'h': info.height, 'res': info.resolution,
                'ox': info.origin.position.x, 'oy': info.origin.position.y,
            }
        await self.send(data)


# ───────────────────────── 指令处理 ─────────────────────────
async def _h_move(c: _Conn, m, rid):
    try:
        lx = float(m.get('linear_x', 0.0)); ly = float(m.get('linear_y', 0.0))
        az = float(m.get('angular_z', 0.0))
    except (TypeError, ValueError):
        return await c.err('move', 'linear_x/angular_z 必须是数字', rid)
    # 2026-12-14：不做入口限速/换算，速度由控制模块决定，急停由 safety_guard 处理。
    if not all(math.isfinite(v) for v in (lx, ly, az)):
        return await c.err('move', '速度必须是有限数值', rid)
    try:
        arm_manual_velocity(lx, az)
    except Exception as e:
        return await c.err('move', f'ROS 不可用: {e}', rid)
    await c.reply('move', 'moving', {'linear_x': lx, 'linear_y': ly, 'angular_z': az}, rid)


async def _h_stop(c: _Conn, m, rid):
    try:
        clear_manual_velocity()
    except Exception as e:
        return await c.err('stop', f'ROS 不可用，请尝试重启 ROS: {e}', rid)
    await c.reply('stop', 'stopped', {'linear_x': 0.0, 'angular_z': 0.0}, rid)


async def _h_lift(c: _Conn, m, rid):
    try:
        cmd = int(m.get('cmd', 0))
    except (TypeError, ValueError):
        cmd = -1
    if cmd not in (0, 1, 2):
        return await c.err('lift', 'cmd must be 0(停止), 1(升起) or 2(下降)', rid)
    try:
        ros_bridge.node.publish_disc_lift(cmd)   # /grinder/disc_lift
    except Exception as e:
        return await c.err('lift', f'ROS 不可用: {e}', rid)
    await c.ok('lift', data={'state': cmd}, request_id=rid)


async def _h_status(c: _Conn, m, rid):
    data = _build_status()
    if rid:
        data['request_id'] = rid
    await c.push_status(data)


async def _h_select_map(c: _Conn, m, rid):
    name = m.get('name', '')
    if not name:
        return await c.err('select_map', '缺少地图名称', rid)
    if not ms.exists(name):
        return await c.err('select_map', f'地图 {name} 不存在', rid)
    ms.select(name)
    # App 也可能走 WS select_map 切图：与 HTTP /slam/map/select 同一套清现场语义，
    # 否则旧 DONE/100%/旧路径会继续占着 /region/current 与 WS。
    cleared, clearing = job_control.clear_scene_and_schedule(ros_bridge.node)
    await c.ok('select_map', f'已切换到地图: {name}',
               {'name': name, 'cleared': cleared, 'clearing': clearing}, rid)
    await broadcast_status()


_HANDLERS = {'move': _h_move, 'stop': _h_stop, 'lift': _h_lift,
             'status': _h_status, 'select_map': _h_select_map}


# ───────────────────────── 端点 ─────────────────────────
async def _push_loop(c: _Conn):
    while True:
        await asyncio.sleep(PUSH_PERIOD)
        await c.push_status(_build_status())


@router.websocket('/ws')
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    c = _Conn(websocket)
    _clients.add(c)
    pusher = None
    try:
        first = _build_status()
        first['isfull'] = True
        await c.push_status(first)
        await c.send({'action': 'upgrade_status', 'update': {'status': 'idle'}})
        pusher = asyncio.create_task(_push_loop(c))
        while True:
            raw = await websocket.receive_text()
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                await c.err('unknown', '无效的 JSON 格式')
                continue
            action = msg.get('action')
            rid = msg.get('request_id')
            h = _HANDLERS.get(action)
            if h is None:
                await c.err(action or 'unknown', f'未知 action: {action}', rid)
            else:
                await h(c, msg, rid)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        _clients.discard(c)
        if pusher:
            pusher.cancel()
