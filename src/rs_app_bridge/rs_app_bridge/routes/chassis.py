"""/api/v1/move、/stop、/motor/reset、/vfd/* —— 接口清单「运动底盘」分组。

接口清单对照：
  POST /api/v1/move、/api/v1/stop           手动遥控：/cmd_vel_manual          -> move/stop
  POST /api/v1/motor/reset                  电机复位：无（接口清单写"无"）      -> motor_reset
  POST/GET /api/v1/vfd/cmd、speed、freq、status  变频器：无                    -> vfd_cmd/vfd_speed/vfd_status
  POST/GET /api/v1/robot/lidar-offset-calib/*    雷达标定：无                  -> 见 routes/calib.py
  POST/GET /api/v1/lift/status、control     升降：无                          -> 不支持，见下方说明
  POST/GET /api/v1/aux/control、status      辅助设备：无                      -> 只对接"灯光"，其余不支持

接口清单这几项备注"未对接，需确认"，这次对着 grinder_remote.py 的真实话题表
（不是 lk_Ros2grinder 参考项目文档里写的 /vfd/run_speed、/vfd/status 等旧硬件
接口名——这版 grinder_remote.py 用的是 /grinder/disc_speed、/grinder/disc_switch）
一一核实后对接：
  - move/stop：发 /cmd_vel_joy（twist_mux 里优先级 100，走 safety_guard 的急停/
    限速保护，不是直接发到 /cmd_vel_out 绕过安全层）。HTTP /move 会锁存速度并
    按 20Hz 续发，避免 HTTP 帧间隔超过 safety_guard 的 0.25s 看门狗造成顿挫；
  - motor/reset：/grinder/reset（Int16，1=左 2=右），grinder_remote.py 已经
    订阅了这个话题（_reset_cb），能直接接；
  - vfd/*：robot_stack 没有独立的"变频器"抽象，磨盘转速/开关就是 grinder_remote
    的 /grinder/disc_speed（RPM）、/grinder/disc_switch（开/关），按这两个话题
    对接，字段名沿用接口清单的 "vfd" 措辞方便 App 对照；
  - lift/control：robot_stack 没有升降平台这个硬件概念（磨盘升降用的是
    disc_lift，不是独立升降平台），接口清单的 lift 如果指的是磨盘升降，
    应该用 /api/v1/aux/control 的 grind_lift，这里不重复定义同名语义；如果
    指的是别的升降硬件，robot_stack 目前没有对应话题，不支持；
  - aux/control：只接"灯光"（/grinder/light），water/fan 这两个设备
    robot_stack 没有对应话题，不支持；grind_lift 接 /grinder/disc_lift。
    响应按 App 协议（api-usage.md §5.1）返回 aux 四开关全量状态，并把同一份状态
    写入 WS ws_status 的 aux 字段供按钮回显；灯光/升降/磨盘指令都是单向写寄存器，
    没有硬件回读话题，因此状态以"最近一次下发成功"为准，进程重启后回到安全默认值。
"""
import asyncio
import math
import threading
import time

from fastapi import APIRouter

from geometry_msgs.msg import Twist

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1')

# ───────────────────────── App 状态回显 ─────────────────────────
# api-usage.md §5.1/§13.4：App 的灯光/磨盘按钮状态以 ws_status 帧为准，
# 而 /grinder/light、/grinder/disc_switch、/grinder/disc_speed 都是单向写寄存器，
# grinder_remote 没有把这些指令镜像回可读话题（只有 disc_rpm 有反馈）。
# 因此在这里记录"最近一次由 App 下发且已成功发布"的目标状态，供 HTTP 响应和
# WS 状态帧共用，保证两个通道看到的值一致；进程重启后回退到全关/停止的安全值。
# water/fan 这版硬件没有对应话题，状态恒为 false（App 侧字段缺失也按 false 处理）。
_STATE_LOCK = threading.Lock()
_AUX_STATE = {'grind_lift': False, 'water': False, 'light': False, 'fan': False}
_VFD_STATE = {'cmd': 'stop', 'target_rpm': 0}

_VFD_RPM_MAX = 1800  # api-usage.md §4.1：App 侧约定的磨盘转速上限


def get_aux_state() -> dict:
    """返回辅助开关全量状态快照（键名与 api-usage.md 的 aux.* 一致）。"""
    with _STATE_LOCK:
        return dict(_AUX_STATE)


def set_aux_state(device: str, on: bool) -> dict:
    with _STATE_LOCK:
        if device in _AUX_STATE:
            _AUX_STATE[device] = bool(on)
        return dict(_AUX_STATE)


def get_vfd_state() -> dict:
    with _STATE_LOCK:
        return dict(_VFD_STATE)


def set_vfd_cmd(cmd: str) -> dict:
    with _STATE_LOCK:
        _VFD_STATE['cmd'] = cmd
        return dict(_VFD_STATE)


def set_vfd_target_rpm(rpm: int) -> dict:
    with _STATE_LOCK:
        _VFD_STATE['target_rpm'] = int(rpm)
        return dict(_VFD_STATE)


_SPEED_LIMIT_LINEAR = 0.6   # 跟 rs_safety/config/safety.yaml 的 max_v 对齐，仅做入口粗校验
_SPEED_LIMIT_ANGULAR = 0.6

# HTTP /move 在 api-usage.md 里定位为"WS 未连接时补首帧"的兜底：它本来不是
# 连续控制通道。但 safety_guard 的 cmd_timeout 只有 0.25s、twist_mux 的
# joystick timeout 0.5s，HTTP 帧间隔偶尔超过 0.25s 就会被下游清零，表现为
# 车一顿一顿。这里把最近一次速度锁存，由内部 20Hz 定时器持续续发到
# cmd_vel_joy，直到收到 /stop 或超过空闲时限（防止 App 断线后车一直跑）。
REPUBLISH_HZ = 20.0
LATCH_IDLE_SEC = 1.0
_latch_target = (0.0, 0.0)
_latch_until = 0.0
_latch_task: asyncio.Task | None = None


def _publish_twist_now(lx: float, az: float):
    t = Twist()
    t.linear.x = float(lx)
    t.angular.z = float(az)
    ros_bridge.node.cmd_vel_manual_pub.publish(t)


def clear_manual_velocity():
    """停止续发并立即发一帧零速；/stop 与 WS stop 共用。"""
    global _latch_task, _latch_until, _latch_target
    task = _latch_task
    _latch_task = None
    _latch_until = 0.0
    _latch_target = (0.0, 0.0)
    if task is not None and not task.done():
        task.cancel()
    _publish_twist_now(0.0, 0.0)


async def _republish_loop():
    """锁存期间按固定频率续发；空闲超时后补一帧零速并自然退出。"""
    global _latch_task
    period = 1.0 / REPUBLISH_HZ
    while True:
        await asyncio.sleep(period)
        try:
            if time.monotonic() >= _latch_until:
                _publish_twist_now(0.0, 0.0)
                if _latch_task is asyncio.current_task():
                    _latch_task = None
                return
            _publish_twist_now(*_latch_target)
        except Exception:
            # ROS 链路不可用时停止续发，避免后台任务反复抛错/刷日志；
            # 下一次 /move 会重新锁存并启动新的定时器。
            if _latch_task is asyncio.current_task():
                _latch_task = None
            return


def arm_manual_velocity(lx: float, az: float):
    """更新目标速度并（必要时）启动续发定时器；零速按停止处理。"""
    global _latch_target, _latch_until, _latch_task
    if lx == 0.0 and az == 0.0:
        clear_manual_velocity()
        return
    _latch_target = (float(lx), float(az))
    _latch_until = time.monotonic() + LATCH_IDLE_SEC
    _publish_twist_now(*_latch_target)
    if _latch_task is None or _latch_task.done():
        _latch_task = asyncio.create_task(_republish_loop())


@router.post('/move')
async def move(data: dict):
    try:
        linear_x = float(data.get('linear_x', 0.0))
        angular_z = float(data.get('angular_z', 0.0))
    except (TypeError, ValueError):
        return err_result('linear_x/angular_z 必须是数字')
    if not all(math.isfinite(v) for v in (linear_x, angular_z)):
        return err_result('速度必须是有限数值')
    if abs(linear_x) > _SPEED_LIMIT_LINEAR or abs(angular_z) > _SPEED_LIMIT_ANGULAR:
        return err_result(f'速度超出安全层硬限速（线速度 ±{_SPEED_LIMIT_LINEAR} m/s，'
                          f'角速度 ±{_SPEED_LIMIT_ANGULAR} rad/s），已拒绝下发；'
                          f'真正的硬限速仍由 safety_guard 兜底，这里只是提前拦截明显超范围的输入。')
    try:
        arm_manual_velocity(linear_x, angular_z)
    except Exception as e:
        return err_result(f'ROS 不可用: {e}')
    return ok_result({'linear_x': linear_x, 'angular_z': angular_z},
                     message='已锁存速度并按 20Hz 续发 /cmd_vel_joy（经 twist_mux→safety_guard）；'
                             f'{LATCH_IDLE_SEC}s 无新指令自动停车')


@router.post('/stop')
async def stop():
    try:
        clear_manual_velocity()
    except Exception as e:
        return err_result(f'ROS 不可用: {e}')
    return ok_result({}, message='已停止续发并发布零速到 /cmd_vel_joy')


@router.post('/motor/reset')
async def motor_reset(data: dict):
    side = str(data.get('side', '')).strip().lower()
    mapping = {'left': 1, 'right': 2}
    if side not in ('left', 'right', 'both'):
        return err_result("side 必须是 'left'、'right' 或 'both'")
    targets = (1, 2) if side == 'both' else (mapping[side],)
    for v in targets:
        ros_bridge.node.publish_motor_reset(v)
    return ok_result({'side': side, 'values': list(targets)}, message='已发布 /grinder/reset')


@router.post('/vfd/cmd')
async def vfd_cmd(data: dict):
    cmd = str(data.get('cmd', '')).strip().lower()
    if cmd not in ('fwd', 'stop'):
        return err_result("cmd 必须是 'fwd'（启动）或 'stop'（停止）")
    ros_bridge.node.publish_disc_switch(cmd == 'fwd')
    set_vfd_cmd(cmd)
    # status 与 WS vfd.status 同口径：App 按这个字段刷新磨盘启停按钮。
    return ok_result({'cmd': cmd, 'status': 'running' if cmd == 'fwd' else 'stopped'},
                     message='已发布 /grinder/disc_switch')


@router.post('/vfd/speed')
async def vfd_speed(data: dict):
    try:
        speed = float(data['speed'])
    except (KeyError, TypeError, ValueError):
        return err_result('需要 speed（RPM，数值）')
    # 上限按 App 协议约定收紧到 1800（Int16 本身能装到 32767，但那不是协议范围）。
    if not math.isfinite(speed) or not 0 <= speed <= _VFD_RPM_MAX:
        return err_result(f'磨盘转速需要在 0–{_VFD_RPM_MAX} RPM 之间')
    rpm = int(round(speed))
    ros_bridge.node.publish_disc_speed(rpm)
    set_vfd_target_rpm(rpm)
    return ok_result({'speed': rpm, 'speed_rpm': rpm}, message='已发布 /grinder/disc_speed')


@router.post('/vfd/freq')
async def vfd_freq():
    return err_result('grinder_remote 没有独立的频率话题（磨盘只接受 RPM 指令 '
                      '/grinder/disc_speed），请改用 /api/v1/vfd/speed。')


@router.get('/vfd/status')
async def vfd_status():
    node = ros_bridge.node
    fields = {
        'disc_rpm': 'grinder/disc_rpm', 'bus_voltage': 'grinder/bus_voltage',
        'vfd_current': 'grinder/vfd_current', 'left_speed_rpm': 'grinder/left_speed',
        'right_speed_rpm': 'grinder/right_speed', 'left_fault': 'grinder/left_fault',
        'right_fault': 'grinder/right_fault', 'left_voltage': 'grinder/left_voltage',
        'right_voltage': 'grinder/right_voltage', 'left_current': 'grinder/left_current',
        'right_current': 'grinder/right_current',
    }
    data = {}
    for key, topic in fields.items():
        entry = node.get_latest(topic, max_age=5.0)
        data[key] = entry[0].data if entry else None
    return ok_result(data)


@router.get('/lift/status')
async def lift_status():
    return err_result(
        'robot_stack 没有独立的升降平台硬件/话题；若指的是磨盘升降，请用 '
        '/api/v1/aux/control {"device": "grind_lift"}（对应 /grinder/disc_lift）。')


@router.post('/lift/control')
async def lift_control():
    return err_result(
        'robot_stack 没有独立的升降平台硬件/话题；若指的是磨盘升降，请用 '
        '/api/v1/aux/control {"device": "grind_lift"}（对应 /grinder/disc_lift）。')


@router.post('/aux/control')
async def aux_control(data: dict):
    device = str(data.get('device', '')).strip().lower()
    on = data.get('on')
    if not isinstance(on, bool):
        return err_result('on 必须是布尔值 true/false')
    if device == 'light':
        ros_bridge.node.publish_light(on)
        aux = set_aux_state('light', on)
        return ok_result({'device': device, 'on': on, 'aux': aux}, message='已发布 /grinder/light')
    if device == 'grind_lift':
        ros_bridge.node.publish_disc_lift(1 if on else 0)
        aux = set_aux_state('grind_lift', on)
        return ok_result({'device': device, 'on': on, 'aux': aux}, message='已发布 /grinder/disc_lift')
    return err_result(
        f"device={device!r} 不支持：robot_stack 只有 'light'（/grinder/light）和 "
        f"'grind_lift'（/grinder/disc_lift）两个可控设备；'water'/'fan' 在这版硬件上"
        f"没有对应话题。")


@router.get('/aux/status')
async def aux_status():
    node = ros_bridge.node
    disc_rpm = node.get_latest('grinder/disc_rpm', max_age=5.0)
    return ok_result({
        # api-usage.md §5.1：与 /aux/control 响应、WS aux 帧同口径的四开关全量状态。
        'aux': get_aux_state(),
        'note': "robot_stack 没有灯光/升降的回读状态话题（均为单向指令，无反馈）；"
               "这里返回最近一次下发成功的指令状态，disc_rpm 可间接反映磨盘是否在转。",
        'disc_rpm': disc_rpm[0].data if disc_rpm else None,
    })
