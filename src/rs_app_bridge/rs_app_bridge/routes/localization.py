"""Publish pose hints, request local correction and report scan availability."""
import asyncio
import math
import time

from fastapi import APIRouter

from geometry_msgs.msg import PoseWithCovarianceStamped

from .. import map_store as ms
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1/slam')

# 手动设原点后等待 relocalization 真正配准成功的最长时间/轮询间隔。
ORIGIN_WAIT_TIMEOUT_S = 60.0
ORIGIN_WAIT_POLL_S = 0.2


async def _wait_until_localized(node, timeout_s=ORIGIN_WAIT_TIMEOUT_S,
                                poll_s=ORIGIN_WAIT_POLL_S,
                                started_at: float | None = None) -> tuple[bool, dict]:
    """发布 /initialpose 后轮询，直到 TRACKING+ready（成功）或 hint 明确失败。

    返回 (是否成功, {state, confidence, source, reason})。只读 bridge 缓存，不阻塞 ROS executor。
    hint_failed 是 latched 话题：relocalization 收到新 initialpose 时先发 false、连续失败
    达阈值才发 true。为避免上一轮残留的 true 误判本轮失败，started_at（发布 initialpose
    的时刻）之后到达的信号才算数——bridge 缓存时间戳与这里同为 time.monotonic()。
    """
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_s
    if started_at is None:
        started_at = time.monotonic()
    last = {'state': 'unknown', 'confidence': 0.0, 'source': 'none', 'reason': 'timeout'}
    while True:
        status = node.get_latest('localization/status', max_age=2.0)
        state = node.get_latest('localization/state', max_age=2.0)
        ready = node.get_latest('localization/ready', max_age=2.0)
        s = status[0] if status else None
        state_name = getattr(s, 'state', '') or (state[0].data if state else '')
        is_ready = bool(ready and ready[0].data) or bool(s and getattr(s, 'ready', False))
        last = {
            'state': state_name or 'unknown',
            'confidence': float(getattr(s, 'confidence', 0.0) or 0.0),
            'source': getattr(s, 'source', '') or 'none',
            'reason': 'timeout',
        }
        if state_name == 'TRACKING' and is_ready:
            return True, last
        # 本轮 hint 配准明确失败：立即返回，不用等满 timeout（成功路径仍等 TRACKING）
        hint = node.get_latest('localization/hint_failed', max_age=None)
        if hint:
            hmsg, age = hint
            arrived_at = time.monotonic() - age
            if getattr(hmsg, 'data', False) and arrived_at > started_at:
                last['reason'] = 'hint_failed'
                return False, last
        if loop.time() >= deadline:
            return False, last
        await asyncio.sleep(poll_s)


@router.post('/origin')
async def set_origin(data: dict):
    try:
        x, y, yaw = float(data['x']), float(data['y']), float(data.get('theta', 0.0))
    except (KeyError, TypeError, ValueError):
        return err_result('需要 x、y 数值，theta 为可选弧度值')
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return err_result('x/y/theta 必须是有限数值')

    name = data.get('map_name')
    if name and name != ms.selected():
        return err_result('请先选中目标地图并启动定位')
    node = ros_bridge.node
    # 这里只能检查 loc 有没有启动（有没有人订阅 initialpose），不能检查“定位
    # 有没有就绪”——那是 localization_readiness() 的职责，两者是不同的信号。
    # 之前把“initialpose 没人订阅”这一种情况报成“定位节点尚未启动”，但 App
    # 侧已经在用 /status 的 localization_ready 显示实时位姿，等于“明明在
    # TRACKING 却提示未启动”，用户看到的就是接口对不上。这里把两种信号分开
    # 报，哪种不满足就说哪种，不要用一个笼统的错误互相掩盖。
    # 注意：这个接口本身就是“手动纠正/找回定位”的手段，不能反过来要求
    # localization_readiness() 已经 ready 才能用——那会让它在真正需要它的
    # 场景（定位丢失、还没 TRACKING）里直接被挡掉，等于把恢复手段废了。
    if node.count_subscribers('initialpose') == 0:
        # count_subscribers() 读的是本地 DDS 发现表：bridge 节点和 relocalization
        # 节点即使都已经在跑，图发现也可能有几百毫秒到几秒的滞后（尤其是刚重启
        # 过 bridge 或 loc 之后的第一次请求）。/global_pose 已经在走就足以证明
        # relocalization 本身在运行——这里短轮询等发现完成，而不是一次读到 0
        # 就直接报错，避免和 App 已经显示实时位姿的情况互相矛盾。
        for _ in range(10):
            await asyncio.sleep(0.2)
            if node.count_subscribers('initialpose') > 0:
                break
        else:
            return err_result('定位节点（relocalization）尚未启动或还未完成对 /initialpose 的订阅，'
                              '请先在系统管理里启动导航栈（loc 模块），稍候几秒后重试')
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    started_at = time.monotonic()   # 本轮请求的起点：用于区分新一轮 hint 失败与上一轮残留信号
    node.initialpose_pub.publish(msg)
    # 发布 /initialpose 只是「请求」，真正成功要等 relocalization 重新配准进入
    # TRACKING + ready。App 仅凭 HTTP status 判断成功与否，所以未达标必须回 error，
    # 否则会出现「后端还没定位、App 已弹定位成功」的假成功。
    # 失败有两条快路径：hint 连续失败（relocalization 上报 hint_failed）立即返回；
    # 否则等满 timeout。成功路径始终是等 TRACKING，不受失败计时影响。
    localized, info = await _wait_until_localized(
        node, ORIGIN_WAIT_TIMEOUT_S, ORIGIN_WAIT_POLL_S, started_at)
    payload = {
        'localized': localized,
        'map_name': name or ms.selected(),
        'x': x, 'y': y, 'yaw': yaw,
        'confidence': round(info['confidence'], 1),
        'auto_searched': False,
        'source': 'manual',
    }
    if localized:
        return ok_result(payload, message='定位成功')
    payload['reason'] = info['reason']
    if info['reason'] == 'hint_failed':
        # 手动选的点配不上：立即告知，让 App 提示用户重新手动匹配（选更准的位置/朝向）
        return err_result('手动匹配失败：所选位置/朝向与地图对不上，请重新手动匹配', data=payload)
    return err_result(
        f'等待定位超时（{int(ORIGIN_WAIT_TIMEOUT_S)}s），当前状态 {info["state"]}，请重新选点或检查地图',
        data=payload)


@router.post('/origin/auto')
async def auto_relocate():
    ok, message = await asyncio.to_thread(
        ros_bridge.node.call_trigger, 'relocalization/correct')
    note = ('注意：relocalization/correct 只是提前触发下一周期的一次局部配准'
           '（适用于 DEAD_RECKONING 推退或 init_only 模式下的手动校正），'
           '不是从零开始的全局重定位；若定位已彻底丢失，应检查 /initialpose'
           '或重启定位节点。')
    if ok:
        return ok_result({}, message=f'{message}；{note}')
    return err_result(f'{message}；{note}')


@router.post('/calibrate')
async def calibrate_voxel(data: dict | None = None):
    """自动标定 kiss_voxel_size：闭环实测若干候选体素，返回推荐值。
    标定耗时数十秒，这里放到线程池执行，避免阻塞 FastAPI event loop。"""
    data = data or {}
    try:
        vmin = float(data.get('voxel_min', 0.5))
        vmax = float(data.get('voxel_max', 2.0))
        candidates = int(data.get('candidates', 8))
        trials = int(data.get('trials', 3))
        interval = float(data.get('trial_interval', 1.0))
        apply_best = bool(data.get('apply_best', False))
    except (TypeError, ValueError):
        return err_result('参数必须是数值：voxel_min/voxel_max/candidates/trials/trial_interval')
    import json as _json
    ok, message, best, report = await asyncio.to_thread(
        ros_bridge.node.call_calibrate_voxel,
        vmin, vmax, candidates, trials, interval, apply_best)
    payload = {'best_voxel': best}
    if report:
        try:
            payload['report'] = _json.loads(report)
        except (ValueError, TypeError):
            payload['report_raw'] = report
    if ok:
        return ok_result(payload, message=message)
    return err_result(message, data=payload)


@router.get('/scan')
async def scan(max_points: int = 1000):
    """供 App 点云对齐设初始位姿：按需取一帧 FAST-LIO 扫描的 2D xy 点。

    relocalization 侧完全按需计算——App 不请求时不采样、不发布点云，节省 RK3588 算力。
    点在底盘(base_footprint)系：App 用 center(x,y)+R(yaw)*p 投到 PGM 打分，与后端
    是否已自动定位无关（无 /odom 时退化为 odom，见 frame 字段），最多 1000 个。
    日志中间件会把本接口的请求参数与响应体整体省略，避免上千个点刷爆 bridge.log。
    """
    if max_points <= 0:
        max_points = 1000
    data = await asyncio.to_thread(ros_bridge.node.get_scan_points, max_points)
    if not data.get('available'):
        # 静默失败：旧固件/未启动定位时按契约返回 available=false，不报 5xx。
        return ok_result({'available': False, 'points': [],
                          'reason': data.get('reason', 'scan unavailable')})
    return ok_result({
        'available': True,
        'points': data['points'],
        'frame': data.get('frame', 'map'),
        'count': data.get('count', len(data['points'])),
    })
