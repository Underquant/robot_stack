"""Publish pose hints, request local correction and report scan availability."""
import asyncio
import math

from fastapi import APIRouter

from geometry_msgs.msg import PoseWithCovarianceStamped

from .. import map_store as ms
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1/slam')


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
    node.initialpose_pub.publish(msg)
    return ok_result({'x': x, 'y': y, 'theta': yaw},
                     message='已发布 /initialpose，relocalization 将以此为中心重新配准')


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
