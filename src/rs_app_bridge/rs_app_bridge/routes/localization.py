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
    if node.count_subscribers('initialpose') == 0:
        return err_result('定位节点尚未启动，请先启动导航栈')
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


@router.get('/scan')
async def scan():
    return ok_result({'available': False, 'reason': 'scan_contract_pending', 'points': []})
