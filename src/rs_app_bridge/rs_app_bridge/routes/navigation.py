"""/api/v1/nav/status、/goal、/cancel —— 接口清单「导航」分组。

接口清单对照：
  GET  /api/v1/nav/status    导航状态：读 /robot_mode             -> nav_status
  POST /api/v1/nav/goal      单点导航：/nav_cmd_group 0x1401      -> nav_goal
  POST /api/v1/nav/cancel    取消导航：/nav_cmd_group 0x1404      -> nav_cancel

robot_stack 的单点导航走标准 Nav2 NavigateToPose action（不是旧架构的 cmd_id
协议），也可以走 rs_interfaces/MissionCommand 的 'goto' 指令（会经过
mission_manager 的状态机）。这里直接用 NavigateToPose action，因为它更底层、
语义最贴近"单点导航"这个接口本身的定义；多点巡航任务请走
/api/v1/mission/command（见 region.py 同级的任务接口，暂未在本次范围内，
见 README 的接口覆盖说明）。
"""
import asyncio
import math

from fastapi import APIRouter

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1/nav')


@router.get('/status')
async def nav_status():
    data = ros_bridge.node.nav_status()
    state = data['state']
    return ok_result({
        **data, 'active': state in ('sending', 'running', 'canceling'),
        'stage': state, 'distance': data.get('distance_remaining'), 'strategy': 'action',
    })


@router.post('/goal')
async def nav_goal(data: dict):
    ready, message = ros_bridge.node.localization_readiness()
    if not ready:
        return err_result(message)
    try:
        x, y = float(data['x']), float(data['y'])
        yaw = float(data.get('yaw', data.get('theta', 0.0)))
    except (KeyError, TypeError, ValueError):
        return err_result('需要 x、y（必填）、yaw（可选，默认 0）')
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return err_result('x/y/yaw 必须是有限数值')
    ok, message = await asyncio.to_thread(ros_bridge.node.send_nav_goal, x, y, yaw)
    if ok:
        return ok_result({'x': x, 'y': y, 'yaw': yaw}, message=message)
    return err_result(message)


@router.post('/cancel')
async def nav_cancel():
    ok, message = await asyncio.to_thread(ros_bridge.node.cancel_nav_goal)
    if ok:
        return ok_result({}, message=message)
    return err_result(message)
