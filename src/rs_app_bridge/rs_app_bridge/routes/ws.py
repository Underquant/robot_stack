"""/ws —— 接口清单「状态」分组：实时推送位姿/状态/进度话题。

接口清单对照：
  WS /ws   实时推送：位姿/状态/进度话题   -> 本文件 websocket_endpoint

做法：固定周期（默认 5Hz）把几个关键缓存值打包成一条 JSON 推给客户端，
不是把 ROS 话题原始消息转发（原始消息里有很多 App 不需要的字段，直接转发
会让客户端自己再做一遍字段映射，没有必要）。字段名和 msg_convert.py 里
REST 接口用的字段名保持一致，方便 App 端复用同一套解析代码。
"""
import asyncio
import json

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from ..msg_convert import (
    chassis_state_to_dict, localization_status_to_dict, mission_state_to_dict, pose_stamped_to_dict,
)
from ..ros_bridge import ros_bridge

router = APIRouter()

_PUSH_HZ = 5.0


def _snapshot() -> dict:
    node = ros_bridge.node
    out: dict = {}

    pose = node.get_latest('global_pose', max_age=2.0)
    out['pose'] = pose_stamped_to_dict(pose[0]) if pose else None

    loc = node.get_latest('localization/status', max_age=5.0)
    out['localization'] = localization_status_to_dict(loc[0]) if loc else None

    cov = node.get_latest('coverage/state', max_age=5.0)
    out['coverage_state'] = cov[0].data if cov else None

    mission = node.get_latest('mission/state', max_age=5.0)
    out['mission'] = mission_state_to_dict(mission[0]) if mission else None

    chassis = node.get_latest('chassis/state', max_age=5.0)
    out['chassis'] = chassis_state_to_dict(chassis[0]) if chassis else None

    safety = node.get_latest('safety/state', max_age=5.0)
    out['safety_state'] = safety[0].data if safety else None

    return out


@router.websocket('/ws')
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    period = 1.0 / _PUSH_HZ
    try:
        while True:
            await websocket.send_text(json.dumps(_snapshot(), ensure_ascii=False))
            await asyncio.sleep(period)
    except WebSocketDisconnect:
        pass
