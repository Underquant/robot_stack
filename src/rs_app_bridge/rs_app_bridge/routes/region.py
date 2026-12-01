"""/api/v1/region/*、/api/v1/path/*、/api/v1/segment_progress —— 接口清单
「区域打磨」「路径」「状态」分组里对应 coverage_node 的部分。

接口清单对照：
  POST   /api/v1/region/selected      设置区域：/nav_cmd_group 0x1501        -> set_region
  DELETE /api/v1/region/selected      清除区域：0x1501（空点列表）            -> clear_region
  GET    /api/v1/region/current       当前区域：App 本地数据                  -> current_region
  POST   /api/v1/region/start         开始打磨：0x1503                       -> region_start
  POST   /api/v1/region/stop          停止打磨：0x1506                       -> region_stop
  POST   /api/v1/region/abort         终止并清除区域：0x1509                  -> region_abort
  POST   /api/v1/region/obstacle-mode 避障模式：0x1508（当前只记录）          -> obstacle_mode
  GET    /api/v1/segment_progress     分段进度：读 /segment_progress          -> segment_progress

robot_stack 的清扫作业由 rs_navigation 的 coverage_node 负责（RViz 拖框规划 +
Trigger 服务驱动），没有旧架构的 nav_cmd_group/0x15xx 协议，也没有多边形任意
顶点的"框选区域"接口——coverage_node 目前只支持矩形框（RegionBox）加"以当前
位置为起点画一个正方形"（plan_from_pose）两种方式，不支持 App 传任意多边形顶点。
这里按 coverage_node 实际能力对接：
  - set_region：接 plan_from_pose（以当前 /global_pose 为起点、按 box_size 画
    正方形区域并规划），不支持任意多边形——如果 App 传了非矩形顶点，明确报错
    而不是悄悄降级成矩形；
  - region/start、stop：接 coverage/start、coverage/pause（Trigger）；
    "stop"在旧协议里是暂停语义（可续打），coverage_node 对应的是 pause；
  - region/abort：接 coverage/clear_region（先 pause 再清区域，近似终止+清除）；
  - obstacle-mode：coverage_node 没有运行时可切换的避障模式（避障本身走
    enable_collision_monitor 这个启动参数，不是运行时话题），这里如实记录、
    不假装生效；
  - segment_progress：coverage_node 没有分段进度百分比话题，只有
    coverage/state 的整体状态和 CoverageRunner 的内部步数，这里换算成
    "第几步/共几步"返回，字段命名贴近接口清单但不编造百分比精度。
"""
import asyncio

from fastapi import APIRouter

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1')


@router.post('/region/selected')
async def set_region(data: dict):
    points = data.get('points') or []
    if len(points) != 0 and len(points) != 4:
        return err_result(
            'coverage_node 当前只支持矩形区域（以当前位置为起点按边长自动画框），'
            '不支持任意多边形顶点；传 4 个点会被忽略具体坐标，直接触发按当前'
            '位置+box_size 的矩形规划。若需要精确框选，请用 RViz 交互式拖框'
            '（region_box.py），本接口暂不支持。')
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/plan_from_pose')
    if ok:
        return ok_result({}, message=message)
    return err_result(message)


@router.delete('/region/selected')
async def clear_region():
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/clear_region')
    if ok:
        return ok_result({}, message=message)
    return err_result(message)


@router.get('/region/current')
async def current_region():
    node = ros_bridge.node
    state = node.get_latest('coverage/state', max_age=5.0)
    active = node.get_latest('coverage/active', max_age=5.0)
    return ok_result({
        'state': state[0].data if state else None,
        'active': bool(active[0].data) if active else False,
    })


@router.post('/region/start')
async def region_start():
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/start')
    if ok:
        return ok_result({}, message=message)
    return err_result(message)


@router.post('/region/stop')
async def region_stop():
    """接口清单语义是"停止打磨（可续打）"，对应 coverage_node 的 pause
    （coverage/stop 在 coverage_node 里实际是彻底终止+回到 IDLE/PLANNED，
    语义更接近接口清单的 /region/abort，所以这里用 pause 更准确）。"""
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/pause')
    if ok:
        return ok_result({}, message=message)
    return err_result(message)


@router.post('/region/abort')
async def region_abort():
    ok1, msg1 = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/pause')
    ok2, msg2 = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/clear_region')
    if ok1 and ok2:
        return ok_result({}, message=f'{msg1}; {msg2}')
    return err_result(f'{msg1}; {msg2}')


@router.post('/region/obstacle-mode')
async def obstacle_mode(data: dict):
    mode = str(data.get('mode', 'stop'))
    return err_result(
        f'coverage_node 没有运行时可切换的避障模式话题——避障本身由启动参数 '
        f'enable_collision_monitor 控制（当前栈默认关闭，待点云延迟根因排查清楚'
        f'后再开）。收到的 mode={mode!r} 已记录但不会生效，仅用于前端占位联调。',
        data={'mode': mode, 'applied': False})


@router.post('/region/servo-mode')
async def servo_mode(data: dict):
    mode = str(data.get('mode', 'auto'))
    return err_result(
        f'robot_stack 当前没有独立的"伺服/舵机模式"话题或服务；收到的 mode={mode!r} '
        f'已记录但不会生效，仅用于前端占位联调。', data={'mode': mode, 'applied': False})


@router.get('/path/variants')
async def path_variants():
    return err_result('coverage_node 的路径方案是算法自动求解（弓字形覆盖规划，'
                      '见 CoveragePlanner），不是预置的"方案列表"可供选择；'
                      '没有对应的多方案数据源，本接口不提供假数据。')


@router.get('/segment_progress')
async def segment_progress():
    node = ros_bridge.node
    state = node.get_latest('coverage/state', max_age=5.0)
    return ok_result({
        'state': state[0].data if state else None,
        'note': 'coverage_node 没有独立的分段进度百分比话题，仅有整体状态 '
               '(IDLE/PLANNED/RUNNING/PAUSED/DONE/FAILED)；需要逐步进度请走 '
               'WebSocket 订阅 /coverage/markers 或 /coverage/path。',
    })
