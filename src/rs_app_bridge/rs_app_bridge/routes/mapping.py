"""/api/v1/slam/start、/stop、/save、/save/status、/status、/map —— 接口清单「建图」分组。

接口清单对照：
  GET  /api/v1/slam/status         建图状态：读 /robot_mode                -> slam_status
  POST /api/v1/slam/start          开始建图：/map_cmd_group 0x1301          -> slam_start
  POST /api/v1/slam/stop           停止建图（不保存）：0x1303               -> slam_stop
  POST /api/v1/slam/save           保存地图：0x1302 is_save=1               -> slam_save
  GET  /api/v1/slam/save/status    保存进度：读保存结果                     -> slam_save_status
  GET  /api/v1/slam/map            实时地图：读 /map                        -> slam_map

robot_stack 的建图是独立进程组（robot.sh mapping 模块），没有旧架构的
0x1301~0x1303 协议。start/stop 通过 routes/system.py 调 robot.sh 起停
tf + lidar + lio_map；save 调 lio_bridge 的 /save_map Trigger，保存后新图
出现在 /api/v1/slam/maps 列表里。建图与导航互斥，由 system.py 检查。
"""
import asyncio

from fastapi import APIRouter

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1/slam')



@router.get('/status')
async def slam_status():
    node = ros_bridge.node
    nav_state = node.get_latest('system/navigation_state', max_age=10.0)
    return ok_result({
        'navigation_stack_state': nav_state[0].data if nav_state else None,
        'note': 'robot_stack 没有专门的建图进程状态话题；如需判断是否在建图，'
               '请在系统管理层查询 mapping.launch.py 对应进程是否存活。',
    })


@router.post('/start')
async def slam_start():
    """开始建图 = 启动 mapping 模式（tf lidar lio_map），与导航互斥。"""
    from .system import start
    return await start({'mode': 'mapping'})


@router.post('/stop')
async def slam_stop(save: bool = False):
    """停止建图。save=true 先保存再停；默认不保存（接口清单：停止建图（不保存））。"""
    from .system import stop
    if save:
        ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'save_map', 60.0)
        if not ok:
            return err_result(f'保存失败，未停止建图：{message}')
    return await stop({'modules': ['tf', 'lidar', 'lio_map']})


@router.post('/save')
async def slam_save():
    """真正可用的部分：建图模式下 lio_bridge 提供 /save_map（std_srvs/Trigger），
    保存为 PCD + PGM + YAML。前提是当前确实跑在 mapping.launch.py 下，否则这个
    服务根本不存在，call_trigger 会超时并如实报告。"""
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'save_map', 60.0)
    if ok:
        return ok_result({}, message=message)
    return err_result(f'{message}（若当前不是建图进程，该服务本就不存在）')


@router.get('/save/status')
async def slam_save_status():
    return err_result('robot_stack 的 /save_map 是同步 Trigger（调用即保存完成或失败），'
                      '没有独立的保存进度可查询；请直接看 /api/v1/slam/save 的调用结果。')


@router.get('/map')
async def slam_map():
    return err_result(
        '/map（nav_msgs/OccupancyGrid）字段是栅格数组，体量大，不适合塞进 REST JSON；'
        '建议通过 WebSocket 推送缩略图或走 rosbridge/foxglove 等专门通道。',
        data={'available': False})
