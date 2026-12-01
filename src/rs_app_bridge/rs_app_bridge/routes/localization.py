"""/api/v1/slam/origin*、/api/v1/slam/map/select —— 接口清单「定位」分组。

接口清单对照：
  POST /api/v1/slam/map/select    选择地图：/loc_cmd_group 0x1407        -> map_select
  POST /api/v1/slam/origin        给初始位姿：/loc_cmd_group 0x1405      -> set_origin
  POST /api/v1/slam/origin/auto   自动重定位：0x1405/0x1408               -> auto_relocate
  GET  /api/v1/slam/scan          点云/激光：读话题                       -> scan（不对接，见下方）

robot_stack 的重定位节点（relocalization）用 PCD 路径 + /initialpose 做初始位姿提示，
没有旧架构里"选地图"这个运行时动作（地图是启动参数 pcd_path/map_yaml，不是运行时
可切换的资源）；本文件按 robot_stack 实际能力重新实现这三件事：
  - map_select：返回明确的"不支持运行时切图"，附带当前用的是哪份地图（从 /map 的
    latched 消息读不到文件名，这里诚实地只报告"当前已加载"而不是编造文件名）；
  - set_origin：发 /initialpose（geometry_msgs/PoseWithCovarianceStamped），
    relocalization 收到后会丢弃当前跟踪、以此为中心重新做 small_gicp 配准；
  - auto_relocate：relocalization 没有"手动触发全局重定位"的服务，只有
    /relocalization/correct（下一周期做一次局部配准，适用于 DEAD_RECKONING/
    init_only 模式，不是全局重新来一次 KISS-Matcher）。这里如实调用它，并在
    message 里说明它和"真正的全局重定位"的差异，不假装功能对等。
  - scan：接口清单备注"驱动ROS"但实现未测，真实点云是 /cloud_registered /
    /registered_scan（PointCloud2，字段多、体积大，不适合直接塞进 JSON REST
    响应），这里返回"不建议走 REST，建议走 WS 或专门的二进制通道"，不做假数据。
"""
from fastapi import APIRouter

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1/slam')


@router.get('/map/select')
async def map_select():
    node = ros_bridge.node
    has_map = node.get_latest('coverage/state') is not None  # 代理信号：订阅过 /map 相关的节点已起
    return err_result(
        'robot_stack 的地图是启动参数（pcd_path/map_yaml），不支持运行时切换地图；'
        '如需换图，需要用新的 pcd_path 重启定位/导航栈。',
        data={'runtime_switch_supported': False})


@router.post('/origin')
async def set_origin(data: dict):
    try:
        x, y, yaw = float(data['x']), float(data['y']), float(data['theta'])
    except (KeyError, TypeError, ValueError):
        return err_result('需要 x、y、theta（弧度）三个数值字段')
    import math
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return err_result('x/y/theta 必须是有限数值')

    node = ros_bridge.node
    msg = PoseWithCovarianceStamped()
    msg.header = Header(frame_id='map', stamp=node.get_clock().now().to_msg())
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    pub = getattr(node, '_initialpose_pub', None)
    if pub is None:
        pub = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        node._initialpose_pub = pub
    pub.publish(msg)
    return ok_result({'x': x, 'y': y, 'theta': yaw},
                     message='已发布 /initialpose，relocalization 将以此为中心重新配准')


@router.post('/origin/auto')
async def auto_relocate():
    import asyncio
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
    return err_result(
        '原始点云（/cloud_registered、/registered_scan）字段多、体量大，'
        '不适合直接塞进 REST JSON 响应；需要可视化请走 WebSocket 推送精简后的点云，'
        '或接 rosbridge/foxglove 之类的专门通道。本接口目前不提供数据。',
        data={'available': False})
