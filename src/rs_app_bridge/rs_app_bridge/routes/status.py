"""/api/v1/status、/api/v1/mode、定位状态/置信度 —— 对应接口清单「状态」「定位」分组里
驱动ROS的只读/简单读写部分。

接口清单对照：
  GET  /api/v1/status                机器人状态：读 /robot_mode 等       -> 本文件 get_status
  GET  /api/v1/mode  POST /api/v1/mode 读写模式：/robot_mode             -> 本文件 get_mode/set_mode
  GET  /api/v1/slam/tf_pose          当前位姿：读 /global_pose           -> 本文件 tf_pose
                                      （本栈的 map→base 位姿，语义等价接口清单的 /odom_base）

说明：接口清单写的 /robot_mode、/odom_base 是旧架构（lk_Ros2grinder）的话题名，
robot_stack 没有这两个话题——定位位姿用 /global_pose，栈内没有统一的"机器人顶层模式"
话题（mapping/navigation 由跑哪个 launch 文件决定，不是一个运行时可切换的话题）。
这里按 robot_stack 的真实信号源重新实现，字段名尽量贴近接口清单，方便 App 对照。
"""
from fastapi import APIRouter

from ..msg_convert import chassis_state_to_dict, localization_status_to_dict, pose_stamped_to_dict
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1')


@router.get('/status')
async def get_status():
    node = ros_bridge.node
    data = {}
    loc = node.get_latest('localization/status', max_age=5.0)
    data['localization'] = localization_status_to_dict(loc[0]) if loc else None
    data['localization_ready'], data['localization_message'] = node.localization_readiness()
    # coverage/state 是 latched 且只在状态跳变时发布，长作业期间按 5s 时效读会误报空闲
    cov = node.get_latest('coverage/state', max_age=None)
    data['coverage_state'] = cov[0].data if cov else None
    nav = node.get_latest('system/navigation_state', max_age=10.0)
    data['navigation_stack_state'] = nav[0].data if nav else None
    chassis = node.get_latest('chassis/state', max_age=5.0)
    data['chassis'] = chassis_state_to_dict(chassis[0]) if chassis else None
    safety = node.get_latest('safety/state', max_age=5.0)
    data['safety_state'] = safety[0].data if safety else None
    return ok_result(data)


@router.get('/mode')
async def get_mode():
    """当前模式：建图由 /slam/start 的会话标记决定（lio 的 /save_map 一直在线，
    不能拿它当判据，否则导航时也会报 mapping）；其余按 coverage/nav 状态推断。"""
    from . import mapping

    node = ros_bridge.node
    # coverage/state 是 latched 且只在状态跳变时发布，长作业期间按 5s 时效读会误报空闲
    cov = node.get_latest('coverage/state', max_age=None)
    nav_state = node.get_latest('system/navigation_state', max_age=10.0)
    if mapping.is_mapping():
        mode = 'mapping'
    elif cov and cov[0].data == 'RUNNING':
        mode = 'region_grinding'
    elif nav_state and nav_state[0].data == 'RUNNING':
        mode = 'navigation'
    else:
        mode = 'idle'
    return ok_result({'mode': mode})


@router.post('/mode')
async def set_mode():
    return err_result(
        'robot_stack 没有可写的顶层模式话题（建图/导航由启动哪个 launch 文件决定）；'
        '如需切换，请通过系统管理接口重启到对应的 launch 配置，而不是运行时下发模式指令。')


@router.get('/slam/tf_pose')
async def tf_pose():
    """返回机器人当前位姿（map→base，来自 /global_pose）。

    机器人一动位姿就变，必须每次读最新缓存（1s 时效）；没有有效位姿时 available=false。
    """
    node = ros_bridge.node
    entry = node.get_latest('global_pose', max_age=1.0)
    if entry is None:
        return ok_result({'available': False, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'yaw_deg': 0.0})
    msg, age = entry
    data = pose_stamped_to_dict(msg)   # frame_id=map, x/y/yaw = 机器人当前位姿
    data['available'] = True
    data['age_sec'] = round(age, 3)
    return ok_result(data)
