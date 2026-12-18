"""/api/v1/working/params —— App 作业参数（api-usage.md §11.8）。

2026-12-14：速度只由控制模块 coverage_node 决定，整条链路不再有限速/换算模块
（急停除外）。速度下发为「强制更新 + 确认生效」：经 ros_bridge.force_work_speed()
同步写 coverage_node 的 motion.v_cmd/w_cmd 并等待确认，再补发 latched 话题；
失败就返回 error，不谎报成功。

对应参考实现 setWorkingParams(workingWidth, robotWidth, workSpeed, turnSpeed)：
部分更新，只处理请求里实际携带的字段。其中 work_speed（m/s）与 turn_speed（rad/s）
是本栈真正生效的两项：发布到 /work_speed、/work_turn_speed，coverage_node 订阅
这两个话题。App 下发的速度就是权威值。

working_width（2026-12-15 修复）：经 /working_width（latched Float32）发布到
coverage_node，覆盖 plan.clean_width —— App 设的磨盘宽真正进入几何规划。此前
只记状态不发话题，规划一直用 yaml 默认 1.55，App 设的 0.50 完全无效。
robot_width 仍只记录状态（车体宽不参与本版弓字规划）。

disc_start_delay（磨盘预热延时，秒，默认 8）：App 下发「开始作业」后先启磨盘、
延时这么久再让车动。这是 bridge 本地的编排参数，不发布 ROS 话题，由 job_control
读取；通过本接口实时修改，改动由 api_log 请求日志自动记录。范围 [0, 60]，0 = 不延时。

状态（最近一次成功下发的作业参数）供 HTTP 与 WS 共用同一口径，进程重启回退默认。
"""
import asyncio
import math
import threading

from fastapi import APIRouter, Body

from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

router = APIRouter(prefix='/api/v1')

_STATE_LOCK = threading.Lock()
# 默认与 coverage.yaml 的 v_cmd/w_cmd 一致（App 未下发时）
_WORKING_STATE = {
    'working_width': 0.50,
    'robot_width': 2.5,
    'work_speed': 0.03,
    'turn_speed': 0.10,
    'disc_start_delay': 8.0,   # 磨盘预热延时（秒），默认 8；0 = 启磨盘后立即移动
}

# 量程与参考实现 app/routes/mapPath.py 一致，避免 App 滑杆值被静默截断。
_RANGES = {
    'working_width': (0.02, 2.2),
    'robot_width': (0.02, 3.0),
    'work_speed': (0.01, 0.5),
    'turn_speed': (0.01, 0.5),
    'disc_start_delay': (0.0, 60.0),
}


def get_working_state() -> dict:
    """返回作业参数全量快照（键名与 api-usage.md §13.4 的 grinder.* 一致）。"""
    with _STATE_LOCK:
        return dict(_WORKING_STATE)


@router.post('/working/params')
async def working_params(data: dict = Body(...)):
    applied, errors = {}, []
    for key, (lo, hi) in _RANGES.items():
        if key not in data:
            continue
        try:
            val = float(data[key])
        except (TypeError, ValueError):
            errors.append(f'{key} 需要数值')
            continue
        if not math.isfinite(val) or not (lo <= val <= hi):
            errors.append(f'{key} 超出范围 [{lo}, {hi}]')
            continue
        applied[key] = val
    if errors:
        return err_result('; '.join(errors))

    # 强制更新：同步写节点参数 + 等确认 + 补发 latched 话题，确保「立刻生效」。
    # 阻塞的 ROS 服务调用放到线程池，不卡 uvicorn 事件循环（与 region/navigation 同款）。
    speed = {k: applied[k] for k in ('work_speed', 'turn_speed') if k in applied}
    if speed:
        try:
            ok, message = await asyncio.to_thread(
                ros_bridge.node.force_work_speed,
                speed.get('work_speed'), speed.get('turn_speed'))
        except Exception as error:  # bridge 未运行时不把值记进状态
            return err_result(f'强制下发作业速度失败: {error}')
        if not ok:
            return err_result(f'强制下发作业速度失败: {message}')

    # 工作宽度：发布 latched 话题覆盖 plan.clean_width。只在本次请求带了才发，
    # 部分更新语义——速度参数单独下发时不该顺带重置宽度。
    if 'working_width' in applied:
        try:
            ros_bridge.node.publish_working_width(applied['working_width'])
        except Exception as error:
            return err_result(f'下发工作宽度失败: {error}')

    # 贴边补扫：有些 App 版本把 edge_sweep 放在作业参数里而不是 /path/set-variant。
    # 两种入口都接受，避免"配置默认开、App 关不掉"（08:27 实车日志里 App 下发
    # edge_sweep=false 却仍按 true 规划，就是因为只有 set-variant 一个入口且 404）。
    if 'edge_sweep' in data:
        if not isinstance(data['edge_sweep'], bool):
            return err_result('edge_sweep 必须是 boolean')
        try:
            applied_v = ros_bridge.node.applied_variant()
            ok, message, applied_state = await asyncio.to_thread(
                ros_bridge.node.set_path_variant,
                int(applied_v['variant']), data['edge_sweep'])
        except Exception as error:
            return err_result(f'下发贴边补扫失败: {error}')
        if not ok:
            return err_result(f'下发贴边补扫失败: {message}')
        applied['edge_sweep'] = data['edge_sweep']

    with _STATE_LOCK:
        _WORKING_STATE.update(applied)
    return ok_result(applied, message='作业参数已下发并生效')
