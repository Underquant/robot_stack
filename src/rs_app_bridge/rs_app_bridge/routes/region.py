"""/api/v1/region/*、/api/v1/path/*、/api/v1/segment_progress —— 接口清单
「区域打磨」「路径」「状态」分组里对应 coverage_node 的部分。

接口清单对照：
  POST   /api/v1/region/selected      设置区域：/nav_cmd_group 0x1501        -> set_region
  DELETE /api/v1/region/selected      清除区域：0x1501（空点列表）            -> clear_region
  GET    /api/v1/region/current       当前区域：App 本地数据                  -> current_region
  POST   /api/v1/region/start         开始/继续：0x1503，带 seg_from/seg_to  -> region_start
  POST   /api/v1/region/stop          停止打磨：0x1506                       -> region_stop
  POST   /api/v1/region/abort         终止并清除区域：0x1509                  -> region_abort
  POST   /api/v1/region/obstacle-mode 避障模式：0x1508（当前只记录）          -> obstacle_mode
  GET    /api/v1/segment_progress     分段进度：读 /segment_progress          -> segment_progress
  GET    /api/v1/region/checkpoint    是否有未完成的作业断点：读 /job_state    -> region_checkpoint
  POST   /api/v1/region/resume        确认续作上次断点：coverage/resume       -> region_resume

robot_stack 的清扫作业由 rs_navigation 的 coverage_node 负责（RViz 拖框规划 +
Trigger 服务驱动），没有旧架构的 nav_cmd_group/0x15xx 协议，也没有多边形任意
顶点的"框选区域"接口——coverage_node 目前只支持矩形框（RegionBox）加"以当前
位置为起点画一个正方形"（plan_from_pose）两种方式，不支持 App 传任意多边形顶点。
这里按 coverage_node 实际能力对接：
  - set_region：空请求调用 plan_from_pose。坐标框选仍通过 RViz 提供。
  - region/start、stop：接 coverage/start、coverage/pause（Trigger）；
    "stop"在旧协议里是暂停语义（可续打），coverage_node 对应的是 pause；
    start 的 seg_from/seg_to 先发 /job_seg_range 再由 coverage/start 一次性消费；
  - region/abort：调用 coverage/stop 后清除区域；
  - obstacle-mode：coverage_node 没有运行时可切换的避障模式话题（避障本身由启动参数
    enable_collision_monitor 控制，不是运行时话题），这里如实记录、
    不假装生效；
  - segment_progress：coverage_node 现已加上 /segment_progress 话题（对齐
    robot_actions/segment_planner.py 的协议格式 "N/M 已完成X%"），见
    rs_navigation/ros/coverage_node.py 的 _publish_progress。

coverage_node 现已按 robot_actions/segment_planner.py 的协议风格加上分段进度/作业状态话题
和断点续作（见 rs_navigation/ros/coverage_node.py 的 _publish_progress / _save_checkpoint /
_try_restore_checkpoint / cmd_resume），以下两条补充这部分：
  - region/checkpoint：读 /job_state 的最新值——节点重启后若读到未完成的断点，会在
    进入 PAUSED 前先停在内部等待态，这里用 job_state 是否为 paused 作为"有可续作
    现场"的近似信号（coverage_node 暂未单独广播"是否有断点"的布尔值，这里不假装
    更精确，App 若需要确定有没有断点请调 coverage/resume 看返回）；
  - region/resume：直接调 coverage/resume 触发重规划，成功后停在 PLANNED，还需要再调一次
    region/start 才真正开始执行（与 coverage_node.cmd_resume 的设计一致：规划完不自动
    起步，留给用户/App 一个确认机会）。

作业状态读取注意：/coverage/state、/job_state 都是 latched 且只在状态跳变时发布，
RUNNING 期间长时间无新报文。按 5s 时效读会误判成 idle，App 的「结束作业」按钮
（AutoFragment.resolveJobUi）据此提示"当前没有进行中的作业"。所以下面所有作业
状态读取都不设 max_age，与 WS 状态帧保持同一口径。
"""
import asyncio
import math

from fastapi import APIRouter, Body

from .. import job_control
from ..response import err_result, ok_result
from ..ros_bridge import ros_bridge

# 方案元数据从 rs_navigation 规划内核读取，保证 App 列表与实际规划器同源（24 项，
# 含本次实现标记 implemented）。rs_app_bridge 与 rs_navigation 同在工作区可直接 import；
# 脱离 ROS 工作区的单测里退回本地最小副本，只影响元数据展示、不影响规划。
try:
    from rs_navigation.planning import all_variants, variant_metadata
except ImportError:  # pragma: no cover - 仅在脱离工作区的单测里触发
    _CORNERS = ('左下', '右下', '右上', '左上')
    _FAMILIES = (('boustrophedon', 'horizontal'), ('boustrophedon', 'vertical'),
                 ('spiral', 'outer_to_inner'), ('spiral', 'inner_to_outer'),
                 ('staggered', 'horizontal'), ('staggered', 'vertical'))
    _NAMES = ('横向弓字', '纵向弓字', '外圈→内圈螺旋', '内圈→外圈螺旋',
              '横向错位光栅', '纵向错位光栅')

    def _local_meta(v):
        fam, direction = _FAMILIES[(v // 4) % 6]
        corner = v % 4
        return {'variant': v, 'name': f'{_CORNERS[corner]}·{_NAMES[(v // 4) % 6]}',
                'family': fam, 'direction': direction, 'start_corner': corner,
                'start_corner_name': _CORNERS[corner], 'recommended': v in (0, 2, 8, 16),
                'supports_edge_sweep': True, 'implemented': True, 'engine': 'full'}

    def variant_metadata(v):
        return _local_meta(int(v) % 24)

    def all_variants():
        return [_local_meta(v) for v in range(24)]

router = APIRouter(prefix='/api/v1')


async def _broadcast_ws() -> None:
    """状态变更后立即推一帧 WS，不让 App 等满 0.5s 轮询周期。

    WS 模块可能未加载/客户端为空，失败只忽略：HTTP 主流程不能被推送拖住。
    """
    try:
        from . import ws
        await ws.broadcast_status()
    except Exception:  # noqa: BLE001 - 状态推送是增强，不影响接口结果
        pass


@router.post('/region/selected')
async def set_region(data: dict):
    ready, message = ros_bridge.node.localization_readiness()
    if not ready:
        return err_result(message)
    points = data.get('points', [])
    if points == []:
        ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/plan_from_pose')
    else:
        if data.get('frame_id', 'map') != 'map':
            return err_result('区域顶点必须使用 map 坐标系')
        if not isinstance(points, list) or len(points) != 4:
            return err_result('points 必须是 map 坐标系下的 4 个矩形顶点')
        normalized = []
        try:
            for point in points:
                if not isinstance(point, (list, tuple)) or len(point) < 2:
                    raise ValueError('每个顶点至少需要 x、y')
                x, y = float(point[0]), float(point[1])
                if not math.isfinite(x) or not math.isfinite(y):
                    raise ValueError('坐标必须是有限数值')
                normalized.append([x, y])
        except (TypeError, ValueError) as error:
            return err_result(f'区域顶点格式错误: {error}')
        ok, message = await asyncio.to_thread(ros_bridge.node.publish_selected_region, normalized)
    if ok:
        # 记下 App 提交的选区，供 WS 的 grinder.region_polygon 回推。
        # App 只把 WS 里的 region_polygon 当作区域图层来源，不记下来就会被后续
        # 空帧覆盖、出现"框选后短暂显示又消失"。空 points = 全图模式，无选区。
        if points:
            ros_bridge.node.set_selected_region(normalized)
        else:
            ros_bridge.node.clear_selected_region()
        return ok_result({'points_count': len(points)}, message=message)
    return err_result(message)


@router.delete('/region/selected')
async def clear_region():
    node = ros_bridge.node
    ok, message = await asyncio.to_thread(node.call_trigger, 'coverage/clear_region')
    if ok:
        node.clear_selected_region()
        # coverage 已经重发空 Path/IDLE/0，但清一次本地缓存可以覆盖服务不可用后的
        # 竞态（旧 latched 帧先到），保证紧接着读 /region/current 也是干净现场。
        try:
            node.clear_job_cache()
        except Exception:  # noqa: BLE001 - 测试桩/旧 bridge 缺方法时安全降级
            pass
        asyncio.create_task(_broadcast_ws())
        return ok_result({}, message=message)
    return err_result(message)


_JOB_STATES = {'idle', 'ready', 'running', 'paused'}


def _current_job_state(node):
    """latched 作业状态；coverage/state 的 PLANNED/DONE 归一化成 ready/idle。

    预热覆盖：start 已受理但车还没动的那段窗口里，coverage 仍是 PLANNED，
    App 的暂停按钮只看 job_state，照搬 ready 会让它晚 8s 才出现（2026-12-19
    现场日志）。这段窗口报 running，与 WS 的 _job_snapshot 同口径。
    """
    override = getattr(job_control, 'reported_job_state', lambda: None)()
    if override is not None:
        return override
    entry = node.get_latest('job_state', max_age=None)
    raw = (getattr(entry[0], 'data', '') if entry else '') or ''
    raw = str(raw).strip().lower()
    if raw not in _JOB_STATES:
        raw = {'planned': 'ready', 'done': 'idle', 'failed': 'idle'}.get(raw, '')
    if not raw:
        state = node.get_latest('coverage/state', max_age=None)
        raw = (getattr(state[0], 'data', '') if state else '') or ''
        raw = str(raw).strip().lower()
        raw = {'planned': 'ready', 'done': 'idle', 'failed': 'idle'}.get(raw, raw)
    return raw or None


@router.get('/region/current')
async def current_region():
    """当前作业快照 —— App 打开「开始作业」弹窗/恢复 UI 时读（对齐 robotcontroller
    `GET /region/current` → `robot_state.get_grinder_snapshot()`）。

    关键（2026-12-15 现场）：App 的「当前还没有作业路径，开始后将执行整条路径」提示
    就是读本接口的 `full_path_pts` 判空的。此前这里只返回状态/进度 5 个字段，
    api-usage.md §11.1 承诺的 `full_path_pts`/`region_polygon`/`segment_labels`/
    `path_variant` 等全缺 —— 即便 coverage_node 已规划好路径，App 弹窗仍认为无路径。
    路径/选区/方案都读 latched 缓存（max_age=None）：规划完成到用户点开弹窗常隔几分钟，
    按 5s 时效读会拿到空值，与 WS 状态帧（ws.py _build_status）保持同一口径。
    """
    node = ros_bridge.node
    state = node.get_latest('coverage/state', max_age=None)
    active = node.get_latest('coverage/active', max_age=None)
    progress = node.get_latest('segment_progress', max_age=None)
    total = node.get_latest('segment_total', max_age=None)

    # 路径点 / 选区 / 生效方案：全部走 latched 读取，规划完几分钟也能读到。
    # 每项独立 try：ROS 未启动或测试桩缺方法时安全降级为默认值，不能让整个接口 500。
    try:
        full_path_pts = node.full_path_points()
    except Exception:
        full_path_pts = []
    try:
        region_polygon = node.selected_region()
    except Exception:
        region_polygon = []
    try:
        applied = node.applied_variant()
    except Exception:
        applied = {'variant': 0, 'edge_sweep': False}
    try:
        segment_labels = node.segment_labels()
    except Exception:
        segment_labels = []
    try:
        preheat = job_control.preheat_status()
    except Exception:
        preheat = {'pending': False, 'delay_s': 0.0, 'remaining_s': 0.0}
    # 预热窗口对上层报运行态：state/active/job_state 三个字段必须一起改，
    # 只改 job_state 时若 App 同时看 coverage_state 仍会判成"未开始"。
    job_override = getattr(job_control, 'reported_job_state', lambda: None)()
    try:
        from .working import get_working_state
        working = get_working_state()
    except Exception:
        working = {}

    return ok_result({
        'state': 'RUNNING' if job_override else (state[0].data if state else None),
        'active': True if job_override else (bool(active[0].data) if active else False),
        # job_state: idle/ready/running/paused —— segment_planner 对齐的作业状态，见本文件顶部说明
        'job_state': _current_job_state(node),
        'segment_progress': (getattr(progress[0], 'data', '') if progress else '') or '',
        # 规划完成即上报（latched）：App「开始作业」弹窗的「总段数」，seg_from/seg_to 的取值范围
        'segment_total': max(0, int(getattr(total[0], 'data', 0) or 0)) if total else 0,
        # —— 以下为 App 恢复 UI / 绘制路径图层所需，缺任一都会让弹窗判"无路径" ——
        'full_path_pts': full_path_pts,
        'full_path_variant': int(applied.get('variant', 0) or 0),
        'region_polygon': region_polygon,
        'selected_points_count': len(region_polygon),
        # coverage_node 规划/切方案时发 latched /segment_labels，清区时发 []。
        'segment_labels': segment_labels,
        # 开始作业默认先转磨盘 8s 再移动：明确回显预热中，避免被误判成"接口卡住"。
        'preheat': preheat,
        'preheat_pending': bool(preheat['pending']),
        'preheat_remaining_s': float(preheat['remaining_s']),
        'path_variant': int(applied.get('variant', 0) or 0),
        'edge_sweep': bool(applied.get('edge_sweep', False)),
        'working_width': working.get('working_width', 0.5),
        'robot_width': working.get('robot_width', 2.5),
        # 后端占位字段（coverage_node 无运行时话题）：与 WS 帧同口径，避免两通道打架。
        'obstacle_mode': 'stop',
        'servo_mode': 'manual',
        'region_stats': {},
    })


@router.post('/region/start')
async def region_start(data: dict = Body(default={})):
    """开始/继续作业（协议 §11.4）。

    seg_from/seg_to 先写 /job_seg_range，coverage_node 在下一次 coverage/start 时
    一次性消费；timeout 旧协议由 region_server 执行，本栈的 coverage_node 没有
    作业超时参数，收下并回显 timeout_applied=false，不假装生效。
    """
    node = ros_bridge.node
    ready, message = node.localization_readiness()
    if not ready:
        return err_result(message)

    seg_from = data.get('seg_from')
    seg_to = data.get('seg_to', -1)
    timeout = data.get('timeout')
    if seg_from is not None:
        try:
            seg_from = int(seg_from)
            seg_to = int(seg_to) if seg_to is not None else -1
        except (TypeError, ValueError):
            return err_result('seg_from/seg_to 必须是整数（seg_to=-1 表示到末尾）')
        if seg_from < 0 or seg_to < -1:
            return err_result('seg_from 必须 >= 0，seg_to 必须 >= -1')
        if seg_to >= 0 and seg_to < seg_from:
            return err_result('seg_to 不能小于 seg_from')
    if timeout is not None:
        try:
            timeout = float(timeout)
        except (TypeError, ValueError):
            return err_result('timeout 必须是秒数（数值）')
        if not math.isfinite(timeout) or timeout <= 0:
            return err_result('timeout 必须是正数秒数')

    if seg_from is not None:
        # 先让 /job_seg_range 的订阅回调落地——它与覆盖作业启动走不同通道，
        # DDS 不保证跨话题顺序，留一小段间隔避免移动开始时还没消费到段范围。
        node.publish_job_seg_range(seg_from, seg_to)
        await asyncio.sleep(0.15)

    # 开始作业编排：自动读取设定的磨盘转速/直行速度 → 启磨盘 → 延时 → 移动。
    # 延时后真正触发 coverage/start 由 job_control 负责（见 job_control.py）；
    # 暂停/停止会作废这次挂起的启动并立刻停磨盘。
    ok, message, applied = await job_control.start_job(
        node, seg_from=seg_from, seg_to=seg_to, suppress_duplicate=True)
    if ok:
        # 协议回显字段由本层组装，不依赖编排模块，避免两者耦合。
        asyncio.create_task(_broadcast_ws())
        return ok_result({
            **applied,
            'seg_from': seg_from,
            'seg_to': seg_to if seg_from is not None else None,
            'timeout': timeout,
            'timeout_applied': False,
        }, message=message)
    return err_result(message)


@router.post('/region/stop')
async def region_stop():
    """接口清单语义是"停止打磨（可续打）"，对应 coverage_node 的 pause
    （coverage/stop 在 coverage_node 里实际是彻底终止+回到 IDLE/PLANNED，
    语义更接近接口清单的 /region/abort，所以这里用 pause 更准确）。

    无论 coverage 当前是否已经在移动，都先立刻停磨盘、作废预热期内挂起的启动，
    再调 coverage/pause——即使是在启磨盘后的 5s 延时窗口里点暂停也不能让车随后动起来。
    """
    # 预热期（磨盘已转、车未动）coverage 仍是 PLANNED，cmd_pause 会以
    # 'not running' 拒绝。此时 stop_job 已经作废挂起的移动并停了磨盘，
    # 用户意图已达成，不能再把这个拒绝当失败回给 App（否则按钮切不回去）。
    was_preheating = bool(getattr(job_control, 'pending_active', lambda: False)())
    await job_control.stop_job(ros_bridge.node)
    if was_preheating:
        asyncio.create_task(_broadcast_ws())
        return ok_result({'grinder_stopped': True, 'paused_before_start': True},
                         message='预热已取消，磨盘已停止')
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/pause')
    if ok:
        asyncio.create_task(_broadcast_ws())
        return ok_result({'grinder_stopped': True}, message=message)
    return err_result(message)


@router.post('/region/abort')
async def region_abort():
    await job_control.stop_job(ros_bridge.node)
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/stop')
    if not ok:
        return err_result(message)
    # clear_region() 负责真正的清区（coverage/clear_region + 清 WS 选区），
    # 这里只在其成功回包上补一个"磨盘已停"标记。
    result = await clear_region()
    if result.get('status') == 'success':
        result.setdefault('data', {})['grinder_stopped'] = True
        asyncio.create_task(_broadcast_ws())
    return result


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
        f'robot_stack 当前没有独立的"伺服/摇杆模式"话题或服务；收到的 mode={mode!r} '
        f'已记录但不会生效，仅用于前端占位联调。', data={'mode': mode, 'applied': False})


@router.get('/path/variants')
async def path_variants():
    """方案列表（24 项）。与 rs_navigation.planning 同源；implemented 标记本次
    真正实现的 8 种弓字，其余会降级到同起点角弓字（App 可据此提示）。"""
    return ok_result({'variants': all_variants(), 'count': 24})


@router.get('/path/variant-info')
async def variant_info(variant: int = 0):
    if not (0 <= int(variant) <= 23):
        return err_result('variant 必须在 0~23')
    return ok_result(variant_metadata(variant))


@router.post('/path/set-variant')
async def set_variant(data: dict = Body(default={})):
    """选择路径方案：{"variant": 0~23（必填）, "edge_sweep": bool（可选）}。

    bridge 发布 /path_variant、/edge_sweep → coverage_node 用当前选区重新规划并
    广播 /coverage/variant_applied；作业进行中 coverage_node 会拒绝，以 WS 回显的
    path_variant 为准。
    """
    if 'variant' not in data:
        return err_result('缺少必填字段 variant')
    try:
        variant = int(data['variant'])
    except (TypeError, ValueError):
        return err_result('variant 必须是 0~23 的整数')
    if not (0 <= variant <= 23):
        return err_result('variant 必须在 0~23')
    edge_sweep = data.get('edge_sweep')
    if edge_sweep is not None and not isinstance(edge_sweep, bool):
        return err_result('edge_sweep 必须是 boolean')
    ok, message, applied = ros_bridge.node.set_path_variant(variant, edge_sweep)
    if ok:
        # 切方案后 App 的「段开始」来自 /region/current + WS；立即推一帧，
        # 不必等 coverage 回执/0.5s 轮询（回执到达后的帧再覆盖一次也无害）。
        asyncio.create_task(_broadcast_ws())
        return ok_result(applied, message=message)
    return err_result(message)


@router.post('/path/next-variant')
async def next_variant():
    """切到下一个方案（当前生效方案 +1，取模 24），保留 edge_sweep 设置。"""
    applied = ros_bridge.node.applied_variant()
    next_v = (int(applied['variant']) + 1) % 24
    ok, message, applied = ros_bridge.node.set_path_variant(next_v, applied['edge_sweep'])
    if ok:
        asyncio.create_task(_broadcast_ws())
        return ok_result(applied, message=message)
    return err_result(message)


@router.get('/segment_progress')
async def segment_progress():
    """分段进度：读 coverage_node 新增的 /segment_progress（对齐 segment_planner
    的 "N/M 已完成X%" 格式字符串）。该话题不是 latched，节点重启/尚未开始过作业时
    读不到历史值；coverage/state 是 latched，不设 max_age，否则长作业中会被误判空闲。"""
    node = ros_bridge.node
    progress = node.get_latest('segment_progress', max_age=None)
    state = node.get_latest('coverage/state', max_age=None)
    return ok_result({
        'state': state[0].data if state else None,
        'job_state': _current_job_state(node),
        'progress': progress[0].data if progress else None,
    })


@router.get('/region/checkpoint')
async def region_checkpoint():
    """是否有未完成的作业断点——见本文件顶部说明：用 /job_state == 'paused' 作为
    近似信号，不保证 100% 准确反映"断点是否存在"，仅用于 App 决定要不要提示
    用户"继续上次作业"。真正要确认/触发续作请调 /region/resume。"""
    node = ros_bridge.node
    job_state = node.get_latest('job_state', max_age=None)   # 不设 max_age：latched 话题，可能是重启前的值
    value = job_state[0].data if job_state else None
    return ok_result({
        'job_state': value,
        'maybe_resumable': value == 'paused',
    })


@router.post('/region/resume')
async def region_resume():
    """确认续作上次断点：调用 coverage_node 的 coverage/resume 服务。
    成功后停在 PLANNED（已重新规划好，但未开始执行），还需要调用一次
    /region/start 才真正带着断点的起始段继续跑。"""
    ok, message = await asyncio.to_thread(ros_bridge.node.call_trigger, 'coverage/resume')
    if ok:
        asyncio.create_task(_broadcast_ws())
        return ok_result({}, message=message)
    return err_result(message)
