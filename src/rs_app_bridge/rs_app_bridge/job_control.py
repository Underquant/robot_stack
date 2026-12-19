"""作业启停编排：开始作业 = 读设定值 → 启磨盘 → 延时 → 移动；暂停/停止 = 立刻停磨盘。

需求（2026-12-14）：
  - App 下发「开始作业」后，自动读取设定的磨盘转速（/vfd/speed 记录的 target_rpm）
    与直行/转向速度（/working/params），先启动磨盘，延时（默认 8s，可实时改）
    之后再触发 coverage/start 让车移动；
  - 「暂停作业」「停止作业」都要**立刻**停止磨盘旋转；
  - 所有控制参数都能实时修改（磨盘转速走 /vfd/speed、直行/转向速度走
    /working/params、预热延时走 /working/params 的 disc_start_delay），每次修改
    由 api_log 请求日志自动记录。

时序与竞态：
  - 延时期间用户点暂停/停止，必须拦住「延时后那次移动」——否则磨盘已停、车却突然走。
    这里用 epoch（纪元）+ asyncio.Task 取消双重保险：start/stop 都递增 epoch，
    延时任务唤醒后若 epoch 已变就放弃触发；stop 还会 cancel 挂起的任务。
  - 恢复作业（从 PAUSED 再 start）按对齐结果重新走「启磨盘 + 延时」，不复用旧节奏。

本模块只编排，不实现底层动作：发话题/调服务由调用方传入的 node 完成，磨盘状态在
chassis，作业参数在 working。不 import ros_bridge，保持无 rclpy 环境下可单测。
"""
import asyncio
import logging
import time

from .routes import chassis, working

LOG = logging.getLogger('rs_app_bridge.job_control')

# 可注入的 sleep，便于无 ROS 环境下精确测试延时（测试可 monkeypatch）。
_sleep = asyncio.sleep
_clock = time.monotonic

# 兜底延时：正常从 working 状态的 disc_start_delay 读，这里只防状态缺键。
# 默认 8s，与 working.py 的 disc_start_delay 保持一致（2026-12-18 由 5s 调整为 8s）。
_FALLBACK_DELAY = 8.0

_pending_start: asyncio.Task | None = None
_epoch = 0
# 预热倒计时回显：HTTP/WS 要把「已受理但在等磨盘预热」明确告诉 App，
# 否则用户连点开始只看到 8s 没动静，会误判成接口卡死（2026-12-19 现场日志）。
_pending_started_at = 0.0
_pending_delay = 0.0
_pending_target: tuple[int | None, int | None] | None = None


def configured_delay() -> float:
    """当前配置的磨盘预热延时（秒）。0 表示启磨盘后立即移动。"""
    try:
        value = float(working.get_working_state().get('disc_start_delay', _FALLBACK_DELAY))
    except (TypeError, ValueError):
        return _FALLBACK_DELAY
    return value if value >= 0 else _FALLBACK_DELAY


def _clear_pending_meta() -> None:
    global _pending_started_at, _pending_delay, _pending_target
    _pending_started_at = 0.0
    _pending_delay = 0.0
    _pending_target = None


def _target_of(seg_from, seg_to) -> tuple[int | None, int | None]:
    """段范围归一化：未指定起点时 seg_to 统一存 None，便于识别重复点击。"""
    return (seg_from, seg_to if seg_from is not None else None)


def _consume_task_result(task: asyncio.Task) -> None:
    """同步取消的任务没人 await 时，取走异常避免 asyncio 打 'never retrieved'。"""
    try:
        if not task.cancelled():
            task.exception()
    except Exception:  # noqa: BLE001 - 仅用于吞掉已记录的启动失败
        pass


def pending_active() -> bool:
    """是否有挂起的预热→移动任务（供 WS/HTTP 状态回显）。"""
    return _pending_start is not None and not _pending_start.done()


def preheat_status() -> dict:
    """当前磨盘预热进度：{pending, delay_s, remaining_s}。

    /region/current 与 WS 每帧带上它，App 就知道「开始已受理、车还要等预热」，
    不会把默认 8s 的工艺延时误判成 HTTP/控制链延迟。
    """
    task = _pending_start
    if task is None or task.done():
        return {'pending': False, 'delay_s': 0.0, 'remaining_s': 0.0}
    remaining = max(0.0, _pending_delay - max(0.0, _clock() - _pending_started_at))
    return {'pending': True, 'delay_s': round(_pending_delay, 3),
            'remaining_s': round(remaining, 3)}


def reported_job_state() -> str | None:
    """对上层（HTTP / WS）报告的作业状态覆盖值；无覆盖时返回 None。

    2026-12-19 现场日志：/region/start 受理只要 13~36ms，但 App 的「暂停」按钮
    只看 job_state；磨盘预热的 8s 里 coverage 还停在 PLANNED/ready，于是按钮要等
    满 8s、coverage/start 真正触发后才切过去，用户以为「点了开始没反应」。

    预热本身就是作业的一部分（磨盘已转、VFD 已 fwd），对上层报 running 是如实
    反映用户意图，不是伪造状态：车何时动仍由 _delayed_start 严格按工艺延时控制。
    预热任务结束/暂停/清区后本覆盖自动消失，真实 coverage 状态随即接管。
    """
    return 'running' if pending_active() else None


async def cancel_pending() -> None:
    """取消挂起的「延时后移动」任务（暂停/停止/再次开始时调用）。"""
    global _pending_start
    task = _pending_start
    _pending_start = None
    _clear_pending_meta()
    if task is not None and not task.done():
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        except Exception:  # noqa: BLE001 - 启动失败已在本任务里处理过
            pass


def stop_job_now(node) -> tuple[bool, str]:
    """同步、立即作废预热并停磨盘（建图/切图清历史用，不等待任何 ROS 服务）。

    与 stop_job 的区别：本函数不 await，适合在 HTTP 受理路径里第一时间掐掉
    「预热结束后那次移动」。epoch 变化后旧任务即使已经醒来也会自行放弃。
    """
    global _epoch, _pending_start
    _epoch += 1
    node.publish_disc_switch(False)
    chassis.set_vfd_cmd('stop')
    task = _pending_start
    _pending_start = None
    _clear_pending_meta()
    if task is not None and not task.done():
        task.cancel()
        task.add_done_callback(_consume_task_result)
    return True, '磨盘已停止'


async def _delayed_start(node, epoch: int, delay: float) -> None:
    """预热延时结束后触发 coverage/start；被暂停/停止/新一轮 start 作废则放弃。"""
    try:
        if delay > 0:
            await _sleep(delay)
        if epoch != _epoch:
            LOG.info('预热延时被暂停/停止作废，不触发移动 (epoch %s != %s)', epoch, _epoch)
            return
        ok, message = await asyncio.to_thread(node.call_trigger, 'coverage/start')
        if not ok:
            # 安全关键：作业没起来就不能让磨盘空转（现场空转 13~14s 的根因之一）。
            # 立即停磨盘 + 同步 VFD 状态；epoch 已是本轮（上面校验过），不会再有误触发。
            LOG.warning('预热结束后触发 coverage/start 失败: %s —— 立即停磨盘', message)
            node.publish_disc_switch(False)
            chassis.set_vfd_cmd('stop')
    except asyncio.CancelledError:
        LOG.info('挂起的移动启动已取消（作业在预热期内被停止）')
        raise
    finally:
        # 只清本轮自己的回显；新一轮 start 已写入新 meta 时不能误清。
        if epoch == _epoch:
            _clear_pending_meta()


async def start_job(node, *, seg_from=None, seg_to=-1,
                    suppress_duplicate: bool = False) -> tuple[bool, str, dict]:
    """开始/恢复作业：读设定值 → 启磨盘 → 挂起延时移动。

    调用方（region.start）负责在调用前发布 /job_seg_range；coverage/start 由本函数
    在延时后触发。返回 (ok, message, data)，data 回显本次实际采用的参数。

    suppress_duplicate=True 时，若同一段范围已有挂起的预热，重复点击「开始」不再
    重置倒计时（2026-12-19 现场：连点 4 次让 8s 预热反复归零，感知延迟被放大）。
    """
    global _pending_start, _epoch, _pending_started_at, _pending_delay, _pending_target

    # 自动读取 App 设定的磨盘转速与直行/转向速度（无需 App 在开始时重复下发）。
    vfd = chassis.get_vfd_state()
    disc_rpm = int(vfd.get('target_rpm', 0) or 0)
    work = working.get_working_state()
    work_speed = work.get('work_speed')
    turn_speed = work.get('turn_speed')
    delay = configured_delay()
    target = _target_of(seg_from, seg_to)

    if suppress_duplicate and pending_active() and _pending_target == target:
        status = preheat_status()
        data = {
            'disc_rpm': disc_rpm,
            'work_speed': work_speed,
            'turn_speed': turn_speed,
            'seg_from': seg_from,
            'seg_to': seg_to if seg_from is not None else None,
            **status,
        }
        return True, f'磨盘预热中，剩余 {status["remaining_s"]:g}s 后开始移动', data

    _epoch += 1
    epoch = _epoch
    await cancel_pending()

    # 启磨盘：先写转速寄存器，再开发板开关；同步更新 WS 回显状态。
    node.publish_disc_speed(disc_rpm)
    node.publish_disc_switch(True)
    chassis.set_vfd_cmd('fwd')

    # 直行/转向速度在开始作业时再强制应用一次，防止 coverage/speed_manager
    # 期间重启后丢掉设定值。失败只告警、不阻断作业（/working/params 已实时生效）。
    force = getattr(node, 'force_work_speed', None)
    if callable(force) and (work_speed is not None or turn_speed is not None):
        try:
            ok, message = await asyncio.to_thread(force, work_speed, turn_speed)
            if not ok:
                LOG.warning('开始作业时重下发速度失败（不影响已生效的设定）: %s', message)
        except Exception as error:  # noqa: BLE001 - 重下发是尽力而为
            LOG.warning('开始作业时重下发速度异常: %s', error)

    data = {
        'disc_rpm': disc_rpm,
        'work_speed': work_speed,
        'turn_speed': turn_speed,
        'preheat_delay_s': delay,
        'seg_from': seg_from,
        'seg_to': seg_to if seg_from is not None else None,
    }
    _pending_started_at = _clock()
    _pending_delay = delay
    _pending_target = target
    _pending_start = asyncio.create_task(_delayed_start(node, epoch, delay))
    if delay > 0:
        return True, f'磨盘已启动，{delay:g}s 后开始移动', {**data, **preheat_status()}
    return True, '磨盘已启动，立即开始移动', {**data, **preheat_status()}


async def stop_job(node) -> tuple[bool, str]:
    """暂停/停止作业：作废挂起的移动，并**立刻**停磨盘。

    底层 coverage 的 pause/stop 由调用方（region.stop/abort）在本函数返回后执行；
    停磨盘必须先做且不受 coverage 服务返回值影响——即使车本来还没开始移动
    （预热期内停止），磨盘也必须停。
    """
    # 顺序是安全关键：先同步熄灭磨盘并让旧 epoch 失效，再 await 残余任务。
    ok, message = stop_job_now(node)
    await cancel_pending()
    return ok, message


# ───────────────────────── 建图/切图清历史作业现场 ─────────────────────────
# coverage_node 的 DONE/进度/路径都是 TRANSIENT_LOCAL（latched）。只清 bridge 本地
# 缓存不够——订阅者重建后还会收到旧值；必须让 coverage_node 发一轮空路径/IDLE/0。
# coverage/clear_region 在 RUNNING/PAUSED 时会拒绝，所以先 coverage/stop。
_CLEAR_SERVICES = ('coverage/stop', 'coverage/clear_region')


def clear_local_scene(node) -> list[str]:
    """立即停磨盘 + 作废预热 + 清空 bridge 侧作业快照/选区（不碰 ROS 服务）。

    返回实际清掉的缓存 key，供 /slam/start、/slam/map/select 回给 App。
    """
    stop_job_now(node)
    try:
        cleared = list(node.clear_job_cache())
    except Exception:  # noqa: BLE001 - 测试桩/旧 bridge 缺方法时安全降级
        cleared = []
    try:
        node.clear_selected_region()
    except Exception:  # noqa: BLE001 - 同上
        pass
    return cleared


async def clear_remote_scene(node, timeout: float = 1.0) -> list[dict]:
    """后台通知 coverage_node 放弃作业现场；服务不在/超时只告警，不阻断切图/建图。"""
    await cancel_pending()
    results = []
    for service in _CLEAR_SERVICES:
        try:
            ok, message = await asyncio.to_thread(node.call_trigger, service, timeout)
        except Exception as error:  # noqa: BLE001 - 清历史是尽力而为
            ok, message = False, f'{error!r}'
        results.append({'service': service, 'ok': bool(ok), 'message': str(message)})
        if not ok:
            LOG.warning('清历史作业调用 %s 未成功: %s', service, message)
    return results


def clear_scene_and_schedule(node, timeout: float = 1.0) -> tuple[list[str], list[str]]:
    """受理路径同步清本地现场，ROS 侧清区放后台任务，保证 HTTP 快速返回。"""
    cleared = clear_local_scene(node)
    try:
        asyncio.create_task(clear_remote_scene(node, timeout))
    except RuntimeError:  # 没有事件循环（纯同步单测）时只做本地清理
        LOG.warning('无事件循环，跳过 coverage 侧清历史作业')
    return cleared, list(_CLEAR_SERVICES)
