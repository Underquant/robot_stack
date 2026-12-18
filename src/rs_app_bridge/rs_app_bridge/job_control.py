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

from .routes import chassis, working

LOG = logging.getLogger('rs_app_bridge.job_control')

# 可注入的 sleep，便于无 ROS 环境下精确测试延时（测试可 monkeypatch）。
_sleep = asyncio.sleep

# 兜底延时：正常从 working 状态的 disc_start_delay 读，这里只防状态缺键。
# 默认 8s，与 working.py 的 disc_start_delay 保持一致（2026-12-18 由 5s 调整为 8s）。
_FALLBACK_DELAY = 8.0

_pending_start: asyncio.Task | None = None
_epoch = 0


def configured_delay() -> float:
    """当前配置的磨盘预热延时（秒）。0 表示启磨盘后立即移动。"""
    try:
        value = float(working.get_working_state().get('disc_start_delay', _FALLBACK_DELAY))
    except (TypeError, ValueError):
        return _FALLBACK_DELAY
    return value if value >= 0 else _FALLBACK_DELAY


async def cancel_pending() -> None:
    """取消挂起的「延时后移动」任务（暂停/停止/再次开始时调用）。"""
    global _pending_start
    task = _pending_start
    _pending_start = None
    if task is not None and not task.done():
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass


def pending_active() -> bool:
    """是否有挂起的预热→移动任务（供 WS 状态回显）。"""
    return _pending_start is not None and not _pending_start.done()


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


async def start_job(node, *, seg_from=None, seg_to=-1) -> tuple[bool, str, dict]:
    """开始/恢复作业：读设定值 → 启磨盘 → 挂起延时移动。

    调用方（region.start）负责在调用前发布 /job_seg_range；coverage/start 由本函数
    在延时后触发。返回 (ok, message, data)，data 回显本次实际采用的参数。
    """
    global _pending_start, _epoch

    _epoch += 1
    epoch = _epoch
    await cancel_pending()

    # 自动读取 App 设定的磨盘转速与直行/转向速度（无需 App 在开始时重复下发）。
    vfd = chassis.get_vfd_state()
    disc_rpm = int(vfd.get('target_rpm', 0) or 0)
    work = working.get_working_state()
    work_speed = work.get('work_speed')
    turn_speed = work.get('turn_speed')
    delay = configured_delay()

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
    _pending_start = asyncio.create_task(_delayed_start(node, epoch, delay))
    if delay > 0:
        return True, f'磨盘已启动，{delay:g}s 后开始移动', data
    return True, '磨盘已启动，立即开始移动', data


async def stop_job(node) -> tuple[bool, str]:
    """暂停/停止作业：作废挂起的移动，并**立刻**停磨盘。

    底层 coverage 的 pause/stop 由调用方（region.stop/abort）在本函数返回后执行；
    停磨盘必须先做且不受 coverage 服务返回值影响——即使车本来还没开始移动
    （预热期内停止），磨盘也必须停。
    """
    global _epoch
    _epoch += 1
    # 顺序是安全关键：先停磨盘（同步、立即），再清理挂起任务。
    # cancel_pending 里 await 被取消的任务可能要等它残存的 to_thread 调用结束
    # （最坏一个服务超时），若放在停磨盘之前会拖慢"立刻停转"。
    node.publish_disc_switch(False)
    chassis.set_vfd_cmd('stop')
    await cancel_pending()
    return True, '磨盘已停止'
