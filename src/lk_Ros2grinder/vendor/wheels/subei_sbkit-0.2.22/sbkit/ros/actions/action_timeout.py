"""
超时看门狗 — 检测建图/导航/手动超时，自动切回 IDLE

职责：
  - 建图模式：/map 帧超过 _MAPPING_MAP_STALL_SEC 无更新 → 停止建图（不保存）→ 切回 IDLE
             （Action Server 的 start goal 只发一次即结束、不流式 feedback，
               建图进程存活以 2D 栅格 simple_mapper 常驻发布的 /map 帧新鲜度为信号）
  - 导航模式：10 秒未收到 Nav feedback → 取消导航 → 切回 IDLE
  - 手动模式：3 秒未收到 move 指令 → 回空闲
  - 充电冲突：已插枪但导航/作业仍在跑 → 取消任务，让模式流转到 CHARGING

此源文件供开发参考，Cython 编译后 _bundle.so 中含同名内联函数。
"""

import time
from ..state.robot_state import robot_state, RobotMode
from ..state.robot_actions import action_fb
from ...common import log

_FEEDBACK_TIMEOUT_SEC = 10.0
_MANUAL_TIMEOUT_SEC = 3.0
_MAPPING_MAP_STALL_SEC = 15.0   # 建图 /map 帧无更新判死阈值（simple_mapper 正常 ~1-2Hz 一帧）
_MAPPING_NO_FRAME_GRACE_TICKS = 15   # 本进程从未收到 /map 帧的容忍 tick 数（约 30s，看门狗 2s/次）
_map_no_frame_ticks = 0              # 连续无 /map 帧计数（重启恢复的僵尸 mapping 判死用）
_charge_conflict_handled = False     # 本次充电冲突是否已下发取消（防每 2s 重复下发）


def _resolve_charge_conflict() -> None:
    """已插充电枪但导航/作业仍在跑 → 取消任务，让顶层模式回 IDLE

    不在 update_chassis_fb 里直接改模式：那里拿不到 action 句柄。这里用
    cancel_goal_async（非阻塞）而非 send_*_stop（同步等 result 会卡住看门狗循环）。
    任务结束后回 IDLE，下一帧 BMS 上报即自动切 CHARGING。
    """
    global _charge_conflict_handled
    if not robot_state.charge_conflict:
        _charge_conflict_handled = False
        return
    if _charge_conflict_handled:
        return
    mode = robot_state.robot_mode
    try:
        if mode == RobotMode.NAVIGATION:
            from . import action_nav
            gh = action_nav._nav.current_handle
            log("charge", "STOP", "已插充电枪且导航进行中，取消导航")
            if gh is not None:
                gh.cancel_goal_async()
            else:
                robot_state.update_robot_nav_cancel()
            _charge_conflict_handled = True
        elif mode == RobotMode.JOB:
            from . import action_region
            gh = action_region._region.current_handle
            log("charge", "STOP", "已插充电枪且作业进行中，取消作业")
            if gh is not None:
                gh.cancel_goal_async()
            else:
                robot_state.end_job(servo=None)
            _charge_conflict_handled = True
    except Exception as e:
        log("charge", "WARN", f"充电冲突处理失败: {e}")


def _check_mapping_liveness() -> None:
    """建图会话存活判定：/map 帧是否持续更新（2D 栅格 simple_mapper 常驻发布）"""
    global _map_no_frame_ticks
    try:
        from ..core import gridmap
        age = gridmap.last_frame_age()
        if age < 0:
            # 本进程从未收到过 /map 帧：
            #  - 真实建图刚启动：首帧 ~1-2s 即到，计数很快复位，不会误杀；
            #  - 重启后从 state.json 恢复的僵尸 mapping（映射进程随旧进程丢失，
            #    永远无帧）→ 连续无帧超阈值判死回 IDLE（对齐 manual 恢复逻辑）。
            _map_no_frame_ticks += 1
            if _map_no_frame_ticks < _MAPPING_NO_FRAME_GRACE_TICKS:
                return
            _map_no_frame_ticks = 0
            log("slam", "TIMEOUT",
                f"建图连续 {_MAPPING_NO_FRAME_GRACE_TICKS} 个周期无 /map 帧"
                "（疑似重启恢复的僵尸 mapping），强制停止并回空闲")
            stop_callback = action_fb.get_timeout_callback("slam_stop")
            if stop_callback:
                stop_callback()
            return
        _map_no_frame_ticks = 0
        if age > _MAPPING_MAP_STALL_SEC:
            log("slam", "TIMEOUT",
                f"建图 /map 帧 {age:.0f}s 无更新，判定建图进程异常，强制停止")
            stop_callback = action_fb.get_timeout_callback("slam_stop")
            if stop_callback:
                stop_callback()
    except Exception as e:
        log("slam", "TIMEOUT", f"建图存活检查异常: {e}")


def check() -> None:
    """检查建图/导航/手动超时（导航 10s，手动 3s，建图按 /map 帧新鲜度）"""
    now = time.time()

    # 充电冲突优先处理：插枪时任务还在跑，先把任务停掉才能流转到 CHARGING
    _resolve_charge_conflict()

    if robot_state.robot_mode == RobotMode.MAPPING:
        _check_mapping_liveness()

    if robot_state.robot_mode == RobotMode.NAVIGATION:
        if not robot_state.nav_active:
            return
        last_time = robot_state.nav_feedback_time
        if last_time <= 0:
            pass
        elif (now - last_time) > _FEEDBACK_TIMEOUT_SEC:
            reason = f"导航反馈超时({_FEEDBACK_TIMEOUT_SEC:.0f}s未收到feedback)"
            log("nav", "TIMEOUT",
                f"导航超时: last_fb={last_time:.1f}, now={now:.1f}，{reason}")
            # 1) 带具体原因标记失败：App 的 _wait_nav_done 读 stage=failed + nav_result_msg，
            #    不再只能看到空消息"导航失败"
            robot_state.update_robot_nav_err(reason)
            # 2) 直接取消仍在运行的 NavServer goal（防止其空跑到总超时才返回,
            #    不走 send_nav_command("nav_stop")：它会调用 update_robot_nav_cancel()
            #    把失败原因/stage 清成 idle，导致 App 看不到上面的具体原因
            try:
                from . import action_nav
                gh = action_nav._nav.current_handle
                cli = action_nav._nav.get_client()
                if gh is not None and cli is not None and cli.server_is_ready():
                    log("nav", "TIMEOUT", "看门狗取消运行中的导航 goal")
                    gh.cancel_goal_async()
            except Exception as e:
                log("nav", "WARN", f"看门狗取消导航 goal 失败: {e}")

    if robot_state.robot_mode == RobotMode.MANUAL:
        from ..state.robot_node import node_holder
        twist_publisher = node_holder.get()

        last_time = twist_publisher._last_move_time if twist_publisher else 0.0
        if last_time <= 0:
            # 本进程从未收到过手动指令（典型：重启后从 state.json 恢复的
            # manual），属陈旧状态，直接回空闲。真实手动操作会在 set_twist
            # 中从 IDLE 重新进入 manual，不受影响。
            log("manual", "TIMEOUT",
                "手动模式无指令记录(重启恢复的陈旧状态)，回空闲")
            robot_state.set_mode(RobotMode.IDLE)
        elif (now - last_time) > _MANUAL_TIMEOUT_SEC:
            log("manual", "TIMEOUT",
                f"手动超时: last_manual={last_time:.1f}, now={now:.1f}，回空闲")
            robot_state.set_mode(RobotMode.IDLE)
