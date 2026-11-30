"""
导航指令 — 走 Action Server（/nav_cmd_group, sbRosPackage nav_server）

协议（对齐 nav_server.py + master_panel）:
  nav_goto: Goal {"cmd_id":"0x1401","is_forward":1,"target":{"x":..,"y":..,"theta":..}}
            → 服务端执行: 置信度≥80 门槛 → mode=auto → confirm_init → /global_path → cmd=start
  nav_stop: 取消当前 goal（服务端 _cancel_cb 发 cmd=stop + mode=manual）
  Feedback {"progress","stage","obstacle_detected","obstacle_distance"} → robot_state
  Result:  成功 → update_robot_nav_finish() / 失败·取消·异常 → update_robot_nav_err()
"""

import json
import time

from ..config import SIMULATION_MODE
from ...common import log
from ...common import ok_result, err_result
from ..motion_authority import MOTION_AUTHORITY, SOURCE_NAVIGATION
from .action_base import ActionClientBase

# ── 导航指令常量（对外指令名保留）──
CMD_NAV_GOTO = "nav_goto"
CMD_NAV_STOP = "nav_stop"

# 后台 result 等待上限: 需覆盖 nav_server 的导航时长上限 (_MAX_RUN_SEC=3600s, 按距离
# 自适应, 最短 60s), 否则服务端超时结果无人接收 → robot_state 不会更新。
# 真卡死由反馈看门狗兜底 (10s 无 feedback → cancel_goal_async, 服务端 _cancel_cb 回
# canceled result), 这里只需留足余量, 故取 3660s (超服务端绝对上限 60s)。
_NAV_RESULT_TIMEOUT = 3660.0


class _NavAction(ActionClientBase):
    """导航 Action 客户端 — 配置见 action_base.ActionClientBase"""
    server_name = "/nav_cmd_group"
    server_label = "导航"
    client_attr = "_nav_action_client"


_nav = _NavAction()
_nav_authority_lease = None


def _release_nav_authority():
    global _nav_authority_lease
    if _nav_authority_lease is not None:
        MOTION_AUTHORITY.release(_nav_authority_lease)
        _nav_authority_lease = None


def _on_nav_fb(feedback):
    """Action feedback → robot_state 导航状态（executor 线程调用）

    注意: rclpy Humble 的 feedback 回调实际收到的是 FeedbackMessage 包装体
    (含 goal_id + feedback, 见 rclpy/action/client.py take_feedback 派发), 不传 goal_handle;
    需先解包出内层 Feedback 消息(含 feedback_msg)再解析, 否则 attribute 不存在。
    """
    try:
        fb_msg = feedback
        if not hasattr(fb_msg, "feedback_msg") and hasattr(fb_msg, "feedback"):
            fb_msg = fb_msg.feedback
        fb = json.loads(fb_msg.feedback_msg or "{}")
        from ..state.robot_state import robot_state
        robot_state.update_robot_nav_step(int(fb.get("progress", 0)), fb)
        # 节流打印收到 feedback（首个 + 之后每 5s 一次），用于验证 feedback 链路
        from ..state.robot_actions import action_fb
        count = action_fb.nav_fb_count_increment()
        now_t = time.time()
        if count <= 1 or (now_t - action_fb.nav_fb_last_log_time) >= 5.0:
            action_fb.nav_fb_last_log_time = now_t
            log("nav", "FB", f"收到 feedback #{count} progress={fb.get('progress')}")
    except Exception as e:
        log("nav", "ERROR", f"处理导航 feedback 异常: {e}")


def _handle_nav_result(result, rerr, errored):
    """导航 goal result 处理（原 _wait_nav_result 主体, 由基类后台线程调用）

    成功 → update_robot_nav_finish(); 失败·取消 → update_robot_nav_err();
    超时 → 仅日志（导航可能仍在进行, 真卡死由看门狗 feedback 10s 兜底）;
    等待异常 → update_robot_nav_err()（与历史行为一致）。
    """
    from action_msgs.msg import GoalStatus
    from ..state.robot_state import robot_state
    if result is None:
        if errored:
            log("nav", "ERROR", f"导航结果异常: {rerr}")
            robot_state.update_robot_nav_err()
            _release_nav_authority()
        else:
            log("nav", "RESULT", f"导航 result 等待超时: {rerr or 'timeout'}，清理句柄")
        return
    try:
        status = result.status
        payload = ActionClientBase.result_payload(result)
        msg = payload.get("msg", "")
        if status == GoalStatus.STATUS_SUCCEEDED:
            robot_state.update_robot_nav_finish(msg or "到达目标点")
        else:
            robot_state.update_robot_nav_err(msg)
        log("nav", "RESULT", f"Action 结束 status={status} msg={msg}")
    finally:
        _release_nav_authority()


def send_nav_command(cmd: str, **kwargs) -> dict:
    """
    ┌─────────────────────────────────────────────────────────┐
    │ 发送导航指令（nav_goto / nav_stop）— Action Server 模式  │
    │                                                         │
    │ nav_goto: 发 0x1401 goal 给 /nav_cmd_group（异步执行）   │
    │   feedback → robot_state.update_robot_nav_step          │
    │   result  → 成功 finish / 失败·取消 err                 │
    │ nav_stop: 取消当前 goal（服务端发 cmd=stop+mode=manual） │
    └─────────────────────────────────────────────────────────┘
    """
    from ..state.robot_node import node_holder
    tp = node_holder.get()
    if not tp:
        return err_result("ROS2 节点未初始化")

    # ═══════════════════ 导航开始（nav_goto）═══════════════════
    if cmd == CMD_NAV_GOTO:
        x = float(kwargs.get("x", 0.0))
        y = float(kwargs.get("y", 0.0))
        # target.theta = 到达朝向（弧度，可选）；缺省不带该键 = 不约束朝向（协议 03 § nav）
        yaw = kwargs.get("yaw")
        target = {"x": x, "y": y}
        if yaw is not None:
            target["theta"] = float(yaw)
        log("nav", "CMD", f"nav_goto → ActionServer target=({x:.2f}, {y:.2f}) theta={target.get('theta')}")

        from ..state.robot_state import robot_state
        if not robot_state.update_robot_nav_start(x, y):
            return err_result("当前非空闲，无法启动导航")
        claim = MOTION_AUTHORITY.claim(
            SOURCE_NAVIGATION,
            owner="nav_action",
            priority=30,
            metadata={"x": f"{x:.3f}", "y": f"{y:.3f}"},
            renew_same=False,
        )
        if not claim.granted:
            robot_state.update_robot_nav_cancel()
            return err_result(f"底盘控制权不可用: {claim.reason}")
        global _nav_authority_lease
        _nav_authority_lease = claim.lease

        if SIMULATION_MODE:
            log("nav", "SIM", f"nav_goto (模拟模式，不发 action goal) target=({x:.2f}, {y:.2f})")
            from ..state.simulation import simulated_action_result
            result = simulated_action_result("nav", cmd, x=x, y=y)
            _release_nav_authority()
            return result

        client = _nav.get_client()
        if client is None:
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            return err_result("ROS2 节点未初始化")
        if not client.wait_for_server(timeout_sec=5.0):
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            return err_result("导航 Action Server (/nav_cmd_group) 不可用")
        if _nav.current_handle is not None:
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            return err_result("已有导航任务进行中")

        goal = _nav.load_interface().Goal(req_msg=json.dumps(
            {"cmd_id": "0x1401", "is_forward": 1, "target": target},
            ensure_ascii=False))
        gh, nerr = _nav.future_result(client.send_goal_async(goal, feedback_callback=_on_nav_fb), 5.0)
        if nerr or gh is None:
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            return err_result(f"发送导航目标失败: {nerr or '超时'}")
        if not gh.accepted:
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            return err_result("导航目标被 Action Server 拒绝")

        _nav.set_handle(gh)
        _nav.spawn_result_waiter(gh, _NAV_RESULT_TIMEOUT, _handle_nav_result)
        log("nav", "OK", "导航目标已下发 /nav_cmd_group (0x1401)")
        return ok_result("导航指令已下发")

    # ═══════════════════ 导航停止（nav_stop）═══════════════════
    elif cmd == CMD_NAV_STOP:
        from ..state.robot_state import robot_state
        if SIMULATION_MODE:
            log("nav", "SIM", "nav_stop (模拟模式)")
            robot_state.update_robot_nav_cancel()
            _release_nav_authority()
            from ..state.simulation import simulated_action_result
            return simulated_action_result("nav", cmd)
        client = _nav.get_client()
        gh = _nav.current_handle
        if gh is not None and client is not None and client.server_is_ready():
            try:
                gh.cancel_goal_async()  # GoalHandle.cancel_goal_async；服务端 _cancel_cb → cmd=stop + mode=manual
            except Exception as e:
                log("nav", "WARN", f"取消导航目标失败: {e}")
        else:
            _release_nav_authority()
        robot_state.update_robot_nav_cancel()
        log("nav", "CMD", "nav_stop (cancel action goal)")
        return ok_result("导航已停止")

    return err_result(f"Unknown command: {cmd}")
