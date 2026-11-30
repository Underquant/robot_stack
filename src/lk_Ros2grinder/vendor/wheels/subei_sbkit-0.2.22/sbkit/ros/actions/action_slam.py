"""
建图指令 — 走 Action Server（/map_cmd_group, sbRosPackage mapping_server）

协议（对齐 mapping_server.py + 主控资料）:
  start_mapping: Goal {"cmd_id":"0x1301"} 启动建图 (simple_mapper 2D + run_slam_online 3D)
                 → 服务端 pkill 旧进程 → 固定 CWD=~ 启动 (3D 稳定落 ~/data/<name>/)
  save_map:      Goal {"cmd_id":"0x1302","is_save":1,"map_name":..,"map_path":..}
                 → save_map 节点 output_dir:=map_path + /lightning/save_map → 2D/3D 单目录, 不杀常驻进程
  stop_mapping:  Goal {"cmd_id":"0x1303","is_save":0} 停止不保存 (超时兜底 force stop)
  Feedback {"status","step","detail"} → 更新 robot_state.map_feedback_time (超时看门狗)
  Result: 成功 → ok_result / 失败 → err_result

对外接口兼容: send_command(即 send_slam_command) / CMD_* / is_mapping_alive() / stop_slam_without_save()
"""

import json
import time

from ..config import SIMULATION_MODE, MAP_SAVE_DIR
from ...common import log
from ...common import ok_result, err_result
from .action_base import ActionClientBase

# ── 建图指令常量（对外指令名保留）──
CMD_START_MAPPING = "start_mapping"
CMD_STOP_MAPPING = "stop_mapping"
CMD_SAVE_MAP = "save_map"

_SAVE_RESULT_TIMEOUT = 60.0  # 保存地图需等 2D(重试)+3D+同步, 最长 ~60s
_START_RESULT_TIMEOUT = 30.0  # start goal 结果等待上限 (正常 ~10s; 超时视为状态未知, 防服务端失联后句柄永久占位)


class _MapAction(ActionClientBase):
    """建图 Action 客户端 — 配置见 action_base.ActionClientBase"""
    server_name = "/map_cmd_group"
    server_label = "建图"
    client_attr = "_map_action_client"


_map = _MapAction()


def _on_map_fb(feedback):
    """建图 feedback → 刷新 map_feedback_time（超时看门狗据此判定建图活性）

    注意: rclpy Humble 的 feedback 回调只传 1 个参数 feedback_msg（不传 goal_handle），
    与 ROS1 actionlib 的 2 参数签名不同。
    """
    try:
        from ..state.robot_state import robot_state
        robot_state.map_feedback_time = time.time()
    except Exception as e:
        log("slam", "WARN", f"刷新建图 feedback 时间戳失败: {e}")


def _handle_map_result(result, rerr, errored):
    """建图 start goal result 处理（原 _wait_map_result 主体, 由基类后台线程调用）

    成功: 记录建图会话起点（供看门狗作存活基线）;
    失败/abort: 后端自愈回 IDLE，避免 mapping_server 启动失败/中途异常后卡死在 MAPPING。
    超时: 视为 goal 状态未知, 清理句柄放行后续指令, 建图存活交由看门狗(/map 帧新鲜度)兜底。
    """
    from ..state.robot_state import robot_state
    if result is None:
        log("slam", "RESULT", f"建图 start goal 结果等待超时: {rerr or 'timeout'}，清理句柄")
        return
    from action_msgs.msg import GoalStatus
    if result.status == GoalStatus.STATUS_SUCCEEDED:
        robot_state.map_feedback_time = time.time()
        try:
            from ..core import gridmap
            gridmap.reset_baseline()
        except Exception:
            pass
        log("slam", "RESULT", "建图 start goal 完成 (succeeded)")
    else:
        log("slam", "RESULT", f"建图 start goal 异常结束 status={result.status}")
        if robot_state.is_mapping:
            robot_state.update_robot_map_err()


def send_save_map_goal(map_name: str, map_path: str, timeout_sec: float = 5.0):
    """发送 save_map goal (0x1302) 并立即返回句柄（不等 result）— 后台异步保存用

    ros_slam.save_map() 同步下发 goal（≤5s）后立即返回，
    后台线程用 wait_goal_result() 等保存结果并完成后处理。

    Returns:
        (goal_handle, err_msg) — 模拟模式/失败时 goal_handle=None
    """
    if SIMULATION_MODE:
        log("slam", "SIM", "save_map (模拟模式，不发 action goal)")
        return None, ""
    log("slam", "CMD", f"save_map → ActionServer (0x1302) name={map_name} map_path={map_path}")
    return _map.send_goal(
        {"cmd_id": "0x1302", "is_save": 1, "map_name": map_name, "map_path": map_path},
        timeout_sec, feedback_cb=_on_map_fb)


def wait_goal_result(gh, timeout_sec: float):
    """等待 action goal result（带超时）— 后台保存线程专用

    Returns:
        (result, err_msg) — 超时/异常时 result=None, err_msg 为原因
    """
    return _map.future_result(gh.get_result_async(), timeout_sec)


def send_command(cmd: str, **kwargs) -> dict:
    """
    ┌─────────────────────────────────────────────────────────┐
    │ 发送建图指令（start_mapping / save_map / stop_mapping）  │
    │                 — Action Server 模式                    │
    │                                                         │
    │ start_mapping: 0x1301 (accept 后异步执行)               │
    │ save_map     : 0x1302 is_save=1 (同步等 result)         │
    │ stop_mapping : 取消当前 goal / 0x1303 is_save=0         │
    └─────────────────────────────────────────────────────────┘
    """
    timeout = float(kwargs.get("timeout_sec", 5.0))

    if SIMULATION_MODE:
        log("slam", "SIM", f"{cmd} (模拟模式，不发 action goal)")
        from ..state.simulation import simulated_action_result
        return simulated_action_result("slam", cmd, **kwargs)

    # ═══════════════════ 开始建图（start_mapping）═══════════════════
    if cmd == CMD_START_MAPPING:
        log("slam", "CMD", "start_mapping → ActionServer (0x1301)")
        gh, err = _map.send_goal({"cmd_id": "0x1301"}, timeout, feedback_cb=_on_map_fb)
        if err:
            return err_result(err)
        _map.set_handle(gh)
        _map.spawn_result_waiter(gh, _START_RESULT_TIMEOUT, _handle_map_result)
        # 注册超时看门狗回调：建图 feedback 超时 → 不保存停止并回 IDLE
        try:
            from ..state.robot_actions import action_fb
            action_fb.register_timeout_callback("slam_stop", stop_slam_without_save)
        except Exception:
            pass
        log("slam", "OK", "建图指令已下发 /map_cmd_group (0x1301)")
        return ok_result("建图指令已下发")

    # ═══════════════════ 保存地图（save_map）═══════════════════
    if cmd == CMD_SAVE_MAP:
        map_name = kwargs.get("map_name", "") or ""
        from ..state.robot_state import robot_state
        map_path = robot_state.map_save_path or MAP_SAVE_DIR
        gh, err = send_save_map_goal(map_name, map_path, timeout)
        if err:
            return err_result(err)
        # 保存必须等 result（2D 重试 + 3D + 同步单目录，最长 _SAVE_RESULT_TIMEOUT）
        try:
            from action_msgs.msg import GoalStatus
            result, rerr = _map.future_result(gh.get_result_async(), _SAVE_RESULT_TIMEOUT)
            if result is None:
                log("slam", "ERR", f"等待保存结果异常/超时: {rerr or 'timeout'}")
                return err_result(rerr or f"等待保存结果超时（{int(_SAVE_RESULT_TIMEOUT)}s）")
            status = result.status
            payload = ActionClientBase.result_payload(result)
            msg = payload.get("message", "地图保存失败")
            if status == GoalStatus.STATUS_SUCCEEDED and payload.get("status") == "success":
                log("slam", "OK", f"地图已保存: {msg}")
                return ok_result(msg)
            log("slam", "ERR", f"地图保存失败: status={status} {msg}")
            return err_result(msg)
        except Exception as e:
            log("slam", "ERR", f"等待保存结果异常: {e}")
            return err_result(f"等待保存结果异常: {e}")

    # ═══════════════════ 停止建图（stop_mapping）═══════════════════
    if cmd == CMD_STOP_MAPPING:
        log("slam", "CMD", "stop_mapping (cancel + 0x1303)")
        client = _map.get_client()
        gh = _map.current_handle
        if client is not None and client.server_is_ready():
            # 1) 有进行中 goal → 先取消（服务端 _cancel_cb → stop_mapping 杀进程）
            if gh is not None:
                try:
                    gh.cancel_goal_async()
                except Exception as e:
                    log("slam", "WARN", f"取消建图目标失败: {e}")
            # 2) 兜底: 无论 goal 是否已结束/句柄是否已清理, 都补发 0x1303 force stop,
            #    防止"goal 已完成但句柄未清理"窗口内 cancel 是空操作导致进程残留
            try:
                client.send_goal_async(_map.load_interface().Goal(
                    req_msg=json.dumps({"cmd_id": "0x1303", "is_save": 0})))
            except Exception as e:
                log("slam", "WARN", f"发送 0x1303 失败: {e}")
        return ok_result("建图已停止")

    return err_result(f"Unknown command: {cmd}")


def stop_slam_without_save() -> dict:
    """停止建图（不保存）— 超时看门狗回调 / 重置状态用"""
    from ..state.robot_state import robot_state, RobotMode
    try:
        send_command(CMD_STOP_MAPPING, timeout_sec=5.0)
    except Exception as e:
        log("slam", "STOP", f"停止建图异常: {e}")
    robot_state.set_mode(RobotMode.IDLE)
    return ok_result("建图已停止（不保存）")


def is_mapping_alive() -> bool:
    """建图是否活跃 — 切 action 后以 robot_state 模式为准（start_slam 成功即 MAPPING）"""
    from ..state.robot_state import robot_state
    return robot_state.is_mapping
