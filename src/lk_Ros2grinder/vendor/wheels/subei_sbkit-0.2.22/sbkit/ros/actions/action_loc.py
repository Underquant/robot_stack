"""
定位指令 — 走 Action Server（/loc_cmd_group, sbRosPackage loc_server）

协议（对齐 loc_server.py + master_panel）:
  loc_switch:    Goal {"cmd_id":"0x1407","map_name":..,"map_path":..}
                 → /map_file + /map_yaml (folder 形态优先, 旧平铺兜底) + 同步 lightning yaml map_path
  loc_start:     Goal {"cmd_id":"0x1405","mode":0,"target":{"x","y","theta"},"map_path":..,"map_name":..}
                 → pkill lightning → 更新 yaml → 启动 run_loc_online → /initialpose
                 (仅等 goal accepted, 重定位异步收敛由后端轮询置信度判定)
  loc_republish: Goal {"cmd_id":"0x1408","target":{"x","y","theta"}}
                 → 补发 /initialpose (不重启进程, 后端未收到置信度时自动触发)
  loc_cancel:    Goal {"cmd_id":"0x1406"} (关闭 run_loc_online, 重新标原点前/手动结束定位时调用)

loc_switch / loc_republish 同步等 result（保证动作完成）; loc_start / loc_cancel fire & forget。
对外接口兼容: send_loc_command / CMD_LOC_* / map_path 透传 (缺省 MAP_SAVE_DIR)
"""

from ..config import SIMULATION_MODE, MAP_SAVE_DIR
from ...common import log
from ...common import ok_result, err_result
from .action_base import ActionClientBase

# ── 定位指令常量（对外指令名保留）──
CMD_LOC_START = "loc_start"
CMD_LOC_CANCEL = "loc_cancel"
CMD_LOC_SWITCH = "loc_switch"
CMD_LOC_REPUBLISH = "loc_republish"

# 同步等 result 的指令（loc_switch / loc_republish）最长时间：8s；
# loc_start 只等 goal accepted, 时间预算让给后端置信度轮询 (/origin 等待 ≤18s, 全流程在 App 30s 读超时内)
_EXEC_RESULT_TIMEOUT = 8.0
_LOC_START_RESULT_TIMEOUT = 60.0
# 后台 result 等待上限 (正常 <8s; 超时清理句柄, 防服务端失联后句柄永久占位)
_LOC_RESULT_TIMEOUT = 60.0


class _LocAction(ActionClientBase):
    """定位 Action 客户端 — 配置见 action_base.ActionClientBase"""
    server_name = "/loc_cmd_group"
    server_label = "定位"
    client_attr = "_loc_action_client"


_loc = _LocAction()


def _current_map_name() -> str:
    """当前选中地图名（loc_start 未显式传 map_name 时使用）"""
    try:
        from ..state.robot_state import robot_state
        return robot_state.selected_map or "map"
    except Exception:
        return "map"


def _send_and_wait(payload: dict, wait_result: bool = True,
                   result_timeout: float = _EXEC_RESULT_TIMEOUT) -> dict:
    """发定位 goal；wait_result=True 同步等 result（保证动作完成）"""
    gh, err = _loc.send_goal(payload, 5.0)
    if err:
        return err_result(err)

    if not wait_result:
        # fire & forget: 后台线程等 result 清理句柄, 避免 goal 句柄泄漏
        _loc.set_handle(gh)
        _loc.spawn_result_waiter(gh, _LOC_RESULT_TIMEOUT)
        return ok_result("定位指令已下发")

    try:
        result, rerr = _loc.future_result(gh.get_result_async(), result_timeout)
        if result is None:
            raise TimeoutError(rerr or f"等待定位结果超时（{int(result_timeout)}s）")
        payload = ActionClientBase.result_payload(result)
        if payload.get("status") == "success":
            extra = {
                key: value for key, value in payload.items()
                if key not in ("status", "message")
            }
            return ok_result(
                extra or None, payload.get("message", "定位指令已执行"))
        return err_result(payload.get("message", "定位指令执行失败"))
    except Exception as e:
        # 超时/异常: 后台线程继续等 result 清理句柄, 前端按已下发处理
        _loc.set_handle(gh)
        _loc.spawn_result_waiter(gh, _LOC_RESULT_TIMEOUT)
        return err_result(f"等待定位结果超时: {e}")


def send_loc_command(cmd: str, **kwargs) -> dict:
    """
    ┌─────────────────────────────────────────────────────────┐
    │ 发送定位指令（loc_switch / loc_start / loc_republish /   │
    │                 loc_cancel）— Action Server 模式        │
    │                                                         │
    │ loc_switch  : 0x1407 (同步等 result)                    │
    │ loc_start   : 0x1405 (默认异步; 可显式 wait_result)      │
    │ loc_republish: 0x1408 (同步等 result, 补发初始位姿)      │
    │ loc_cancel  : 0x1406 (忽略, 立即返回)                   │
    └─────────────────────────────────────────────────────────┘
    """
    map_path = kwargs.get("map_path") or MAP_SAVE_DIR
    map_name = kwargs.get("map_name") or _current_map_name()

    if SIMULATION_MODE:
        log("loc", "SIM", f"{cmd} map={map_name} (模拟模式，不发 action goal)")
        from ..state.simulation import simulated_action_result
        return simulated_action_result("loc", cmd, map_name=map_name, map_path=map_path)

    # ═══════════════════ 切换地图（loc_switch）═══════════════════
    if cmd == CMD_LOC_SWITCH:
        log("loc", "CMD", f"loc_switch → ActionServer (0x1407) map={map_name} map_path={map_path}")
        return _send_and_wait({"cmd_id": "0x1407", "map_name": map_name, "map_path": map_path})

    # ═══════════════════ 取消定位（loc_cancel）═══════════════════
    if cmd == CMD_LOC_CANCEL:
        # 关闭 run_loc_online (重新标原点前/手动结束定位时调用); 定位成功后保持运行供导航
        log("loc", "CMD", "loc_cancel → ActionServer (0x1406, 关闭 run_loc_online)")
        return _send_and_wait({"cmd_id": "0x1406"}, wait_result=False)

    # ═══════════════════ 开始定位（loc_start）═══════════════════
    if cmd == CMD_LOC_START:
        target = kwargs.get("target", {}) or {}
        wait_result = bool(kwargs.get("wait_result", False))
        result_timeout = float(kwargs.get(
            "result_timeout", _LOC_START_RESULT_TIMEOUT))
        mode = "同步等结果" if wait_result else "仅等接受"
        log("loc", "CMD",
            f"loc_start → ActionServer (0x1405, {mode}) "
            f"map={map_name} target={target}")
        return _send_and_wait({
            "cmd_id": "0x1405", "mode": 0,
            "target": {"x": float(target.get("x", 0)),
                       "y": float(target.get("y", 0)),
                       "theta": float(target.get("theta", 0)),
                       "strict_yaw": bool(target.get("strict_yaw", False))},
            "map_path": map_path, "map_name": map_name,
        }, wait_result=wait_result, result_timeout=result_timeout)

    # ═══════════════════ 补发初始位姿（loc_republish）═══════════════════
    if cmd == CMD_LOC_REPUBLISH:
        target = kwargs.get("target", {}) or {}
        log("loc", "CMD", f"loc_republish → ActionServer (0x1408) target={target}")
        return _send_and_wait({
            "cmd_id": "0x1408",
            "target": {"x": float(target.get("x", 0)),
                       "y": float(target.get("y", 0)),
                       "theta": float(target.get("theta", 0))},
            "map_name": map_name, "map_path": map_path,
        })

    return err_result(f"Unknown command: {cmd}")
