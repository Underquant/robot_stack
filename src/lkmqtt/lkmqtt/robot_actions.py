"""机器人动作发送器 —— 把 action+cmd 翻译成 cmd_id 的 ROS2 Action Goal。

对齐 sb 的 action_slam.py / action_loc.py / action_nav.py / action_region.py：
  - 建图   走 /map_cmd_group      cmd_id 0x13xx
  - 定位   走 /loc_cmd_group      cmd_id 0x14xx
  - 导航   走 /nav_cmd_group      cmd_id 0x14xx
  - 区域作业 走 /region_cmd_group  cmd_id 0x15xx

对外接口统一：send_{slam|loc|nav|region}_command(cmd, **kwargs) -> dict
返回规范（对齐 sb ok_result / err_result）：
  {"status": "success", "message": "..."}  或  {"status": "error", "message": "..."}

本模块是纯发送逻辑，不依赖 rclpy 节点实例；节点通过 bind_node() 注入。
"""
from . import ros_config
from .action_client import ActionClientBase

# ---------- 结果封装（对齐 sb ok_result / err_result） ----------
def ok_result(data=None, message: str = "") -> dict:
    out = {"status": "success"}
    if message:
        out["message"] = message
    if data is not None:
        out["result"] = data
    return out


def err_result(message: str) -> dict:
    return {"status": "error", "message": message}


# ---------- 三个 Action Client 单例 ----------
_map = ActionClientBase(ros_config.ACTION_SERVER_MAP, "建图")
_loc = ActionClientBase(ros_config.ACTION_SERVER_LOC, "定位")
_nav = ActionClientBase(ros_config.ACTION_SERVER_NAV, "导航")
_region = ActionClientBase(ros_config.ACTION_SERVER_REGION, "区域作业")


def bind_node(node):
    """把 rclpy 节点绑定到所有 Action Client（节点就绪后调用一次）。"""
    _map.bind_node(node)
    _loc.bind_node(node)
    _nav.bind_node(node)
    _region.bind_node(node)


# ============================================================
# 建图（0x13xx）
# ============================================================
def send_slam_command(cmd: str, **kwargs) -> dict:
    """发送建图指令：start_mapping / save_map / stop_mapping。"""
    if ros_config.SIMULATION_MODE:
        return ok_result(message=f"{cmd} (模拟模式，不发 Action Goal)")

    if cmd == "start_mapping":
        gh, err = _map.send_goal({"cmd_id": ros_config.CMD_ID_SLAM["start_mapping"]},
                                  timeout=ros_config.ACTION_GOAL_ACCEPT_TIMEOUT)
        if err:
            return err_result(err)
        _map.set_handle(gh)
        # 异步：后台等 result，成功后仅清理句柄
        _map.spawn_result_waiter(gh, ros_config.ACTION_RESULT_TIMEOUT)
        return ok_result(message="建图指令已下发")

    if cmd == "save_map":
        map_name = kwargs.get("map_name", "")
        map_path = kwargs.get("map_path", "")
        payload = {
            "cmd_id": ros_config.CMD_ID_SLAM["save_map"],
            "is_save": 1,
            "map_name": map_name,
            "map_path": map_path,
        }
        gh, err = _map.send_goal(payload)
        if err:
            return err_result(err)
        # 保存必须同步等 result
        result, rerr = _map.future_result(
            gh.get_result_async(), ros_config.ACTION_RESULT_TIMEOUT)
        if result is None:
            return err_result(rerr or "等待保存结果超时")
        from action_msgs.msg import GoalStatus
        payload = _map._adapter.decode_result(result)
        if result.status == GoalStatus.STATUS_SUCCEEDED and payload.get("status") == "success":
            return ok_result(message=payload.get("message", "地图已保存"))
        return err_result(payload.get("message", "地图保存失败"))

    if cmd == "stop_mapping":
        # 先取消进行中的 goal，再兜底补发 0x1303 force stop
        _map.cancel_current()
        client = _map.get_client()
        if client is not None and client.server_is_ready():
            try:
                goal = _map._adapter.encode_goal(
                    {"cmd_id": ros_config.CMD_ID_SLAM["stop_mapping"], "is_save": 0})
                client.send_goal_async(goal)
            except Exception as e:
                print(f"[slam] 发送 0x1303 失败: {e}")
        return ok_result(message="建图已停止")

    return err_result(f"Unknown command: {cmd}")


# ============================================================
# 定位（0x14xx）
# ============================================================
def send_loc_command(cmd: str, **kwargs) -> dict:
    """发送定位指令：loc_start / loc_cancel / loc_switch / loc_republish。"""
    if ros_config.SIMULATION_MODE:
        return ok_result(message=f"{cmd} (模拟模式，不发 Action Goal)")

    map_name = kwargs.get("map_name", "map")
    map_path = kwargs.get("map_path", "")

    if cmd == "loc_switch":
        payload = {"cmd_id": ros_config.CMD_ID_LOC["loc_switch"],
                   "map_name": map_name, "map_path": map_path}
        gh, err = _loc.send_goal(payload)
        if err:
            return err_result(err)
        result, rerr = _loc.future_result(
            gh.get_result_async(), ros_config.ACTION_RESULT_TIMEOUT)
        if result is None:
            return err_result(rerr or "等待切图结果超时")
        p = _loc._adapter.decode_result(result)
        if p.get("status") == "success":
            return ok_result(message=p.get("message", "地图已切换"))
        return err_result(p.get("message", "切图失败"))

    if cmd == "loc_cancel":
        # fire & forget：关闭 run_loc_online
        gh, err = _loc.send_goal({"cmd_id": ros_config.CMD_ID_LOC["loc_cancel"]})
        if err:
            return err_result(err)
        _loc.set_handle(gh)
        _loc.spawn_result_waiter(gh)
        return ok_result(message="定位取消指令已下发")

    if cmd == "loc_start":
        target = kwargs.get("target", {}) or {}
        payload = {
            "cmd_id": ros_config.CMD_ID_LOC["loc_start"],
            "mode": 0,
            "target": {
                "x": float(target.get("x", 0)),
                "y": float(target.get("y", 0)),
                "theta": float(target.get("theta", 0)),
                "strict_yaw": bool(target.get("strict_yaw", False)),
            },
            "map_path": map_path,
            "map_name": map_name,
        }
        gh, err = _loc.send_goal(payload)
        if err:
            return err_result(err)
        _loc.set_handle(gh)
        _loc.spawn_result_waiter(gh)
        return ok_result(message="定位启动指令已下发")

    if cmd == "loc_republish":
        target = kwargs.get("target", {}) or {}
        payload = {
            "cmd_id": ros_config.CMD_ID_LOC["loc_republish"],
            "target": {
                "x": float(target.get("x", 0)),
                "y": float(target.get("y", 0)),
                "theta": float(target.get("theta", 0)),
            },
            "map_name": map_name,
            "map_path": map_path,
        }
        gh, err = _loc.send_goal(payload)
        if err:
            return err_result(err)
        result, rerr = _loc.future_result(
            gh.get_result_async(), ros_config.ACTION_RESULT_TIMEOUT)
        if result is None:
            return err_result(rerr or "等待补发位姿结果超时")
        p = _loc._adapter.decode_result(result)
        if p.get("status") == "success":
            return ok_result(message=p.get("message", "初始位姿已补发"))
        return err_result(p.get("message", "补发初始位姿失败"))

    return err_result(f"Unknown command: {cmd}")


# ============================================================
# 导航（0x14xx）
# ============================================================
def send_nav_command(cmd: str, **kwargs) -> dict:
    """发送导航指令：nav_goto / nav_stop。"""
    if ros_config.SIMULATION_MODE:
        return ok_result(message=f"{cmd} (模拟模式，不发 Action Goal)")

    if cmd == "nav_goto":
        x = float(kwargs.get("x", 0.0))
        y = float(kwargs.get("y", 0.0))
        target = {"x": x, "y": y}
        yaw = kwargs.get("yaw")
        if yaw is not None:
            target["theta"] = float(yaw)
        payload = {"cmd_id": ros_config.CMD_ID_NAV["nav_goto"],
                   "is_forward": 1, "target": target}
        gh, err = _nav.send_goal(payload)
        if err:
            return err_result(err)
        _nav.set_handle(gh)
        _nav.spawn_result_waiter(gh, ros_config.ACTION_NAV_RESULT_TIMEOUT)
        return ok_result(message="导航目标已下发")

    if cmd == "nav_stop":
        _nav.cancel_current()
        return ok_result(message="导航已停止")

    return err_result(f"Unknown command: {cmd}")


# ============================================================
# 区域作业（0x15xx）
# ============================================================
def send_region_command(cmd: str, **kwargs) -> dict:
    """发送区域作业指令：region_publish / region_start / region_stop ..."""
    if ros_config.SIMULATION_MODE:
        return ok_result(message=f"{cmd} (模拟模式，不发 Action Goal)")

    cid = ros_config.CMD_ID_REGION.get(cmd)
    if cid is None:
        return err_result(f"Unknown command: {cmd}")

    # 组装 payload（按 cmd 拼字段）
    payload = {"cmd_id": cid}
    if cmd == "region_publish":
        points = kwargs.get("points", []) or []
        payload["points"] = points
    elif cmd == "region_variant":
        payload["variant"] = kwargs.get("variant", 0)
        payload["edge_sweep"] = kwargs.get("edge_sweep", True)
    elif cmd == "region_start":
        payload["timeout"] = kwargs.get("timeout", 7200)
    elif cmd == "region_params":
        payload["working_width"] = kwargs.get("working_width", 0.12)
        payload["robot_width"] = kwargs.get("robot_width", 0.12)
    elif cmd == "region_obstacle":
        payload["mode"] = kwargs.get("mode", "stop")

    gh, err = _region.send_goal(payload)
    if err:
        return err_result(err)

    if ros_config.is_sync_result(cmd):
        # 配置类同步等 result
        result, rerr = _region.future_result(
            gh.get_result_async(), ros_config.ACTION_RESULT_TIMEOUT)
        if result is None:
            return err_result(rerr or "等待作业指令结果超时")
        p = _region._adapter.decode_result(result)
        if p.get("status") == "success":
            return ok_result(message=p.get("message", "作业指令已执行"))
        return err_result(p.get("message", "作业指令执行失败"))

    # 执行类异步下发 + 后台等 result
    _region.set_handle(gh)
    _region.spawn_result_waiter(gh)
    return ok_result(message="作业指令已下发")
