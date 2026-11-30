"""
区域作业指令 — 走 Action Server（/region_cmd_group, sbRosPackage region_server）

协议（对齐 region_server.py + 主控资料）:
  region_publish:  Goal {"cmd_id":"0x1501","points":[[x,y,z],...]}   发布框选区域
  region_variant:  Goal {"cmd_id":"0x1502","variant":0~23,"edge_sweep":true}  切换路径方案
  region_start:    Goal {"cmd_id":"0x1503","timeout":7200}           开始自动作业
  region_stop:     Goal {"cmd_id":"0x1504"}                          停止作业
  region_resume:   Goal {"cmd_id":"0x1505"}                          断点续打
  region_clear:    Goal {"cmd_id":"0x1506"}                          清除续打
  region_params:   Goal {"cmd_id":"0x1507","working_width":0.12,"robot_width":0.12}  作业参数
  region_obstacle: Goal {"cmd_id":"0x1508","mode":"stop"|"off"}      停障开关(开/关; 绕障已停用)
  region_abort:    Goal {"cmd_id":"0x1509"}                          结束作业(清段/进度/选区)

配置类指令（0x1501/0x1502/0x1506/0x1507/0x1508）同步等 result;
执行类指令（0x1503/0x1505）异步下发 + feedback 更新 robot_state;
0x1504/0x1509 同步等 result（立即返回）。
"""
import json

from ...common import log
from ...common import ok_result, err_result
from ..motion_authority import MOTION_AUTHORITY, SOURCE_JOB
from .action_base import ActionClientBase

# ── 区域作业指令常量（对外指令名保留）──
CMD_REGION_PUBLISH = "region_publish"     # 0x1501
CMD_REGION_VARIANT = "region_variant"     # 0x1502
CMD_REGION_START = "region_start"         # 0x1503
CMD_REGION_STOP = "region_stop"           # 0x1504
CMD_REGION_RESUME = "region_resume"       # 0x1505
CMD_REGION_CLEAR = "region_clear"         # 0x1506
CMD_REGION_PARAMS = "region_params"       # 0x1507
CMD_REGION_OBSTACLE = "region_obstacle"   # 0x1508
CMD_REGION_ABORT = "region_abort"         # 0x1509

_CMD_MAP = {
    CMD_REGION_PUBLISH: "0x1501",
    CMD_REGION_VARIANT: "0x1502",
    CMD_REGION_START: "0x1503",
    CMD_REGION_STOP: "0x1504",
    CMD_REGION_RESUME: "0x1505",
    CMD_REGION_CLEAR: "0x1506",
    CMD_REGION_PARAMS: "0x1507",
    CMD_REGION_OBSTACLE: "0x1508",
    CMD_REGION_ABORT: "0x1509",
}

_EXEC_RESULT_TIMEOUT = 15.0   # 配置类指令等待 result 超时


class _RegionAction(ActionClientBase):
    """区域作业 Action 客户端 — 配置见 action_base.ActionClientBase"""
    server_name = "/region_cmd_group"
    server_label = "区域作业"
    client_attr = "_region_action_client"


_region = _RegionAction()
_job_authority_lease = None


def _claim_job_authority(cmd: str):
    global _job_authority_lease
    claim = MOTION_AUTHORITY.claim(
        SOURCE_JOB,
        owner="region_action",
        priority=30,
        metadata={"cmd": cmd},
        renew_same=False,
    )
    if not claim.granted:
        return None, claim.reason
    _job_authority_lease = claim.lease
    return claim.lease, ""


def _release_job_authority():
    global _job_authority_lease
    if _job_authority_lease is not None:
        MOTION_AUTHORITY.release(_job_authority_lease)
        _job_authority_lease = None


def _on_region_fb(feedback):
    """Action feedback → robot_state（executor 线程调用）

    注意: rclpy Humble 的 feedback 回调收到 FeedbackMessage 包装体(goal_id+feedback),
    需先解包内层 Feedback(含 feedback_msg)再解析。
    """
    try:
        fb_msg = feedback
        if not hasattr(fb_msg, "feedback_msg") and hasattr(fb_msg, "feedback"):
            fb_msg = fb_msg.feedback
        fb = json.loads(fb_msg.feedback_msg or "{}")
        from ..state.robot_state import robot_state
        # 段进度文本同步给 robot_state（App 读取）
        seg = fb.get("segment_progress")
        if seg:
            robot_state.segment_progress = seg
        # 不写 full_path_pts: region feedback 里它是"点数(int)"，而 robot_state.full_path_pts
        # 是完整路径点列表(由 /full_path Marker 回调 set_full_path 写入)。同名不同义，
        # 错误赋值会让 get_grinder_snapshot 的 list() 抛 TypeError, 打断整条 WS 状态广播。
        # 避障状态透传: 执行端停障时只有零速, 不写这里 App 就只看到机器人莫名不动
        if "obstacle_detected" in fb:
            robot_state.set_obstacle_status(bool(fb["obstacle_detected"]),
                                            float(fb.get("obstacle_distance", 0.0)))
    except Exception:
        pass


def is_job_running() -> bool:
    """区域作业(0x1503 开始 / 0x1505 续打)是否进行中 —— 以 action goal 句柄为准

    作业期间不允许切换路径方案: 新方案的路径几何与已完成进度无法衔接, 车机
    segment_planner 也会拒绝切换并保持原路径 (否则机器人会掉头奔向新路径起点)。
    """
    return _region.current_handle is not None


def _send_sync(payload: dict, result_handler=None) -> dict:
    """配置类指令: 发 goal 并同步等 result"""
    gh, err = _region.send_goal(payload, 5.0)
    if err:
        return err_result(err)
    try:
        result, rerr = _region.future_result(gh.get_result_async(), _EXEC_RESULT_TIMEOUT)
        if result is None:
            raise TimeoutError(rerr or f"等待区域作业结果超时（{int(_EXEC_RESULT_TIMEOUT)}s）")
        payload = ActionClientBase.result_payload(result)
        # 文案字段有两个来源: region_server 自有的 _result 用 msg, base 的 _ok/_err 用 message。
        # 只认 msg 会把 _err 的文案吞掉 —— 2026-09-12 停止送达确认: 服务端回的
        # "停止未生效：执行端仍在作业中（停止指令未送达）…" 走的正是 message, 落到
        # App 就只剩通用"区域作业指令执行失败", 用户根本看不出是没停下来。
        msg = payload.get("message") or payload.get("msg") or ""
        if msg and payload.get("status") == "error":
            return err_result(msg)
        if payload.get("progress", -1) >= 0 and "msg" in payload:
            return ok_result(msg or "区域作业指令已执行")
        return err_result(msg or "区域作业指令执行失败")
    except Exception as e:
        # 超时/异常: 后台线程等 result 至结束后清理句柄, 前端按已下发处理
        _region.set_handle(gh)
        _region.spawn_result_waiter(gh, None, handler=result_handler)
        return err_result(f"等待区域作业结果超时: {e}")


def _on_job_done(result, err_msg, errored) -> None:
    """作业 goal 结束（完成 / 失败 / 被停 / 取消）→ 复位 JOB 模式回 IDLE

    这是"路径中"唯一的自然出口：不接这个回调，作业跑完或中途被停后 robot_mode
    会永久停在 JOB，之后所有入口都按"非空闲"拒绝 → 状态卡死。
    servo=None: 不动伺服模式，保持作业结束时的状态。
    """
    try:
        from ..state.robot_state import robot_state
        robot_state.end_job(servo=None)
    except Exception:
        pass
    _release_job_authority()


def _send_async(payload: dict) -> dict:
    """执行类指令（region_start / region_resume）: 发 goal 异步执行"""
    if _region.current_handle is not None:
        return err_result("已有区域作业进行中")
    lease, claim_error = _claim_job_authority(payload.get("cmd_id", ""))
    if lease is None:
        return err_result(f"底盘控制权不可用: {claim_error}")
    try:
        gh, err = _region.send_goal(payload, 5.0, feedback_cb=_on_region_fb)
    except Exception:
        _release_job_authority()
        raise
    if err:
        _release_job_authority()
        return err_result(err)
    _region.set_handle(gh)
    # 作业最长可跑数小时: 不设等待上限, result 到达即清理句柄并复位 JOB 模式
    _region.spawn_result_waiter(gh, None, handler=_on_job_done)
    return ok_result("区域作业指令已下发")


def send_region_command(cmd: str, **kwargs) -> dict:
    """
    ┌─────────────────────────────────────────────────────────┐
    │ 发送区域作业指令（region_*）— Action Server 模式        │
    │                                                         │
    │ region_publish: 0x1501 框选区域 (同步)                  │
    │ region_variant: 0x1502 路径方案 (同步)                  │
    │ region_start  : 0x1503 自动作业 (异步+feedback)         │
    │ region_stop   : 0x1504 停止 (同步)                      │
    │ region_resume : 0x1505 续打 (异步+feedback)             │
    │ region_clear  : 0x1506 清续打 (同步)                    │
    │ region_params : 0x1507 作业参数 (同步)                  │
    │ region_obstacle:0x1508 停障开关 (同步)                 │
    │ region_abort  :0x1509 结束作业 (同步)                   │
    └─────────────────────────────────────────────────────────┘
    """
    from ..config import SIMULATION_MODE

    if cmd not in _CMD_MAP:
        return err_result(f"Unknown command: {cmd}")
    cmd_id = _CMD_MAP[cmd]

    if SIMULATION_MODE:
        log("region", "SIM", f"{cmd} ({cmd_id}) (模拟模式，不发 action goal)")
        from ..state.simulation import simulated_action_result
        return simulated_action_result("region", cmd)

    # 构造 goal payload（与 region_server / app 路由对齐）
    if cmd == CMD_REGION_PUBLISH:
        points = kwargs.get("points")
        if points is None:
            points = []
        if not isinstance(points, list):
            return err_result("points 必须是数组")
        if 0 < len(points) < 3:
            return err_result("points 至少需要 3 个顶点")
        payload = {"cmd_id": cmd_id, "points": points}
        if points:
            log("region", "CMD", f"region_publish (0x1501) pts={len(points)}")
        else:
            log("region", "CMD", "region_publish (0x1501) pts=0 → 全图覆盖模式")
        return _send_sync(payload)

    if cmd == CMD_REGION_VARIANT:
        payload = {"cmd_id": cmd_id, "variant": int(kwargs.get("variant", 0))}
        if "edge_sweep" in kwargs:
            payload["edge_sweep"] = bool(kwargs["edge_sweep"])
        log("region", "CMD", f"region_variant (0x1502) variant={payload['variant']}")
        return _send_sync(payload)

    if cmd == CMD_REGION_START:
        payload = {"cmd_id": cmd_id}
        if "timeout" in kwargs:
            payload["timeout"] = float(kwargs["timeout"])
        # 段范围(App「确定开始」对话框): 起始段/结束段, 绝对 0-based, seg_to<0 = 到末尾。
        # 缺省不带 → region_server 不下发 /job_seg_range, 车机沿用当前段与原有范围
        for k in ("seg_from", "seg_to"):
            if kwargs.get(k) is not None:
                payload[k] = int(kwargs[k])
        log("region", "CMD", f"region_start (0x1503) {payload}")
        return _send_async(payload)

    if cmd == CMD_REGION_STOP:
        log("region", "CMD", "region_stop (0x1504)")
        result = _send_sync({"cmd_id": cmd_id}, result_handler=_on_job_done)
        if result.get("status") == "success":
            _release_job_authority()
        return result

    if cmd == CMD_REGION_ABORT:
        log("region", "CMD", "region_abort (0x1509)")
        result = _send_sync({"cmd_id": cmd_id}, result_handler=_on_job_done)
        if result.get("status") == "success":
            _release_job_authority()
        return result

    if cmd == CMD_REGION_RESUME:
        payload = {"cmd_id": cmd_id}
        if "timeout" in kwargs:
            payload["timeout"] = float(kwargs["timeout"])
        log("region", "CMD", "region_resume (0x1505)")
        return _send_async(payload)

    if cmd == CMD_REGION_CLEAR:
        log("region", "CMD", "region_clear (0x1506)")
        return _send_sync({"cmd_id": cmd_id})

    if cmd == CMD_REGION_PARAMS:
        payload = {"cmd_id": cmd_id}
        if "working_width" in kwargs:
            payload["working_width"] = float(kwargs["working_width"])
        if "robot_width" in kwargs:
            payload["robot_width"] = float(kwargs["robot_width"])
        # 作业速度 (App 滑杆): 直行 m/s / 旋转 rad/s, 缺省不下发, 执行端保持参数默认
        if "work_speed" in kwargs:
            payload["work_speed"] = float(kwargs["work_speed"])
        if "turn_speed" in kwargs:
            payload["turn_speed"] = float(kwargs["turn_speed"])
        log("region", "CMD", f"region_params (0x1507) {payload}")
        return _send_sync(payload)

    if cmd == CMD_REGION_OBSTACLE:
        # 停障开关 (2026-09-28): 'stop' = 停障开(默认) / 'off' = 停障关。
        # 这是发送侧的白名单 —— 不在这里放行 off, 请求根本到不了 region_server 0x1508。
        # 'detour' 仍拒绝: 绕障已停用(2026-09-27), 执行端实现保留但通道关闭。
        mode = str(kwargs.get("mode", "stop")).strip().lower()
        if mode not in ("stop", "off"):
            return err_result("mode 只能是 'stop'(停障开) 或 'off'(停障关), 绕障已停用")
        log("region", "CMD", f"region_obstacle (0x1508) mode={mode}")
        return _send_sync({"cmd_id": cmd_id, "mode": mode})

    return err_result(f"Unknown command: {cmd}")
