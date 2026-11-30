"""任务执行管理器

职责（系统中控说明 3.1 节）：
  1. 任务状态机：pending → running → paused → completed / failed
  2. 途经点推进：按 items 的 order_index 顺序，逐个发布导航目标 /nav/goal
  3. 到达动作：到达途经点后按 order_index 顺序执行 action 序列
       action_type:  1=等待  2=升降动作  3=洒水  4=磨盘启停  5=灯光  6=风机
  4. step_auto 机制：
       step_auto=1 → 动作序列完成后自动进入下一途经点（自动模式）
       step_auto=0 → 动作序列完成后挂起，等待前端 POST /confirm-step
  5. 统计：TaskWork 累计 duration / waypoint_count / mileage
  6. 日志：关键节点写入 TaskLogEntity

对外 API ：
  start_task(task_id, executor) -> work_id
  pause_task(task_id)
  resume_task(task_id)
  end_task(task_id, reason="")
  confirm_step(task_id) -> 推进到下一途经点
  tick() -> 每秒调用，累加时长、检测导航到达

机器人对接：
  nav 模块 通过 sbRos.robot_state.nav.status ("idle"/"running"/"succeeded"/"failed"/"canceled")
  以及 robot_state.odom.pose 里程
"""

from app.services.robot_stack import invoke

import math
import json
import time
from datetime import datetime
from typing import Optional, List, Tuple, Any

from app.database import (
    db,
    TaskEntity, TaskItemEntity, TaskItemActionEntity,
    TaskWorkEntity, TaskLogEntity, TaskPlanEntity,
)
from sbkit.common.io.json_io import json_object, json_value
from sbkit.ros import robot_state
from sbkit.ros.config import SIMULATION_MODE
from sbkit.ros.vendors.grinder.vfd_hw import publish_vfd_switch, publish_vfd_speed, AUX_DEVICE_TOPICS
from sbkit.ros.state.robot_msg import TOPIC_GRINDER_LIGHT
from sbkit import log


# =============================================================
# 状态常量
# =============================================================
TASK_STATUS_PENDING = "pending"
TASK_STATUS_RUNNING = "running"
TASK_STATUS_PAUSED = "paused"
TASK_STATUS_COMPLETED = "completed"
TASK_STATUS_FAILED = "failed"
TASK_STATUS_CANCELED = "canceled"

TASK_ITEM_STATUS_PENDING = "pending"
TASK_ITEM_STATUS_RUNNING = "running"
TASK_ITEM_STATUS_ACTION = "action"
TASK_ITEM_STATUS_WAIT_STEP = "wait_step"
TASK_ITEM_STATUS_DONE = "done"
TASK_ITEM_STATUS_FAILED = "failed"


# =============================================================
# 运行时内存缓存（单任务并发：同一时刻只有 1 个 running 任务）
# =============================================================
_runtime: dict = {
    "task_id": None,          # 当前执行任务ID
    "work_id": None,          # 当前 TaskWorkEntity.id
    "run_number": 0,
    "item_index": 0,          # 当前途经点下标（0-based）
    "items": [],              # TaskItemEntity 列表（已按 order_index 排序）
    "actions": [],            # 当前途经点待执行动作列表
    "action_index": 0,
    "action_wait_until": 0.0, # 等待动作的结束时间戳
    "tick_duration": 0.0,     # 本 work 累计秒
    "start_odom_x": 0.0,
    "start_odom_y": 0.0,
    "mileage": 0.0,
    "last_odom_x": 0.0,
    "last_odom_y": 0.0,
}


# =============================================================
# 内部工具
# =============================================================
def _log_task(
    msg: str,
    level: str = "INFO",
    task_item_id: Optional[int] = None,
    task_item_action_id: Optional[int] = None,
    log_type: int = 1,
):
    """写 TaskLog + sbCommon 日志"""
    try:
        log_entity = TaskLogEntity()
        log_entity.task_id = _runtime["task_id"] or 0
        log_entity.task_work_id = _runtime["work_id"] or 0
        log_entity.task_item_id = task_item_id
        log_entity.task_item_action_id = task_item_action_id
        log_entity.run_number = _runtime["run_number"] or 0
        log_entity.log_type = log_type
        log_entity.level = level
        log_entity.message = msg
        db().insert(log_entity)
    except Exception as e:
        log("task_manager", "LOG_ERR", str(e))
    log("task_manager", level, f"[task={_runtime['task_id']}] {msg}")


def _load_items_sorted(task_id: int) -> List:
    """加载 task 的 items 并按 order_index ASC 排序"""
    rows = db().find_by(TaskItemEntity, task_id=task_id) or []
    rows.sort(key=lambda r: (int(r.order_index or 0), int(r.id or 0)))
    return rows


def _load_actions_sorted(task_id: int, task_item_id: int) -> List:
    rows = db().find_by(TaskItemActionEntity, task_id=task_id, task_item_id=task_item_id) or []
    rows.sort(key=lambda r: (int(r.order_index or 0), int(r.id or 0)))
    return rows


def _set_task_status(task_id: int, status: str, error_msg: str = ""):
    task = db().find_by_id(TaskEntity, task_id)
    if not task:
        return
    task.status = status
    if error_msg:
        task.error_msg = error_msg[:255]
    db().update(task)


def _set_item_status(item, status: str):
    item.status = status
    db().update(item)


def _publish_nav_goal(item) -> bool:
    """把途经点坐标发布给导航模块（真实模式走 Action Server，模拟模式由 robot_state 驱动）"""
    try:
        x = float(item.x or 0.0)
        y = float(item.y or 0.0)
        if SIMULATION_MODE:
            # 模拟模式：只更新状态 + 定时到达，不发 action goal
            # 注意: 必须用 SIMULATION_MODE 判断 —— 曾写成 getattr(robot_state, "simulation", True),
            # 而 RobotState 并无该属性, 默认值 True 恒生效 -> 真机也会写入 _sim_arrive_ts,
            # 导致 tick() 在 2~8s 后误判"已到达"并提前执行动作(升降/磨盘/洒水)后跳下一站。
            robot_state.update_robot_nav_start(x, y)
            robot_state.nav_stage = "moving"
            dx = x - float(robot_state.map_x or robot_state.odom_x or 0.0)
            dy = y - float(robot_state.map_y or robot_state.odom_y or 0.0)
            dist = math.hypot(dx, dy) or 1.0
            eta_ms = int(min(8000, max(2000, dist * 1000)))
            _runtime["_sim_arrive_ts"] = time.time() + eta_ms / 1000.0
        else:
            # 真实模式：走 Action Server /nav_cmd_group (0x1401)，与手动导航同一条通路
            # （set_nav_goal 内部会调 update_robot_nav_start，失败时返回 err_result）
            # 2026-09-10 修正: 旧版调 ros_bridge.publish_nav_goal —— 该函数全仓不存在,
            # AttributeError 被 except 吞掉, 于是真机从不发导航目标, 任务卡死在第一个途经点。
            from sbkit.ros import ros_bridge
            res = invoke("navigate", x, y)
            if res.get("status") != "success":
                log("task_manager", "NAV_GOAL_FAIL",
                    f"({x:.2f},{y:.2f}): {res.get('message', '')}")
                return False
            robot_state.nav_stage = "moving"
        return True
    except Exception as e:
        log("task_manager", "NAV_GOAL_ERR", str(e))
        return False


def _distance_moved() -> float:
    """odom 位移增量（米）— 直接从 robot_state.odom_x / odom_y property 取"""
    x = float(getattr(robot_state, "odom_x", 0.0) or 0.0)
    y = float(getattr(robot_state, "odom_y", 0.0) or 0.0)
    if _runtime["last_odom_x"] == 0.0 and _runtime["last_odom_y"] == 0.0:
        _runtime["last_odom_x"] = x
        _runtime["last_odom_y"] = y
        return 0.0
    dx = x - _runtime["last_odom_x"]
    dy = y - _runtime["last_odom_y"]
    _runtime["last_odom_x"] = x
    _runtime["last_odom_y"] = y
    return math.hypot(dx, dy)


# =============================================================
# 对外 API
# =============================================================
def start_task(task_id: int, executor: str = "web") -> Tuple[bool, str, int]:
    """启动任务
    Returns: (ok, msg, work_id)
    """
    global _runtime
    # 1. 校验：不能重复启动 running 任务
    if _runtime["task_id"] is not None:
        return False, f"已有任务 {_runtime['task_id']} 正在执行", 0
    running_task = db().find_by(TaskEntity, status=TASK_STATUS_RUNNING)
    if running_task:
        return False, f"任务 {running_task[0].id} 已处于 running 状态", 0
    # 2. 取任务 + items
    task = db().find_by_id(TaskEntity, task_id)
    if not task:
        return False, f"任务 {task_id} 不存在", 0
    items = _load_items_sorted(task_id)
    if not items:
        return False, "任务没有配置途经点", 0
    # 3. 任务状态 + run_number + work 记录
    task.run_count = int(task.run_count or 0) + 1
    run_number = task.run_count
    # start_time 必须在这里落库: _set_task_status 内部另取一份实例、只写 status,
    # 本函数对 task 的改动不在其中 ⟹ 原先 run_count 的 +1 也一并丢失(第 N 次执行
    # 只体现在 task_work.run_number), task.start_time 一直是空(详情接口按它算时长)。
    task.start_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    db().update(task)
    _set_task_status(task_id, TASK_STATUS_RUNNING)

    work = TaskWorkEntity()
    work.task_id = task_id
    work.run_number = run_number
    work.start_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    work.end_time = ""
    work.duration_sec = 0.0
    work.mileage_m = 0.0
    work.waypoint_count = len(items)
    work.status = TASK_STATUS_RUNNING
    work.executor = executor
    work.fail_reason = ""
    db().insert(work)
    work_id = int(work.id or 0)

    # 4. 初始化内存态
    start_x = float(getattr(robot_state, "odom_x", 0.0) or 0.0)
    start_y = float(getattr(robot_state, "odom_y", 0.0) or 0.0)
    _runtime = {
        "task_id": task_id,
        "work_id": work_id,
        "run_number": run_number,
        "item_index": -1,      # 马上会 +1 到 0
        "items": items,
        "actions": [],
        "action_index": 0,
        "action_wait_until": 0.0,
        "tick_duration": 0.0,
        "start_odom_x": start_x,
        "start_odom_y": start_y,
        "mileage": 0.0,
        "last_odom_x": start_x,
        "last_odom_y": start_y,
        "_sim_arrive_ts": 0.0,
    }
    # 所有途经点重置为 pending
    for it in items:
        it.status = TASK_ITEM_STATUS_PENDING
        db().update(it)

    _log_task(f"任务启动：{task.task_name or ''}，共 {len(items)} 个途经点，第 {run_number} 次执行", level="INFO")
    # 推进到第一个途经点
    _advance_to_next_item(first=True)
    return True, "任务已启动", work_id


def pause_task(task_id: int) -> Tuple[bool, str]:
    if _runtime["task_id"] != task_id:
        return False, "任务不在执行中"
    _set_task_status(task_id, TASK_STATUS_PAUSED)
    # 若正在导航则取消：设置 nav_stage = canceled
    stage = str(getattr(robot_state, "nav_stage", "idle") or "idle")
    if stage in ("moving", "rotating", "running"):
        try:
            robot_state.nav_stage = "canceled"
        except Exception:
            pass
    _log_task("任务被暂停", level="WARN", log_type=2)
    return True, "已暂停"


def resume_task(task_id: int) -> Tuple[bool, str]:
    if _runtime["task_id"] != task_id:
        return False, "任务不在执行中"
    task = db().find_by_id(TaskEntity, task_id)
    if not task or task.status != TASK_STATUS_PAUSED:
        return False, "任务状态非 paused"
    _set_task_status(task_id, TASK_STATUS_RUNNING)
    current_item = _runtime["items"][_runtime["item_index"]]
    # 若在途中，重新发导航
    if current_item and current_item.status in (TASK_ITEM_STATUS_RUNNING, TASK_ITEM_STATUS_WAIT_STEP):
        _publish_nav_goal(current_item)
    _log_task("任务继续执行", level="INFO")
    return True, "已继续"


def end_task(task_id: int, reason: str = "manual") -> Tuple[bool, str]:
    """手动结束任务（canceled / completed 共用）"""
    if _runtime["task_id"] != task_id:
        return False, "任务不在执行中"
    _finish_runtime(TASK_STATUS_CANCELED, reason)
    return True, f"任务已结束：{reason}"


def confirm_step(task_id: int) -> Tuple[bool, str]:
    """step_auto=0 时，前端手动确认步骤完成，推进下一途经点"""
    if _runtime["task_id"] != task_id:
        return False, "任务不在执行中"
    item = _runtime["items"][_runtime["item_index"]] if 0 <= _runtime["item_index"] < len(_runtime["items"]) else None
    if not item or item.status != TASK_ITEM_STATUS_WAIT_STEP:
        return False, "当前没有等待确认的步骤"
    _set_item_status(item, TASK_ITEM_STATUS_DONE)
    _log_task(f"途经点 {item.order_index} [{item.point_name or item.name}] 前端确认完成", level="INFO",
              task_item_id=item.id)
    _advance_to_next_item()
    return True, "步骤已确认"


def get_progress() -> dict:
    """当前任务进度（前端 GET /tasks/current/progress 直接用）"""
    task_id = _runtime["task_id"]
    if task_id is None:
        return {"running": False, "task": None, "message": "无任务执行中"}
    task = db().find_by_id(TaskEntity, task_id)
    total = len(_runtime["items"])
    idx = max(0, _runtime["item_index"])
    cur_item = _runtime["items"][idx] if 0 <= idx < total else None
    # 兼容前端：构造一个 nav dict（nav_stage→status 映射）
    stage = str(getattr(robot_state, "nav_stage", "idle") or "idle")
    nav_progress = float(getattr(robot_state, "nav_progress", 0.0) or 0.0)
    nav_elapsed = float(getattr(robot_state, "nav_elapsed", 0.0) or 0.0)
    try:
        gx = float(robot_state.nav_goal_x or 0.0)
        gy = float(robot_state.nav_goal_y or 0.0)
    except Exception:
        gx, gy = 0.0, 0.0
    nav = {
        "status": stage,
        "progress": nav_progress,
        "elapsed_sec": nav_elapsed,
        "goal": {"x": gx, "y": gy},
        "error": "" if stage != "failed" else str(getattr(robot_state, "last_err", "") or ""),
    }
    return {
        "running": True,
        "task": task_to_summary(task) if task else None,
        "work_id": _runtime["work_id"],
        "run_number": _runtime["run_number"],
        "current_index": idx,
        "waypoint_total": total,
        "waypoint_done": sum(1 for it in _runtime["items"] if it.status == TASK_ITEM_STATUS_DONE),
        "current_waypoint": task_item_to_dict(cur_item) if cur_item else None,
        "pending_actions_count": max(0, len(_runtime["actions"]) - _runtime["action_index"]),
        "duration_sec": round(_runtime["tick_duration"], 1),
        "mileage_m": round(_runtime["mileage"], 2),
        "nav": nav,
    }


# =============================================================
# 途经点推进与动作执行
# =============================================================
def _advance_to_next_item(first: bool = False):
    """进入下一个途经点（或第一个）"""
    if not first:
        _runtime["item_index"] += 1
    else:
        _runtime["item_index"] = 0
    idx = _runtime["item_index"]
    items = _runtime["items"]
    if idx >= len(items):
        # 全部完成
        _finish_runtime(TASK_STATUS_COMPLETED, "全部途经点完成")
        return
    item = items[idx]
    _set_item_status(item, TASK_ITEM_STATUS_RUNNING)
    _log_task(
        f"→ 进入途经点 {item.order_index} [{item.point_name or item.name}] 坐标=({item.x:.2f},{item.y:.2f},{item.theta:.2f})",
        level="INFO", task_item_id=item.id,
    )
    # 加载动作
    _runtime["actions"] = _load_actions_sorted(_runtime["task_id"], item.id)
    _runtime["action_index"] = 0
    _runtime["action_wait_until"] = 0.0
    # 发送导航
    ok = _publish_nav_goal(item)
    if not ok:
        _set_item_status(item, TASK_ITEM_STATUS_FAILED)
        _finish_runtime(TASK_STATUS_FAILED, f"途经点{item.order_index}导航发送失败")


def _on_arrive_current_item():
    """导航到达 → 开始执行当前途经点动作序列"""
    item = _runtime["items"][_runtime["item_index"]]
    _set_item_status(item, TASK_ITEM_STATUS_ACTION)
    try:
        robot_state.nav_stage = "succeeded"
    except Exception:
        pass
    _log_task(f"✓ 到达途经点 {item.order_index}，开始执行 {len(_runtime['actions'])} 个动作",
              level="INFO", task_item_id=item.id)
    _run_next_action()


def _run_next_action():
    """执行下一个动作；若全部完成 → 根据 step_auto 决定自动推进/等待前端确认"""
    idx = _runtime["item_index"]
    item = _runtime["items"][idx]
    if _runtime["action_index"] >= len(_runtime["actions"]):
        # 动作全部完成
        step_auto = int(getattr(item, "is_step_auto", 1) or 1)
        if step_auto == 0:
            _set_item_status(item, TASK_ITEM_STATUS_WAIT_STEP)
            _log_task(f"途经点 {item.order_index} 动作完成，等待前端 confirm-step（step_auto=0）",
                      level="INFO", task_item_id=item.id)
        else:
            _set_item_status(item, TASK_ITEM_STATUS_DONE)
            _log_task(f"途经点 {item.order_index} 动作全部完成，自动推进（step_auto=1）",
                      level="INFO", task_item_id=item.id)
            _advance_to_next_item()
        return
    act = _runtime["actions"][_runtime["action_index"]]
    try:
        params = json_object(act.action_params)
        _execute_action(item, act, params)
        act.status = TASK_ITEM_STATUS_DONE
        db().update(act)
        _log_task(f"  ⚙ 动作 {_runtime['action_index']+1}/{len(_runtime['actions'])} 类型={act.action_type} 执行完成",
                  level="INFO", task_item_id=item.id, task_item_action_id=act.id)
    except Exception as e:
        act.status = TASK_ITEM_STATUS_FAILED
        db().update(act)
        _log_task(f"  ✗ 动作失败：类型={act.action_type} err={e}", level="ERROR", log_type=3,
                  task_item_id=item.id, task_item_action_id=act.id)
        _finish_runtime(TASK_STATUS_FAILED, f"途经点{item.order_index}动作{act.action_type}失败: {e}")
        return
    _runtime["action_index"] += 1


def _execute_action(item, act, params: dict):
    """
    单个动作执行（同步写入 robot_state 对应字段，由桥接层/广播链发话题）
      1=等待  params: {"seconds": 5}
      2=升降  params: {"lift1": 1, "lift2": 0}   1=上升/-1=下降/0=停止
      3=洒水  params: {"enable": true}
      4=磨盘  params: {"cmd": "fwd", "speed": 800, "freq": 50} 或 {"cmd": "stop"}
      5=灯光  params: {"enable": true, "mode": "AUTO"}
      6=风机  params: {"enable": true, "level": 2}
    """
    t = int(act.action_type or 0)
    if t == 1:  # 等待（非阻塞，设时间戳，tick 中判断到期）
        sec = max(1, min(int(params.get("seconds") or 3), 600))
        _runtime["action_wait_until"] = time.time() + sec
    elif t == 2:  # 升降（主升降 lift_state: 1=上升 2=下降 0=停止）
        l1 = int(params.get("lift1") or 0)
        # 把 1/-1/0 映射到 robot_state.lift_state (1=上升/2=下降/0=停止)
        if l1 == 1:
            robot_state.lift_state = 1
        elif l1 == -1:
            robot_state.lift_state = 2
        else:
            robot_state.lift_state = 0
        # 磨盘辅助升降（若传了 lift2，作为 grind_lift 开关）
        if "lift2" in params and int(params.get("lift2") or 0) != 0:
            robot_state.aux_grind_lift = int(params.get("lift2")) > 0
    elif t == 3:  # 洒水
        en = bool(params.get("enable", False))
        robot_state.aux_water = en
        # 发布到 ROS 话题（真实模式）：与 REST /aux/control、MQTT grind_aux 同一话题
        try:
            from sbkit.ros import ros_bridge
            ros_bridge.publish_topic(AUX_DEVICE_TOPICS["water"], "std_msgs/Bool", {"data": en})
        except Exception:
            pass
    elif t == 4:  # 磨盘 VFD
        cmd = str(params.get("cmd") or "stop").strip()
        spd = float(params.get("speed") or 0)
        freq = float(params.get("freq") or 0)
        # 开关：与 REST /vfd/cmd、MQTT grind_vfd 同一实现；清扫记录联动（emit_vfd_cmd →
        # sweep_record.on_vfd_cmd）也在那里面，不再直接调 _sr.on_vfd_cmd
        publish_vfd_switch(cmd)
        if cmd == "fwd":
            if spd > 0:
                # 与 REST /vfd/speed 同一实现：落 robot_state 目标转速 + 发 /vfd/run_speed
                publish_vfd_speed(spd)
            if freq > 0:
                robot_state.set_vfd_freq(freq)
    elif t == 5:  # 灯光（/grinder/light Int16 前照灯）
        en = bool(params.get("enable", False))
        robot_state.aux_light = en
        try:
            from sbkit.ros import ros_bridge
            ros_bridge.publish_topic(TOPIC_GRINDER_LIGHT, "std_msgs/Int16",
                                     {"data": 1 if en else 0})
        except Exception:
            pass
    elif t == 6:  # 风机
        en = bool(params.get("enable", False))
        robot_state.aux_fan = en
        try:
            from sbkit.ros import ros_bridge
            ros_bridge.publish_topic(AUX_DEVICE_TOPICS["fan"], "std_msgs/Bool", {"data": en})
        except Exception:
            pass
    else:
        _log_task(f"  ? 未知 action_type={t} 已跳过", level="WARN")


# =============================================================
# tick：每秒调用，推进进度
# =============================================================
def tick():
    """1s 心跳：累加时长/里程、导航到达检测、等待动作计时"""
    if _runtime["task_id"] is None:
        return
    try:
        # 1. 累加
        _runtime["tick_duration"] += 1.0
        dm = _distance_moved()
        if dm > 0.001:
            _runtime["mileage"] += dm
        # 写 DB（降低频：每 10s 写一次；最后结束会再写）
        if int(_runtime["tick_duration"]) % 10 == 0 and _runtime["work_id"]:
            work = db().find_by_id(TaskWorkEntity, _runtime["work_id"])
            if work:
                work.duration_sec = round(_runtime["tick_duration"], 1)
                work.mileage_m = round(_runtime["mileage"], 2)
                db().update(work)
        # 2. 任务若处于 paused，跳过
        task = db().find_by_id(TaskEntity, _runtime["task_id"])
        if not task or task.status != TASK_STATUS_RUNNING:
            return
        # 3. 当前途经点状态分支
        idx = _runtime["item_index"]
        if idx < 0 or idx >= len(_runtime["items"]):
            return
        item = _runtime["items"][idx]
        if item.status == TASK_ITEM_STATUS_RUNNING:
            # 导航中：检查到达
            stage = str(getattr(robot_state, "nav_stage", "idle") or "idle")
            sim_arrive_ts = _runtime.get("_sim_arrive_ts", 0.0)
            arrived = False
            if stage == "succeeded":
                arrived = True
            elif sim_arrive_ts and time.time() >= float(sim_arrive_ts):
                arrived = True
            if arrived:
                _runtime["_sim_arrive_ts"] = 0.0
                _on_arrive_current_item()
            elif stage == "failed":
                _log_task(f"✗ 途经点 {item.order_index} 导航失败", level="ERROR", log_type=3, task_item_id=item.id)
                _finish_runtime(TASK_STATUS_FAILED, f"途经点{item.order_index}导航失败")
        elif item.status == TASK_ITEM_STATUS_ACTION:
            # 动作执行中：如果在等待，到时间后再推进下一个动作
            if _runtime["action_wait_until"] > 0 and time.time() >= _runtime["action_wait_until"]:
                _runtime["action_wait_until"] = 0.0
                _run_next_action()
            elif _runtime["action_wait_until"] == 0.0:
                _run_next_action()
        # wait_step / done 等其他状态由外部接口驱动
    except Exception as e:
        log("task_manager", "TICK_ERR", str(e))


# =============================================================
# 收尾
# =============================================================
def _finish_runtime(final_status: str, reason: str):
    """正常/异常结束：写 DB + 清内存 + 取消导航"""
    global _runtime
    task_id = _runtime["task_id"] or 0
    work_id = _runtime["work_id"] or 0
    # 1. 取消导航
    stage = str(getattr(robot_state, "nav_stage", "idle") or "idle")
    if stage in ("moving", "rotating", "running"):
        try:
            robot_state.nav_stage = "canceled"
        except Exception:
            pass
        try:
            from sbkit.ros import ros_bridge
            # 2026-09-10 修正: 旧版发 /nav/cancel 话题 —— 全仓无任何订阅者, 真机取消了任务
            # 机器人仍会继续跑向旧目标。改走 Action cancel（与手动导航停止同一通路）
            invoke("cancel_navigation")
        except Exception:
            pass
    # 2. Task
    err_msg = reason if final_status in (TASK_STATUS_FAILED, TASK_STATUS_CANCELED) else ""
    if task_id:
        _set_task_status(task_id, final_status, err_msg)
        if final_status == TASK_STATUS_COMPLETED:
            # 任务级结束时刻: 原实现先取 `getattr(task, "end_time", "") or now` 再判
            # `if not _last_end` —— 该值恒非空(兜底就是 now) ⟹ 这段永不执行,
            # task.end_time 一直是空。改为直接落库。
            task = db().find_by_id(TaskEntity, task_id)
            if task:
                try:
                    task.end_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
                    db().update(task)
                except Exception:
                    pass
    # 3. Work
    if work_id:
        work = db().find_by_id(TaskWorkEntity, work_id)
        if work:
            work.end_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            work.duration_sec = round(_runtime["tick_duration"], 1)
            work.mileage_m = round(_runtime["mileage"], 2)
            work.status = final_status
            if final_status in (TASK_STATUS_FAILED, TASK_STATUS_CANCELED):
                work.fail_reason = reason[:255]
            db().update(work)
    # 4. 日志
    level = "INFO" if final_status == TASK_STATUS_COMPLETED else "ERROR" if final_status == TASK_STATUS_FAILED else "WARN"
    _log_task(f"任务结束 status={final_status} 原因={reason} 时长={round(_runtime['tick_duration'],1)}s 里程={round(_runtime['mileage'],2)}m",
              level=level, log_type=4 if final_status == TASK_STATUS_COMPLETED else 3)
    # 5. 清内存
    _runtime = {
        "task_id": None, "work_id": None, "run_number": 0,
        "item_index": 0, "items": [],
        "actions": [], "action_index": 0, "action_wait_until": 0.0,
        "tick_duration": 0.0, "start_odom_x": 0.0, "start_odom_y": 0.0,
        "mileage": 0.0, "last_odom_x": 0.0, "last_odom_y": 0.0,
        "_sim_arrive_ts": 0.0,
    }


# =============================================================
# 跳步（由 /select-waypoint 接口调用）
# =============================================================
def _jump_to_item(task_id: int, item_id: int) -> Tuple[bool, str]:
    """跳转到指定途经点（要求任务处于 running/paused）"""
    if _runtime["task_id"] != task_id:
        return False, "任务不在执行中"
    idx = None
    for i, it in enumerate(_runtime["items"]):
        if int(getattr(it, "id", 0) or 0) == int(item_id):
            idx = i
            break
    if idx is None:
        return False, "途经点不在当前任务中"
    _runtime["item_index"] = idx - 1  # 因为 _advance_to_next_item 会先 +1
    # 取消当前导航
    stage = str(getattr(robot_state, "nav_stage", "idle") or "idle")
    if stage in ("moving", "rotating", "running"):
        try:
            robot_state.nav_stage = "canceled"
        except Exception:
            pass
        try:
            from sbkit.ros import ros_bridge
            # 2026-09-10 修正: 旧版发 /nav/cancel 话题 —— 全仓无任何订阅者, 真机取消了任务
            # 机器人仍会继续跑向旧目标。改走 Action cancel（与手动导航停止同一通路）
            invoke("cancel_navigation")
        except Exception:
            pass
    task = db().find_by_id(TaskEntity, task_id)
    if not task or task.status == TASK_STATUS_PAUSED:
        _set_task_status(task_id, TASK_STATUS_RUNNING)
    _advance_to_next_item(first=False)
    return True, "已跳转到指定途经点"


# =============================================================
# 查询 / 序列化（供路由层直接使用）
# =============================================================
def task_to_summary(t) -> dict:
    if not t:
        return {}
    return {
        "id": t.id,
        "task_name": t.task_name or "",
        "task_type": int(t.task_type or 0),
        "priority": int(t.priority or 0),
        "status": t.status or TASK_STATUS_PENDING,
        "map_name": t.map_name or "",
        "run_count": int(t.run_count or 0),
        "start_time": getattr(t, "start_time", "") or "",
        "end_time": getattr(t, "end_time", "") or "",
        "create_time": getattr(t, "create_time", "") or "",
    }


def task_to_detail(t) -> dict:
    d = task_to_summary(t)
    try:
        d["cron_expr"] = json_value(getattr(t, "cron_expr", None), None)
    except Exception:
        d["cron_expr"] = None
    try:
        d["params"] = json_object(getattr(t, "params", None))
    except Exception:
        d["params"] = {}
    d["error_msg"] = getattr(t, "error_msg", "") or ""
    # 途经点
    items = _load_items_sorted(int(t.id))
    d["waypoints"] = [task_item_to_dict(it, with_actions=True, task_id=int(t.id)) for it in items]
    d["waypoint_count"] = len(items)
    return d


def task_item_to_dict(it, with_actions: bool = False, task_id: Optional[int] = None) -> dict:
    if not it:
        return {}
    d = {
        "id": it.id,
        "task_id": it.task_id,
        "name": it.name or "",
        "point_name": it.point_name or "",
        "order_index": int(it.order_index or 0),
        "x": round(float(it.x or 0.0), 4),
        "y": round(float(it.y or 0.0), 4),
        "theta": round(float(it.theta or 0.0), 4),
        "speed": round(float(it.speed or 0.0), 2),
        "is_step_auto": int(getattr(it, "is_step_auto", 1) or 1),
        "is_dynamic": int(getattr(it, "is_dynamic", 0) or 0),
        "priority": int(it.priority or 0),
        "status": it.status or TASK_ITEM_STATUS_PENDING,
    }
    if with_actions:
        tid = int(task_id or it.task_id or 0)
        acts = _load_actions_sorted(tid, int(it.id))
        d["actions"] = [task_action_to_dict(a) for a in acts]
    return d


def task_action_to_dict(a) -> dict:
    if not a:
        return {}
    try:
        params = json_object(a.action_params)
    except Exception:
        params = {}
    return {
        "id": a.id,
        "task_id": a.task_id,
        "task_item_id": a.task_item_id,
        "action_type": int(a.action_type or 0),
        "action_params": params,
        "order_index": int(a.order_index or 0),
        "status": a.status or TASK_ITEM_STATUS_PENDING,
    }


def work_to_dict(w) -> dict:
    if not w:
        return {}
    return {
        "id": w.id,
        "task_id": w.task_id,
        "run_number": int(w.run_number or 0),
        "start_time": w.start_time or "",
        "end_time": w.end_time or "",
        "duration_sec": round(float(w.duration_sec or 0.0), 1),
        "mileage_m": round(float(w.mileage_m or 0.0), 2),
        "waypoint_count": int(w.waypoint_count or 0),
        "status": w.status or "",
        "executor": w.executor or "",
        "fail_reason": w.fail_reason or "",
    }


def log_to_dict(l) -> dict:
    if not l:
        return {}
    return {
        "id": l.id,
        "task_id": l.task_id,
        "task_work_id": l.task_work_id,
        "task_item_id": l.task_item_id,
        "task_item_action_id": l.task_item_action_id,
        "run_number": int(l.run_number or 0),
        "log_type": int(l.log_type or 0),
        "level": l.level or "INFO",
        "message": l.message or "",
        "create_time": getattr(l, "create_time", "") or "",
    }


# =============================================================
# CRUD 帮助函数（路由层调用，保持简洁）
# =============================================================
def list_tasks(status: str = "", keyword: str = "", page: int = 1, page_size: int = 20) -> Tuple[List, int]:
    """任务列表分页
    Returns: (rows, total)
    """
    try:
        rows = db().find_all(TaskEntity, limit=5000) or []
    except Exception as e:
        log("task_manager", "LIST_ERR", str(e))
        return [], 0
    if status:
        rows = [r for r in rows if (r.status or "") == status]
    if keyword:
        kw = str(keyword).strip().lower()
        rows = [r for r in rows if kw in (r.task_name or "").lower()]
    rows.sort(key=lambda r: (int(r.id or 0)), reverse=True)
    total = len(rows)
    start = max(0, (page - 1) * page_size)
    return rows[start:start + page_size], total


def get_task_detail(task_id: int) -> Optional[dict]:
    t = db().find_by_id(TaskEntity, task_id)
    return task_to_detail(t) if t else None


# =============================================================
# 引用域（协议 04 § slam/delete_map · map_point/delete 的 references / refs）
# =============================================================
def references(map_name: str, point_name: str = "") -> list:
    """谁引用了该地图 / 该图内的某个标点 → [{"domain","id","name"}]，domain 恒为 "task"

    本机型唯一落库的引用域是**作业任务**：`TaskEntity.map_name` 指向地图、
    `TaskItemEntity.point_name` 指向标点名（同一张图内唯一）。`point_name` 为空串时
    查地图级引用（`delete_map` 据此判「被作业引用不可删」→ 4204），否则查标点级引用
    （`map_point/delete` 的 `references` / `refs` 回报）。

    由 app 启动时经 `p04_map_ledger.set_reference_provider` 注册给 MQTT 侧调用
    （sbRosMqtt 不 import app.*，同 grinder_hw.set_on_vfd_cmd_callback 的分工）。
    """
    if not map_name:
        return []
    try:
        tasks = db().find_by(TaskEntity, map_name=map_name)
        if not tasks:
            return []
        if not point_name:
            return [{"domain": "task", "id": str(t.id), "name": t.task_name or ""}
                    for t in tasks]
        by_id = {int(t.id): t for t in tasks}
        items = db().find_by(TaskItemEntity, point_name=point_name)
    except Exception as e:
        log("task_manager", "REF_ERR", str(e))
        return []

    refs, seen = [], set()
    for it in items:
        tid = int(it.task_id or 0)
        task = by_id.get(tid)
        if task is None or tid in seen:
            continue
        seen.add(tid)
        refs.append({"domain": "task", "id": str(tid), "name": task.task_name or ""})
    return refs


def create_task(data: dict) -> Tuple[bool, str, int]:
    """创建任务（含途经点与动作，事务式：主失败回滚子表）"""
    created_ids: List[Tuple[str, int]] = []
    try:
        task = TaskEntity()
        task.task_name = str(data.get("task_name") or "").strip()[:128]
        if not task.task_name:
            return False, "任务名称不能为空", 0
        task.task_type = int(data.get("task_type") or 1)
        task.priority = int(data.get("priority") or 0)
        task.status = TASK_STATUS_PENDING
        task.run_count = 0
        task.map_name = str(data.get("map_name") or "")[:64]
        params = data.get("params") or {}
        task.params = json.dumps(params, ensure_ascii=False)
        cron = data.get("cron_expr")
        task.cron_expr = json.dumps(cron, ensure_ascii=False) if cron is not None else ""
        db().insert(task)
        task_id = int(task.id)
        created_ids.append(("task", task_id))
        # 途经点
        waypoints = data.get("waypoints") or []
        for i, wp in enumerate(waypoints):
            item = TaskItemEntity()
            item.task_id = task_id
            item.name = str(wp.get("name") or f"途经点{i+1}")[:64]
            item.point_name = str(wp.get("point_name") or item.name)[:64]
            item.order_index = int(wp.get("order_index") or (i + 1))
            item.x = float(wp.get("x") or 0.0)
            item.y = float(wp.get("y") or 0.0)
            item.theta = float(wp.get("theta") or 0.0)
            item.speed = float(wp.get("speed") or 0.0)
            item.is_step_auto = int(wp.get("is_step_auto", 1) or 1)
            item.is_dynamic = int(wp.get("is_dynamic", 0) or 0)
            item.priority = int(wp.get("priority") or 0)
            item.status = TASK_ITEM_STATUS_PENDING
            db().insert(item)
            item_id = int(item.id)
            created_ids.append(("item", item_id))
            # 动作
            for j, act in enumerate(wp.get("actions") or []):
                ent = TaskItemActionEntity()
                ent.task_id = task_id
                ent.task_item_id = item_id
                ent.action_type = int(act.get("action_type") or 0)
                ent.action_params = json.dumps(act.get("action_params") or {}, ensure_ascii=False)
                ent.order_index = int(act.get("order_index") or (j + 1))
                ent.status = TASK_ITEM_STATUS_PENDING
                db().insert(ent)
                created_ids.append(("action", int(ent.id)))
        return True, "创建成功", task_id
    except Exception as e:
        # 回滚：依次删除已创建
        for kind, rid in reversed(created_ids):
            try:
                if kind == "action":
                    db().delete_by_id(TaskItemActionEntity, rid)
                elif kind == "item":
                    db().delete_by_id(TaskItemEntity, rid)
                else:
                    db().delete_by_id(TaskEntity, rid)
            except Exception:
                pass
        log("task_manager", "CREATE_ERR", str(e))
        return False, f"创建失败：{e}", 0


def update_task(task_id: int, data: dict) -> Tuple[bool, str]:
    """更新任务（仅 pending / canceled / failed 允许修改）"""
    task = db().find_by_id(TaskEntity, task_id)
    if not task:
        return False, "任务不存在"
    if task.status in (TASK_STATUS_RUNNING, TASK_STATUS_PAUSED):
        return False, "任务运行中，无法修改"
    changed = False
    if "task_name" in data:
        task.task_name = str(data["task_name"]).strip()[:128]
        changed = True
    if "task_type" in data:
        task.task_type = int(data["task_type"])
        changed = True
    if "priority" in data:
        task.priority = int(data["priority"])
        changed = True
    if "map_name" in data:
        task.map_name = str(data["map_name"])[:64]
        changed = True
    if "params" in data:
        task.params = json.dumps(data["params"], ensure_ascii=False)
        changed = True
    if "cron_expr" in data:
        task.cron_expr = json.dumps(data["cron_expr"], ensure_ascii=False) if data["cron_expr"] is not None else ""
        changed = True
    if changed:
        db().update(task)
    # 途经点整体替换（若传了 waypoints）
    if "waypoints" in data:
        # 删旧
        old_items = db().find_by(TaskItemEntity, task_id=task_id) or []
        for it in old_items:
            olds = db().find_by(TaskItemActionEntity, task_id=task_id, task_item_id=it.id) or []
            for a in olds:
                db().delete(a)
            db().delete(it)
        # 插新（与 create 相同逻辑）
        for i, wp in enumerate(data["waypoints"] or []):
            item = TaskItemEntity()
            item.task_id = task_id
            item.name = str(wp.get("name") or f"途经点{i+1}")[:64]
            item.point_name = str(wp.get("point_name") or item.name)[:64]
            item.order_index = int(wp.get("order_index") or (i + 1))
            item.x = float(wp.get("x") or 0.0)
            item.y = float(wp.get("y") or 0.0)
            item.theta = float(wp.get("theta") or 0.0)
            item.speed = float(wp.get("speed") or 0.0)
            item.is_step_auto = int(wp.get("is_step_auto", 1) or 1)
            item.is_dynamic = int(wp.get("is_dynamic", 0) or 0)
            item.priority = int(wp.get("priority") or 0)
            item.status = TASK_ITEM_STATUS_PENDING
            db().insert(item)
            for j, act in enumerate(wp.get("actions") or []):
                ent = TaskItemActionEntity()
                ent.task_id = task_id
                ent.task_item_id = int(item.id)
                ent.action_type = int(act.get("action_type") or 0)
                ent.action_params = json.dumps(act.get("action_params") or {}, ensure_ascii=False)
                ent.order_index = int(act.get("order_index") or (j + 1))
                ent.status = TASK_ITEM_STATUS_PENDING
                db().insert(ent)
    return True, "更新成功"


def delete_task(task_id: int) -> Tuple[bool, str]:
    if _runtime["task_id"] == task_id:
        return False, "任务执行中，请先结束"
    task = db().find_by_id(TaskEntity, task_id)
    if not task:
        return False, "任务不存在"
    items = db().find_by(TaskItemEntity, task_id=task_id) or []
    for it in items:
        acts = db().find_by(TaskItemActionEntity, task_id=task_id, task_item_id=it.id) or []
        for a in acts:
            db().delete(a)
        db().delete(it)
    # logs / works / plans 也清理（可选保留，此处一并删保持整洁）
    for l in (db().find_by(TaskLogEntity, task_id=task_id) or []):
        db().delete(l)
    for w in (db().find_by(TaskWorkEntity, task_id=task_id) or []):
        db().delete(w)
    for p in (db().find_by(TaskPlanEntity, task_id=task_id) or []):
        db().delete(p)
    db().delete(task)
    return True, "删除成功"


def list_works(task_id: Optional[int] = None, limit: int = 100) -> List:
    try:
        if task_id:
            rows = db().find_by(TaskWorkEntity, task_id=task_id, limit=limit) or []
        else:
            rows = db().find_all(TaskWorkEntity, limit=limit) or []
        rows.sort(key=lambda r: int(r.id or 0), reverse=True)
        return rows
    except Exception as e:
        log("task_manager", "WORKS_ERR", str(e))
        return []


def list_logs(task_id: Optional[int] = None, work_id: Optional[int] = None, limit: int = 200) -> List:
    try:
        if work_id:
            rows = db().find_by(TaskLogEntity, task_work_id=work_id, limit=limit) or []
        elif task_id:
            rows = db().find_by(TaskLogEntity, task_id=task_id, limit=limit) or []
        else:
            rows = db().find_all(TaskLogEntity, limit=limit) or []
        rows.sort(key=lambda r: int(r.id or 0), reverse=True)
        return rows
    except Exception as e:
        log("task_manager", "LOGS_ERR", str(e))
        return []


def duplicate_task(task_id: int, new_name: str = "") -> Tuple[bool, str, int]:
    """复制任务（含途经点+动作，新名默认 原名_副本）"""
    src = db().find_by_id(TaskEntity, task_id)
    if not src:
        return False, "源任务不存在", 0
    name = (new_name or "").strip() or f"{src.task_name or '任务'}_副本"
    data = task_to_detail(src)
    data["task_name"] = name[:128]
    data.pop("id", None)
    for wp in data.get("waypoints") or []:
        wp.pop("id", None)
        wp.pop("status", None)
        for a in wp.get("actions") or []:
            a.pop("id", None)
            a.pop("status", None)
    return create_task(data)
