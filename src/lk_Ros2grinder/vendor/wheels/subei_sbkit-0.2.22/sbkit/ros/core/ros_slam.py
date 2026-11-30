import datetime
import json
import math
import os
import shutil
import threading
import time
from typing import Optional

import yaml as _yaml

from ..config import MAP_SAVE_DIR
from ..state.robot_state import robot_state, RobotMode
from .slam_pose import ResolvedPose, resolve_end_pose, resolve_start_pose
from ...common import log
from ...common import ok_result, err_result
from ..actions.action_base import ActionClientBase
from ..actions.action_slam import (
    send_command as send_slam_command,
    send_save_map_goal, wait_goal_result,
    _SAVE_RESULT_TIMEOUT,
    CMD_START_MAPPING, CMD_STOP_MAPPING,
)


# ── 后台异步保存状态（问题 2: 保存不再阻塞 Web 请求线程）──
# active: 保存任务进行中（防并发重复下发 goal）; switch_loc: 保存完成后自动切图
# result: 最近一次保存任务结果 {"ok": bool, "map_name": str, "error": str}，None=尚无任务
_SAVE_LOCK = threading.Lock()
_save_task = {"active": False, "switch_loc": False, "result": None}


# ── SLAM 建图进程等待 ──

def wait_for_slam_server(timeout_sec: float = 10.0) -> bool:
    """等待建图进程启动完成（subprocess 方式，无 Action Server）

    按主控资料（master_panel.py）建图方式为启动子进程，
    这里轮询 is_mapping_alive() 判断建图进程是否已存活。
    """
    from ..actions.action_slam import is_mapping_alive
    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        if is_mapping_alive():
            return True
        time.sleep(0.5)
    return False


# ── 建图状态 ──

def get_slam_status():
    """获取建图状态"""
    try:
        server_online = _check_server_online()
        return {
            "available": server_online,
            "is_mapping": robot_state.is_mapping,
            "server_online": server_online,
            "map_save_path": robot_state.map_save_path or MAP_SAVE_DIR,
        }
    except Exception as e:
        log("slam", "STATUS", f"获取状态异常: {e}")
        return {
            "available": False,
            "is_mapping": False,
            "server_online": False,
            "map_save_path": MAP_SAVE_DIR,
        }


def _check_server_online() -> bool:
    """检查建图进程是否存活（subprocess 方式，替代原 /map_cmd_group Action Server 检查）"""
    try:
        from ..actions.action_slam import is_mapping_alive
        return is_mapping_alive()
    except Exception:
        log.warn("检查建图进程状态异常", module="slam")
    return False


def _cleanup_auto_map_files():
    """清理建图进程残留的 auto_map.pgm / auto_map.yaml，避免下一次建图读到旧数据"""
    for fname in ("auto_map.pgm", "auto_map.yaml"):
        fpath = os.path.join(MAP_SAVE_DIR, fname)
        try:
            if os.path.isfile(fpath):
                os.remove(fpath)
                log("slam", "INIT", f"已删除残留文件: {fpath}")
        except OSError as e:
            log("slam", "INIT", f"删除 {fpath} 失败: {e}")


def start_slam():
    if robot_state.is_mapping:
        log("slam", "START", "建图已在运行中，忽略重复启动")
        return err_result("建图已在运行中")

    if robot_state.robot_mode != RobotMode.IDLE:
        return err_result("当前非空闲状态，请先结束当前操作再建图")

    # Reject broken LiDAR/IMU streams before FAST-LIO consumes them. Bad stamps
    # or dropped frames otherwise surface only as wall ghosting, stretched
    # trajectories and holes in the generated 2D map, which cannot be repaired
    # after saving.
    try:
        from .ros_twist import twist_publisher
        if twist_publisher is None:
            return err_result("建图前检查失败: ROS 节点未初始化")
        sensor_report = twist_publisher.check_mapping_sensors(duration_s=2.5)
        log(
            "slam",
            "PREFLIGHT",
            "LiDAR={lidar} IMU={imu} skew={skew}".format(
                lidar=sensor_report["lidar"],
                imu=sensor_report["imu"],
                skew=sensor_report.get("source_skew_s"),
            ),
        )
        if not sensor_report.get("ok"):
            return err_result(
                f"建图前传感器检查未通过: {sensor_report.get('reason', '未知')}"
            )
    except Exception as exc:
        log("slam", "PREFLIGHT_FAIL", f"建图前传感器检查异常: {exc}")
        return err_result(f"建图前传感器检查异常: {exc}")

    # 清理上一次建图进程残留的 auto_map 文件，避免读到旧数据
    _cleanup_auto_map_files()

    # 重置 /map 新鲜度基线：防上一会话旧帧被看门狗误判为"建图已死"
    try:
        from . import gridmap
        gridmap.reset_baseline()
    except Exception:
        pass

    log("slam", "START", "开始建图流程...", sep=True)
    log("slam", "START", "发送 start_mapping (0x1301)...")
    result = send_slam_command(CMD_START_MAPPING, timeout_sec=15.0)

    if result.get("status") == "success":
        robot_state.set_mode(RobotMode.MAPPING)
        robot_state.slam_start_x = robot_state.map_x
        robot_state.slam_start_y = robot_state.map_y
        robot_state.slam_start_yaw = robot_state.map_yaw
        log(
            "slam",
            "START",
            f"建图起点已记录: ({robot_state.slam_start_x:.3f}, "
            f"{robot_state.slam_start_y:.3f}, {robot_state.slam_start_yaw:.3f})",
        )
        log("slam", "START", f"建图启动成功: {result.get('result', 'ok')}")
        return ok_result("建图已启动")
    elif "rejected" in str(result.get("message", "")).lower():
        robot_state.set_mode(RobotMode.MAPPING)
        robot_state.slam_start_x = robot_state.map_x
        robot_state.slam_start_y = robot_state.map_y
        robot_state.slam_start_yaw = robot_state.map_yaw
        log("slam", "START", "Goal rejected，server 端已在建图中，同步 client 状态为建图中")
        return ok_result("建图已在运行中（状态已同步）")
    else:
        log("slam", "START", f"建图启动失败: {result.get('message', '未知错误')}")
        return err_result(result.get("message", "建图启动失败"))


def stop_slam():
    """停止建图并保存地图，回到 IDLE 模式（保存后台异步执行）

    问题 2 修复: 原实现同步等 60s 保存 result 才回 IDLE, 超出 App 读超时(30s)。
    现保存指令下发后立即回 IDLE 返回"已下发"; 地图保存完成后后台自动切图。
    """
    log("slam", "STOP", "停止建图（自动保存地图）...", sep=True)
    if not robot_state.is_mapping:
        # 幂等: 已非建图状态, 仅确保 IDLE
        robot_state.set_mode(RobotMode.IDLE)
        return ok_result(message="建图已停止")

    save_result = save_map(switch_loc=True)
    if save_result.get("status") == "success":
        robot_state.set_mode(RobotMode.IDLE)
        return ok_result({"save_result": save_result}, message="建图已停止，地图后台保存中")

    # 已有保存任务进行中: 复用该任务（已标记完成后切图）, 同样视为已下发
    if save_result.get("message") == "已有保存任务进行中，请稍候重试":
        robot_state.set_mode(RobotMode.IDLE)
        return ok_result({"save_result": save_result}, message="建图已停止，地图后台保存中")

    # 下发失败（服务不可用等）→ 保持建图状态，让用户可重试
    err_msg = save_result.get("message", "停止建图失败")
    log("slam", "STOP", f"停止建图失败（保存未下发），保持建图状态: {err_msg}")
    return err_result(err_msg)


def stop_slam_without_save():
    """停止建图（不保存地图），回到 IDLE 模式

    用于开始建图前重置状态：发送 0x1303 指令，is_save=0。
    """
    log("slam", "STOP", "停止建图（不保存地图）...", sep=True)
    result = send_slam_command(CMD_STOP_MAPPING, timeout_sec=5.0)
    log("slam", "STOP", f"stop_mapping（不保存）响应: {result}")
    # 无论指令返回成功或失败，都切回 IDLE 模式（重置状态用）
    robot_state.set_mode(RobotMode.IDLE)
    if result.get("status") == "success":
        return ok_result(message="建图已停止（不保存）")
    # 指令失败也不阻塞后续 start_slam，仅记录日志
    log("slam", "STOP", f"停止建图（不保存）指令异常: {result.get('message', '未知错误')}")
    return ok_result(message="建图已停止（不保存）")


def save_map(map_name: str = None, switch_loc: bool = False):
    """保存地图（后台异步）— 同步段仅"生成名称 + 下发 goal"（≤5s），立即返回"已下发"

    问题 2 修复: 原实现同步等 60s 保存 result, 超出 App 读超时(30s) 导致前端重试双写。
    现拆两段: 下发后立即返回 map_name；"等 result + 后处理 + 缓存 + 切图/选中"由后台线程完成。
    保存成功后自动把该地图设为当前选中地图（时机见 _save_worker：须等文件与缓存就绪）。

    Args:
        map_name: 显式保存名（同名覆盖）; None 自动命名（秒级 + 冲突加序号）
        switch_loc: 保存完成后自动发送 CMD_LOC_SWITCH 切到新图（仅 /slam/stop(save=True) 使用）
    """
    global _save_task
    # 与 list_maps() 保持一致的地图目录，避免缓存写入/读取路径分裂
    map_path = robot_state.map_save_path or MAP_SAVE_DIR
    if map_name:
        # 显式指定名称: 按用户意图保存（同名覆盖）
        ts_name = map_name
    else:
        # 自动命名: 秒级 + 冲突加序号, 防同分钟/同秒重复保存覆盖丢数据
        ts_name = datetime.datetime.now().strftime('map_%y%m%d%H%M%S')
        if os.path.exists(os.path.join(map_path, ts_name)):
            i = 1
            while os.path.exists(os.path.join(map_path, f"{ts_name}_{i}")):
                i += 1
            ts_name = f"{ts_name}_{i}"
    ts_dir = os.path.join(map_path, ts_name)
    try:
        os.makedirs(ts_dir, exist_ok=True)
        os.chmod(ts_dir, 0o2777)
    except OSError:
        pass

    with _SAVE_LOCK:
        if _save_task["active"]:
            if switch_loc:
                # /slam/stop 撞上进行中的手动保存: 复用该保存任务, 完成后自动切图
                _save_task["switch_loc"] = True
                log("slam", "SAVE", "已有保存任务进行中，复用并标记完成后切图")
            return err_result("已有保存任务进行中，请稍候重试")
        _save_task["active"] = True
        _save_task["switch_loc"] = switch_loc
        _save_task["result"] = None

    log("slam", "SAVE", f"发送 save_map (0x1302), name={ts_name}, dir={ts_dir}...", sep=True)
    try:
        gh, err = send_save_map_goal(ts_name, map_path, timeout_sec=5.0)
    except Exception as e:
        gh, err = None, f"发送保存目标异常: {e}"
    if err:
        with _SAVE_LOCK:
            _save_task["active"] = False
        log("slam", "SAVE", f"save_map 下发失败: {err}")
        return err_result(err)

    threading.Thread(target=_save_worker, args=(gh, ts_name, ts_dir, map_path), daemon=True).start()
    log("slam", "SAVE", f"save_map 已下发 (0x1302)，后台保存中: {ts_name}")
    return ok_result({"map_name": ts_name, "map_dir": ts_dir}, message="地图保存指令已下发，后台保存中")


def _save_worker(gh, ts_name: str, ts_dir: str, map_path: str):
    """后台保存线程：等 save goal result → 后处理 → 缓存 → 完成后切图

    由 save_map() 下发 goal 成功后启动, 不阻塞 Web 请求线程。
    gh 为 None 表示模拟模式（无 action goal, 直接完成后处理）。
    结束前把结果写入 _save_task["result"]，供 get_save_status() 轮询查询。
    """
    global _save_task
    succeeded = False
    error_msg = ""
    try:
        if gh is None:
            # 模拟模式: 跳过 action result 等待
            log("slam", "SAVE", f"地图保存 (模拟): {ts_name}")
            succeeded = True
        else:
            from action_msgs.msg import GoalStatus
            result, rerr = wait_goal_result(gh, _SAVE_RESULT_TIMEOUT)
            if result is None:
                error_msg = rerr or "保存结果等待超时"
                log("slam", "SAVE", f"保存结果等待超时: {error_msg}，地图文件以后台 save_map 节点输出为准")
            elif result.status == GoalStatus.STATUS_SUCCEEDED:
                payload = ActionClientBase.result_payload(result)
                if payload.get("status") == "success":
                    log("slam", "SAVE", f"地图保存完成: {payload.get('message', ts_name)}")
                    succeeded = True
                else:
                    error_msg = payload.get('message', '未知错误')
                    log("slam", "SAVE", f"地图保存失败: {error_msg}")
            else:
                error_msg = f"保存 goal 异常结束 status={result.status}"
                log("slam", "SAVE", error_msg)

        if succeeded:
            _post_process_saved_map(ts_name, ts_dir, map_path)
            # 选中新地图必须等保存完成：过早（下发时）切换会让 App 去加载尚未写完的
            # 地图文件而失败，且地图名之后不再变化、不会重试，新图等于没选中
            robot_state.set_selected_map(ts_name)
            _invalidate_previous_map_region()
            with _SAVE_LOCK:
                do_switch = _save_task["switch_loc"]
            if do_switch:
                _switch_to_saved_map(ts_name, map_path)
    except Exception as e:
        error_msg = f"后台保存线程异常: {e}"
        log("slam", "SAVE", error_msg)
    finally:
        with _SAVE_LOCK:
            _save_task["result"] = {
                "ok": succeeded,
                "map_name": ts_name,
                "error": error_msg,
            }
            _save_task["active"] = False


def get_save_status() -> dict:
    """查询最近一次地图后台保存的状态（/slam/stop(save=True) 后供前端轮询）

    返回字段:
      saving   : 保存任务是否仍在进行
      saved    : 保存任务已结束且成功（地图文件/缓存/切图均完成）
      failed   : 保存任务已结束但失败
      map_name : 本次保存的地图名（无任务时为空）
      error    : 失败原因（无任务时为空）
    """
    with _SAVE_LOCK:
        active = _save_task["active"]
        result = _save_task.get("result")
    if not result:
        return {"saving": active, "saved": False, "failed": False,
                "map_name": "", "error": ""}
    return {
        "saving": active,
        "saved": (not active) and bool(result.get("ok")),
        "failed": (not active) and not bool(result.get("ok")),
        "map_name": result.get("map_name") or "",
        "error": result.get("error") or "",
    }


def add_start_end_points(
    map_name: str,
    map_dir: str,
    start_x: float | None = None,
    start_y: float | None = None,
    start_yaw: float | None = None,
    end_x: float | None = None,
    end_y: float | None = None,
    end_yaw: float | None = None,
) -> None:
    """Upsert automatic START/END points using authoritative SLAM poses.

    For freshly saved maps, ``index.txt`` is the start-pose authority. The
    state snapshot is only a fallback because it may still carry the previous
    map's coordinates immediately after switching maps. The save-time pose is
    used for END only while it lies inside the saved map canvas.
    """
    from ..config import MapPointsFileName, MapPointType

    if start_x is None:
        start_pose = resolve_start_pose(
            map_dir,
            (
                robot_state.slam_start_x,
                robot_state.slam_start_y,
                robot_state.slam_start_yaw,
            ),
        )
        start_x, start_y, start_yaw = start_pose.x, start_pose.y, start_pose.yaw
        log(
            "slam",
            "POST_GEN",
            f"起点来源={start_pose.source}: "
            f"({start_x:.3f}, {start_y:.3f}, {start_yaw:.3f})"
            + (f"; {start_pose.detail}" if start_pose.detail else ""),
        )
    else:
        start_pose = ResolvedPose(
            float(start_x),
            float(start_y or 0.0),
            float(start_yaw or 0.0),
            "explicit",
        )
        start_y = start_pose.y
        start_yaw = start_pose.yaw

    if end_x is None:
        end_pose = resolve_end_pose(
            map_dir,
            (robot_state.map_x, robot_state.map_y, robot_state.map_yaw),
            start_pose,
        )
        end_x, end_y, end_yaw = end_pose.x, end_pose.y, end_pose.yaw
        log(
            "slam",
            "POST_GEN",
            f"终点来源={end_pose.source}: "
            f"({end_x:.3f}, {end_y:.3f}, {end_yaw:.3f})"
            + (f"; {end_pose.detail}" if end_pose.detail else ""),
        )
    else:
        end_y = float(end_y or 0.0)
        end_yaw = float(end_yaw or 0.0)

    point_path = os.path.join(map_dir, MapPointsFileName)
    try:
        with open(point_path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, json.JSONDecodeError):
        data = None
    if not isinstance(data, dict):
        data = {"map_name": map_name, "loc_points": []}
    loc_points = data.get("loc_points")
    if not isinstance(loc_points, list):
        loc_points = []
        data["loc_points"] = loc_points

    loc_points = [
        point
        for point in loc_points
        if point.get("landmark_type") not in (MapPointType.START, MapPointType.END)
    ]
    now = int(time.time())
    start_id = max((int(point.get("id", 0)) for point in loc_points), default=0) + 1

    def point(point_id: int, name: str, x: float, y: float, yaw: float,
              landmark_type: int, description: str) -> dict:
        return {
            "id": point_id,
            "name": name,
            "map_name": map_name,
            "x": round(float(x), 3),
            "y": round(float(y), 3),
            "theta": round(float(yaw), 3),
            "theta_deg": round(math.degrees(float(yaw)), 2),
            "landmark_type": landmark_type,
            "speed": 100,
            "priority": 1,
            "is_enabled": True,
            "params": "",
            "description": description,
            "source": "auto_generated",
            "created_at": now,
            "updated_at": now,
        }

    loc_points.append(
        point(
            start_id,
            "起点",
            start_x,
            start_y,
            start_yaw,
            MapPointType.START,
            "建图起点（自动生成）",
        )
    )
    loc_points.append(
        point(
            start_id + 1,
            "终点",
            end_x,
            end_y,
            end_yaw,
            MapPointType.END,
            "建图终点（自动生成）",
        )
    )
    data["loc_points"] = loc_points
    with open(point_path, "w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2)

    try:
        update_map_cache_counts(map_name, landmark_count=len(loc_points))
    except Exception:
        pass

    log(
        "slam",
        "POST_GEN",
        f"已自动添加起点/终点标点: "
        f"起点({start_x:.3f}, {start_y:.3f}) 终点({end_x:.3f}, {end_y:.3f})",
    )


def _post_process_saved_map(ts_name: str, ts_dir: str, map_path: str):
    """保存成功后的后处理：标点边界、缩略图、地图列表缓存更新（原 save_map 后半段）"""
    try:
        from ..utils.map_post_gen import run_post_gen
        # ⚠️ 保存建图时不自动生成标点/分区（防止"新地图带着模拟点/区"的问题）
        # 仅生成 map_boundary.json，标点/分区留给用户后续通过
        # POST /api/v1/slam/map/auto-gen 接口或手动添加
        run_post_gen(ts_name, ts_dir,
                     num_loc_points=1,
                     generate_points=False,
                     generate_areas=False)
    except Exception as e:
        log("slam", "POST_GEN", f"地图后处理失败: {e}")
    try:
        add_start_end_points(ts_name, ts_dir)
    except Exception as e:
        log("slam", "POST_GEN", f"自动添加起点/终点标点失败: {e}")
    try:
        from .. import generate_thumbnail
        pgm_file = os.path.join(ts_dir, "map.pgm")
        thumb_file = os.path.join(ts_dir, "thumb.png")
        generate_thumbnail(pgm_file, thumb_file)
    except Exception as e:
        log("slam", "THUMB", f"生成缩略图失败: {e}")
    try:
        pgm_file = os.path.join(ts_dir, "map.pgm")
        yaml_file = os.path.join(ts_dir, "map.yaml")
        if os.path.isfile(pgm_file) and os.path.isfile(yaml_file):
            mtime = max(os.path.getmtime(pgm_file), os.path.getmtime(yaml_file))
            meta = _read_map_yaml(yaml_file)
            boundary = _read_map_boundary(ts_dir)
            entry = _build_map_entry(
                name=ts_name, map_dir=ts_dir, pgm=pgm_file, yaml=yaml_file,
                mtime=mtime, meta=meta, boundary=boundary
            )
            _cache_add_map(map_path, entry)
    except Exception as e:
        log("slam", "SAVE", f"更新地图列表缓存失败: {e}")
    # 兜底：重建全量缓存，保证列表与实际目录一致（追加失败/同名覆盖等场景）
    try:
        maps = _scan_all_maps(map_path)
        _write_map_list_cache(map_path, maps)
    except Exception as e:
        log("slam", "SAVE", f"重建地图列表缓存失败: {e}")


def _switch_to_saved_map(ts_name: str, map_path: str):
    """保存完成后切到新图（原 /slam/stop 路由的 loc_switch 移到后台保存完成回调）"""
    try:
        from .. import send_loc_command, CMD_LOC_SWITCH
        send_loc_command(CMD_LOC_SWITCH, map_name=ts_name, map_path=map_path)
        log("slam", "SAVE", f"已切换到地图 {ts_name}")
    except Exception as e:
        log("slam", "SAVE", f"切换地图失败: {e}")


def _invalidate_previous_map_region():
    """选中新图后作废旧图遗留的规划路径 / 作业区域（坐标属于上一张地图）

    与 WebSocket select_map 的处理保持一致（0x1509 清段 + 清空 robot_state 的
    full_path_pts/region_polygon）：保存新图会自动选中新图，若不作废，车机侧旧图的
    full_path_pts 仍会被当作"当前路径"继续经 WS 推送，App 便会在新地图上画出上一张
    地图的路径线（新建地图成功后看到旧路径的根因）。

    尽力而为：0x1509 失败只记日志；robot_state 一律清空 —— 旧图坐标随切图已失效，
    继续下发给任何客户端都是错的。
    """
    try:
        from .. import send_region_command, CMD_REGION_ABORT
        reset = send_region_command(CMD_REGION_ABORT)
        if reset.get("status") != "success":
            log("slam", "SAVE_REGION_RESET_FAIL",
                f"region_abort 未成功: {reset.get('message', '')}")
    except Exception as e:
        log("slam", "SAVE_REGION_RESET_FAIL", f"region_abort 异常: {e}")
    # set_region_polygon([]) 同时把 full_path_pts 清空、full_path_variant 置 -1，
    # 模拟/缓存侧不会再把旧图路径当作"当前方案"的路径复用
    robot_state.set_region_polygon([])
    robot_state.region_stats = None
    # 旧图现场已作废（0x1509 同时清掉车机侧断点），开机弹框的待确认标记一并消费
    robot_state.clear_resume_pending()


MAP_LIST_CACHE_FILE = "map_list.json"
MAP_LIST_CACHE_VERSION = 3


def list_maps():
    """列出已有地图，从 map_list.json 读取；文件不存在/版本过时/缓存为空则扫描重建。

    缓存为空也必须重扫：`_cache_remove_map` / `_cache_update_map` 曾在缓存文件被删后
    把空表写回（见 `_load_maps_or_scan` 注释）。若此处原样返回，列表就被永久遮蔽。
    """
    map_path = robot_state.map_save_path or MAP_SAVE_DIR
    cache_path = os.path.join(map_path, MAP_LIST_CACHE_FILE)

    if os.path.isfile(cache_path):
        try:
            with open(cache_path, 'r', encoding='utf-8') as f:
                cache = json.load(f) or {}
            if cache.get("version") == MAP_LIST_CACHE_VERSION:
                maps = cache.get("maps") or []
                if maps:
                    return {"maps": maps, "count": len(maps)}
                log("slam", "LIST", "缓存为空，重扫目录确认（防空表缓存遮蔽）")
            else:
                log("slam", "LIST", f"缓存版本过时 ({cache.get('version')} → {MAP_LIST_CACHE_VERSION})，将重建")
        except Exception as e:
            log("slam", "LIST", f"读取缓存失败，将重建: {e}")

    log("slam", "LIST", "扫描地图，创建/更新地图列表缓存...")
    maps = _scan_all_maps(map_path)
    _write_map_list_cache(map_path, maps)
    return {"maps": maps, "count": len(maps)}


def _scan_all_maps(map_path: str) -> list:
    """扫描所有地图目录，构建完整信息列表"""
    maps = []
    try:
        for entry in os.listdir(map_path):
            full = os.path.join(map_path, entry)
            if not os.path.isdir(full):
                if entry.endswith('.pgm'):
                    base = entry[:-4]
                    if base == 'auto_map':
                        continue
                    yaml_path = os.path.join(map_path, base + '.yaml')
                    if os.path.isfile(yaml_path):
                        mtime = max(os.path.getmtime(full), os.path.getmtime(yaml_path))
                        meta = _read_map_yaml(yaml_path)
                        boundary = _read_map_boundary(map_path)
                        maps.append(_build_map_entry(
                            name=base, map_dir=map_path, pgm=full, yaml=yaml_path,
                            mtime=mtime, meta=meta, boundary=boundary
                        ))
                continue
            pgm_file = os.path.join(full, "map.pgm")
            yaml_file = os.path.join(full, "map.yaml")
            if not os.path.isfile(pgm_file) or not os.path.isfile(yaml_file):
                continue
            mtime = max(os.path.getmtime(pgm_file), os.path.getmtime(yaml_file))
            meta = _read_map_yaml(yaml_file)
            boundary = _read_map_boundary(full)
            maps.append(_build_map_entry(
                name=entry, map_dir=full, pgm=pgm_file, yaml=yaml_file,
                mtime=mtime, meta=meta, boundary=boundary
            ))
    except (FileNotFoundError, PermissionError) as e:
        log("slam", "LIST", f"扫描地图异常: {e}")
        return []

    maps.sort(key=lambda m: m["modified"], reverse=True)
    return maps


def _build_map_entry(name: str, map_dir: str, pgm: str, yaml: str,
                     mtime: float, meta: dict, boundary: dict) -> dict:
    """构建单个地图条目"""
    from .. import generate_thumbnail
    dims = boundary.get("dimensions") or {}
    w_m = float(dims.get("width_m", 0.0) or 0.0)
    h_m = float(dims.get("height_m", 0.0) or 0.0)
    a_m2 = float(dims.get("area_m2", 0.0) or 0.0)
    if w_m == 0.0 and meta.get("width") and meta.get("resolution"):
        w_m = meta["width"] * meta["resolution"]
    if h_m == 0.0 and meta.get("height") and meta.get("resolution"):
        h_m = meta["height"] * meta["resolution"]
    if a_m2 == 0.0:
        a_m2 = w_m * h_m
    thumb_path = os.path.join(map_dir, "thumb.png")
    if not os.path.isfile(thumb_path):
        generate_thumbnail(pgm, thumb_path)
    has_thumb = os.path.isfile(thumb_path)

    return {
        "name": name,
        "display_name": boundary.get("map_name") or name,
        "dir": map_dir,
        "pgm": pgm,
        "yaml": yaml,
        "size": os.path.getsize(pgm),
        "modified": mtime,
        "modified_str": datetime.datetime.fromtimestamp(mtime).strftime('%m-%d %H:%M'),
        "width": meta.get("width", 0),
        "height": meta.get("height", 0),
        "resolution": meta.get("resolution", 0.0),
        "width_m": w_m,
        "height_m": h_m,
        "area_m2": a_m2,
        "landmark_count": _count_landmarks(map_dir),
        "area_count": _count_areas(map_dir),
        "thumbnail_url": f"/api/slam/map/thumbnail?name={name}" if has_thumb else "",
    }


def _count_landmarks(map_dir: str) -> int:
    path = os.path.join(map_dir, "map_points.json")
    try:
        with open(path, 'r', encoding='utf-8') as f:
            data = json.load(f) or {}
            return len(data.get("loc_points") or [])
    except Exception:
        return 0


def _count_areas(map_dir: str) -> int:
    path = os.path.join(map_dir, "map_areas.json")
    try:
        with open(path, 'r', encoding='utf-8') as f:
            data = json.load(f) or {}
            return len(data.get("areas") or [])
    except Exception:
        return 0


def _read_map_list_cache(map_path: str) -> dict:
    """读取 map_list.json，失败返回空字典"""
    cache_path = os.path.join(map_path, MAP_LIST_CACHE_FILE)
    try:
        with open(cache_path, 'r', encoding='utf-8') as f:
            return json.load(f) or {}
    except Exception:
        return {}


def _load_maps_or_scan(map_path: str) -> list:
    """读取缓存中的 maps；文件缺失/损坏/版本过时则全量重扫。

    绝不能把「读不到缓存」当成「没有地图」：缓存文件会被 `map/erase` 与
    `generate-all-thumbnails` 主动删除（当作失效手段）。此时若写回空表，就得到一个
    version 合法的空缓存，`list_maps()` 会一直信任它，UI 地图列表永久为空。
    """
    cache = _read_map_list_cache(map_path)
    if cache.get("version") == MAP_LIST_CACHE_VERSION:
        maps = cache.get("maps")
        if isinstance(maps, list):
            return maps
    return _scan_all_maps(map_path)


def _write_map_list_cache(map_path: str, maps: list):
    """写入 map_list.json"""
    import time
    cache = {
        "version": MAP_LIST_CACHE_VERSION,
        "generated_at": time.time(),
        "count": len(maps),
        "maps": maps,
    }
    try:
        cache_path = os.path.join(map_path, MAP_LIST_CACHE_FILE)
        with open(cache_path, 'w', encoding='utf-8') as f:
            json.dump(cache, f, ensure_ascii=False, indent=2)
        log("slam", "LIST", f"地图列表缓存已写入 v{MAP_LIST_CACHE_VERSION} ({len(maps)} 个)")
    except Exception as e:
        log("slam", "LIST", f"写入缓存失败: {e}")


def _cache_add_map(map_path: str, entry: dict):
    """向 map_list.json 添加/更新一条（按 modified 倒序）；异常时重建全量缓存兜底"""
    try:
        maps = _load_maps_or_scan(map_path)
        # 同名地图去重：再次保存同一名称时更新条目而非追加
        maps = [m for m in maps if not (isinstance(m, dict) and m.get("name") == entry.get("name"))]
        maps.append(entry)
        maps.sort(key=lambda m: m.get("modified", 0), reverse=True)
        _write_map_list_cache(map_path, maps)
    except Exception as e:
        log("slam", "CACHE", f"追加地图缓存失败，重建全量缓存: {e}")
        try:
            maps = _scan_all_maps(map_path)
            _write_map_list_cache(map_path, maps)
        except Exception as e2:
            log("slam", "CACHE", f"重建地图缓存失败: {e2}")


def _cache_remove_map(map_path: str, map_name: str):
    """从 map_list.json 删除一行"""
    maps = _load_maps_or_scan(map_path)
    maps = [m for m in maps if m.get("name") != map_name]
    _write_map_list_cache(map_path, maps)


def _cache_update_map(map_path: str, map_name: str, updates: dict):
    """更新 map_list.json 中指定地图的字段"""
    maps = _load_maps_or_scan(map_path)
    for m in maps:
        if m.get("name") == map_name:
            m.update(updates)
            break
    _write_map_list_cache(map_path, maps)


def update_map_cache_counts(map_name: str,
                            landmark_count: Optional[int] = None,
                            area_count: Optional[int] = None) -> None:
    """供路由层调用的公开接口：更新 map_list.json 中指定地图的标点/分区计数。

    Args:
        map_name: 地图目录名
        landmark_count: 若不为 None，则更新 landmark_count 字段
        area_count: 若不为 None，则更新 area_count 字段
    """
    map_path = robot_state.map_save_path or MAP_SAVE_DIR
    updates = {}
    if landmark_count is not None:
        updates["landmark_count"] = int(landmark_count)
    if area_count is not None:
        updates["area_count"] = int(area_count)
    if not updates:
        return
    try:
        _cache_update_map(map_path, map_name, updates)
    except Exception as e:
        log("slam", "CACHE", f"更新地图 {map_name} 缓存计数失败: {e}")


def _read_map_yaml(yaml_path: str) -> dict:
    """读 map.yaml → {width, height, resolution}

    宽高得从 PGM 头取: 标准 map.yaml 只写 image/resolution/origin/negate/
    occupied_thresh/free_thresh, 从来没有 width/height 字段 —— 早先按 yaml 键读,
    结果恒为 0, 地图列表的 width/height 就一直是 0, width_m/height_m 只能靠
    map_boundary.json 的 dimensions 兜底 (没写就是 0)。
    yaml 里若真有宽高仍优先采用(兼容非标准写法), 缺了才去看 PGM。
    """
    try:
        with open(yaml_path, 'r') as f:
            data = _yaml.safe_load(f) or {}
        resolution = float(data.get("resolution", 0.0))
        w = int(data.get("width", 0) or 0)
        h = int(data.get("height", 0) or 0)
        if w <= 0 or h <= 0:
            image = str(data.get("image") or "")
            pgm_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
            if image and os.path.isfile(pgm_path):
                # 复用唯一那份 PGM 解析器 (utils.map_converter.parse_pgm),
                # 不再手写第三份头解析
                from ..utils.map_converter import parse_pgm
                with open(pgm_path, 'rb') as f:
                    w, h, _ = parse_pgm(f.read())
        return {"width": int(w), "height": int(h), "resolution": resolution}
    except Exception:
        return {"width": 0, "height": 0, "resolution": 0.0}


def _read_map_boundary(map_dir: str) -> dict:
    boundary_path = os.path.join(map_dir, "map_boundary.json")
    try:
        with open(boundary_path, 'r', encoding='utf-8') as f:
            return json.load(f) or {}
    except Exception:
        return {}


def _read_map_display_name(map_dir: str, fallback: str) -> str:
    return _read_map_boundary(map_dir).get("map_name") or fallback


def delete_map(map_name: str) -> dict:
    """删除地图（删除目录或 pgm+yaml 文件对）"""
    map_path = robot_state.map_save_path or MAP_SAVE_DIR
    full_dir = os.path.join(map_path, map_name)
    pgm_file = os.path.join(map_path, map_name + '.pgm')
    yaml_file = os.path.join(map_path, map_name + '.yaml')

    deleted = False
    try:
        if os.path.isdir(full_dir):
            shutil.rmtree(full_dir)
            deleted = True
        elif os.path.isfile(pgm_file):
            os.remove(pgm_file)
            if os.path.isfile(yaml_file):
                os.remove(yaml_file)
            deleted = True
        else:
            return err_result(f"地图 {map_name} 不存在")
    except Exception as e:
        return err_result(f"删除失败: {str(e)}")

    if deleted:
        if robot_state.selected_map == map_name:
            robot_state.set_selected_map("")
        try:
            _cache_remove_map(map_path, map_name)
        except Exception as e:
            log("slam", "DELETE", f"更新缓存失败: {e}")
        return ok_result({"deleted": map_name})
    return err_result("删除失败")


def rename_map(old_name: str, new_name: str) -> dict:
    """重命名地图（修改 map_boundary.json 中的 map_name 字段，不改目录名）"""
    if old_name == new_name:
        return err_result("新名称与原名称相同")

    map_path = robot_state.map_save_path or MAP_SAVE_DIR
    map_dir = os.path.join(map_path, old_name)
    boundary_path = os.path.join(map_dir, "map_boundary.json")

    if not os.path.isdir(map_dir):
        pgm_file = os.path.join(map_path, old_name + '.pgm')
        if not os.path.isfile(pgm_file):
            return err_result(f"地图 {old_name} 不存在")
        try:
            with open(boundary_path, 'w', encoding='utf-8') as f:
                json.dump({"map_name": new_name}, f, ensure_ascii=False, indent=2)
        except Exception as e:
            return err_result(f"重命名失败: {str(e)}")
    elif not os.path.isfile(boundary_path):
        try:
            with open(boundary_path, 'w', encoding='utf-8') as f:
                json.dump({"map_name": new_name}, f, ensure_ascii=False, indent=2)
        except Exception as e:
            return err_result(f"重命名失败: {str(e)}")
    else:
        try:
            with open(boundary_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            data["map_name"] = new_name
            with open(boundary_path, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            return err_result(f"重命名失败: {str(e)}")

    try:
        _cache_update_map(map_path, old_name, {"display_name": new_name})
    except Exception as e:
        log("slam", "RENAME", f"更新缓存失败: {e}")

    return ok_result({"old_name": old_name, "new_name": new_name})
