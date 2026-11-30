"""应用生命周期管理 — 在 app 包层面管理 ROS/MQTT/DB 的启停"""

import asyncio
import os
import subprocess
import time
from contextlib import asynccontextmanager

from fastapi import FastAPI

from app.database import DatabaseManager
from app.database.seed import run_all as seed_run_all
from app.routes.ws_broadcast import broadcast_status, broadcast_upgrade_status
from app.utils import log_error_async, log_operation_async
from sbkit.ros import robot_state, robot_err, init_ros, start_executor, stop_executor, check_action_timeout
from sbkit.ros import is_ros_healthy, restart_ros
from sbkit.ros.state import log_events, set_grinder_params_provider
from sbkit.ros.vendors.grinder.vfd_hw import set_on_vfd_cmd_callback
from app.services import robot_stack
from sbkit import log
from sbkit import generate_device_no, get_config_bool


def _error_code_to_module(code: str) -> str:
    """机器人错误码 → 操作日志 module 分类"""
    if code.startswith("E_NAV_") or code.startswith("W_NAV_") or code == "E_LOC_FAIL":
        return "navigation"
    if code.startswith("E_SLAM_") or code.startswith("W_SLAM_") or code.startswith("W_MAP_"):
        return "slam"
    # 其余归为 robot（低电量、阻挡、底盘、ROS 崩溃等）
    return "robot"


async def _on_robot_error(code: str, level, message: str):
    """机器人错误回调 → 写入 sys_log_err"""
    module = _error_code_to_module(code)
    log_level = "ERROR" if level in ("fault", "severe") else "WARN"
    await log_error_async(
        module=module,
        error_message=f"[{code}] {message}",
        error_type=code,
        level=log_level,
    )


# 主事件循环句柄 —— FastAPI lifespan 运行在其中, 由 _bind_main_loop() 抓取。
# 这两个回调的来源都是 ROS executor 的 daemon 子线程 (sbRos/core/ros_lifecycle.py),
# 而 Python 3.10 在子线程里调 asyncio.get_event_loop() 会直接抛 RuntimeError
# ("There is no current event loop in thread ..."), 异常一旦被吞就是静默丢事件,
# 所以一律经 call_soon_threadsafe 投递回主循环。
_main_loop: "asyncio.AbstractEventLoop | None" = None


def _bind_main_loop() -> None:
    global _main_loop
    _main_loop = asyncio.get_running_loop()
    # 事件循环就绪后把 asyncio 未处理异常也接进崩溃上报（钩子在 app/__init__.py 已装）
    from sbkit.web.crash_reporter import crash_reporter
    crash_reporter.bind_loop(_main_loop)


def _schedule_on_main_loop(coro) -> None:
    """子线程 → 主事件循环投递协程（未绑定循环即丢弃, 不留 'never awaited' 告警）"""
    loop = _main_loop
    try:
        if loop is None or loop.is_closed():
            coro.close()
            return
        loop.call_soon_threadsafe(loop.create_task, coro)
    except RuntimeError:
        coro.close()


def _register_robot_error_callback():
    """注册机器人错误持久化回调（ROS 子线程 → 主事件循环）"""
    def _sync_callback(code, level, message):
        _schedule_on_main_loop(_on_robot_error(code, level, message))
    robot_err.set_on_error_callback(_sync_callback)


async def _on_ros_log_event(payload: dict):
    """车机节点日志事件 → sys_log / sys_log_err

    operation: 指令结果 (每条指令一条) → 操作日志
    error:     车机节点 warn/error 文本     → 错误日志
    """
    node = str(payload.get("node") or "")
    module = log_events.module_of(node)
    if payload.get("kind") == "error":
        level = str(payload.get("level") or "ERROR").upper()
        await log_error_async(
            module=module,
            error_message=f"[{node}] {payload.get('message', '')}",
            error_type=node,
            level="WARN" if level == "WARN" else "ERROR",
        )
        return
    await log_operation_async(
        module=module,
        action_type=str(payload.get("action") or "EXECUTE"),
        description=f"[{node}] {payload.get('description', '')}",
        result=int(payload.get("result", 0) or 0),
        error_message=str(payload.get("error_message") or "") or None,
    )


def _register_ros_log_callback():
    """注册车机节点日志事件回调（ROS 子线程 → 主事件循环）"""
    def _sync_callback(payload):
        _schedule_on_main_loop(_on_ros_log_event(payload))
    log_events.set_on_event_callback(_sync_callback)


def _register_vfd_cmd_callback():
    """注册 VFD 指令 → 清扫记录钩子（REST 与 MQTT 两条路径共用，写库在 app 层）"""
    from app.services import sweep_record
    set_on_vfd_cmd_callback(sweep_record.on_vfd_cmd)


def _register_grinder_params_provider():
    """注册工艺参数读取函数（robot_state.get_grinder_snapshot 用，读盘在 app 层）"""
    from app.services.grinder_params import get_group_values
    set_grinder_params_provider(get_group_values)


# ── 车机常驻节点保活 ──
# 8 组常驻节点（底盘/雷达/里程计/倾斜矫正/Action Server+segment_planner/定位/执行端/行人追踪）
# 此前只在 start.sh 开机时拉起一次, 进程崩溃后无人管。这里由看门狗周期巡检, 缺失时调
# start.sh --ensure-nodes 自愈 —— 启动命令仍以 start.sh 为唯一来源, 不在 app 层复制
# 一份（工作区探测、linaro 属主切换、UDPv4/GLOG 环境都在那边）。
_NODE_GUARD_SCRIPT = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "start.sh"
)


def _probe_missing_nodes():
    """巡检常驻节点, 返回缺失项 [(key, name)]; 探测不可用时返回 None

    复用只读 /proc 扫描工具: 判定正则与 start.sh 的 _ensure_user 一致, 已排除
    pgrep/pkill 自身命令行, 僵尸进程 cmdline 为空也天然不算存活。
    """
    from sbkit.common.runtime.process_probe import find_matching_processes
    from sbkit.web.selfcheck import _ROS_NODES, _SENSOR_NODES
    from sbkit.ros import robot_state

    mapping = bool(getattr(robot_state, "is_mapping", False))
    missing = []
    for key, name, pattern in list(_ROS_NODES) + list(_SENSOR_NODES):
        hits = find_matching_processes(pattern)
        if hits is None:
            return None  # 非 Linux / 读不到 /proc: 放弃本轮巡检
        if hits:
            continue
        # 建图期间定位进程让位关闭属正常状态（start.sh 4e-6 同样跳过）:
        # 既认后端建图标志, 也直接认建图进程 —— 标志可能与实际进程不一致
        if key == "node_loc" and (mapping or find_matching_processes("run_slam_online")):
            continue
        missing.append((key, name))
    return missing


def _run_node_guard() -> None:
    """调 start.sh --ensure-nodes 拉起缺失节点（已在跑的会被 _ensure_user 跳过）

    成败不在这里判定: 调用方随后会复检一次进程表, 以复检结果为准。
    """
    try:
        proc = subprocess.run(
            ["/bin/bash", _NODE_GUARD_SCRIPT, "--ensure-nodes"],
            capture_output=True, text=True, timeout=300,
        )
    except Exception as exc:
        log("watchdog", "NODE_GUARD_ERR", f"节点自愈调用失败: {type(exc).__name__}: {exc}")
        return
    if proc.returncode != 0:
        tail = (proc.stderr or proc.stdout or "").strip().splitlines()[-3:]
        log("watchdog", "NODE_GUARD_ERR",
            f"节点自愈退出码 {proc.returncode}: {' | '.join(tail)}")


async def _watchdog_loop():
    """后台看门狗 — 每 2 秒检查建图/导航 feedback 超时 + ROS executor 健康；
    另按 10s 节拍巡检车机常驻节点，缺失则调 start.sh --ensure-nodes 自愈"""
    log("watchdog", "START", "看门狗后台任务已启动")

    _unhealthy_count = 0
    _is_restarting = False
    _last_restart = 0.0
    _consecutive_failures = 0
    _RESTART_THRESHOLD = 3    # 连续 3 次不健康（~6s）触发重启
    _RESTART_COOLDOWN = 30    # 两次重启最小间隔
    _MAX_RETRIES = 3          # 连续重启失败 3 次后放弃（需人工介入）

    # ── 常驻节点保活参数 ──
    from sbkit.ros.config import SIMULATION_MODE as _SIM_MODE
    _NODE_PROBE_EVERY = 10.0     # 巡检节拍（秒）
    _NODE_MISS_THRESHOLD = 3     # 连续缺席 3 次（~30s）才动手
    _NODE_GUARD_COOLDOWN = 120   # 两次自愈最小间隔
    _NODE_GUARD_MAX_RETRIES = 3  # 连续自愈无效 3 次后放弃（需人工介入）
    _guard_enabled = (
        (not _SIM_MODE)
        and os.path.isfile(_NODE_GUARD_SCRIPT)
        and get_config_bool("watchdog_node_guard", False)
    )
    _node_probe_at = 0.0
    _node_miss_count = 0
    _node_guard_at = 0.0
    _node_guard_failures = 0
    _node_guard_gave_up = False
    if not _guard_enabled:
        log("watchdog", "NODE_GUARD_OFF",
            "常驻节点保活未启用（模拟模式 / 找不到 start.sh / "
            "config.yaml 的 watchdog_node_guard 未显式开启）")

    # ── ROS executor 自动重启开关 ──
    _ros_auto_restart = get_config_bool("watchdog_ros_auto_restart", False)
    if not _ros_auto_restart:
        log("watchdog", "AUTO_RESTART_OFF",
            "ROS 自动重启未启用（config.yaml 的 watchdog_ros_auto_restart=false）")

    while True:
        try:
            await asyncio.sleep(2.0)
            check_action_timeout()
        except Exception:
            pass

        # ── ROS executor 健康检查与自动恢复 ──
        if _ros_auto_restart:
            try:
                if not is_ros_healthy():
                    if _is_restarting:
                        continue  # 等待当前重启完成
                    if _consecutive_failures >= _MAX_RETRIES:
                        log("watchdog", "AUTO_RESTART_GIVE_UP",
                            f"连续 {_MAX_RETRIES} 次重启失败，放弃自动恢复，等待人工介入")
                        continue

                    _unhealthy_count += 1
                    if _unhealthy_count >= _RESTART_THRESHOLD:
                        now = time.time()
                        if now - _last_restart >= _RESTART_COOLDOWN:
                            log("watchdog", "AUTO_RESTART",
                                f"ROS 连续 {_RESTART_THRESHOLD} 次检测不健康，自动重启 "
                                f"(第 {_consecutive_failures + 1} 次尝试)")
                            _unhealthy_count = 0
                            _last_restart = now
                            _is_restarting = True
                            await asyncio.to_thread(restart_ros)
                            _is_restarting = False
                            # 重启后检查是否恢复
                            if not is_ros_healthy():
                                _consecutive_failures += 1
                                log("watchdog", "AUTO_RESTART_FAIL",
                                    f"重启失败（连续 {_consecutive_failures} 次）")
                            else:
                                _consecutive_failures = 0
                                log("watchdog", "AUTO_RESTART_OK", "ROS 自动重启成功")
                        else:
                            remain = _RESTART_COOLDOWN - (now - _last_restart)
                            log("watchdog", "AUTO_RESTART_SKIP",
                                f"重启冷却中（剩余 {remain:.0f}s），跳过")
                else:
                    if _unhealthy_count > 0:
                        log("watchdog", "RECOVERED", "ROS 已恢复（不健康计数已清零）")
                    _unhealthy_count = 0
                    _consecutive_failures = 0
            except Exception:
                log("watchdog", "ROS_CHECK_ERR", "ROS 健康检查异常")
                # 异常不应影响重启计数，重置重启锁让下一轮重试
                _is_restarting = False

        # ── 车机常驻节点保活 ──
        # 节拍独立于上面的 2s 主循环: 每 _NODE_PROBE_EVERY 秒巡检一次, 某组节点连续
        # _NODE_MISS_THRESHOLD 次缺席（~30s）才动手。这段迟滞用来躲开"合法缺席":
        # 重定位 0x1405 先杀后起 run_loc_online、ROS 包部署 pkill 后再重启节点,
        # 都在数秒内完成, 不该被当故障处理。
        if _guard_enabled:
            try:
                now = time.time()
                if now - _node_probe_at < _NODE_PROBE_EVERY:
                    continue
                _node_probe_at = now

                missing = await asyncio.to_thread(_probe_missing_nodes)
                if missing is None:
                    continue  # 环境不支持 /proc 探测（非 Linux）

                if not missing:
                    if _node_miss_count > 0:
                        log("watchdog", "NODE_GUARD_RECOVERED", "常驻节点已齐（缺席计数清零）")
                    _node_miss_count = 0
                    _node_guard_failures = 0
                    _node_guard_gave_up = False
                    continue

                _node_miss_count += 1
                _names = "/".join(n for _, n in missing)
                if _node_miss_count < _NODE_MISS_THRESHOLD:
                    log("watchdog", "NODE_GUARD_PROBE",
                        f"常驻节点缺席（{_node_miss_count}/{_NODE_MISS_THRESHOLD}）: {_names}")
                    continue

                if _node_guard_failures >= _NODE_GUARD_MAX_RETRIES:
                    if not _node_guard_gave_up:
                        _node_guard_gave_up = True
                        log("watchdog", "NODE_GUARD_GIVE_UP",
                            f"连续 {_NODE_GUARD_MAX_RETRIES} 次自愈后仍缺席，"
                            f"放弃自动恢复，等待人工介入: {_names}")
                    continue

                if now - _node_guard_at < _NODE_GUARD_COOLDOWN:
                    continue

                _node_guard_at = now
                log("watchdog", "NODE_GUARD_RESTART",
                    f"常驻节点连续缺席 {_NODE_MISS_THRESHOLD} 次，执行自愈 "
                    f"(第 {_node_guard_failures + 1} 次): {_names}")
                await asyncio.to_thread(_run_node_guard)
                _node_miss_count = 0

                # 以复检结果为准（脚本退出码正常不代表节点真的起来了）
                still = await asyncio.to_thread(_probe_missing_nodes)
                if still:
                    _node_guard_failures += 1
                    log("watchdog", "NODE_GUARD_FAIL",
                        f"自愈后仍缺席（连续 {_node_guard_failures} 次）: "
                        f"{'/'.join(n for _, n in still)}")
                else:
                    _node_guard_failures = 0
                    log("watchdog", "NODE_GUARD_OK", "常驻节点自愈成功")
            except Exception:
                log("watchdog", "NODE_GUARD_ERR", "常驻节点巡检异常")


async def _reconcile_stop_threshold() -> None:
    """开机做一次停障阈值一致性校验（见 lidar_offset_calib.reconcile_stop_threshold）

    背景：老版本（≤2.0.208）的雷达标定只写 odom_offset.yaml 的 lidar_x，没有同步
    obstacle_threshold 这一步；升级到本版本后标定不会自动重跑，该值就一直是旧的
    （2026-09-30 在 192.168.90.1 实测）。这里在开机时补一次。
    延迟 30s 是等 start.sh 拉起 path_follower 等节点 —— 校验命中时会重启 path_follower，
    与开机自启同时抢会两边都失败。
    """
    try:
        if not get_config_bool("calib_stop_threshold_reconcile", False):
            log("lifespan", "STOP_THR_RECONCILE",
                "停障阈值开机校验未启用（config.yaml 的 calib_stop_threshold_reconcile 未显式开启）")
            return
        await asyncio.sleep(30.0)
        from app.services import lidar_offset_calib
        await asyncio.to_thread(lidar_offset_calib.reconcile_stop_threshold)
    except Exception as exc:                    # noqa: BLE001 开机自检失败不该影响启动
        log("lifespan", "STOP_THR_RECONCILE",
            f"停障阈值开机校验失败: {type(exc).__name__}: {exc}")


async def _warm_current_map_nav_cache() -> None:
    """服务就绪后在后台预生成当前地图响应，避免首次打开地图承担 PGM 转换。"""
    await asyncio.sleep(1.5)
    try:
        from app.routes.map import prewarm_nav_cache

        await prewarm_nav_cache()
    except asyncio.CancelledError:
        raise
    except Exception as e:
        log("lifespan", "MAP_PREWARM", f"地图响应预生成失败: {type(e).__name__}: {e}")


async def _generate_map_thumbnails_in_background() -> None:
    """服务放行后补生成已有地图缩略图，不阻塞 HTTP/MQTT 就绪。"""
    try:
        from sbkit.ros import generate_all_thumbnails

        count = await asyncio.to_thread(generate_all_thumbnails)
        log.info(f"已生成 {count} 个地图缩略图")
    except asyncio.CancelledError:
        raise
    except Exception as e:
        log("lifespan", "THUMB", f"生成已有地图缩略图失败: {type(e).__name__}: {e}")


@asynccontextmanager
async def lifespan(app: FastAPI):
    # ── startup ──
    # 先抓住主事件循环，_register_robot_error_callback / _register_ros_log_callback
    # 的桥接要靠它把 ROS 子线程的回调投递回来
    _bind_main_loop()

    # 生成设备编号（写入 data/.device_no）
    device_no = generate_device_no()
    log.info(f"设备编号: {device_no}")

    log.info("正在初始化数据库...")
    DatabaseManager()
    seed_run_all()

    # ── 后端进程自身未处理异常上报（协议 10 § 异常日志上报）──
    # 主线程 / 子线程 / asyncio 任务未处理异常 → 落 sys_app_crash，由 app_crash_upload 转发平台
    from app.services import backend_crash_guard as _backend_crash
    _backend_crash.install()
    _backend_crash.install_asyncio()

    log.info("正在恢复上次状态...")
    robot_state.load_from_json()
    robot_err.load_from_json()
    _register_robot_error_callback()
    _register_ros_log_callback()
    _register_vfd_cmd_callback()
    _register_grinder_params_provider()

    # 注册机型专属的自检扩展（上装通讯 / 雷达网口 / 任务号 / 自检台账）
    from sbkit.web.selfcheck import (
        register_sensor_nodes,
        set_chassis_serial_check,
        set_lidar_iface_provider,
        set_selfcheck_state_sink,
        set_task_id_provider,
    )
    from app.services import grinder_params as _grinder_params
    from app.services import task_manager as _task_manager
    from app.services.selfcheck_state import apply as _apply_selfcheck_state

    register_sensor_nodes([("chassis_serial", "上装通讯", r"grinder_remote")])
    set_chassis_serial_check(
        name="底盘串口",
        process_pattern=r"grinder_remote",
        topic="/grinder/left_speed",
        process_label="底盘驱动",
    )
    set_lidar_iface_provider(
        lambda: (
            (_grinder_params.get_group_values("grinder_1_5_2") or {})
            .get("lidar_net_iface", "")
        )
    )
    set_task_id_provider(lambda: (_task_manager._runtime or {}).get("task_id"))
    set_selfcheck_state_sink(_apply_selfcheck_state)

    log.info("正在初始化 ROS...")
    init_ros()
    start_executor()
    robot_stack.stack = robot_stack.RobotStack()
    asyncio.create_task(broadcast_status())
    asyncio.create_task(broadcast_upgrade_status())


    # 开机统计：
    #  - 模拟模式：写看板基准（昨日/今日）+ 启动模拟数据生成器，让前端看到持续动态数据
    #  - 真机：只记一次开机时刻，看板的开机时长按「本次运行时长」动态推算（不周期写库）
    try:
        from sbkit.ros.config import SIMULATION_MODE as _SIM
        from app.services import daily_stats as _ds
        if _SIM:
            # 看板统计基准（昨日/今日）写入 daily_stats 表
            _ds.seed_demo()
            from app.services.sim_data import sim_data_loop
            asyncio.create_task(sim_data_loop())
            log.info("模拟数据生成器已启动（simulation_mode=true）")
        else:
            _ds.record_boot()
    except Exception as e:
        log("lifespan", "SIM_DATA", f"统计初始化失败: {e}")

    log.info("ROS 初始化完成，应用就绪")

    # 缩略图与当前地图响应均在服务放行后后台生成；地图较多时不再推迟 HTTP 可用时间。
    asyncio.create_task(_generate_map_thumbnails_in_background())
    asyncio.create_task(_warm_current_map_nav_cache())

    try:
        yield
    finally:
        await asyncio.to_thread(robot_stack.stack.close)
        robot_stack.stack = None

    # ── shutdown ──
    # 先把本次运行时长固化进当日开机统计，再停服务（真机不逐秒写库，只在停止时落一次）
    try:
        from sbkit.ros.config import SIMULATION_MODE as _SIM
        if not _SIM:
            from app.services import daily_stats as _ds
            _ds.freeze_boot()
    except Exception as e:
        log("lifespan", "BOOT_FREEZE", f"固化开机时长失败: {e}")
    try:
        from app.services.camera_stream import camera_stream

        camera_stream.stop()
    except Exception:
        pass
    try:
        stop_executor()
    except Exception:
        pass
    log("ros2", "STOP", "应用已关闭")
    try:
        from sbkit.common.runtime.logging import flush_file_logs
        flush_file_logs(timeout=2.0)
    except Exception:
        pass
