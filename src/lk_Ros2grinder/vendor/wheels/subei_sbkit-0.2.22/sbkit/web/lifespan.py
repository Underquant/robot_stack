"""应用生命周期管理 —— 在 sbkit.web 层编排 ROS / MQTT / DB 的启停

`make_lifespan()` 按 `enable_ros` / `enable_mqtt` / `enable_db` 三个开关决定启动哪些
子系统；模块级 `lifespan` 是默认全开的实例，供上层直接沿用
（`app.router.lifespan_context = lifespan`）。

原实现另在此处注册了若干**业务**回调（清扫记录钩子 / 工艺参数读取 / 地图引用域 /
日志上报 / 开机统计 / 种子数据）—— 这些属上层工程职责，均不迁入，见 README「已知差异」。
"""

import asyncio
import os
import subprocess
import time
from contextlib import asynccontextmanager

from fastapi import FastAPI

from ..common import get_project_root, log
from ..cloud import start_mqtt_service, stop_mqtt_service
from ..commonDb import DatabaseManager
from ..commonIot import generate_device_no
from ..ros import (
    check_action_timeout, init_ros, is_ros_healthy, restart_ros,
    robot_err, robot_state, start_executor, stop_executor,
)
from ..ros.state import log_events
from .operation_log import log_error_async, log_operation_async
from .ws.broadcast import broadcast_status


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
# 这两个回调的来源都是 ROS executor 的 daemon 子线程 (sbkit/ros/core/ros_lifecycle.py),
# 而 Python 3.10 在子线程里调 asyncio.get_event_loop() 会直接抛 RuntimeError
# ("There is no current event loop in thread ..."), 异常一旦被吞就是静默丢事件,
# 所以一律经 call_soon_threadsafe 投递回主循环。
_main_loop: "asyncio.AbstractEventLoop | None" = None


def _bind_main_loop() -> None:
    global _main_loop
    _main_loop = asyncio.get_running_loop()
    # 事件循环就绪后把 asyncio 未处理异常也接进崩溃上报（钩子由 create_app 安装）
    from .crash_reporter import crash_reporter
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


# ── 车机常驻节点保活 ──
# 常驻节点（底盘/雷达/里程计/倾斜矫正/Action Server+segment_planner/定位/执行端）
# 此前只在 start.sh 开机时拉起一次, 进程崩溃后无人管。这里由看门狗周期检查, 缺失时调
# start.sh --ensure-nodes 自愈 —— 启动命令仍以 start.sh 为唯一来源, 不在库内复制
# 一份（工作区探测、属主切换、UDPv4/GLOG 环境都在那边）。
_NODE_GUARD_SCRIPT = os.path.join(get_project_root(), "start.sh")


def _probe_missing_nodes():
    """探测常驻节点, 返回缺失项 [(key, name)]; 探测不可用时返回 None

    复用自检模块的 /proc 扫描: 判定正则与 start.sh 的 _ensure_user 一致, 已排除
    pgrep/pkill 自身命令行, 僵尸进程 cmdline 为空也天然不算存活。
    """
    from ..ros import robot_state
    from .selfcheck import _procs, _ROS_NODES, _SENSOR_NODES

    mapping = bool(getattr(robot_state, "is_mapping", False))
    missing = []
    for key, name, pattern in list(_ROS_NODES) + list(_SENSOR_NODES):
        hits = _procs(pattern)
        if hits is None:
            return None  # 非 Linux / 读不到 /proc: 放弃本轮探测
        if hits:
            continue
        # 建图期间定位进程让位关闭属正常状态（start.sh 同样跳过）:
        # 既认后端建图标志, 也直接认建图进程 —— 标志可能与实际进程不一致
        if key == "node_loc" and (mapping or _procs("run_slam_online")):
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
    另按 10s 节拍探测车机常驻节点，缺失则调 start.sh --ensure-nodes 自愈"""
    log("watchdog", "START", "看门狗后台任务已启动")

    _unhealthy_count = 0
    _is_restarting = False
    _last_restart = 0.0
    _consecutive_failures = 0
    _RESTART_THRESHOLD = 3    # 连续 3 次不健康（~6s）触发重启
    _RESTART_COOLDOWN = 30    # 两次重启最小间隔
    _MAX_RETRIES = 3          # 连续重启失败 3 次后放弃（需人工介入）

    # ── 常驻节点保活参数 ──
    from ..ros.config import SIMULATION_MODE as _SIM_MODE
    _NODE_PROBE_EVERY = 10.0     # 探测节拍（秒）
    _NODE_MISS_THRESHOLD = 3     # 连续缺席 3 次（~30s）才动手
    _NODE_GUARD_COOLDOWN = 120   # 两次自愈最小间隔
    _NODE_GUARD_MAX_RETRIES = 3  # 连续自愈无效 3 次后放弃（需人工介入）
    _guard_enabled = (not _SIM_MODE) and os.path.isfile(_NODE_GUARD_SCRIPT)
    _node_probe_at = 0.0
    _node_miss_count = 0
    _node_guard_at = 0.0
    _node_guard_failures = 0
    _node_guard_gave_up = False
    if not _guard_enabled:
        log("watchdog", "NODE_GUARD_OFF",
            "常驻节点保活未启用（模拟模式，或找不到 start.sh）")

    while True:
        try:
            await asyncio.sleep(2.0)
            check_action_timeout()
        except Exception:
            pass

        # ── ROS executor 健康检查与自动恢复 ──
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
        # 节拍独立于上面的 2s 主循环: 每 _NODE_PROBE_EVERY 秒探测一次, 某组节点连续
        # _NODE_MISS_THRESHOLD 次缺席（~30s）才动手。这段迟滞用来躲开"合法缺席":
        # 重定位先杀后起 run_loc_online、ROS 包部署 pkill 后再重启节点,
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
                log("watchdog", "NODE_GUARD_ERR", "常驻节点探测异常")


def make_lifespan(*, enable_ros: bool = True, enable_mqtt: bool = True,
                  enable_db: bool = True):
    """构造按开关启停子系统的 lifespan 上下文管理器。

    Args:
        enable_ros:  启动 ROS 初始化、状态恢复、状态广播与看门狗。
        enable_mqtt: 启停 MQTT 服务（设备号生成亦随此项）。
        enable_db:   初始化数据库（建表）。
    """

    @asynccontextmanager
    async def _lifespan(app: FastAPI):
        # ── startup ──
        # 先抓住主事件循环，_register_robot_error_callback / _register_ros_log_callback
        # 的桥接要靠它把 ROS 子线程的回调投递回来
        _bind_main_loop()

        # 生成设备编号（写入 data/.device_no）
        device_no = generate_device_no()
        log.info(f"设备编号: {device_no}")

        if enable_db:
            log.info("正在初始化数据库...")
            DatabaseManager()

        if enable_ros:
            log.info("正在恢复上次状态...")
            robot_state.load_from_json()
            robot_err.load_from_json()
            _register_robot_error_callback()
            _register_ros_log_callback()

            log.info("正在初始化 ROS...")
            init_ros()
            start_executor()
            asyncio.create_task(broadcast_status())
            asyncio.create_task(_watchdog_loop())

        log.info("应用就绪")

        # 为已有地图生成缩略图（放线程池，避免阻塞事件循环 —— 地图多时这里是纯 CPU/IO 长任务）
        if enable_ros:
            try:
                from ..ros import generate_all_thumbnails
                count = await asyncio.to_thread(generate_all_thumbnails)
                log.info(f"已生成 {count} 个地图缩略图")
            except Exception as e:
                log("lifespan", "THUMB", f"生成已有地图缩略图失败: {e}")

        # ── MQTT ──
        if enable_mqtt:
            start_mqtt_service()

        yield

        # ── shutdown ──
        # 先停 MQTT 再停 ROS：确保关闭时 MQTT 仍在线，能正常发送 DISCONNECT
        if enable_mqtt:
            stop_mqtt_service()
        if enable_ros:
            try:
                stop_executor()
            except Exception:
                pass
        log("ros2", "STOP", "应用已关闭")

    return _lifespan


# 默认全开 —— 供上层直接沿用（app.router.lifespan_context = lifespan）
lifespan = make_lifespan()
