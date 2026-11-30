"""
日志工具 — 模块 / 时间 / 文件 / 控制台（带颜色 + 级别）

日志文件（4 个）:
  logs/YYYYMMDD/app.log   — 应用级事件（robot/ros2/cmd/bridge/…）
  logs/YYYYMMDD/slam.log  — 建图流程
  logs/YYYYMMDD/ws.log    — WebSocket 连接/断开
  logs/YYYYMMDD/error.log — 所有 ERROR/FATAL 汇总

用法:
  log("slam", "START", "开始建图...")                           → 文件+控制台
  log("cmd", "TX", "linear=0.50", console=False)                → 仅文件
  log("slam", "MAP", "地图已保存", sep=True)                    → 带分隔线
  log("pub", "DEBUG", "...", console=False, file=False)          → 仅控制台
  log.info("应用启动完成")                                       → 快捷 INFO

日志级别控制（环境变量 ROBOT_LOG_LEVEL）:
  DEBUG  → 全部输出（开发调试）
  INFO   → 正常输出（生产默认）
  SUCCESS → 仅成功/警告/错误
  WARN   → 仅警告/错误
  ERROR  → 仅错误
"""

import atexit
import logging
import os
import queue
import time
import shutil
import threading
from datetime import datetime, timedelta

from ..config.config_utils import (
    get_config,
    get_config_int,
    get_config_path,
    get_project_root,
)

# 日志根目录：惰性创建（导入库不应产生文件系统副作用）
_LOG_DIR: str = ""
_log_dir_ready = False


def _cleanup_expired_dirs() -> None:
    """按 log_file_retention_days 清理过期日期目录（<=0 不清理）。"""
    try:
        keep_days = get_config_int("log_file_retention_days", 30)
        if keep_days <= 0:
            return
        cutoff = datetime.now() - timedelta(days=keep_days)
        for name in os.listdir(_LOG_DIR):
            p = os.path.join(_LOG_DIR, name)
            if os.path.isdir(p) and name.isdigit():
                try:
                    if datetime.strptime(name, "%Y%m%d") < cutoff:
                        shutil.rmtree(p)
                except ValueError:
                    pass
    except Exception:
        logging.warning("清理过期日志目录失败")


def _ensure_log_dir() -> str:
    """首次写日志时确定并创建日志根目录，顺带做过期目录清理。"""
    global _LOG_DIR, _log_dir_ready
    if _log_dir_ready:
        return _LOG_DIR
    _LOG_DIR = get_config_path("dir_log", os.path.join(get_project_root(), "logs"), "ROBOT_LOG_DIR")
    try:
        os.makedirs(_LOG_DIR, exist_ok=True)
    except OSError:
        logging.warning("创建日志目录失败: %s", _LOG_DIR)
    _log_dir_ready = True
    _cleanup_expired_dirs()
    return _LOG_DIR


def _positive_env_int(name: str, default: int) -> int:
    """Read a positive integer without letting a bad environment break import."""

    try:
        value = int(os.environ.get(name, ""))
    except ValueError:
        return default
    return value if value > 0 else default


# ── 单个日志文件最大字节（默认 10 MB）──
_MAX_LOG_BYTES = _positive_env_int("ROBOT_MAX_LOG_BYTES", 10 * 1024 * 1024)
# ── 最多保留几个滚动副本 ──
_MAX_LOG_BACKUPS = 3

# ── 日志级别控制 ──
# 优先级: DEBUG < INFO < SUCCESS < WARN < ERROR < FATAL
_LEVEL_ORDER = {"DEBUG": 0, "INFO": 1, "SUCCESS": 2, "WARN": 3, "ERROR": 4, "FATAL": 5}
_DEFAULT_LEVEL = "INFO"
_CONFIGURED_LEVEL = str(
    get_config("log_level", _DEFAULT_LEVEL, "ROBOT_LOG_LEVEL")
).upper()
_CURRENT_LEVEL = _LEVEL_ORDER.get(
    _CONFIGURED_LEVEL,
    _LEVEL_ORDER[_DEFAULT_LEVEL],
)


def _should_log(level: str) -> bool:
    """根据全局级别判断是否应该输出该日志"""
    return _LEVEL_ORDER.get(level.upper(), 0) >= _CURRENT_LEVEL


def _rotate_file(path: str):
    """文件超过 _MAX_LOG_BYTES 时滚动：app.log → app.1.log → app.2.log → app.3.log（丢弃最旧）"""
    if not os.path.isfile(path):
        return
    try:
        size = os.path.getsize(path)
    except OSError:
        return
    if size < _MAX_LOG_BYTES:
        return
    for i in range(_MAX_LOG_BACKUPS - 1, 0, -1):
        older = f"{path}.{i}"
        if os.path.isfile(older):
            dst = f"{path}.{i + 1}"
            try:
                os.replace(older, dst)
            except OSError:
                pass
    try:
        os.replace(path, f"{path}.1")
    except OSError:
        pass


# ── 写入路径缓存：日期目录只建一次，roll 检查按累计字节触发 ──
# 原来每写一行日志都要 strftime + makedirs + isfile + getsize 四个系统调用，
# 高频日志（每秒几十上百行）下开销可观。
_dir_cache_date = ""
_dir_cache_path = ""
_written_since_check: dict = {}   # path → 自上次滚动检查以来写入的字节数


def _day_dir() -> str:
    """当日日志目录，按日期缓存（跨天自动切换）"""
    global _dir_cache_date, _dir_cache_path
    _ensure_log_dir()
    today = datetime.now().strftime('%Y%m%d')
    if today != _dir_cache_date:
        _dir_cache_date = today
        _dir_cache_path = os.path.join(_LOG_DIR, today)
        try:
            os.makedirs(_dir_cache_path, exist_ok=True)
        except OSError:
            logging.warning("创建日志日期目录失败: %s", _dir_cache_path)
    return _dir_cache_path


def _maybe_rotate(path: str, nbytes: int) -> None:
    """累计写入逼近单文件上限时才真去查一次大小并滚动。

    文件只会因本进程写入而增长，所以用"自己写了多少"判断即可 ——
    除首次（可能承接上次运行遗留的大文件，需真查一次）外不再 stat。
    """
    written = _written_since_check.get(path)
    if written is None:
        _written_since_check[path] = nbytes
        _rotate_file(path)
        return
    written += nbytes
    if written < _MAX_LOG_BYTES:
        _written_since_check[path] = written
        return
    _written_since_check[path] = 0
    _rotate_file(path)


def _write_file(filename: str, line: str):
    """兼容入口：普通日志进入有界后台队列，避免阻塞 ROS/HTTP 线程。"""
    _enqueue_file(filename, line, critical=False)


_file_write_lock = threading.RLock()


def _write_file_sync(filename: str, line: str):
    """同步写入一行；调用方负责串行化文件访问。"""
    path = os.path.join(_day_dir(), f"{filename}.log")
    data = line + "\n"
    _maybe_rotate(path, len(data))
    try:
        with open(path, 'a', encoding='utf-8') as f:
            f.write(data)
    except OSError:
        pass


def _write_file_batch(batch):
    """按文件名合并一批日志，减少高频日志的 open/close 次数。"""
    grouped = {}
    for filename, line in batch:
        grouped.setdefault(filename, []).append(line)
    with _file_write_lock:
        for filename, lines in grouped.items():
            path = os.path.join(_day_dir(), f"{filename}.log")
            data = "\n".join(lines) + "\n"
            _maybe_rotate(path, len(data))
            try:
                with open(path, 'a', encoding='utf-8') as f:
                    f.write(data)
            except OSError:
                pass


_FILE_QUEUE_STOP = object()
_FILE_QUEUE_SIZE = max(
    128,
    _positive_env_int("ROBOT_LOG_QUEUE_SIZE", 8192),
)
_file_write_queue = queue.Queue(maxsize=_FILE_QUEUE_SIZE)
_file_writer_thread = None
_file_writer_start_lock = threading.Lock()
_file_writer_closed = False
_dropped_file_lines = 0


def _file_writer_loop():
    """单写线程消费日志；每批最多 64 行，按文件一次追加。"""
    global _dropped_file_lines
    while True:
        item = _file_write_queue.get()
        if item is _FILE_QUEUE_STOP:
            _file_write_queue.task_done()
            return

        batch = [item]
        stop_after_batch = False
        while len(batch) < 64:
            try:
                queued = _file_write_queue.get_nowait()
            except queue.Empty:
                break
            if queued is _FILE_QUEUE_STOP:
                stop_after_batch = True
                break
            batch.append(queued)

        try:
            _write_file_batch(batch)
            with _file_write_lock:
                dropped = _dropped_file_lines
                _dropped_file_lines = 0
            if dropped:
                with _file_write_lock:
                    _write_file_sync(
                        "error",
                        f"日志队列已满，丢弃 {dropped} 条普通日志",
                    )
        except Exception as exc:
            try:
                with _file_write_lock:
                    _write_file_sync(
                        "error",
                        f"日志后台写入失败: {type(exc).__name__}: {exc}",
                    )
            except Exception:
                pass
        finally:
            for _ in batch:
                _file_write_queue.task_done()
            if stop_after_batch:
                _file_write_queue.task_done()
                return


def _ensure_file_writer():
    global _file_writer_thread
    thread = _file_writer_thread
    if thread is not None and thread.is_alive():
        return
    with _file_writer_start_lock:
        if _file_writer_thread is not None and _file_writer_thread.is_alive():
            return
        if _file_writer_closed:
            return
        _file_writer_thread = threading.Thread(
            target=_file_writer_loop,
            name="sb-log-writer",
            daemon=False,
        )
        _file_writer_thread.start()


def _enqueue_file(filename: str, line: str, critical: bool = False):
    """普通日志走有界队列；错误/FATAL 同步写入，避免进程异常时丢失。"""
    global _dropped_file_lines
    if critical or _file_writer_closed:
        with _file_write_lock:
            _write_file_sync(filename, line)
        return

    _ensure_file_writer()
    if _file_writer_thread is None or not _file_writer_thread.is_alive():
        with _file_write_lock:
            _write_file_sync(filename, line)
        return
    try:
        _file_write_queue.put_nowait((filename, line))
    except queue.Full:
        with _file_write_lock:
            _dropped_file_lines += 1


def flush_file_logs(timeout: float = 2.0) -> bool:
    """等待普通日志落盘；超时返回 False，不阻塞进程退出。"""
    deadline = time.monotonic() + max(0.0, timeout)
    with _file_write_queue.all_tasks_done:
        while _file_write_queue.unfinished_tasks:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            _file_write_queue.all_tasks_done.wait(remaining)
    return True


def log_writer_status() -> dict:
    """非阻塞日志写入队列快照，供健康检查和线上诊断使用。"""
    thread = _file_writer_thread
    with _file_write_queue.mutex:
        queued = len(_file_write_queue.queue)
        unfinished = _file_write_queue.unfinished_tasks
    with _file_write_lock:
        dropped = _dropped_file_lines
    return {
        "writer_started": thread is not None,
        "writer_alive": bool(thread and thread.is_alive()),
        "queue_size": queued,
        "unfinished": unfinished,
        "queue_max": _FILE_QUEUE_SIZE,
        "dropped": dropped,
        "closed": _file_writer_closed,
    }


def _shutdown_file_logs():
    global _file_writer_closed
    with _file_writer_start_lock:
        if _file_writer_closed:
            return
        _file_writer_closed = True
        thread = _file_writer_thread
    if thread is None or not thread.is_alive():
        return
    flush_file_logs()
    try:
        _file_write_queue.put_nowait(_FILE_QUEUE_STOP)
    except queue.Full:
        # 关闭阶段拒绝继续入队；丢弃尚未处理的普通日志，确保写线程能收到停止信号。
        while True:
            try:
                _file_write_queue.get_nowait()
            except queue.Empty:
                break
            else:
                _file_write_queue.task_done()
        _file_write_queue.put_nowait(_FILE_QUEUE_STOP)
    thread.join(timeout=2.0)


# CPython 会先等待非 daemon 线程，再执行普通 atexit；线程级钩子必须先发 STOP。
_register_thread_exit = getattr(threading, "_register_atexit", None)
if _register_thread_exit is not None:
    _register_thread_exit(_shutdown_file_logs)
else:
    atexit.register(_shutdown_file_logs)


# ── ANSI 颜色 ──
_COLORS = {
    "DEBUG":   "\033[90m",   # 灰色
    "INFO":    "\033[0m",    # 默认
    "SUCCESS": "\033[92m",   # 绿色
    "WARN":    "\033[93m",   # 黄色
    "ERROR":   "\033[91m",   # 红色
    "FATAL":   "\033[41;97m",# 红底白字
}
_RESET = "\033[0m"
_BOLD  = "\033[1m"
_DIM   = "\033[2m"

# ── 模块颜色 ──
_MODULE_COLORS = {
    "slam":   "\033[96m",    # 青色
    "bridge": "\033[95m",    # 洋红
    "robot":  "\033[94m",    # 蓝色
    "nav":    "\033[92m",    # 绿色
    "cmd":    "\033[93m",    # 黄色
    "ros2":   "\033[91m",    # 红色
    "odom":   "\033[36m",    # 暗青
    "twist":  "\033[35m",    # 暗洋红
    "pub":    "\033[33m",    # 暗黄
}

# ── module → 文件映射：module 归类到独立日志文件（error.log 单独处理）──
_MODULE_FILE = {
    "slam": "action_slam",  # map_cmd_group 建图指令（独立文件）
    "nav":  "action_nav",   # nav_cmd_group 导航指令（独立文件）
    "loc":  "action_loc",   # loc_cmd_group 定位指令（独立文件）
    "gridmap": "robot_gridmap",  # /map 话题数据
    "tf2":  "robot_tf",     # /tf 坐标变换
    "ws":   "ws",
    "ws_status": "ws_status",
    "ws_cmd":    "ws_cmd",
    "ws_err":    "ws_err",
    "http": "api",
    "cmd":  "robot_cmd",    # 速度/指令收发
    "ai":   "ai",     # AI / YOLO 检测
    "mqtt": "mqtt",   # MQTT 通信
    "lift": "robot_lift",   # 升降控制
    "debug": "debug", # 调试日志（独立文件）
    "task_run": "task_run",  # 任务执行日志（独立文件）
}


def _log_filename(module: str) -> str:
    """返回该 module 对应的日志文件名（不含扩展名）"""
    return _MODULE_FILE.get(module, "app")

# ── 核心日志函数 ──

_ts_cache = ""
_ts_time = 0
_sep_time = 0


def _ts():
    global _ts_cache, _ts_time
    now = time.time()
    if now - _ts_time >= 0.001:
        _ts_cache = datetime.now().strftime("%H:%M:%S.%f")[:12]
        _ts_time = now
    return _ts_cache


def _write_sep(module: str = None):
    """写入分隔线 (5 秒内防刷)"""
    global _sep_time
    now = time.time()
    if now - _sep_time < 5:
        return
    _sep_time = now
    line = "─" * 72
    print(_DIM + line + _RESET, flush=True)
    _write_file(_log_filename(module or "robot"), line)


def _auto_level(step: str) -> str:
    """根据 step 标签自动推断日志级别"""
    step_upper = step.upper()
    if step_upper in ("FATAL",):
        return "FATAL"
    if step_upper in ("ERROR", "FAIL", "ERR"):
        return "ERROR"
    if step_upper in ("WARN",):
        return "WARN"
    if step_upper in ("START", "STOP", "CONNECT", "DISCONNECT", "CLEANUP", "READY"):
        return "SUCCESS"
    if step_upper in ("RX", "TX", "DEBUG", "MON"):
        return "DEBUG"
    return "INFO"


class _Log:
    """统一日志入口 — 支持 log(module, step, msg) 和 log.info(msg) 等快捷写法"""

    def __call__(self, module: str, step: str, msg: str, file: bool = True,
                 console: bool = True, sep: bool = False, level: str = None):
        """
        Args:
            module:  模块名 (slam / robot / cmd / nav / bridge / ros2 ...)
            step:    步骤标签 (START / STOP / WS / RX / TX / INFO ...)
            msg:     日志内容
            file:    True=写文件到 logs/YYYYMMDD/{module}.log
            console: True=控制台输出（带颜色）
            sep:     True=在日志前插入分隔线
            level:   日志级别 (DEBUG/INFO/SUCCESS/WARN/ERROR/FATAL)，None 则自动推断
        """
        lvl = level or _auto_level(step)
        if not _should_log(lvl):
            return

        if sep:
            _write_sep(module)
        ts = _ts()

        lvl_color = _COLORS.get(lvl, "")
        mod_color = _MODULE_COLORS.get(module, "")

        # ── 控制台输出 ──
        if console:
            is_tx = step.upper() == "TX"
            is_rx = step.upper() == "RX"

            if is_tx or is_rx:
                _write_sep(module)
                if is_rx:
                    line_color = "\033[96m"
                    arrow = "←"
                else:
                    line_color = "\033[92m"
                    arrow = "→"
                brief = msg[:120] + ("…" if len(msg) > 120 else "")
                console_line = (
                    f"\n"
                    f"{line_color}"
                    f"{_DIM}{ts}  [{module:>8s}] {arrow} {brief}"
                    f"{_RESET}"
                    f"\n"
                )
            else:
                console_line = (
                    f"{lvl_color}"
                    f"{_DIM}{ts}  [{module:>8s}] {msg}"
                    f"{_RESET}"
                )
            print(console_line, flush=True)

        # ── 文件写入：归类到 app.log / slam.log ──
        if file:
            file_line = f"[{ts}] [{module:<6s}/{lvl}] {msg}"
            _write_file(_log_filename(module), file_line)

        # ── 错误日志独立汇总──
        if file and lvl in ("ERROR", "FATAL"):
            _write_file("error", f"[{ts}] [{module:<6s}/{lvl}] {msg}")
            flush_file_logs(0.1)

    def info(self, msg: str, module: str = "robot", **kwargs):
        """快捷: INFO 级别日志"""
        self(module, "INFO", msg, **kwargs)

    def warn(self, msg: str, module: str = "robot", **kwargs):
        """快捷: WARN 级别日志"""
        self(module, "WARN", msg, **kwargs)

    def err(self, msg: str, module: str = "robot", traceback: str = None, **kwargs):
        """快捷: ERROR 级别日志

        Args:
            msg: 错误消息
            module: 模块名
            traceback: 完整堆栈字符串，传入后会展开写入 error.log
        """
        if traceback:
            kwargs.setdefault("file", True)
            self(module, "ERROR", msg, **kwargs)
            ts = _ts()
            # Keep the documented ``_write_file`` seam so embedders and tests
            # can replace the sink without reaching into the queue internals.
            _write_file(
                "error",
                f"[{ts}] [app    /FATAL] ── 调用堆栈 ──",
            )
            _write_file("error", traceback)
            flush_file_logs(0.5)
        else:
            self(module, "ERROR", msg, **kwargs)

    def send(self, msg: str, module: str = "robot", **kwargs):
        """快捷: TX 发送日志"""
        self(module, "TX", msg, **kwargs)

    def rece(self, msg: str, module: str = "robot", **kwargs):
        """快捷: RX 接收日志"""
        self(module, "RX", msg, **kwargs)


def log_exception(module: str, exc: BaseException, context: str = "") -> None:
    """统一异常日志 —— 带完整堆栈写入 `logs/<day>/error.log`

    全库 300+ 处 `except Exception` 的**推荐写法**：既保留「降级不崩」的车载语义，
    又把 traceback 留住，避免现场只剩一句 `str(exc)` 无从定位。

    用法（必须拿到异常对象，用 `except Exception as e:` 而不是裸 `except Exception:`）：

        try:
            ...
        except Exception as e:
            log_exception("robot", e, "处理导航指令")

    Args:
        module:  模块名（与 `log()` 的 module 同口径）
        exc:     异常对象
        context: 可选的中文上下文（说明「在做什么时失败」）
    """
    import traceback as _tb

    try:
        stack = "".join(_tb.format_exception(type(exc), exc, exc.__traceback__))
    except Exception:  # 极端情况下格式化失败，至少把消息留下
        stack = f"（堆栈格式化失败）{exc}"

    head = f"{context}：" if context else ""
    log.err(f"{head}{type(exc).__name__}: {exc}", module=module, traceback=stack)


log = _Log()
