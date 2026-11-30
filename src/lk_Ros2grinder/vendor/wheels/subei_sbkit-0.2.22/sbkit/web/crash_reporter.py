"""进程级「未处理错误 / 闪退」即时上报工具类

任何**未被捕获的异常**或**进程异常退出**都要第一时间告诉平台，而不是只留在本地日志里等运维翻。
本类一次安装五类钩子：

  1. 主线程未捕获异常                 → `sys.excepthook`
  2. 子线程未捕获异常                 → `threading.excepthook`
  3. 抛不出去的异常（`__del__` / GC） → `sys.unraisablehook`
  4. asyncio 未处理异常 / 任务异常     → `loop.set_exception_handler`
  5. 硬崩溃（SIGSEGV / SIGABRT …）     → `faulthandler` 把各线程堆栈落盘

第 5 类进程当场就死了，根本来不及跑 Python 代码，故走「落盘 + **下次启动立即上报**」：
崩塌事件不丢，上报时附带崩溃堆栈摘要，报完即删转储文件（`DATA_DIR/crash_dump.txt`）。

上报口径（协议 08 § 告警）：`category=robot` / `code=ROS_CRASH`
（00 § 告警码：ROS 运行环境崩溃 / 主控进程异常退出）。与其它告警同一出口 ——
经 `p08_alert_handler.raise_alert` 立即推 `alertReport`（QoS 1），断线期间自动进离线补发队列；
同时登记 `robot_err` 的 `E_ROSCRASH`，使该告警在 `status.data.robot_err` / `status.data.alarms`
里保持活跃、不被 `p08_alert_handler.sync_alerts` 当「已消失」回收。

上报内容分两层，平台侧一眼能定位、不靠猜：
  · `text`（人读）：`主控进程异常·<来源中文> | <异常类型>: <消息> | 位置 <文件:行 函数> | 版本/设备/已运行`
  · `extra`（结构化）：来源、异常类型与消息、崩溃位置、**崩溃点堆栈链**、发生时刻、
    版本号、设备编号、机型 / 机器人名、主机名、系统与 Python 版本、PID、线程名、进程已运行时长、
    线程数、MQTT / ROS 健康状态、进程 RSS、磁盘剩余 —— 完整堆栈仍走本地 `error.log` 与
    `sys_log_err`（协议 10 HTTP 上报），MQTT 告警只带压缩后的定位信息，避免每拍 status 反复背上大报文。

用法（在进程入口安装一次即可，之后无需各业务模块显式调用）::

    from sbkit.web.crash_reporter import crash_reporter
    crash_reporter.install()                     # 装钩子；顺带补报上次崩溃
    crash_reporter.install(loop=asyncio.get_running_loop())   # 事件循环就绪后绑定
    crash_reporter.report("磁盘写满", kind="manual")           # 业务代码也可主动上报
"""

import faulthandler
import os
import platform
import re
import signal
import sys
import threading
import time
import traceback

from ..common import log
from ..commonIot import util_iso_time

# 进程启动时刻（本模块在 app/__init__.py 的导入期即被加载，≈ 进程启动）—— 用于算「已运行多久」
_PROCESS_START = time.time()

# ── 平台上报口径（协议 00 § 告警码）──
_ALERT_CATEGORY = "robot"
_ALERT_CODE = "ROS_CRASH"        # ROS 运行环境崩溃 / 主控进程异常退出
_INTERNAL_CODE = "E_ROSCRASH"    # robot_err 内部码（p08 已把它桥接成上面的平台码）

# 崩溃转储文件名（落在 DATA_DIR，与 err.json / alert_ledger.json 同级）
_DUMP_FILENAME = "crash_dump.txt"

# 需要兜底的致命信号：进程收到即死，只能靠落盘 + 下次启动补报
_FATAL_SIGNALS = ("SIGSEGV", "SIGBUS", "SIGFPE", "SIGILL", "SIGABRT")

# 同一来源重复上报的节流窗口（秒）—— 抖动的线程 / 任务不该刷爆平台推送
_THROTTLE_S = 5.0

# 崩溃转储带进告警的最大字符数（取尾部 = 崩溃时刻的各线程栈）
_DUMP_TAIL_MAX = 2000

# 上报字段的长度上限 —— 告警会随每拍 status 反复上行，必须压住体积
_MESSAGE_MAX = 300
_STACK_SUMMARY_MAX = 600
_STACK_FRAMES = 3

# 来源 kind → 中文描述（平台/运维一眼看懂是哪类问题）
_SOURCE_TEXT = {
    "main_thread": "主线程未捕获异常",
    "thread": "子线程未捕获异常",
    "unraisable": "异常无法抛出（析构 / GC 期间）",
    "asyncio": "asyncio 任务未处理异常",
    "fatal_signal": "上次运行进程硬崩溃（信号 / 段错误）",
    "manual": "主动上报",
    "unhandled": "未处理错误",
}

# 堆栈里的帧行，两种格式都要认:
#   traceback  : File "app/x.py", line 12, in foo
#   faulthandler: File "/opt/app/x.py", line 12 in foo   （崩溃转储用的就是这个）
_FRAME_RE = re.compile(r'File "([^"]+)", line (\d+),? in (\S+)')

# 路径裁剪：命中这些工程目录就从该目录开始显示，否则只留尾部 2 段
_PROJECT_DIRS = (
    "app/", "business/", "sbRosMqtt/", "sbRosPackage/",
    "sbkit/", "deploy/", "tests/",
)


def _dump_path() -> str:
    """崩溃转储文件路径（延迟取 DATA_DIR，避免导入顺序耦合）"""
    from ..ros.config import DATA_DIR
    return os.path.join(DATA_DIR, _DUMP_FILENAME)


def _format_exc(exc_type, exc_value, exc_tb) -> str:
    """异常三元组 → 完整堆栈文本（格式化本身失败时兜底成一行）"""
    try:
        return "".join(traceback.format_exception(exc_type, exc_value, exc_tb))
    except Exception:
        return f"{exc_type}: {exc_value}"


def _short(value, limit: int) -> str:
    """超长文本截断（保留头部并注明截掉了多少）"""
    text = str(value or "")
    if len(text) <= limit:
        return text
    return text[:limit] + f"…(已截断 {len(text) - limit} 字)"


def _fmt_duration(seconds: float) -> str:
    """秒 → `1d2h3m` / `2h3m` / `3m4s` / `5s`（人读的已运行时长）"""
    sec = int(max(0.0, seconds))
    day, rem = divmod(sec, 86400)
    hour, rem = divmod(rem, 3600)
    minute, sec = divmod(rem, 60)
    if day:
        return f"{day}d{hour}h{minute}m"
    if hour:
        return f"{hour}h{minute}m"
    if minute:
        return f"{minute}m{sec}s"
    return f"{sec}s"


def _frame_of(line: str) -> str:
    """帧行 → `app/x.py:12 foo`（裁掉部署绝对路径前缀，只留工程内相对路径）"""
    m = _FRAME_RE.search(line or "")
    if not m:
        return ""
    path, lineno, func = m.group(1), m.group(2), m.group(3)
    path = path.replace("\\", "/")
    for folder in _PROJECT_DIRS:
        if path.startswith(folder):
            break
        idx = path.find("/" + folder)
        if idx >= 0:
            path = path[idx + 1:]
            break
    else:
        path = "/".join(path.split("/")[-2:])
    return f"{path}:{lineno} {func}"


def _frames_of(tb_text: str) -> list:
    """按出现顺序取出所有帧（`文件:行 函数`）"""
    return [f for f in (_frame_of(ln) for ln in str(tb_text or "").splitlines()) if f]


def _crash_location(tb_text: str) -> str:
    """崩溃点定位

    两种堆栈方向相反：
      · traceback（most recent call last）最后一帧才是抛出点
      · faulthandler 转储（most recent call first）栈顶就是崩溃点
    """
    frames = _frames_of(tb_text)
    if not frames:
        return ""
    if "most recent call first" in str(tb_text or ""):
        return frames[0]
    return frames[-1]


def _stack_summary(tb_text: str) -> str:
    """崩溃点堆栈链（只留最后/最先几帧，够定位又不撑大报文）"""
    text = str(tb_text or "")
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines:
        return ""
    frames = _frames_of(text)
    if not frames:
        return _short(lines[-1], _STACK_SUMMARY_MAX)
    if "most recent call first" in text:
        # 硬崩溃转储：栈顶在前，`崩溃点 ← 调用者`
        summary = " ← ".join(frames[:_STACK_FRAMES])
    else:
        # 普通 traceback：调用在前，`外层 → … → 抛出点 → 异常行`
        summary = " → ".join(frames[-_STACK_FRAMES:])
        if not _frame_of(lines[-1]):
            summary = f"{summary} → {lines[-1]}"
    return _short(summary, _STACK_SUMMARY_MAX)


def _exc_type_of(message: str) -> str:
    """从 `TypeError: xxx` 形式的消息里取异常类名（取不到则空）"""
    head = str(message or "").split(":", 1)[0].strip()
    return head if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.]*", head) else ""


def _proc_rss_mb():
    """进程常驻内存（MB）—— 判断是否 OOM 边缘，取不到返回 None"""
    try:
        with open("/proc/self/statm", "r", encoding="ascii") as f:
            pages = int(f.read().split()[1])
        return round(pages * os.sysconf("SC_PAGE_SIZE") / 1024 / 1024, 1)
    except Exception:
        return None


def _disk_free_mb():
    """数据分区剩余空间（MB）—— 闪退常见原因之一就是写满，取不到返回 None"""
    try:
        from ..ros.config import DATA_DIR
        st = os.statvfs(DATA_DIR)
        return round(st.f_bavail * st.f_frsize / 1024 / 1024)
    except Exception:
        return None


def _runtime_context() -> dict:
    """崩溃时刻的运行上下文（全字段尽力而为，任一项取不到就不带那项）"""
    ctx = {
        "pid": os.getpid(),
        "thread": threading.current_thread().name,
        "uptime_s": round(time.time() - _PROCESS_START, 1),
        "uptime": _fmt_duration(time.time() - _PROCESS_START),
    }
    try:
        from ..ros import config as ros_config
        ctx["app_version"] = ros_config.APP_VERSION
        ctx["device_no"] = ros_config.DEVICE_NO
        ctx["robot_type"] = ros_config.ROBOT_TYPE
        ctx["robot_name"] = ros_config.ROBOT_NAME
    except Exception:
        pass
    try:
        ctx["host"] = platform.node()
        ctx["os"] = f"{platform.system()} {platform.release()}"
        ctx["python"] = platform.python_version()
    except Exception:
        pass
    try:
        ctx["thread_count"] = len(threading.enumerate())
    except Exception:
        pass
    try:
        from ..commonIot import is_connected
        ctx["mqtt_connected"] = bool(is_connected())
    except Exception:
        pass
    try:
        from ..ros import is_ros_healthy
        ctx["ros_healthy"] = bool(is_ros_healthy())
    except Exception:
        pass
    rss = _proc_rss_mb()
    if rss is not None:
        ctx["rss_mb"] = rss
    free = _disk_free_mb()
    if free is not None:
        ctx["disk_free_mb"] = free
    return ctx


def _build_text(kind: str, message: str, location: str, ctx: dict) -> str:
    """人读摘要 —— 平台告警列表 `text` 直接用这一行"""
    parts = [f"主控进程异常·{_SOURCE_TEXT.get(kind, kind)}: {message}"]
    if location:
        parts.append(f"位置 {location}")
    if ctx.get("app_version"):
        parts.append(f"v{ctx['app_version']}")
    if ctx.get("device_no"):
        parts.append(f"设备 {ctx['device_no']}")
    # 补报的硬崩溃说的是「上一次进程」，当前进程的 uptime 会误导，故不拼
    if ctx.get("uptime") and kind != "fatal_signal":
        parts.append(f"已运行 {ctx['uptime']}")
    return _short(" | ".join(parts), 500)


class CrashReporter:
    """未处理错误 / 闪退 → 平台即时上报（线程安全、幂等、自身绝不抛异常）"""

    def __init__(self):
        self._lock = threading.RLock()
        self._installed = False
        self._last = {}            # 节流表：(kind, message) → 上次上报时刻
        self._dump_file = None     # faulthandler 的落盘句柄，须全程持有引用
        self._orig_excepthook = None
        self._orig_thread_hook = None
        self._orig_unraisable_hook = None

    # ══════════════════════════════════════════════════════════
    #  安装
    # ══════════════════════════════════════════════════════════

    def install(self, loop=None):
        """安装全部钩子（幂等）；`loop` 非空时同时绑定 asyncio 异常处理器"""
        with self._lock:
            if self._installed:
                if loop is not None:
                    self.bind_loop(loop)
                return
            self._installed = True
        self._install_excepthook()
        self._install_thread_hook()
        self._install_unraisable_hook()
        self._report_pending_dump()      # 先补报上次崩溃，再重建本次的转储文件
        self._install_faulthandler()
        if loop is not None:
            self.bind_loop(loop)
        log("crash", "START", "崩溃 / 未处理错误上报已启用（MQTT alertReport）")

    def bind_loop(self, loop):
        """绑定 asyncio 事件循环的异常处理器（未处理任务异常走这里）"""
        try:
            loop.set_exception_handler(self._on_asyncio_exc)
        except Exception as e:
            log("crash", "WARN", f"asyncio 异常处理器绑定失败: {e}")

    def _install_excepthook(self):
        """主线程未捕获异常"""
        try:
            self._orig_excepthook = sys.excepthook
            sys.excepthook = self._on_uncaught
        except Exception as e:
            log("crash", "WARN", f"sys.excepthook 安装失败: {e}")

    def _install_thread_hook(self):
        """子线程未捕获异常（含 ROS executor 之外的各 daemon 线程）"""
        if not hasattr(threading, "excepthook"):
            return
        try:
            self._orig_thread_hook = threading.excepthook
            threading.excepthook = self._on_thread_exc
        except Exception as e:
            log("crash", "WARN", f"threading.excepthook 安装失败: {e}")

    def _install_unraisable_hook(self):
        """无法抛出的异常（`__del__` / 析构期）"""
        if not hasattr(sys, "unraisablehook"):
            return
        try:
            self._orig_unraisable_hook = sys.unraisablehook
            sys.unraisablehook = self._on_unraisable
        except Exception as e:
            log("crash", "WARN", f"sys.unraisablehook 安装失败: {e}")

    def _install_faulthandler(self):
        """硬崩溃兜底：致命信号触发时把各线程堆栈写进转储文件

        `faulthandler.enable()` 保留默认行为（也写 stderr，systemd journal 里有第二份）；
        逐个致命信号再登记到转储文件 —— 这两件事不冲突，前者是全局兜底、后者给下次启动取证用。
        """
        try:
            faulthandler.enable()
        except Exception as e:
            log("crash", "WARN", f"faulthandler 启用失败: {e}")
        try:
            self._dump_file = open(_dump_path(), "w", encoding="utf-8", errors="replace")
        except OSError as e:
            self._dump_file = None
            log("crash", "WARN", f"崩溃转储文件不可用（硬崩溃将只进 journal）: {e}")
            return
        for name in _FATAL_SIGNALS:
            sig = getattr(signal, name, None)
            if sig is None:            # 平台/系统不支持该信号（如 Windows 无 SIGBUS）
                continue
            try:
                faulthandler.register(sig, file=self._dump_file, all_threads=True, chain=False)
            except Exception as e:
                log("crash", "WARN", f"{name} 崩溃转储注册失败: {e}")

    # ══════════════════════════════════════════════════════════
    #  钩子实现（一律先上报、再转交原钩子，绝不让原行为变样）
    # ══════════════════════════════════════════════════════════

    def _on_uncaught(self, exc_type, exc_value, exc_tb):
        try:
            self.report(
                f"{exc_type.__name__}: {exc_value}",
                kind="main_thread",
                traceback_text=_format_exc(exc_type, exc_value, exc_tb),
            )
        except Exception:
            pass
        if self._orig_excepthook is not None:
            self._orig_excepthook(exc_type, exc_value, exc_tb)

    def _on_thread_exc(self, args):
        try:
            thread = getattr(args, "thread", None)
            self.report(
                f"{args.exc_type.__name__}: {args.exc_value}",
                kind="thread",
                traceback_text=_format_exc(args.exc_type, args.exc_value, args.exc_traceback),
                extra={"thread_name": getattr(thread, "name", "") or "",
                       "thread_id": getattr(thread, "ident", None),
                       "thread_daemon": bool(getattr(thread, "daemon", False))},
            )
        except Exception:
            pass
        if self._orig_thread_hook is not None:
            self._orig_thread_hook(args)

    def _on_unraisable(self, args):
        try:
            self.report(
                f"{args.exc_type.__name__}: {args.exc_value}",
                kind="unraisable",
                traceback_text=_format_exc(args.exc_type, args.exc_value, args.exc_traceback),
                extra={"err_msg": str(getattr(args, "err_msg", "") or ""),
                       "object": _short(repr(getattr(args, "object", "")), 200)},
            )
        except Exception:
            pass
        if self._orig_unraisable_hook is not None:
            self._orig_unraisable_hook(args)

    def _on_asyncio_exc(self, loop, context):
        """asyncio 未处理异常照默认行为会只打日志 —— 这里改为同时上报平台"""
        try:
            exc = context.get("exception")
            if exc is not None:
                message = f"{type(exc).__name__}: {exc}"
                tb_text = _format_exc(type(exc), exc, exc.__traceback__)
            else:
                message = str(context.get("message") or "asyncio 未处理异常")
                tb_text = ""
            task = context.get("task")
            self.report(message, kind="asyncio", traceback_text=tb_text,
                        extra={"handle": _short(repr(context.get("handle")), 200),
                               "task": _short(repr(task), 200),
                               "task_name": (task.get_name() if hasattr(task, "get_name") else ""),
                               "future": _short(repr(context.get("future")), 200)})
        except Exception:
            pass

    # ══════════════════════════════════════════════════════════
    #  上报
    # ══════════════════════════════════════════════════════════

    def report(self, message, kind="unhandled", traceback_text="", extra=None):
        """立即上报一条崩溃 / 未处理错误；返回告警对象（被节流或上报失败时返回 None）

        三个出口同时走，任一处失败不影响其余：
          1. 本地 `logs/YYYYMMDD/error.log`（含完整堆栈，现场排障用）
          2. 本地错误日志库 `sys_log_err`（App「错误日志」页 + 协议 10 HTTP 批量上报，完整堆栈在此）
          3. 平台 MQTT `alertReport`（**即时**通道，断线自动进离线补发队列；带定位信息与运行上下文）
        """
        message = _short(message, _MESSAGE_MAX)
        key = (kind, message)
        now = time.time()
        with self._lock:
            if now - self._last.get(key, 0.0) < _THROTTLE_S:
                return None
            self._last[key] = now

        # ── 组装完整报文字段 ──
        ctx = _runtime_context()
        location = _crash_location(traceback_text)
        exc_type = _exc_type_of(message)
        detail = {
            "source": kind,                                   # 机器可读来源
            "source_text": _SOURCE_TEXT.get(kind, kind),      # 中文来源
            "message": message,                               # 原始错误消息
            "exception_type": exc_type,                       # 异常类名（便于平台归类统计）
            "location": location,                             # 崩溃点 文件:行 函数
            "stack_summary": _stack_summary(traceback_text),   # 崩溃点堆栈链（最后几帧）
            "occurred_at": util_iso_time(now),
        }
        detail.update(ctx)
        if kind == "fatal_signal":
            # 补报的是「上一次进程」，当前进程的运行时长没有参考意义，去掉免得误读
            detail.pop("uptime", None)
            detail.pop("uptime_s", None)
        for k, v in (extra or {}).items():
            detail.setdefault(k, v)
        text = _build_text(kind, message, location, ctx)

        # 1) 本地日志（error.log 带完整堆栈 + 控制台）
        try:
            log.err(text, module="crash", traceback=traceback_text or None)
        except Exception:
            pass

        # 2) 本地错误日志库（完整堆栈入库 → 协议 10 HTTP 上报给平台；DB 未就绪时静默跳过）
        try:
            from .operation_log import log_error
            log_error(module="crash", error_message=text,
                      error_type=exc_type or kind,
                      stack_trace=traceback_text or None,
                      level="FATAL", extra_info=detail)
        except Exception:
            pass

        # 3) 登记内部错误码 —— p08.sync_alerts 按 robot_err 评估告警存续，
        #    不登记就会被下一次 status 节拍当「已消失」回收掉。
        try:
            from ..ros.state.robot_err import robot_err
            robot_err.add_fault(_INTERNAL_CODE, text)
        except Exception as e:
            log("crash", "WARN", f"登记内部错误码失败: {e}")

        # 4) 平台即时上报（alertReport）
        try:
            from ..cloud.alert import raise_alert
            return raise_alert(
                _ALERT_CATEGORY, _ALERT_CODE, "critical", text, extra=detail)
        except Exception as e:
            log("crash", "ERROR", f"平台上报失败（已留本地日志与台账）: {e}")
            return None

    # ══════════════════════════════════════════════════════════
    #  上次运行硬崩溃的补报
    # ══════════════════════════════════════════════════════════

    def _report_pending_dump(self):
        """启动时检查崩溃转储 —— 有内容说明上次是硬崩溃，立即补报并清理"""
        path = _dump_path()
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                dump = f.read().strip()
        except FileNotFoundError:
            return
        except OSError as e:
            log("crash", "WARN", f"读取崩溃转储失败: {e}")
            return
        if not dump:
            try:
                os.remove(path)
            except OSError:
                pass
            return

        try:
            mtime = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(path)))
        except OSError:
            mtime = ""
        # 转储首行是 faulthandler 的结论，如 `Fatal Python error: Segmentation fault`
        headline = ""
        for line in dump.splitlines():
            if line.strip():
                headline = line.strip()
                break
        tail = dump[-_DUMP_TAIL_MAX:]
        message = (f"{headline or '进程异常退出'}（崩溃时间 {mtime or '未知'}，"
                   f"转储 {len(dump)} 字节）")
        self.report(message, kind="fatal_signal", traceback_text=tail,
                    extra={"dump_headline": headline, "dump_mtime": mtime,
                           "dump_bytes": len(dump), "dump_file": path,
                           "dump_tail": tail})
        try:
            os.remove(path)
        except OSError:
            pass


# ── 全局单例 ──
crash_reporter = CrashReporter()


def install(loop=None):
    """便捷入口：安装钩子（等价 `crash_reporter.install(loop)`）"""
    crash_reporter.install(loop)


__all__ = ["CrashReporter", "crash_reporter", "install"]
