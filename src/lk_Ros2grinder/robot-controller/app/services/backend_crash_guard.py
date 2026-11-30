"""后端进程未处理异常上报：落 `sys_app_crash`（err_type=unhandled, module=backend）

见 `.doc/MQTT协议/10-HTTP接口.md` § 异常日志上报：设备异常 / 崩溃（闪退、未处理异常等
**进程级故障**）与常规运行日志分端点上报、各自维护游标。

App 侧的闪退由 App 上报 → 本机路由 `/api/v1/log/crash/report` 落库；**后端进程自身**的
未处理异常同属进程级故障，必须走同一条队列 —— 否则平台只看到 App 崩溃、看不到后端故障。
故这里安装进程级兜底钩子，把异常落进同一张 `sys_app_crash` 表，由现有
`app_crash_upload.upload_loop` 带签到令牌转发到 `/api/RosDeviceLog/error`：

1. `sys.excepthook`  —— 主线程顶层未捕获异常（解释器级兜底）；
2. `threading.excepthook` —— 子线程未捕获异常（Python 3.8+）；
3. `loop.set_exception_handler` —— asyncio 任务 / 回调未处理异常（见 `install_asyncio`）。

三条约束（与 App 侧口径一致）：
- **先落本地、再发网络**：这里只写库，网络由后台任务负责；
- **绝不外抛 + 重入保护**：兜底自身再抛异常会吞掉原始故障；
- `platform_http_host` 未配置时能力自动关闭（`upload_loop` 自行退出），记录只留在本地库。
"""

import json
import sys
import threading
import traceback

from app.database import SysAppCrashEntity, db
from sbkit import log

# 上报条目的模块名（协议 10 § errors[] 条目 module，自由文本，平台不做枚举校验）
_MODULE = "backend"

# 堆栈上限（协议 10 § errors[] 条目：超长由设备侧截断、保留顶部帧；与上传侧同值）
_MAX_STACK = 8000

# 安装标记 / 安装前的钩子（只在放弃兜底时交回，本项目不放弃）
_installed = False
_prev_excepthook = None
_prev_thread_hook = None

# 重入保护：兜底逻辑自身抛异常时不再递归走一遍
_in_handling = threading.local()


def _app_version() -> str:
    """异常发生时的后端版本；取不到回落空串（上传侧再用外层 APP_VERSION 兜底）"""
    try:
        from sbkit.ros.config import APP_VERSION
        return str(APP_VERSION or "")
    except Exception:
        return ""


def _record(source: str, exc_type, exc_value, exc_tb) -> None:
    """把一个未处理异常落进 `sys_app_crash`（err_type=unhandled）—— 本函数**绝不外抛**"""
    if getattr(_in_handling, "busy", False):
        return
    _in_handling.busy = True
    try:
        stack = "".join(traceback.format_exception(exc_type, exc_value, exc_tb))
        if len(stack) > _MAX_STACK:
            stack = stack[:_MAX_STACK]   # 保留顶部帧
        message = f"未处理异常（{source}）：{getattr(exc_type, '__name__', 'Unknown')}: {exc_value}"
        try:
            data_text = json.dumps({"source": source}, ensure_ascii=False)
        except (TypeError, ValueError):
            data_text = "{}"
        row = SysAppCrashEntity()
        row.err_type = "unhandled"
        row.module = _MODULE
        row.code = ""
        row.message = message[:1000]
        row.stack = stack
        row.data = data_text
        row.app_version = _app_version()
        row.before_insert()
        db().insert(row)
        log("backend_crash", "ERROR", message)
    except Exception as e:
        # 兜底失败只能记本地日志；此处再抛会吞掉原始故障
        try:
            log("backend_crash", "ERROR", f"后端未处理异常落库失败: {e}")
        except Exception:
            pass
    finally:
        _in_handling.busy = False


def _sys_hook(exc_type, exc_value, exc_tb):
    """主线程顶层未捕获异常：先落库，再交回原处理器（保证 stderr 现场不丢）"""
    _record("主线程", exc_type, exc_value, exc_tb)
    if _prev_excepthook is not None:
        try:
            _prev_excepthook(exc_type, exc_value, exc_tb)
        except Exception:
            pass


def _thread_hook(args):
    """子线程未捕获异常"""
    name = getattr(getattr(args, "thread", None), "name", "") or "?"
    _record(f"线程 {name}", args.exc_type, args.exc_value, args.exc_traceback)


def install() -> None:
    """安装进程级兜底（主线程 + 子线程）；重复调用无副作用"""
    global _installed, _prev_excepthook, _prev_thread_hook
    if _installed:
        return
    _installed = True
    _prev_excepthook = sys.excepthook
    sys.excepthook = _sys_hook
    if hasattr(threading, "excepthook"):
        _prev_thread_hook = threading.excepthook
        threading.excepthook = _thread_hook
    log("backend_crash", "INIT", "后端未处理异常兜底已安装（主线程 + 子线程）")


def install_asyncio(loop=None) -> None:
    """安装 asyncio 未处理异常处理器（任务 / 回调）—— 须在事件循环运行后调用

    只记录、不改变默认行为：记录后仍交回默认处理器打印，便于现场从 stderr 看原始现场。
    """
    try:
        if loop is None:
            import asyncio
            loop = asyncio.get_running_loop()

        def _loop_handler(loop_, context):
            exc = context.get("exception")
            if exc is not None:
                task = context.get("task")
                source = f"asyncio 任务 {task!r}" if task is not None else "asyncio 回调"
                _record(source, type(exc), exc, exc.__traceback__)
            loop_.default_exception_handler(context)

        loop.set_exception_handler(_loop_handler)
        log("backend_crash", "INIT", "后端未处理异常兜底已安装（asyncio）")
    except Exception as e:
        try:
            log("backend_crash", "WARN", f"asyncio 异常处理器安装失败: {e}")
        except Exception:
            pass


__all__ = ["install", "install_asyncio"]
