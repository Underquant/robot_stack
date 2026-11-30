import asyncio
import json
import os
import shlex
import subprocess
import tempfile
import logging
import time
import uuid
import urllib.error
import urllib.parse
import urllib.request

from fastapi import APIRouter, Depends, Request

from app.utils import AppError

from app.config import APP_VERSION, APP_NAME, UPGRADE_API_URL, PLATFORM_OTA_BASE
from app.utils import OperationLogger
from app.utils.robot_helpers import mode_label
from sbkit.ros import DEVICE_ID, DEVICE_NO, RobotMode, robot_state
from sbkit import get_current_user, get_optional_user, ok_result, err_result

router = APIRouter(prefix="/api/v1/system")
logger = logging.getLogger(__name__)

_UPDATE_STATUS_FILE = os.path.join(tempfile.gettempdir(), "robot-controller-update-status.json")

# 车机自带升级脚本：平台 OTA 只负责「建单 + 给取包直链」，下载 / 校验 / 刷写 / 重启 / 回滚
# 全在本机完成（见 _launch_apply_detached）。
_UPDATE_SCRIPT = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "deploy", "update.sh",
)
_INSTALL_DIR = os.path.dirname(os.path.dirname(_UPDATE_SCRIPT))

# ── 脚本执行（POST /api/v1/system/exec）──
# 调试/运维用：请求体直接带脚本内容，落临时文件后由对应解释器执行。
#   type=bash  → bash  <file>
#   type=python→ python3 <file>
# detached=false 同步等结果（回 exit_code/stdout/stderr，超时上限 _EXEC_TIMEOUT_MAX）；
# detached=true  独立 systemd 单元后台跑（回单元名与日志路径，脚本跑完自删）。
_EXEC_DIR = os.path.join(tempfile.gettempdir(), "robot-script-exec")
_EXEC_INTERPRETERS = {
    "bash": ("bash", ".sh"),
    "python": ("python3", ".py"),
}
_EXEC_ALIASES = {
    "bash": "bash", "sh": "bash", "shell": "bash", "shellscript": "bash",
    "python": "python", "python3": "python", "py": "python",
}
_EXEC_TIMEOUT_DEFAULT = 30      # 秒
_EXEC_TIMEOUT_MAX = 300         # 秒，同步执行上限
_EXEC_OUTPUT_LIMIT = 64 * 1024  # 单路（stdout/stderr）回包字节上限
_EXEC_CONTENT_LIMIT = 1024 * 1024  # 脚本内容上限 1MB
_EXEC_READ_LIMIT_DEFAULT = 64 * 1024   # GET /exec/log 单次返回字节数
_EXEC_READ_LIMIT_MAX = 1024 * 1024     # GET /exec/log 单次上限 1MB


def _decode_output(raw) -> str:
    """bytes → 文本并按上限截断（超限追加省略标记）"""
    if not raw:
        return ""
    text = raw.decode("utf-8", "replace") if isinstance(raw, bytes) else str(raw)
    if len(text) > _EXEC_OUTPUT_LIMIT:
        text = text[:_EXEC_OUTPUT_LIMIT] + f"\n…（输出超过 {_EXEC_OUTPUT_LIMIT} 字节，已截断）"
    return text


def _write_script_file(script_type: str, content: str) -> str:
    """脚本内容落临时文件 → 绝对路径（同一时刻多次调用互不覆盖）"""
    _interp, ext = _EXEC_INTERPRETERS[script_type]
    os.makedirs(_EXEC_DIR, exist_ok=True)
    path = os.path.join(_EXEC_DIR, f"script_{int(time.time())}_{uuid.uuid4().hex[:8]}{ext}")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(content)
    return path


def _persist_exec_log(stdout_raw, stderr_raw) -> str:
    """把完整输出落盘（stdout + stderr 合并，带分隔标记）→ 日志绝对路径

    仅在同步执行输出超限（被 _decode_output 截断）时调用，供 GET /exec/log 分段捞回。
    """
    os.makedirs(_EXEC_DIR, exist_ok=True)
    path = os.path.join(_EXEC_DIR, f"out_{int(time.time())}_{uuid.uuid4().hex[:8]}.log")
    out = stdout_raw or b""
    err = stderr_raw or b""
    with open(path, "wb") as f:
        f.write(b"===== STDOUT =====\n")
        f.write(out)
        if not out.endswith(b"\n"):
            f.write(b"\n")
        f.write(b"===== STDERR =====\n")
        f.write(err)
        if not err.endswith(b"\n"):
            f.write(b"\n")
    return path


def _run_script_sync(script_type: str, path: str, timeout: int) -> dict:
    """同步执行脚本 → {exit_code, stdout, stderr, timed_out, duration, truncated, log}

    subprocess.run 的 timeout 到点只杀直接子进程（孙进程可能残留），调试用途可接受。
    用完即删脚本文件；输出被截断时把完整输出另存为日志（log 指向该文件，未截断为 None），
    调用方可再用 GET /exec/log 按 offset/limit 分段读取。
    """
    interp = _EXEC_INTERPRETERS[script_type][0]
    started = time.time()
    timed_out = False
    try:
        proc = subprocess.run(
            [interp, path], capture_output=True, timeout=timeout,
        )
        exit_code = proc.returncode
        stdout_raw, stderr_raw = proc.stdout, proc.stderr
    except subprocess.TimeoutExpired as e:
        timed_out = True
        exit_code = -1
        stdout_raw, stderr_raw = e.stdout, e.stderr
        stderr_raw = (stderr_raw or b"") + f"\n超出 {timeout}s 超时，已终止（子进程可能残留）".encode()
    except Exception as e:
        exit_code = -1
        stdout_raw, stderr_raw = b"", f"执行异常: {e}".encode()
    finally:
        try:
            os.remove(path)
        except OSError:
            pass

    truncated = (len(stdout_raw or b"") > _EXEC_OUTPUT_LIMIT
                 or len(stderr_raw or b"") > _EXEC_OUTPUT_LIMIT)
    log_path = None
    if truncated:
        try:
            log_path = _persist_exec_log(stdout_raw, stderr_raw)
        except OSError as e:
            logger.warning(f"[system] 脚本完整输出落盘失败: {e}")

    return {
        "exit_code": exit_code,
        "stdout": _decode_output(stdout_raw),
        "stderr": _decode_output(stderr_raw),
        "timed_out": timed_out,
        "duration": round(time.time() - started, 3),
        "truncated": truncated,
        "log": log_path,
    }


def _launch_script_detached(script_type: str, path: str) -> tuple:
    """独立 systemd 单元里后台执行脚本 → (是否已启动, 单元名或失败原因)

    与 _launch_apply_detached 同一范式：脚本若要重启 robot-controller，作为本服务子进程
    会被 KillMode=control-group 一起杀掉，故用 systemd-run 起独立 transient 单元。
    输出重定向到 _EXEC_DIR 下的日志文件，脚本结束后自删临时脚本（--collect 自动回收单元）。
    """
    interp = _EXEC_INTERPRETERS[script_type][0]
    log_path = os.path.join(_EXEC_DIR, f"exec_{int(time.time())}_{uuid.uuid4().hex[:8]}.log")
    unit = f"robot-controller-exec-{int(time.time())}"
    inner = (
        f"{interp} {shlex.quote(path)} > {shlex.quote(log_path)} 2>&1; "
        f"rm -f {shlex.quote(path)}"
    )
    try:
        proc = subprocess.run(
            ["systemd-run", "--collect", f"--unit={unit}", "bash", "-c", inner],
            capture_output=True, text=True, timeout=15,
        )
    except FileNotFoundError:
        proc = None
    except Exception as e:
        proc = None
        logger.error(f"[system] 脚本执行 systemd-run 调用异常: {e}", exc_info=True)

    if proc is not None and proc.returncode == 0:
        return True, {"unit": unit, "log": log_path}

    reason = (proc.stderr or proc.stdout or "").strip() if proc is not None else "系统无 systemd-run"

    # 兜底：无 systemd-run 时用 setsid 脱离会话（仍在服务 cgroup 内，重启可能被带走，尽力而为）
    try:
        subprocess.Popen(
            ["setsid", "bash", "-c", inner],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        logger.warning(f"[system] systemd-run 不可用（{reason}），已用 setsid 兜底执行脚本")
        return True, {"unit": "setsid-fallback", "log": log_path}
    except Exception as e:
        try:
            os.remove(path)
        except OSError:
            pass
        return False, f"systemd-run 失败（{reason}）；setsid 兜底亦失败: {e}"


def _read_exec_log(path: str, offset: int, limit: int) -> dict:
    """按 offset/limit 分段读取 exec 日志 → {path, size, offset, bytes, eof, content}

    只允许读取 _EXEC_DIR 目录内的文件（realpath 前缀校验），防止借该接口读任意文件。
    offset 是**字节**偏移；起点超过文件末尾则回空内容且 eof=true。
    """
    base = os.path.realpath(_EXEC_DIR)
    real = os.path.realpath(path or "")
    if not path or (real != base and not real.startswith(base + os.sep)):
        raise AppError(status_code=400, message=f"path 必须是 {_EXEC_DIR} 下的日志文件")
    if not os.path.isfile(real):
        raise AppError(status_code=404, message="日志文件不存在")

    size = os.path.getsize(real)
    offset = max(0, min(int(offset), size))
    limit = max(1, min(int(limit), _EXEC_READ_LIMIT_MAX))
    with open(real, "rb") as f:
        f.seek(offset)
        data = f.read(limit)
    return {
        "path": real,
        "size": size,
        "offset": offset,
        "bytes": len(data),
        "eof": offset + len(data) >= size,
        "content": data.decode("utf-8", "replace"),
    }


# ── 平台 OTA 端点（RosDeviceOta，协议 10 § OTA 端点）──
# App 的「检查更新 / 立即升级」经车机中转调这里：车机才是平台建档的那台设备（DEVICE_NO）。
#   check   GET  只读，问「有没有新版」，不建单（未点升级时 url / otaNo 为 null）
#   upgrade POST 建升级单并回**取包直链**（url + otaNo），已有进行中的单则复用不重复建
# 前缀取 platform_http_host（路径由协议固定，设备不拼路径）；取包直链由平台现给。
# 取包与平台无关 MQTT：拿到 url 后本机直接 HTTP GET（匿名、按票据）。
# version 参数是**车机当前版本**（平台拿它判该不该升），不是本地要发的新版本。
PLATFORM_OTA_CHECK_URL = f"{PLATFORM_OTA_BASE}/check"
PLATFORM_OTA_UPGRADE_URL = f"{PLATFORM_OTA_BASE}/upgrade"
_PLATFORM_OTA_TIMEOUT = 15


def read_update_status() -> dict:
    """读取升级状态文件。

    状态由升级脚本落盘（/tmp，重启即清）⟹「无文件」= 尚无升级动作，属正常 idle
    而**不是**错误；若回错误，消费方会把「还没升过级」当失败处理。

    本函数是 /update/status 与 WS 的 upgrade_status 推送共用的唯一出口，保证
    两条通道对同一份文件给出相同判定。
    """
    if not os.path.isfile(_UPDATE_STATUS_FILE):
        return {"status": "idle", "message": "等待操作", "time": ""}
    try:
        with open(_UPDATE_STATUS_FILE, "r") as f:
            return json.load(f)
    except Exception:
        return {"status": "error", "message": "无法读取升级状态", "time": ""}


def read_app_upgrade_status() -> dict:
    """读取车机本地升级状态。"""
    return read_update_status()


def _platform_ota_call(url: str, method: str) -> dict:
    """调平台 OTA 接口 → 平台回包 `{"status": bool, "msg": str, "data": {...}}`

    deviceNo 用硬件绑定号 DEVICE_NO（15 位、前缀 90，与平台建档的编号一致），version 用
    APP_VERSION。POST 必须带零长 body —— 平台前置网关对没有 body 的 POST 回 411
    Length Required。网络/HTTP 层失败一律抛 AppError(502)，路由层不必碰 urllib。
    """
    if not PLATFORM_OTA_BASE:
        raise AppError(status_code=502, message="未配置 platform_http_host，平台 HTTP 能力已关闭")
    query = urllib.parse.urlencode({"deviceNo": DEVICE_NO, "version": APP_VERSION})
    req = urllib.request.Request(
        f"{url}?{query}",
        data=b"" if method == "POST" else None,
        method=method,
    )
    try:
        with urllib.request.urlopen(req, timeout=_PLATFORM_OTA_TIMEOUT) as resp:
            return json.loads(resp.read().decode("utf-8", "replace"))
    except urllib.error.HTTPError as e:
        raise AppError(status_code=502, message=f"平台升级服务器返回 HTTP {e.code}")
    except Exception as e:
        raise AppError(status_code=502, message=f"无法连接平台升级服务器: {e}")


def _platform_ota_check() -> dict:
    """问平台本机有无可升级版本 → 平台的 data 段

    「目标版本低于当前版本，平台不推荐降级」这类是 status=true 的正常结论（hasUpgrade
    = false），只有 status=false 才算调用失败。
    """
    payload = _platform_ota_call(PLATFORM_OTA_CHECK_URL, "GET")
    if not payload.get("status"):
        raise AppError(status_code=502, message=payload.get("msg") or "平台检测升级失败")
    return payload.get("data") or {}


def _platform_ota_upgrade() -> dict:
    """请平台建升级单 → 平台的 data 段（含取包直链 url / otaNo / sha256 / targetVersion）

    平台不会经 MQTT 推包：`upgrade` 的产出就是这张单 + 直链，取包由本机 HTTP 完成
    （见 _launch_apply_detached）。已有进行中的单时平台复用该单、不重复建。
    """
    payload = _platform_ota_call(PLATFORM_OTA_UPGRADE_URL, "POST")
    if not payload.get("status"):
        raise AppError(status_code=502, message=payload.get("msg") or "平台下发升级失败")
    return payload.get("data") or {}


def _launch_apply_detached(url: str, sha256: str, size: int = 0) -> tuple:
    """在独立 systemd 单元里按平台直链下载并刷写 → (是否已启动, 单元名或失败原因)

    升级末尾会 `systemctl restart robot-controller`，而 systemd 默认 KillMode=control-group：
    会把单元 cgroup 内的进程全部杀掉。脚本若是本服务的子进程，会在重启瞬间被带走 ——
    之后的健康检查、状态落盘、失败回滚都不会执行（表现为「升级卡在 updating」或半成品）。
    故用 systemd-run 起一个独立 transient 单元（--collect 结束后自动回收）来跑脚本。

    sha256 由平台在 /upgrade 回包里声明，经 ROBOT_OTA_PKG_SHA256 传给升级脚本做**哈希绑定**
    （平台包不带 .sig，update.sh 只认这一种放行方式）；为空则退化为要求包自带签名。
    size（平台的 packageSize）供升级脚本算下载百分比 —— wget 自己的 dot 进度重定向到文件后
    只在结束时刷一行，逐秒采样抓不到，只能靠「已下载字节 / 总字节」。
    """
    unit = f"robot-controller-update-{int(time.time())}"
    env = []
    if sha256:
        env.append(f"--setenv=ROBOT_OTA_PKG_SHA256={sha256}")
    if size > 0:
        env.append(f"--setenv=ROBOT_OTA_PKG_SIZE={size}")
    cmd = [
        "systemd-run", "--collect", f"--unit={unit}",
        f"--property=WorkingDirectory={_INSTALL_DIR}",
        *env,
        "bash", _UPDATE_SCRIPT, "--download", url,
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    except FileNotFoundError:
        proc = None
    except Exception as e:
        proc = None
        logger.error(f"[system] systemd-run 调用异常: {e}", exc_info=True)

    if proc is not None and proc.returncode == 0:
        return True, unit

    reason = (proc.stderr or proc.stdout or "").strip() if proc is not None else "系统无 systemd-run"

    # 兜底：无 systemd-run 时用 setsid 脱离会话（仍在服务 cgroup 内，重启可能被带走，尽力而为）
    try:
        env_map = dict(os.environ)
        if sha256:
            env_map["ROBOT_OTA_PKG_SHA256"] = sha256
        if size > 0:
            env_map["ROBOT_OTA_PKG_SIZE"] = str(size)
        subprocess.Popen(
            ["setsid", "bash", _UPDATE_SCRIPT, "--download", url],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            env=env_map, start_new_session=True,
        )
        logger.warning(f"[system] systemd-run 不可用（{reason}），已用 setsid 兜底启动升级")
        return True, "setsid-fallback"
    except Exception as e:
        return False, f"systemd-run 失败（{reason}）；setsid 兜底亦失败: {e}"


@router.get("/version")
async def system_version(current_user: dict = Depends(get_optional_user)):
    """获取系统版本信息 + **上次检查/升级的结果**（只读，不查平台）

    2026-09-24: 不再在这里跑 `update.sh --check`。本接口会被 App 启动预加载、进设置页、
    进升级页反复拉取，跑检查等于「车机自己开机检测」——既产生外网请求，又会把正在进行的
    升级进度覆写掉。检测改由 **App 显式请求**（POST /update/check）或**平台经 MQTT 下发**
    触发；这里只把脚本已落盘的结果如实回给调用方。
    """
    info = {
        "version": APP_VERSION,
        "app_name": APP_NAME,
        "device_id": DEVICE_ID,
        "upgrade_api_url": UPGRADE_API_URL,
        "update_available": False,
        "remote_version": "",
        "update_status": "unknown",
        "update_message": "",
    }
    status = read_update_status()
    info["update_status"] = status.get("status", "unknown")
    info["update_message"] = status.get("message", "")
    # 脚本查到新版本会落成 update-available（目标版本写在 message 里，如「发现新版本: 2.0.163」），
    # 故 remote_version 留空 —— App 侧对空串已有「有新版本 X / 有更新」兜底展示。
    info["update_available"] = info["update_status"] == "update-available"
    return ok_result(info)


@router.get("/selfcheck")
async def system_selfcheck(current_user: dict = Depends(get_optional_user)):
    """环境自检 — 一次返回通讯链路 / 传感器与底盘 / ROS 服务 / 站点数据与系统资源

    只读接口：仅采集状态，不触发任何 ROS 指令。同步探测（/proc、磁盘、温度、
    日志 tail）通过 asyncio.to_thread 卸载，不阻塞事件循环。

    本地界面触发的自检**同样走 HTTP 上报**（source=local，协议 12 § 设备侧口径）——
    这里把已取到的结果交自检上报队列后台补传，不影响本次同步返回。
    """
    from sbkit.web.selfcheck import run_selfcheck
    result = await asyncio.to_thread(run_selfcheck)
    from app.services import selfcheck_report
    selfcheck_report.report_result(result, selfcheck_report.SOURCE_LOCAL)
    return ok_result(result)


@router.post("/selfcheck/repair")
async def system_selfcheck_repair(request: Request, current_user: dict = Depends(get_current_user)):
    """一键修复 — 按当前自检结论执行可自动处理的恢复动作

    与自检不同这是**写操作**（拉起进程 / 重启 ROS / 重启主控 / 删旧日志），故要求登录并记
    操作日志。执行体整体卸载到线程池（同步探测与 subprocess 都阻塞）。

    若修复方案里含「重启主控」，本进程即将被结束 —— 回包先发出去，实际重启交给独立
    systemd 单元延迟触发（见 selfcheck_repair._schedule_service_restart）；此时 data 里的
    service_restart=true 且 selfcheck 为空，App 应等重连后再刷新自检。
    """
    from sbkit.web.selfcheck_repair import run_repair

    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")
    data = await asyncio.to_thread(run_repair)

    actions = data.get("actions") or []
    summary = "，".join(
        f"{a.get('name')}"
        f"{'成功' if a.get('status') == 'done' else ('失败' if a.get('status') == 'fail' else '跳过')}"
        for a in actions
    ) or "无动作"
    if any(a.get("status") == "fail" for a in actions):
        await op_log("环境自检一键修复", result=1, error_message=summary)
    else:
        await op_log(f"环境自检一键修复（{summary}）")
    return ok_result(data)


@router.post("/update/check")
async def system_update_check(request: Request, current_user: dict = Depends(get_current_user)):
    """检查更新 — 经车机中转问平台（App 的「检查更新」按钮）

    回包 data 段与 App 的 UpdateCheckData 对齐：current_version / remote_version /
    update_available / changelog。平台不下发更新说明，changelog 恒为空串。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")
    try:
        data = await asyncio.to_thread(_platform_ota_check)
    except AppError as e:
        await op_log("检查系统更新", result=1, error_message=str(e.detail))
        raise
    await op_log("检查系统更新")
    # 「有没有新版」看 hasNewVersion，**不能**看 hasUpgrade —— 实测（2026-09-24）：
    #   未建单：hasUpgrade=false / hasNewVersion=true / targetVersion=2.0.165 / url=null
    #   建单后：hasUpgrade=true  / 回可取包直链（upgrade 建单，check 也带 url）
    # 即 hasUpgrade 是「有可取包的**升级单**」，hasNewVersion 才是「平台**有更高版本**」。
    # 用 hasUpgrade 当门禁会死锁：没建单 → 按钮永远灰着 → 永远建不了单。
    return ok_result({
        "current_version": data.get("currentVersion") or APP_VERSION,
        "remote_version": data.get("targetVersion") or "",
        "update_available": bool(data.get("hasNewVersion")),
        "changelog": "",
    })


@router.post("/update/apply")
async def system_update_apply(request: Request, current_user: dict = Depends(get_current_user)):
    """触发系统升级 — 请平台建单，拿直链在本机 HTTP 取包并刷写（App 的「立即升级」按钮）

    平台不给取包直链就是「无包可升」（如本机已是最新），此时不下发任何东西。
    升级脚本在独立 systemd 单元里跑（见 _launch_apply_detached）：受理即返回，进度由 WS 的
    upgrade_status 推送（broadcast_upgrade_status 观察状态文件变化后主动推），排障仍可查
    /update/status。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")

    if not os.path.isfile(_UPDATE_SCRIPT):
        await op_log("触发系统升级", result=1, error_message="升级脚本不存在")
        raise AppError(status_code=500, message="升级脚本不存在")

    # 已在升级中（状态文件存在且为 updating）→ 直接拒绝，不再重复下发
    if read_update_status().get("status") == "updating":
        await op_log("触发系统升级", result=1, error_message="正在升级中")
        return err_result("正在升级中，请等待完成")

    # 空闲门禁：升级要重启服务、期间整机不可用（作业/导航/建图/手动/充电中一律拒绝）。
    # 判据与平台 MQTT 通道保持一致（sbRosMqtt/src/p09_firmware_handler.py 门禁 1，只放行 idle）
    # —— 两条入口只挡一条，等于没挡。
    if robot_state.robot_mode != RobotMode.IDLE:
        await op_log("触发系统升级", result=1,
                     error_message=f"机器人当前模式 {mode_label()}，非空闲")
        return err_result(f"机器人当前模式：{mode_label()}，仅空闲时可升级")

    try:
        data = await asyncio.to_thread(_platform_ota_upgrade)
    except AppError as e:
        await op_log("触发系统升级", result=1, error_message=str(e.detail))
        raise

    url = data.get("url") or ""
    target = data.get("targetVersion") or ""
    if not url:
        msg = f"平台未提供升级包（当前 {APP_VERSION}"
        msg += f"，最新 {target}）" if target else "）"
        await op_log("触发系统升级", result=1, error_message=msg)
        return err_result(msg)

    started, detail = await asyncio.to_thread(
        _launch_apply_detached, url, data.get("sha256") or "", int(data.get("packageSize") or 0))
    if not started:
        await op_log("触发系统升级", result=1, error_message=detail)
        raise AppError(status_code=500, message=f"升级启动失败: {detail}")

    logger.info(f"[system] 升级已启动: {detail} → {target or url}")
    await op_log("触发系统升级")
    return ok_result(message=f"开始升级到 {target}" if target else "升级已触发，进度将由主控推送")


@router.get("/update/status")
async def system_update_status(current_user: dict = Depends(get_current_user)):
    """查询升级进度（网页端 / 排障用；App 改由 WS 的 upgrade_status 帧推送）"""
    status = read_update_status()
    # 读坏才回错误（与升级脚本的 error 状态区分：前者是文件不可读，后者是升级本身失败）
    if status.get("status") == "error":
        return err_result(status.get("message") or "无法读取升级状态")
    return ok_result(status)


@router.post("/exec")
async def system_exec(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """直接执行脚本内容 — 调试/运维用

    请求体：
      {
        "content":  "echo hello",   # 必填，脚本正文
        "type":     "bash",         # 选填 bash|sh|shell / python|python3|py，默认 bash
        "timeout":  30,             # 选填，仅同步模式生效，1~300 秒，默认 30
        "detached": false           # 选填，true=后台独立单元执行，false=同步等结果
      }

    同步（detached=false，默认）：data = {exit_code, stdout, stderr, timed_out, duration,
      truncated, log}。stdout/stderr 各限 64KB，超限截断且 truncated=true，此时完整输出
      落盘到 log 指向的文件，可用 GET /exec/log 按 offset/limit 分段捞回；未截断时 log=null。
    异步（detached=true）：data = {unit, log}，脚本输出写入 log 所指文件，执行后临时脚本自删。

    仅需登录（不校验机器人模式）。脚本以服务进程身份运行（无 sudo），需要 root 的
    操作请在脚本内自行调用 sudo。执行记录写操作日志（只记类型/长度，不记正文）。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")

    content = data.get("content")
    if not isinstance(content, str) or not content.strip():
        await op_log("执行脚本", result=1, error_message="content 缺失或为空")
        raise AppError(status_code=400, message="content 必填，且必须是非空字符串")
    if len(content.encode("utf-8")) > _EXEC_CONTENT_LIMIT:
        await op_log("执行脚本", result=1, error_message="脚本内容超过上限")
        raise AppError(status_code=400, message=f"脚本内容超过上限 {_EXEC_CONTENT_LIMIT // 1024}KB")

    raw_type = str(data.get("type", "bash") or "bash").strip().lower()
    script_type = _EXEC_ALIASES.get(raw_type)
    if not script_type:
        await op_log("执行脚本", result=1, error_message=f"不支持的 type={raw_type}")
        raise AppError(status_code=400, message="type 只支持 bash（sh/shell）或 python（python3/py）")

    detached = bool(data.get("detached", False))
    try:
        timeout = int(data.get("timeout") or _EXEC_TIMEOUT_DEFAULT)
    except (TypeError, ValueError):
        timeout = _EXEC_TIMEOUT_DEFAULT
    timeout = max(1, min(timeout, _EXEC_TIMEOUT_MAX))

    summary = f"执行{script_type}脚本（{len(content.encode('utf-8'))} 字节, detached={detached}）"

    try:
        path = await asyncio.to_thread(_write_script_file, script_type, content)
    except Exception as e:
        await op_log(summary, result=1, error_message=f"脚本落盘失败: {e}")
        raise AppError(status_code=500, message=f"脚本落盘失败: {e}")

    if detached:
        started, detail = await asyncio.to_thread(_launch_script_detached, script_type, path)
        if not started:
            await op_log(summary, result=1, error_message=detail)
            raise AppError(status_code=500, message=f"脚本启动失败: {detail}")
        logger.info(f"[system] 脚本已后台启动: {detail}")
        await op_log(summary)
        return ok_result({**detail, "detached": True}, message="脚本已在后台执行")

    result = await asyncio.to_thread(_run_script_sync, script_type, path, timeout)
    if result["exit_code"] != 0:
        err_brief = (result["stderr"] or result["stdout"]).strip().splitlines()
        await op_log(summary, result=1,
                     error_message=f"exit_code={result['exit_code']} " + (err_brief[-1] if err_brief else ""))
    else:
        await op_log(summary)
    return ok_result({**result, "detached": False})


@router.get("/exec/log")
async def system_exec_log(
    path: str,
    offset: int = 0,
    limit: int = _EXEC_READ_LIMIT_DEFAULT,
    current_user: dict = Depends(get_current_user),
):
    """分段读取脚本执行日志 — 与 POST /exec 配套（排障用）

    query：
      path    必填，POST /exec 返回的 log 路径（限 /tmp/robot-script-exec 下）
      offset  选填，起始**字节**偏移，默认 0
      limit   选填，本次最多返回字节数，1~1048576，默认 65536

    data = {path, size, offset, bytes, eof, content}：从 offset 读 limit 字节，
    eof=true 表示已读到末尾；按 eof 循环拉取即可取回完整输出。
    """
    return ok_result(await asyncio.to_thread(_read_exec_log, path, offset, limit))


