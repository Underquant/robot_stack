"""环境自检一键修复 — 把自检里「软件能自愈」的问题一次性处理掉

与 selfcheck.py 的分工：selfcheck 是**只读**采集（无副作用），本模块**有副作用**
（拉起进程 / 重启 ROS / 重启后端 / 删旧日志），只在用户显式点「一键修复」时调用，
绝不由自检自身触发。

四类动作，各有触发条件；当前不存在的问题如实回「无需处理」，不假装做了事：
  1. 清理旧日志     磁盘 ≥93%       → 删掉昨天以前的日志目录（不动地图）
  2. 拉起车机程序   常驻节点缺席     → start.sh --ensure-nodes
  3. 重启车机通讯   ROS 通讯异常     → ros_lifecycle.restart_ros()
  4. 重启主控程序   内存 ≥95% / 负载 ≥200% / 重启 ROS 后仍异常 → 重启后端服务

第 4 项会结束本进程，故实现上分两条分支：
  - 需要重启主控：只做磁盘清理 + 安排重启，**不做**拉起节点 / 重启 ROS（重启后它们
    自然重建），回包 service_restart=true、selfcheck=null，由 App 等重连后再自检；
  - 不需要重启主控：做完 2/3 后立刻复检，把复检结果一并回给 App（页面直接刷新）。

重启主控必须脱离服务 cgroup：systemd 默认 KillMode=control-group，本进程里直接
`systemctl restart robot-controller` 会连自己一起被杀，重启永远发不出去。故用
systemd-run 的定时器起独立单元（与 deploy/ota/apply.sh 同一范式）。
"""

import os
import shutil
import subprocess
import time
from datetime import datetime, timedelta

from ..common import log
from ..ros import LOG_DIR, ros_lifecycle

from .selfcheck import FAIL, SelfcheckBusy, run_selfcheck

DONE, SKIP, FAILED = "done", "skip", "fail"

_SERVICE_NAME = "robot-controller"
_SERVICE_RESTART_DELAY = 4      # 秒：留给 HTTP 回包送达与 App 收到结果的时间
_OLD_LOG_KEEP_DAYS = 1          # 保留今天与昨天的日志目录
_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_START_SCRIPT = os.path.join(_PROJECT_ROOT, "start.sh")


# ════════════════ 基础工具 ════════════════

def _action(key, name, status, detail):
    return {"key": key, "name": name, "status": status, "detail": detail}


def _items_by_key(report) -> dict:
    """自检结果 → {检查项 key: 检查项}，便于按 key 取结论"""
    out = {}
    for cat in (report or {}).get("categories") or []:
        for it in cat.get("items") or []:
            out[it.get("key")] = it
    return out


def _bad(item) -> bool:
    """该项是否需要处理（只有 fail 才动手；warn 不动，避免过度修复）"""
    return bool(item) and item.get("status") == FAIL


def _fmt_mb(n: float) -> str:
    return f"{n / (1024 ** 2):.1f}MB"


def _dir_size(path: str) -> int:
    total = 0
    for root, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                continue
    return total


# ════════════════ 1. 清理旧日志 ════════════════

def _clean_old_logs():
    """删除 LOG_DIR 下昨天以前的 YYYYMMDD 日志目录 → (释放字节, 删除目录数)

    只动按日期命名的日志目录：地图、数据、配置一律不碰。保留最近一天，让问题刚发生时
    仍能查到昨天的日志。与 sbCommon 里「日志目录 30 天自动清理」同一批目录，这里只是
    把保留期压缩到 1 天当作应急释放空间的手段。
    """
    try:
        names = os.listdir(LOG_DIR)
    except OSError:
        return 0, 0
    cutoff = datetime.now() - timedelta(days=_OLD_LOG_KEEP_DAYS)
    freed = removed = 0
    for name in names:
        if not (name.isdigit() and len(name) == 8):
            continue
        path = os.path.join(LOG_DIR, name)
        if not os.path.isdir(path):
            continue
        try:
            if datetime.strptime(name, "%Y%m%d") >= cutoff:
                continue
        except ValueError:
            continue
        size = _dir_size(path)
        try:
            shutil.rmtree(path)
        except OSError:
            continue
        freed += size
        removed += 1
    return freed, removed


def _repair_disk(disk_item):
    if not _bad(disk_item):
        detail = "磁盘空间充足，无需清理" if disk_item else "没有读到磁盘检查结论，未做清理"
        return _action("disk", "清理旧日志", SKIP, detail)

    before = disk_item.get("value") or ""
    freed, removed = _clean_old_logs()
    if removed == 0:
        return _action("disk", "清理旧日志", SKIP,
                       f"磁盘{before}，但没有可清理的旧日志，需要人工处理")

    try:
        usage = shutil.disk_usage(LOG_DIR if os.path.isdir(LOG_DIR) else "/")
        after = f"已用 {round(usage.used / usage.total * 100)}%"
    except OSError:
        after = "已清理"
    log("repair", "CLEAN_LOGS", f"一键修复清理旧日志: {removed} 天 / {_fmt_mb(freed)}")
    return _action("disk", "清理旧日志", DONE,
                   f"删除 {removed} 天旧日志，释放 {_fmt_mb(freed)}（磁盘 {before} → {after}）")


# ════════════════ 2. 拉起缺失的车机常驻节点 ════════════════

def _repair_nodes():
    """缺席的常驻节点立刻调 start.sh --ensure-nodes 拉起

    探测与拉起复用看门狗那套（app/lifespan.py）：判定正则、_ensure_user 跳过已在跑的
    进程都在 start.sh 那边，这里只负责「不等看门狗的 30s 迟滞与 120s 冷却，立刻做一次」。
    """
    if not os.path.isfile(_START_SCRIPT):
        return _action("nodes", "拉起车机程序", SKIP, "当前环境没有车机启动脚本，不适用")

    try:
        from .lifespan import _probe_missing_nodes, _run_node_guard
    except Exception:
        return _action("nodes", "拉起车机程序", SKIP, "当前环境无车机看门狗实现，不适用")

    try:
        missing = _probe_missing_nodes()
    except Exception as e:
        return _action("nodes", "拉起车机程序", FAILED,
                       f"检查车机程序时出错：{type(e).__name__}: {e}")
    if missing is None:
        return _action("nodes", "拉起车机程序", SKIP, "当前环境无法检查进程，不适用")
    if not missing:
        return _action("nodes", "拉起车机程序", SKIP, "车机程序都在运行，无需拉起")

    names = "、".join(n for _, n in missing)
    log("repair", "ENSURE_NODES", f"一键修复拉起缺失节点: {names}")
    _run_node_guard()

    # 以复检结果为准（脚本退出码正常不代表节点真的起来了）
    still = _probe_missing_nodes()
    if still:
        left = "、".join(n for _, n in still)
        return _action("nodes", "拉起车机程序", FAILED,
                       f"已尝试拉起 {names}，但 {left} 仍未运行，请联系我们")
    return _action("nodes", "拉起车机程序", DONE, f"已拉起 {names}")


# ════════════════ 3. 重启车机通讯（ROS） ════════════════

def _repair_ros():
    """ROS 通讯异常时重启 → (动作, 重启后是否仍异常)

    仍异常时由调用方升级为「重启主控」：局部重启救不回来的，只剩整机重启这一招。
    """
    try:
        if ros_lifecycle.is_ros_healthy():
            return _action("ros", "重启车机通讯", SKIP, "车机通讯正常，无需重启"), False
    except Exception as e:
        log("repair", "ROS_CHECK_ERR", f"读取车机通讯状态出错: {type(e).__name__}: {e}")

    log("repair", "ROS_RESTART", "一键修复重启 ROS")
    try:
        result = ros_lifecycle.restart_ros() or {}
    except Exception as e:
        return _action("ros", "重启车机通讯", FAILED,
                       f"重启车机通讯出错：{type(e).__name__}: {e}"), True
    if result.get("status") == "error":
        return _action("ros", "重启车机通讯", FAILED,
                       f"重启车机通讯失败：{result.get('message') or '未知原因'}"), True

    try:
        healthy = bool(ros_lifecycle.is_ros_healthy())
    except Exception:
        healthy = False
    if healthy:
        return _action("ros", "重启车机通讯", DONE, "已重启车机通讯，通讯恢复正常"), False
    return _action("ros", "重启车机通讯", FAILED, "已重启车机通讯，但通讯仍异常"), True


# ════════════════ 4. 重启主控程序（后端服务） ════════════════

def _schedule_service_restart():
    """脱离服务 cgroup 延迟重启后端 → (是否已受理, 单元名或失败原因)

    systemd-run 的 --collect 让独立单元跑完自动回收；--on-active 让它延迟几秒再动手，
    等本接口的回包先送达 App（否则连接先断，App 只会看到请求失败）。
    """
    unit = f"robot-controller-repair-{int(time.time())}"
    cmd = [
        "systemd-run", "--collect", f"--unit={unit}",
        f"--property=WorkingDirectory={_PROJECT_ROOT}",
        f"--on-active={_SERVICE_RESTART_DELAY}",
        "/bin/systemctl", "restart", _SERVICE_NAME,
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    except FileNotFoundError:
        proc = None
    except Exception as e:
        proc = None
        log("repair", "SERVICE_RESTART_ERR", f"systemd-run 调用异常: {type(e).__name__}: {e}")

    if proc is not None and proc.returncode == 0:
        return True, unit

    reason = (proc.stderr or proc.stdout or "").strip() if proc is not None else "系统无 systemd-run"

    # 兜底：setsid 脱离会话后延迟重启。本进程仍在服务 cgroup 内、会随重启被杀，但那时
    # 重启指令已交给 systemd，被杀不影响重启本身（与 apply.sh 的兜底同理）。
    try:
        subprocess.Popen(
            ["setsid", "/bin/sh", "-c",
             f"sleep {_SERVICE_RESTART_DELAY}; exec /bin/systemctl restart {_SERVICE_NAME}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
        )
        log("repair", "SERVICE_RESTART_FALLBACK",
            f"systemd-run 不可用（{reason}），改用 setsid 兜底重启")
        return True, "setsid-fallback"
    except Exception as e:
        return False, f"systemd-run 失败（{reason}）；setsid 兜底亦失败: {e}"


# ════════════════ 汇总 ════════════════

def run_repair() -> dict:
    """执行一键修复 → 回包 data 段（永不抛异常）

    动作顺序有讲究：能局部恢复的（清日志 / 拉节点 / 重启 ROS）先做，需要整机重启主控的
    排最后 —— 一旦决定重启主控，局部恢复就没必要做了（重启会把它们全部重建）。
    """
    started = time.time()
    items = _items_by_key(run_selfcheck())

    actions = [_repair_disk(items.get("disk"))]

    memory, load = items.get("memory"), items.get("load")
    if _bad(memory):
        escalate = f"内存{memory.get('value')}偏高"
    elif _bad(load):
        escalate = f"系统负载{load.get('value')}偏高"
    else:
        escalate = ""
        actions.append(_repair_nodes())
        ros_action, ros_still_bad = _repair_ros()
        actions.append(ros_action)
        if ros_still_bad:
            escalate = "车机通讯重启后仍未恢复"

    if escalate:
        accepted, detail = _schedule_service_restart()
        if accepted:
            log("repair", "SERVICE_RESTART", f"一键修复重启主控: {escalate} → {detail}")
            actions.append(_action("service", "重启主控程序", DONE,
                                   f"{escalate}，已安排重启主控，稍后会自动重连"))
            # 重启会结束本进程，复检只能等 App 重连后再做 → selfcheck 留空
            return _payload(actions, started, True, None)
        actions.append(_action("service", "重启主控程序", FAILED,
                               f"{escalate}，但重启主控失败：{detail}，请联系我们"))
        return _payload(actions, started, False, _recheck())

    return _payload(actions, started, False, _recheck())


def _recheck():
    """修复后复检：抢不到自检锁（别处正在自检）就留空，修复结论照常回包"""
    try:
        return run_selfcheck()
    except SelfcheckBusy:
        return None


def _payload(actions, started, service_restart, recheck) -> dict:
    return {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "elapsed_ms": int((time.time() - started) * 1000),
        "service_restart": bool(service_restart),
        "actions": actions,
        "selfcheck": recheck,
    }
