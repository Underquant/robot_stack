"""ROS 节点重启脚手架 — lidar_apply / robot_param_apply 共用的「以非 root 身份跑 bash 脚本」工具

两个 service 都要「写参数文件 → 重启车机 ROS 节点」，重启这一段（定位工作区、降权到
业务用户、bash -s 执行、日志目录准备、输出摘要）此前在两边各写一份、逐字重复；
集中到本模块后仅一处维护。两处原实现完全等价（仅临时文件名前缀不同），行为不变。

为什么脚本走 `bash -s`(stdin) 而不是 `bash -c`: pkill/pgrep 的模式串里有
install/<节点> 这类字面量，出现在解释器 cmdline 里会命中自己所在的 shell
（start.sh _ensure_user 自匹配陷阱的同类问题，详见 lidar_apply.py 模块说明）。
"""

import os
import subprocess
import tempfile

try:
    import pwd
except ImportError:  # 非 Linux 开发环境
    pwd = None

# 单次重启脚本的超时（秒）—— 起节点/等 pgrep 命中的总预算
SCRIPT_TIMEOUT = 90

# 工作区候选清单 —— app 侧**唯一**的一份（robot_actions / selfcheck / lidar_apply 都从这里取）。
# 跨 ROS 包边界无法再合一：ROS 节点装在 ~/ros_ws，import 不到本模块，它自持一份等价清单
# （sbRosPackage/robot_actions/robot_actions/paths.py）；shell 侧是 start.sh 的 _probe_ws()。
# **三处改一处必须同步另外两处**，否则某处静默找不到工作区（表现成"该节点起不来"）。
# 顺序与 start.sh 4e-0/4e-5 一致：本机家目录优先（$HOME 可能是 /root），再逐个别名家目录兜底。
_ROS_WS_CANDIDATES = (
    os.path.expanduser("~/ros_ws"), "/home/linaro/ros_ws", "/home/ubuntu/ros_ws",
    os.path.expanduser("~/sb/v2.0/ros_ws"), "/home/linaro/sb/v2.0/ros_ws",
    "/home/ubuntu/sb/v2.0/ros_ws",
)
_HL_WS_CANDIDATES = (
    os.path.expanduser("~/hl_ws"), "/home/linaro/hl_ws", "/home/ubuntu/hl_ws",
)
_WS_LIVOX_CANDIDATES = (
    os.path.expanduser("~/ws_livox"), "/home/linaro/ws_livox", "/home/ubuntu/ws_livox",
)


def _find_ws(candidates) -> str:
    for d in candidates:
        if os.path.isfile(os.path.join(d, "install", "setup.bash")):
            return d
    return ""


def find_ros_ws() -> str:
    """定位 sbRosPackage 工作区（与 start.sh 4e-5 同一候选顺序，新位置优先、旧位置兜底）"""
    return _find_ws(_ROS_WS_CANDIDATES)


def find_hl_ws() -> str:
    """定位 hl_ws 工作区（lightning / grinder_remote 等 hl 侧源码所在的仓库）"""
    return _find_ws(_HL_WS_CANDIDATES)


def find_ws_livox() -> str:
    """定位 ws_livox 工作区（与 start.sh 4e-0 同一候选顺序）"""
    return _find_ws(_WS_LIVOX_CANDIDATES)


def is_root() -> bool:
    return hasattr(os, "geteuid") and os.geteuid() == 0


def node_user() -> str:
    """非 root 业务用户（与 start.sh _NODE_USER 同一策略）"""
    if pwd is None:
        return ""
    for u in ("linaro", "ubuntu"):
        try:
            pwd.getpwnam(u)
            return u
        except KeyError:
            continue
    return ""


def as_user(cmd: str) -> str:
    """以非 root 身份执行（root 启动的 ROS 节点名显示 _NODE_NAME_UNKNOWN_ 且难管理）

    ROS_DOMAIN_ID 必须显式带过去：sudo 默认 env_reset，start.sh 导出的域号到不了
    `sudo -u ... bash -lc` 子 shell，重启出来的节点会落回域 0，与 start.sh 拉起的
    其他节点互相看不见（表现为定位/底盘话题空、ros2 node list 少一半节点）。
    """
    user = node_user()
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    env = f"env ROS_DOMAIN_ID={domain} " if domain.isdigit() else ""
    if is_root() and user:
        return f"sudo -u {user} {env}bash -lc \"{cmd}\""
    return f"bash -lc \"{cmd}\""


def source_chain(ws: str, hl_ws: str = "") -> str:
    """与 start.sh / 部署脚本同一 source 顺序（humble → hl_ws → ros_ws）"""
    srcs = ["source /opt/ros/humble/setup.bash"]
    if hl_ws:
        srcs.append(f"source '{hl_ws}/install/setup.bash'")
    srcs.append(f"source '{ws}/install/setup.bash'")
    return " && ".join(srcs)


def mklog(path: str) -> str:
    """确保日志文件所在目录存在并放开写权限（后端可能以 root 写、节点以业务用户读）"""
    d = os.path.dirname(path)
    if not os.path.isdir(d):
        os.makedirs(d, exist_ok=True)
        try:
            os.chmod(d, 0o777)  # 已存在的目录不动它（start.sh 建的 logs/ros 带 setgid）
        except OSError:
            pass
    return path


def run_script(script: str, prefix: str = "ros_restart_") -> tuple[bool, str]:
    """bash -s 从 stdin 读脚本执行 —— 脚本内容不进 cmdline，pkill -f 不会自匹配。

    输出落到临时文件而不是管道：新拉起的 ros2 进程会继承调用方的 fd，若用管道
    (capture_output)，只要有一个后代还攥着写端就读不到 EOF，明明重启成功也会被判超时。

    返回 (是否跑完, 输出)；超时/起不来都为 False，避免"没跑成"被当成"重启成功"。
    """
    fd, path = tempfile.mkstemp(prefix=prefix, suffix=".log")
    try:
        with os.fdopen(fd, "wb") as out:
            try:
                subprocess.run(["/bin/bash", "-s"], input=script.encode(),
                               stdout=out, stderr=subprocess.STDOUT,
                               timeout=SCRIPT_TIMEOUT)
                ok, tail = True, ""
            except subprocess.TimeoutExpired:
                ok, tail = False, f"重启脚本超时（>{SCRIPT_TIMEOUT}s）"
            except Exception as e:
                ok, tail = False, f"{type(e).__name__}: {e}"
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            output = f.read().strip()
        return ok, (output + "\n" + tail if tail else output)
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass


def brief(text: str) -> str:
    """压成单行短摘要 —— 会写进错误提示与操作日志，不能塞整段脚本输出"""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    return " | ".join(lines[-3:])[:300]
