#!/usr/bin/env python3
"""重编车机上的外部工作区（hl_ws / ws_livox），并落位到现场。

一条命令做完整件事，带实时进度（可以直接盯着看）：
  1. 按源码指纹判断这次要编哪个工作区（livox 变了连带 hl_ws）
  2. 把仓库里对应的工作区源码打成包并传到车机
  3. 跑 deploy/rebuild_ws.sh（远端 setsid 脱离，本地轮询进度）
  4. 编完自检 → 备份旧 install → 落位 → 重启服务 → 校验 6 个包可见

规矩（没有开关可绕，见 rebuild_ws.sh 头部）：
  · 每个要编的工作区都从零编译，不复用 build/ 缓存
  · 不带 --symlink-install，install 里是实体文件
  · 源码只认仓库版；车机上原有的 src/build 保持不动（只替换 install，且先备份）
  · 不在本次目标里的工作区：源码、build/、车上 install 全都不碰

用法:
  python deploy/rebuild_ws.py                 # 用 config.py 的 CURRENT_ROBOT
  python deploy/rebuild_ws.py --robot ROBOT_C # 指定机型（车机地址随之变）
  python deploy/rebuild_ws.py --all           # 忽略指纹，两个工作区都编
"""
from __future__ import annotations

import argparse
import os
import sys
import tarfile
import tempfile
import time

import paramiko

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(_SCRIPT_DIR)
ROS_ROOT = os.path.dirname(PROJECT_ROOT)          # 仓库的 Ros2/ 目录
sys.path.insert(0, _SCRIPT_DIR)
import config as _config  # noqa: E402
import ws_fingerprint  # noqa: E402

WORK = "/home/linaro/ws_full"
LOG = f"{WORK}/rebuild_ws.log"
RC = f"{WORK}/rebuild_ws.rc"

# 仓库路径 → 远端相对路径 → 所属工作区（与 rebuild_ws.sh 的 WS_TARGETS 取值一致）
TREES = [
    ("hl_ws/lightning-lm-master", "hl_ws/lightning-lm-master", "hl_ws"),
    ("hl_ws/boustrophedon_navigation", "hl_ws/boustrophedon_navigation", "hl_ws"),
    ("hl_ws/grinder_remote", "hl_ws/grinder_remote", "hl_ws"),
    ("hl_ws/LiDAR_Human_Tracker_ROS2-main", "hl_ws/LiDAR_Human_Tracker_ROS2-main", "hl_ws"),
    ("livox/ws_livox/src", "livox_ws/src", "livox"),
]
SKIP_DIRS = {"build", "install", "log", ".git", "__pycache__", ".pytest_cache"}
_VALID_ROBOTS = ("CURRENT_ROBOT", "ROBOT_A", "ROBOT_B", "ROBOT_C", "ROBOT_D")

# 关注这些包的编译进度（其余包是纯 Python，秒级完成）
_PKG_LABEL = {
    "livox_ws/livox_ros_driver2": "livox_driver2",
    "livox_ws/FAST_LIO_ROS2": "fast_lio",
    "hl_ws/lightning-lm-master": "lightning",
    "hl_ws/LiDAR_Human_Tracker_ROS2-main": "human_tracker",
    "hl_ws/boustrophedon_navigation": "boustrophedon",
    "hl_ws/grinder_remote": "grinder_remote",
}


def log(msg: str) -> None:
    print(f"[rebuild] {msg}", flush=True)


def make_tar(targets: list[str]) -> str:
    """把仓库源码打成一个 tar.gz（只打本次要编的工作区，跳过构建产物与缓存）"""
    path = os.path.join(tempfile.gettempdir(), "rebuild_ws_src.tar.gz")
    n = 0
    with tarfile.open(path, "w:gz") as tf:
        for local, remote, ws in TREES:
            if ws not in targets:
                continue
            base = os.path.join(ROS_ROOT, local.replace("/", os.sep))
            if not os.path.isdir(base):
                raise SystemExit(f"源码目录不存在: {base}")
            for dirpath, dirnames, filenames in os.walk(base):
                dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
                for f in filenames:
                    src = os.path.join(dirpath, f)
                    arc = f"{remote}/{os.path.relpath(src, base)}".replace(os.sep, "/")
                    tf.add(src, arcname=arc)
                    n += 1
    log(f"源码 {n} 个文件 → {os.path.getsize(path)/1048576:.1f} MB")
    return path


def _bar(built: int, total: int, width: int = 12) -> str:
    filled = 0 if total <= 0 else min(width, int(width * built / total))
    return "[" + "#" * filled + "." * (width - filled) + f"] {built}/{total}"


def _probe(ssh: paramiko.SSHClient) -> dict:
    """取一次远端进度（一个 bash 脚本，输出 key=value）"""
    _, out, err = ssh.exec_command(f"bash {WORK}/progress.sh", timeout=60)
    txt = out.read().decode("utf-8", "replace")
    data: dict = {"pkgs": []}
    for ln in txt.splitlines():
        ln = ln.strip()
        if ln.startswith("pkg="):
            name, built, total = ln[4:].rsplit(":", 2)
            data["pkgs"].append((name, int(built), int(total)))
        elif "=" in ln:
            k, v = ln.split("=", 1)
            data[k] = v
    return data


def _mmss(sec: str | int) -> str:
    try:
        s = int(sec)
    except (TypeError, ValueError):
        return "--:--"
    return f"{s // 60:02d}:{s % 60:02d}"


def main() -> int:
    ap = argparse.ArgumentParser(description="重编 hl_ws / ws_livox 并落位（带实时进度）")
    ap.add_argument("--robot", choices=_VALID_ROBOTS, help="目标机型（默认 config.py 的 CURRENT_ROBOT）")
    ap.add_argument("--all", action="store_true", help="忽略源码指纹，两个工作区都编")
    args = ap.parse_args()

    robot = getattr(_config, args.robot) if args.robot else _config.CURRENT_ROBOT
    log(f"目标: {robot['user']}@{robot['host']}:{robot['port']}")

    if args.all:
        targets, reason = ["livox", "hl_ws"], "指定 --all"
    else:
        targets, reason = ws_fingerprint.decide(PROJECT_ROOT)
    if not targets:
        log(f"编译范围: 无（{reason}）—— 车上 install 原样保留，不需要连车机")
        return 0
    ws_targets = ",".join(targets)
    log(f"编译范围: {ws_targets}（{reason}）")

    tar = make_tar(targets)
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(robot["host"], robot["port"], robot["user"], robot["password"], timeout=15)

    try:
        sftp = ssh.open_sftp()
        ssh.exec_command(f"mkdir -p {WORK}")[1].channel.recv_exit_status()
        log("上传执行 / 进度脚本")
        for name in ("rebuild_ws.sh", "rebuild_ws_progress.sh"):
            sftp.put(os.path.join(_SCRIPT_DIR, name), f"{WORK}/{name}")
            sftp.chmod(f"{WORK}/{name}", 0o755)
        ssh.exec_command(f"mv {WORK}/rebuild_ws_progress.sh {WORK}/progress.sh")[1].channel.recv_exit_status()

        log("上传源码包")
        sftp.put(tar, f"{WORK}/src.tar.gz")
        sftp.close()

        # 解到 src_repo：每次重建，避免上一次残留的源码混进来
        cmd = (
            f"cd {WORK} && rm -rf src_repo && mkdir -p src_repo "
            f"&& tar xzf src.tar.gz -C src_repo && rm -f src.tar.gz && echo OK"
        )
        _, out, err = ssh.exec_command(cmd, timeout=300)
        if out.read().decode().strip() != "OK":
            print(err.read().decode("utf-8", "replace"))
            return 1
        log("源码已就位")

        # setsid 脱离：本地 SSH 断线不影响编译（2026-10-25 曾被断线连根拔掉两次）。
        # 独立 channel 用完即关，不读输出 —— 后台进程即使把 stdout 重定向到
        # /dev/null，exec_command 的 channel 也要等 EOF，直接 read() 会挂到超时。
        chan = ssh.get_transport().open_session()
        chan.exec_command(
            f"cd {WORK} && WS_TARGETS={ws_targets} "
            f"setsid nohup bash {WORK}/rebuild_ws.sh >/dev/null 2>&1 </dev/null"
        )
        time.sleep(2)
        chan.close()
        log(f"开始编译（远端后台，目标 {ws_targets}；Ctrl+C 只退本地，编译会继续）")
        print()

        deadline = time.time() + 90 * 60
        started = time.time()
        rc = None
        last_phase = ""
        while rc is None:
            time.sleep(4)
            try:
                st = _probe(ssh)
            except Exception as exc:                      # 网络抖动：不中断，继续轮询
                print(f"\n[rebuild] 进度查询失败（{exc}），继续重试", flush=True)
                continue

            # 至少跑过 20 秒再认 rc：避免读到上一轮遗留的退出码（.sh 启动后会先删掉它）
            if st.get("rc", "").strip().isdigit() and time.time() - started > 20:
                rc = int(st["rc"])
                break

            phase = st.get("phase", "")
            if phase and phase != last_phase:
                last_phase = phase
                print(f"\n{phase}", flush=True)

            pkgs = st["pkgs"]
            # 优先显示还在编的包；都没有分母时（首次运行）显示已编数量
            active = [x for x in pkgs if x[2] > 0 and x[1] < x[2]] \
                or [x for x in pkgs if x[2] == 0] or pkgs[-1:]
            parts = []
            for name, built_n, total in active:
                label = _PKG_LABEL.get(name, name.split("/")[-1])
                if total > 0:
                    parts.append(f"{label:<13}{_bar(min(built_n, total), total)}")
                else:
                    parts.append(f"{label:<13}{built_n} obj")
            line = f"  {_mmss(st.get('elapsed'))}  " + "   ".join(parts)
            print("\r" + line.ljust(110), end="", flush=True)

            if time.time() > deadline:
                print("\n[rebuild] 超时（90 分钟）", flush=True)
                return 1

        print("\n")
        log(f"远端脚本结束，退出码 {rc}")

        # 把脚本最后一段（自检 / 落位 / 包可见性）打出来
        sftp = ssh.open_sftp()
        try:
            data = sftp.open(LOG, "rb").read().decode("utf-8", "replace")
        finally:
            sftp.close()
        keep = [ln for ln in data.splitlines() if ln.startswith("[") or "Summary" in ln]
        print("\n".join(keep[-24:]))
        return rc
    finally:
        ssh.close()


if __name__ == "__main__":
    sys.exit(main())
