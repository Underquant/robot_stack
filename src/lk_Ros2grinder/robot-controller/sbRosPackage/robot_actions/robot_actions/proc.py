# -*- coding: utf-8 -*-
"""子进程工具 — 单一事实来源。

`pkill_f` 原先叫 `common._pkill`、私有在 common.py 里, 但 loc_server 一直在跨模块调它
(`common._pkill("run_loc_online")`)。它本身与"建图进程管理"无关, 是通用的"按命令行杀进程",
四个 server 都可能是调用方, 故上提到这里并去掉下划线前缀。
"""
import subprocess
import time


def pkill_f(pattern: str) -> None:
    """按命令行子串强杀进程 (`pkill -9 -f <pattern>`), 失败静默。

    **pattern 是 ERE 正则, 不是字面量**, 会被命令行里任意位置含该串的进程命中 ——
    包括调用方自己的祖先 shell。本项目已踩过同类坑: 运维命令行里出现 "bin/loc_server"
    时 `pgrep -f` 会匹配到运维 shell 自己, 导致 start.sh 误判"已在跑"而跳过启动。
    所以改动/新增 pattern 前先想清楚会不会误伤: 优先用带路径或子命令的窄模式
    (如 "ros2 run lightning run_slam_online") 而不是裸包名。

    注意 `-f` 匹配的是 /proc/<pid>/cmdline, 不含进程名本身, 所以 pattern 里带空格的
    多词串是可行的("fast_lio mapping.launch.py" 就是这么用的)。
    """
    try:
        subprocess.run(["pkill", "-9", "-f", pattern], timeout=3, capture_output=True)
    except Exception:
        pass


def terminate_f(pattern: str, wait: float = 2.0) -> None:
    """先礼后兵地停进程: 先 `pkill -f`(SIGTERM), 等 wait 秒仍在再 `pkill -9 -f`。

    与 pkill_f 只差「信号 + 等待」: 给进程机会走自己的 shutdown(RCLCPP 节点收到
    SIGTERM 会干净退出, 退出码 0), 而不是一律 SIGKILL。Fast-LIO 是**会话式**进程
    (每次 0x1301 建图先杀后起、0x1302 停建图再杀), 一律 -9 会让 fast_lio.log 里留下
    `process has died [exit code -9]` —— 2026-09-30 在 192.168.90.1 排查时, 11 次启动
    配 3 条 -9 记录, 一度被误读成崩溃, 实为主动重启。

    同样注意: pattern 是 ERE、会命中命令行里含该串的任意进程(见 pkill_f 的提醒)。
    """
    try:
        subprocess.run(["pkill", "-TERM", "-f", pattern], timeout=3, capture_output=True)
    except Exception:
        return
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline:
        try:
            # pgrep 排除自身; 无匹配即已收尾成功
            if subprocess.run(["pgrep", "-f", pattern], timeout=3,
                              capture_output=True).returncode != 0:
                return
        except Exception:
            return
        time.sleep(0.1)
    try:
        subprocess.run(["pkill", "-9", "-f", pattern], timeout=3, capture_output=True)
    except Exception:
        pass
