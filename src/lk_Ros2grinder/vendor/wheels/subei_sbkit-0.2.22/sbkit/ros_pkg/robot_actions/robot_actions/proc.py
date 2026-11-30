# -*- coding: utf-8 -*-
"""子进程工具 — 单一事实来源。

`pkill_f` 原先叫 `common._pkill`、私有在 common.py 里, 但 loc_server 一直在跨模块调它
(`common._pkill("run_loc_online")`)。它本身与"建图进程管理"无关, 是通用的"按命令行杀进程",
四个 server 都可能是调用方, 故上提到这里并去掉下划线前缀。
"""
import subprocess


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
