#!/usr/bin/env python3
"""一键打包及上传（手动任务入口）。

用法（零参数）:

    python tools/release.py

做的事，一条流水线跑到底：

    全量编译 .so（车机上 detached，断线不影响）
      → 出 OTA 包 + 一键安装包
      → 上传静态站（latest.txt 最后翻）
      → 登记平台 OTA（只登记，不下发车机）
      → 删除车机编译根目录 ~/.sbros2

默认值（不传参数时）:

  * 版本：patch 自增（2.2.3 → 2.2.4）；要 minor/major 时显式传 --bump minor|major
  * 载荷：默认带 --with-hl-ws（hl_ws / ws_livox 成品只能靠 OTA 载荷更新到现场车机；
    带它才会先按源码指纹重编改动过的工作区）
  * 设备号：自动读目标车机 data/.device_no —— 不在这里写死任何编号，换车不用改脚本
  * 密码：取 deploy/config.py 的 SFTP_PUBLISH（随项目维护，不当参数传、不交互问）；
    要临时换账号用环境变量 RC_SFTP_PASSWORD / RC_SFTP_KEY 覆盖
  * 车机：deploy/config.py 的 CURRENT_ROBOT（= 笔记本当前连的那台）

其余参数原样透传给 deploy/ota_release.py，例如:

    python tools/release.py --dry-run      # 只做检查与计划，不编译/不上传/不要密码
    python tools/release.py --status       # 只读查询平台 OTA 状态
    python tools/release.py --robot 90车   # 指定别的编译机配置名
"""

import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


def _apply_sftp_credential() -> None:
    """把静态站口令补进环境变量（下游 publish_sftp.py 只认 RC_SFTP_*）。

    口令由 deploy/config.py 的 SFTP_PUBLISH 随项目维护：不当命令行参数（会进 shell
    历史与进程列表），也不交互提问 —— 现场就是「一条命令跑完」。
    """
    if os.environ.get("RC_SFTP_PASSWORD") or os.environ.get("RC_SFTP_KEY"):
        return
    from deploy.config import SFTP_PUBLISH

    password = SFTP_PUBLISH.get("password")
    if password:
        os.environ["RC_SFTP_PASSWORD"] = password


def main(argv=None) -> int:
    extra = list(sys.argv[1:] if argv is None else argv)
    # --status 与 --bump 互斥；其余动作（含 --dry-run）都要版本号 —— 预演也得算出目标版本
    if "--status" not in extra and not any(
        a == "--bump" or a.startswith("--bump=") for a in extra
    ):
        extra = ["--bump", "patch", *extra]

    # 现场车机的 hl_ws / ws_livox 成品只能靠 OTA 载荷更新；不带 --with-hl-ws 时
    # build.py 会因缺载荷清单直接拒绝打包。一键发版默认带上。
    if "--status" not in extra and "--with-hl-ws" not in extra:
        extra = [*extra, "--with-hl-ws"]

    # 只读动作不补静态站口令：预演 / 查状态都不上传
    read_only = any(a in ("--status", "--dry-run", "--check", "--local-only") for a in extra)
    if not read_only:
        _apply_sftp_credential()

    from deploy.ota_release import main as publish_main

    return publish_main(extra)


if __name__ == "__main__":
    raise SystemExit(main())
