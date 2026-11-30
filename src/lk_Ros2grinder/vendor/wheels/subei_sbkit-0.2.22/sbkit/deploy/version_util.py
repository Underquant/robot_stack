"""版本与机型读取的**纯逻辑** —— 从 `build.py` 抽出来，使它可以被单测。

背景：`build.py` 是顶层脚本（模块级就执行 argparse 与打包流程，`import` 它会直接
`SystemExit`），逻辑无法被测试覆盖。本模块只收「纯计算 / 纯读取」的部分，
`build.py` 保留编排与 IO，以薄包装调用这里，行为不变。

约定：
- 不引入第三方依赖，不读环境变量，不做 IO 之外的副作用；
- 所有告警经 `on_warn` 回调外抛（默认静默），便于测试断言；
- 机型相关的**默认值由调用方传入**，本模块不内置任何机型名。
"""

from __future__ import annotations

import os
import re

__all__ = [
    "bump_version",
    "parse_robot_type",
    "read_robot_type",
    "list_model_profiles",
]

_ROBOT_TYPE_RE = re.compile(r"(?m)^\s*robot_type\s*:\s*(.*)$")


def bump_version(version: str, part: str = "patch", on_warn=None) -> str:
    """自增版本号：只接受纯 semver 主体（`2.0.0`→`2.0.1`）。

    带后缀（`-grinder-s1` 这类）**原样返回** —— 平台 OTA 与协议 09 都拿版本号做比较，
    带后缀会被判成另一个版本，宁可不自增也不能改成错的。

    Args:
        version: 原版本号
        part:    `major` / `minor` / `patch`（其它值按 patch 处理）
        on_warn: 告警回调 `fn(msg)`；默认静默

    Returns:
        自增后的版本号；格式非法时返回原值
    """

    def _warn(msg):
        if on_warn:
            on_warn(msg)

    parts = str(version).split(".")
    if len(parts) != 3:
        _warn(f"版本号格式异常 ({version})，跳过自增")
        return version
    try:
        major, minor, patch = int(parts[0]), int(parts[1]), int(parts[2])
    except ValueError:
        _warn(f"版本号非数字 ({version})，跳过自增")
        return version

    if part == "major":
        major, minor, patch = major + 1, 0, 0
    elif part == "minor":
        minor, patch = minor + 1, 0
    else:  # patch
        patch += 1
    return f"{major}.{minor}.{patch}"


def parse_robot_type(text: str, default: str = "") -> str:
    """从 config.yaml 文本里解析 `robot_type`（纯函数，便于覆盖各种脏写法）。

    两种坑都在这里处理：

    1. **行内注释**：`robot_type: robot_x  # 说明` 若整段当成值，写进包内声明的单值
       就成了废字符串 —— 老固件拿它做等值比对，必然判「不匹配」回 4608。
    2. **引号**：`robot_type: "robot_x"` 要剥掉，否则带引号的值同样比对不上。

    解析不出（键缺失 / 值为空）时返回 `default`，由调用方决定是否算致命。
    """
    m = _ROBOT_TYPE_RE.search(text or "")
    val = (m.group(1).split("#", 1)[0] if m else "").strip()
    if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
        val = val[1:-1]
    return val.strip() or default


def read_robot_type(project_root: str, default: str = "", on_warn=None) -> str:
    """读 `<工程根>/config/config.yaml` 的 `robot_type`。

    与设备侧 `sbkit.ros.config.ROBOT_TYPE` 同源。读不到时返回 `default`
    （调用方传机型默认值，本模块不内置机型名）。
    """
    path = os.path.join(project_root, "config", "config.yaml")
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError as e:
        if on_warn:
            on_warn(f"读取 config.yaml 失败（{e}），机型按默认值")
        return default
    return parse_robot_type(text, default=default)


def list_model_profiles(project_root: str, on_warn=None) -> list:
    """列出 `<工程根>/config/models/` 下的机型 profile 名（不含扩展名）。

    这是「本包适用哪些机型」的事实来源 —— 打包时该目录整目录带上，
    所以白名单 = 目录里有哪些 profile。

    `lidars.yaml` 是雷达型号表、与机型无关（按台装配决定），**必须排除** ——
    混进去会让白名单里多一个永远匹配不上的名字。
    """
    models_dir = os.path.join(project_root, "config", "models")
    try:
        names = sorted(
            os.path.splitext(f)[0]
            for f in os.listdir(models_dir)
            if f.lower().endswith((".yaml", ".yml")) and f != "lidars.yaml"
        )
    except OSError as e:
        if on_warn:
            on_warn(f"读取机型 profile 目录失败（{e}），白名单退化为单机型")
        return []
    return names
