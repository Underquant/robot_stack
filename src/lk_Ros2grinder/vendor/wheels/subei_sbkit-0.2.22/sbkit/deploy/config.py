#!/usr/bin/env python3
"""远程机器人配置（构建机 → 车机的 SSH 目标）

本文件的 CURRENT_ROBOT 只决定**在哪台车上编译/部署**（prebuild_so.py 借它当 aarch64
编译机），与「这份包适用哪种机型」是两件事，不要混：

    机型 = 车机 config.yaml 的 robot_type，每台各自、**可远程配置**，
    现场可经 MQTT `configWrite` 的 `robot_type` 键 / App 机型选择器改写
    （写回该台 config.yaml 并立即热生效，见 sbkit/ros/config.py 的 apply_robot_type）。
    包适用机型 = **构建机本仓库**的声明（build.py:write_firmware_manifest 写进包内
        firmware_manifest.json）：config/models/*.yaml 里的全部 profile 构成白名单
        robot_types，config/config.yaml 的 robot_type 只留作单值、给尚未升级的老固件
        做等值兼容 —— 于是打出来的是**通用包**，一份包通行所有机型。

## ⚠ 凭据不要写进本文件

本文件会被 `sync.manifest.json` 同步给**每一个新主控**，写死真实 IP / 账号 / 口令等于
把一台车的凭据灌进所有工程，且明文口令一旦入库就永久留在 git 历史里（删文件也删不掉）。
库内因此只保留**占位值**，实际目标由环境变量或工程外的同名文件提供：

    SB_ROBOT_HOST / SB_ROBOT_PORT / SB_ROBOT_USER / SB_ROBOT_PASSWORD / SB_ROBOT_KEY

优先级：**环境变量 > 工程根 `deploy_config.py`（不入库）> 本文件的占位值**。

环境变量（槽位后缀 `_A` / `_B` / `_C`；不带后缀时对三个槽位同时生效）：

    SB_ROBOT_HOST[_A|_B|_C]  SB_ROBOT_PORT[_A|_B|_C]  SB_ROBOT_USER[...]
    SB_ROBOT_PASSWORD[...]   SB_ROBOT_KEY[...]        （SSH 私钥路径，推荐）

工程外文件（加到 `.gitignore`）：工程根 `deploy_config.py` 里定义
`ROBOT_A` / `ROBOT_B` / `ROBOT_C`（或统一的 `ROBOT`）字典即可。

另建议改用 SSH 密钥认证（`key_file` 指向私钥），口令认证仅作兜底。
"""

import os

# ── 占位模板：不要在这里写真值 ──────────────────────────────────────────────
_TEMPLATE = {
    "host": "",
    "port": 22,
    "user": "",
    "password": "",
    "key_file": "",          # SSH 私钥路径（推荐）；留空时回退口令认证
    "install_dir": "/opt/robot-controller",
    "maps_dir": "/home/linaro/sb/v2.0/maps",
    "data_dir": "/home/linaro/sb/v2.0/data",
    "logs_dir": "/home/linaro/sb/v2.0/logs",
}

_ENV_MAP = {
    "host": "SB_ROBOT_HOST",
    "user": "SB_ROBOT_USER",
    "password": "SB_ROBOT_PASSWORD",
    "key_file": "SB_ROBOT_KEY",
}

_OVERRIDE = None


def _override_module():
    """工程外覆盖：**工程根**/deploy_config.py（应加 .gitignore），可定义 ROBOT_A/B/C"""
    global _OVERRIDE
    if _OVERRIDE is not None:
        return _OVERRIDE
    import importlib.util

    for candidate in ("deploy_config.py", os.path.join("config", "deploy_config.py")):
        path = os.path.join(os.getcwd(), candidate)
        if not os.path.isfile(path):
            continue
        spec = importlib.util.spec_from_file_location("_sb_deploy_config", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)  # noqa: S102 —— 工程内自建文件，属可信输入
        _OVERRIDE = mod
        return mod
    _OVERRIDE = False
    return None


def _load_slot(slot: str, env_suffix: str) -> dict:
    """按槽位装配一台目标机：环境变量 > 工程外 override > 占位值"""
    out = dict(_TEMPLATE)

    # 1) 环境变量（CI / 构建机不落盘注入）
    for key, var in _ENV_MAP.items():
        val = os.environ.get(f"{var}{env_suffix}", "").strip() or os.environ.get(var, "").strip()
        if val:
            out[key] = val
    port = os.environ.get(f"SB_ROBOT_PORT{env_suffix}", "").strip()
    if port.isdigit():
        out["port"] = int(port)

    # 2) 工程外 override（只在有值时覆盖，避免把占位值盖回去）
    mod = _override_module()
    if mod is not None:
        for src_name in (slot, "ROBOT"):
            src = getattr(mod, src_name, None)
            if isinstance(src, dict):
                for k in out:
                    v = src.get(k)
                    if v not in (None, ""):
                        out[k] = v
                break
    return out


ROBOT_A = _load_slot("ROBOT_A", "_A")
ROBOT_B = _load_slot("ROBOT_B", "_B")
ROBOT_C = _load_slot("ROBOT_C", "_C")

# 实际生效目标：默认 A；`prebuild_so.py --robot ROBOT_C` 可切到别的槽位。
CURRENT_ROBOT = ROBOT_A
