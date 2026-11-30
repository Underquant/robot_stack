"""
雷达参数下发服务 — 把「雷达参数」分区（grinder_1_5_*）的值写进车机配置文件，
做到"保存即生效"（grinder_1_5_1/2 重启雷达节点；grinder_1_5_3 只写 lightning
配置、不重启任何节点 —— 见 LIGHTNING_GROUP 注释）。

下发对象（车机上真正被加载的文件，路径与 start.sh 4e-0 探测的 WS 一致；具体型号的
launch/config 文件名取自机型 profile 引用的雷达型号表 config/models/lidars.yaml）:
    {WS}/install/livox_ros_driver2/share/livox_ros_driver2/launch_ROS2/<launch>
        ← grinder_1_5_1 雷达驱动设置（xfer_format / publish_freq / multi_topic / frame_id）
    {WS}/install/livox_ros_driver2/share/livox_ros_driver2/config/<config>
        ← grinder_1_5_2 雷达硬件设置（IP / 点云坐标类型 / 扫描模式 / 安装外参）
    {WS}/src/livox_ros_driver2/ 下同名副本一并写入（colcon --symlink-install 时 install
    侧就是 src 的软链，两次写入落在同一份文件上；非软链时两侧都改，避免重编后又变回去）
    程序面 config/lightning.yaml（路径解析见 _lightning_yaml）
        ← grinder_1_5_3 建图定位设置（point_filter_num / filter_size_scan /
          ivox_grid_resolution / roi.height_min）

首次改写前留一份 <文件>.bak（仅当 .bak 不存在时创建），便于现场回滚。

重启（对齐 start.sh 4e-0 / 4e-2 的启动方式: linaro 身份 + nohup；Livox 单独走默认 DDS 传输）:
    grinder_1_5_1 / grinder_1_5_2 → 重启 Livox 驱动 → 再重启雷达倾斜矫正
    （倾斜矫正不随后者参数变化，但点云链上游被重建，一并重启保证订阅干净）

Livox 的 DDS 传输必须跟 start.sh 4e-0 保持一致: **不设** FASTDDS_BUILTIN_TRANSPORTS。
本服务是 root 服务进程的子进程, 环境里带着 start.sh 末尾导出的 UDPv4, 不显式 unset
就会把驱动重新拉成纯 UDP —— MID360 CustomMsg 单帧约 320KB @10Hz, 纯 UDP 实测掉到
1~2Hz, Fast-LIO 无 /Odometry → 建图 15s 超时失败（2026-10-25 现场复现）。
即"在 App 里改一次雷达参数"就会把一键安装包修好的点云链路打回坏的状态。

为什么脚本走 `bash -s`(stdin) 而不是写临时文件或 `bash -c`:
    pkill/pgrep 的模式串里有 livox_ros_driver2 / install/lidar_tilt_correction 这些字面量，
    若它们出现在解释器的 cmdline 里（bash -c "..."），pkill -f 会命中自己所在的 shell
    把脚本打断在同一行（start.sh _ensure_user 自匹配陷阱的同类问题）。
"""

import json
import os
import re

from sbkit import log, atomic_write_text, get_config_path, get_project_root
from sbkit.ros.config import LIDAR_CONFIG, LIDAR_LAUNCH, LOG_DIR, MODEL_LIDAR_TOPIC
from sbkit.models import resolve_model
from app.services.node_restart import (
    as_user as _as_user,
    run_script as _run,
    mklog as _mklog,
    brief as _brief,
    find_ros_ws as _find_ros_ws,
    find_hl_ws as _find_hl_ws,
    find_ws_livox as _find_ws,
    source_chain as _source_chain,
)

# 需要下发（保存后不落盘即生效）的分组
LIDAR_GROUPS = ("grinder_1_5_1", "grinder_1_5_2")

# lightning 建图/定位参数（grinder_1_5_3）：只就地写程序面 lightning.yaml，**不重启任何
# 节点** —— lightning 进程不是本服务拉起的，就地重启得复制 start.sh 的 flock/nohup 全套；
# 而两条消费链天然会重读：建图是会话式（robot_actions 起建图时 --config 读文件），定位
# run_loc_online 在 0x1405 重定位（标原点）被 pkill+拉起时重读。故不进 param_apply 的
# RESTART_GROUPS（建图中也允许保存 —— 在跑的进程早已把配置读进内存，改文件不影响它）。
LIGHTNING_GROUP = "grinder_1_5_3"

_SHARE_REL = "install/livox_ros_driver2/share/livox_ros_driver2"
_SRC_REL = "src/livox_ros_driver2"
# 型号差异（launch/config 文件名）取自机型 profile 引用的雷达型号表
# （config/models/lidars.yaml），不在此写死 —— 换雷达型号只改 yaml。
_LAUNCH_SUB = f"launch_ROS2/{LIDAR_LAUNCH}"
_CONFIG_SUB = f"config/{LIDAR_CONFIG}"

# launch 文件里的可调项 → (变量名, 取值渲染)
_LAUNCH_VARS = {
    "xfer_format": lambda v: str(int(v)),
    "publish_freq": lambda v: f"{float(v)}",
    "multi_topic": lambda v: str(int(v)),
    "frame_id": lambda v: "'" + str(v) + "'",
}

_IP_RE = re.compile(r"^(?:\d{1,3}\.){3}\d{1,3}$")
_FRAME_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_/]*$")


# ──────────────────────────────────────────────────────────
#  取值校验（下发前的格式检查）
# ──────────────────────────────────────────────────────────

def validate(values: dict) -> str | None:
    """校验会写进车机文件的字符串字段，返回错误信息（None=通过）"""
    ip = values.get("lidar_ip")
    if ip is not None:
        ip = str(ip).strip()
        # 空 = 现场还没填（config.yaml 的 lidar_ip 默认就是空的），不是"填错了"：
        # 跳过校验，_write_config 也跳过不写。按格式错误拦掉会连带这组其它字段都存不了。
        if ip and (not _IP_RE.match(ip) or any(int(x) > 255 for x in ip.split("."))):
            return "雷达 IP 地址格式不正确（应形如 192.168.3.194）"
    fid = values.get("frame_id")
    if fid is not None:
        if not _FRAME_RE.match(str(fid)):
            return "点云坐标系只能由字母/数字/下划线/斜杠组成，且以字母开头"
    return None


# ──────────────────────────────────────────────────────────
#  文件改写
# ──────────────────────────────────────────────────────────

def _targets(ws: str, sub: str) -> list[str]:
    """install(share) 侧与 src 侧的同名文件，只返回存在的"""
    out = []
    for rel in (_SHARE_REL, _SRC_REL):
        p = os.path.join(ws, rel, sub)
        if os.path.isfile(p):
            out.append(p)
    return out


def _backup(path: str) -> None:
    bak = path + ".bak"
    if os.path.exists(bak):
        return
    try:
        with open(path, "rb") as src, open(bak, "wb") as dst:
            dst.write(src.read())
    except Exception as e:
        log("params", "LIDAR_BAK_FAIL", f"{path}: {e}")


def _write_text(path: str, text: str) -> None:
    """就地改写（保留 inode/属主，install 侧是软链时即改到 src）"""
    _backup(path)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def _sub_var(text: str, name: str, value: str) -> str | None:
    """替换 launch 文件里 `name = 旧值` 的值，保留行尾注释；找不到返回 None"""
    pat = re.compile(rf"^(\s*{name}\s*=\s*)([^\s#]+)(\s*(?:#.*)?)$", re.M)
    if not pat.search(text):
        return None
    return pat.sub(lambda m: m.group(1) + value + m.group(3), text)


# YAML 标量行 `name: 值`（值可带引号，行尾可有注释）—— 用于替换 ROS 侧的
# lid_topic / livox_lidar_topic，与 start.sh 的 sed 同一目标，但保留行尾注释
_YAML_SCALAR_PAT = r'^([ \t]*%s[ \t]*:)[ \t]*("?)([^"#\n]*)\2?[ \t]*(#.*)?$'


def _sub_yaml_scalar(text: str, name: str, value: str,
                     quote: bool = True) -> tuple[str | None, str | None]:
    """替换 YAML 里 `name: 旧值` 为 `name: value`（保留缩进与行尾注释）

    quote=True（默认）写成带引号的 `name: "value"` —— 字符串口径（话题名等）；
    数值口径传 quote=False 写裸标量，与 default_livox.yaml 的字面形态一致，
    人工 diff/核对不吃亏（lightning 的 yaml-cpp 两种写法都按数值读）。

    返回 (新文本, 旧值)；键不存在时返回 (None, None) —— 调用方据此区分
    「配置里没这个键」（不生效）与「值本来就对」（无需重写）。
    """
    pat = re.compile(_YAML_SCALAR_PAT % re.escape(name), re.M)
    m = pat.search(text)
    if m is None:
        return None, None
    old = m.group(3).strip()
    mid = f' "{value}"' if quote else f" {value}"

    def _sub(mm):
        return mm.group(1) + mid + ((" " + mm.group(4)) if mm.group(4) else "")
    return pat.sub(_sub, text, count=1), old


def _write_launch(ws: str, values: dict) -> list[str]:
    written = []
    for path in _targets(ws, _LAUNCH_SUB):
        with open(path, "r", encoding="utf-8") as f:
            text = f.read()
        new = text
        for key, var in _LAUNCH_VARS.items():
            if key not in values:
                continue
            replaced = _sub_var(new, key, var(values[key]))
            if replaced is None:
                raise RuntimeError(f"{os.path.basename(path)} 中未找到 {key} 定义行")
            new = replaced
        if new != text:
            _write_text(path, new)
        written.append(path)
    return written


def _write_config(ws: str, values: dict) -> list[str]:
    written = []
    for path in _targets(ws, _CONFIG_SUB):
        with open(path, "r", encoding="utf-8") as f:
            cfg = json.load(f)
        lidars = cfg.get("lidar_configs") or []
        if not lidars:
            raise RuntimeError(f"{os.path.basename(path)} 中缺少 lidar_configs")
        lidar = lidars[0]
        # 空 = 未填，不改动（与 validate 同一口径）：写个空 IP 进驱动 config 会让雷达起不来
        ip = str(values.get("lidar_ip", "")).strip()
        if ip:
            lidar["ip"] = ip
        if "pcl_data_type" in values:
            lidar["pcl_data_type"] = int(values["pcl_data_type"])
        if "pattern_mode" in values:
            lidar["pattern_mode"] = int(values["pattern_mode"])
        ext = lidar.setdefault("extrinsic_parameter", {})
        for key in ("roll", "pitch", "yaw"):
            fk = f"extrinsic_{key}"
            if fk in values:
                ext[key] = float(values[fk])
        # livox_ros_driver2 解析 extrinsic 时 roll/pitch/yaw 走 GetFloat()、x/y/z 走
        # GetInt()（parse_livox_lidar_cfg.cpp）——x/y/z 必须是整数，写成 0.0 会触发
        # rapidjson 断言（kIntFlag）把驱动打崩（exit -6），故这里取整除。
        for key in ("x", "y", "z"):
            fk = f"extrinsic_{key}"
            if fk in values:
                ext[key] = int(round(float(values[fk])))
        _write_text(path, json.dumps(cfg, indent=2, ensure_ascii=False) + "\n")
        written.append(path)
    return written


# grinder_1_5_3 字段 → lightning.yaml 标量行（字段 key 与 yaml 键逐字一致；
# height_min 实际在 roi: 段，lidar_loc_outlier_th / lidar_loc_pos_noise 在 pgo: 段，
# 但全文件各自仅此一处同名键，按行替换不受段位影响）
_LIGHTNING_VARS = {
    # g2p5 同源 2D 图
    "with_g2p5": lambda v: "true" if v else "false",
    "grid_map_resolution": lambda v: str(float(v)),
    "esti_floor": lambda v: "true" if v else "false",
    "lidar_height": lambda v: str(float(v)),
    "floor_height": lambda v: str(float(v)),
    "min_th_floor": lambda v: str(float(v)),
    "max_th_floor": lambda v: str(float(v)),
    # fasterlio 段（前处理）
    "point_filter_num": lambda v: str(int(v)),
    "filter_size_scan": lambda v: str(float(v)),
    "ivox_grid_resolution": lambda v: str(float(v)),
    # roi 段
    "height_min": lambda v: str(float(v)),
    "range_max": lambda v: str(float(v)),
    "loc_range_max": lambda v: str(float(v)),
    # lidar_loc 段（定位匹配，2026-10-17 空旷场地）
    "filter_intensity_min": lambda v: str(float(v)),
    "force_2d": lambda v: "true" if v else "false",
    "auto_corridor_enabled": lambda v: "true" if v else "false",
    "auto_corridor_degeneracy_threshold": lambda v: str(float(v)),
    "auto_corridor_trigger_frames": lambda v: str(int(v)),
    "auto_corridor_release_frames": lambda v: str(int(v)),
    "auto_corridor_longitudinal_weight": lambda v: str(float(v)),
    "auto_corridor_lateral_weight": lambda v: str(float(v)),
    "grid_search_angle_range": lambda v: str(float(v)),
    "grid_search_angle_step": lambda v: str(int(v)),
    "lidar_loc_odom_th": lambda v: str(float(v)),
    "min_init_confidence": lambda v: str(float(v)),
    "update_err_h": lambda v: str(float(v)),
    "update_err_v": lambda v: str(float(v)),
    "update_lidar_loc_score": lambda v: str(float(v)),
    # pgo 段（图优化噪声，2026-10-17 空旷场地）
    "lidar_loc_outlier_th": lambda v: str(float(v)),
    "lidar_loc_pos_noise": lambda v: str(float(v)),
}


def _write_lightning(values: dict) -> list[str]:
    """把建图/定位参数就地写进程序面 lightning.yaml（不重启进程，见 LIGHTNING_GROUP）"""
    path = _lightning_yaml()
    if not path:
        raise RuntimeError("未找到 lightning 配置（程序面 config/lightning.yaml 与 ~/hl_ws 都缺）")
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    new = text
    changed = False
    for key, render in _LIGHTNING_VARS.items():
        if key not in values:
            continue
        val = render(values[key])
        replaced, old = _sub_yaml_scalar(new, key, val, quote=False)
        if replaced is None:
            raise RuntimeError(f"{os.path.basename(path)} 中未找到 {key} 键（配置版本过旧？）")
        if old != val:
            new = replaced
            changed = True
    if changed:
        _write_text(path, new)  # 值已一致就不写（不白动 mtime，同 derive_model_lidar_topic 口径）
    return [path]


# ──────────────────────────────────────────────────────────
#  节点重启
# ──────────────────────────────────────────────────────────

def _livox_log() -> str:
    return os.path.join(LOG_DIR, "ros", "livox.log")


def _tilt_log() -> str:
    return os.path.join(LOG_DIR, "ros", "lidar_tilt_correction.log")


def _restart_livox(ws: str) -> tuple[bool, str]:
    logfile = _mklog(_livox_log())
    launch = ("cd '{ws}' && source install/setup.bash && "
              "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && "
              # 与 start.sh 4e-0 一致: Livox 走默认 SHM+UDP。纯 UDPv4 会把 320KB/帧的
              # 点云打到 1~2Hz, 建图拿不到 /Odometry(见模块文档)
              "unset FASTDDS_BUILTIN_TRANSPORTS && "
              f"exec ros2 launch livox_ros_driver2 {LIDAR_LAUNCH}").format(ws=ws)
    script = (
        "pkill -9 -f 'livox_ros_driver2|livox_lidar_publisher' 2>/dev/null || true\n"
        "for i in $(seq 1 5); do\n"
        "    pgrep -f 'livox_ros_driver2|livox_lidar_publisher' >/dev/null 2>&1 || break\n"
        "    sleep 1\n"
        "done\n"
        # setsid + 三重定向（对齐 _restart_ltc.sh）：新会话彻底脱离本脚本，
        # 且不继承调用方任何 fd —— 既不会让 subprocess 等不到 EOF（实测过的坑），
        # 也不会让 ROS 节点攥着后端的日志句柄（项目里"节点假死"的同源问题）
        + f"(setsid {_as_user(launch)} >> '{logfile}' 2>&1 < /dev/null &)\n"
        "for i in $(seq 1 15); do\n"
        "    sleep 1\n"
        "    pgrep -f 'livox_ros_driver2_node|livox_lidar_publisher' >/dev/null 2>&1 && break\n"
        "done\n"
        "pgrep -f 'livox_ros_driver2_node|livox_lidar_publisher' >/dev/null 2>&1 || echo LIVOX_NOT_RUNNING\n"
        f"tail -n 5 '{logfile}' 2>/dev/null | sed 's/^/  LOG| /'\n"
    )
    ran, out = _run(script)
    ok = ran and "LIVOX_NOT_RUNNING" not in out
    return ok, "" if ok else _brief(out)


def _restart_tilt() -> tuple[bool, str]:
    ltc_ws = _find_ros_ws()
    hl_ws = _find_hl_ws()
    if not ltc_ws:
        return False, "未找到 sbRosPackage 工作区（~/ros_ws/install/setup.bash）"

    logfile = _mklog(_tilt_log())
    # 与 start.sh 4e-2 同一 source 链（humble → hl_ws → ros_ws；ws_livox 已烘焙进 ros_ws 前缀链）
    publish_cloud = "true" if MODEL_LIDAR_TOPIC == "/cloud_tilt_corrected" else "false"
    cmd = ("{} && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && "
           "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && "
           "exec ros2 run lidar_tilt_correction lidar_tilt_correction "
           f"--ros-args -p publish_cloud:={publish_cloud}").format(
               _source_chain(ltc_ws, hl_ws))
    script = (
        "pkill -9 -f 'install/lidar_tilt_correction' 2>/dev/null || true\n"
        "for i in $(seq 1 5); do\n"
        "    pgrep -f 'install/lidar_tilt_correction' >/dev/null 2>&1 || break\n"
        "    sleep 1\n"
        "done\n"
        + f"(setsid {_as_user(cmd)} >> '{logfile}' 2>&1 < /dev/null &)\n"
        "for i in $(seq 1 10); do\n"
        "    sleep 1\n"
        "    pgrep -f 'install/lidar_tilt_correction' >/dev/null 2>&1 && break\n"
        "done\n"
        "pgrep -f 'install/lidar_tilt_correction' >/dev/null 2>&1 || echo LTC_NOT_RUNNING\n"
    )
    ran, out = _run(script)
    ok = ran and "LTC_NOT_RUNNING" not in out
    return ok, "" if ok else _brief(out)


# ──────────────────────────────────────────────────────────
#  点云主题派生（机型切换联动，对齐 start.sh 4e-0b / 4e-6）
# ──────────────────────────────────────────────────────────

# Fast-LIO 基础配置（在 ws_livox 里，colcon build 会重铺，故只作为派生来源）
_FL_BASE_REL = ("install", "fast_lio", "share", "fast_lio", "config", "mid360.yaml")
# 派生副本落点：<sbRosPackage 工作区>/params/fast_lio.yaml（起建图的 robot_actions 优先读它）
_FL_OUT_NAME = "fast_lio.yaml"
# lightning 配置：真源是程序面 `<项目根>/config/lightning.yaml`（与 config.yaml 同目录，
# OTA 整目录回收保留）；由 loc_server 就地维护 map_path，故只能**就地改同一份**。
# 解析口径必须与 robot_actions/paths.py 的 lightning_yaml()、start.sh 4e-6 一致 ——
# 三处不同步 = 定位读不到配置 / 点云主题不生效，且没有任何报错。
_LIGHTNING_LEGACY_REL = ("src", "lightning-lm-master", "config", "default_livox.yaml")


def _lightning_yaml() -> str:
    """lightning 配置路径（env > config.yaml > 默认落点 > 旧源码树 > install 成品）

    与 robot_actions/paths.lightning_yaml() 同口径：只选**实际存在**的候选，老车未迁移时
    自动落到旧源码树那份（不因升级突然找不到配置）；都没找到返回空串，调用方按"未找到"
    跳过下发、只告警不报错。
    """
    for p in (get_config_path("lightning_yaml", "", "ROBOT_LIGHTNING_YAML"),
              os.path.join(get_project_root(), "config", "lightning.yaml")):
        if p and os.path.isfile(p):
            return p
    ws = _find_hl_ws()
    if ws:
        for rel in (_LIGHTNING_LEGACY_REL,
                    ("install", "lightning", "lib", "lightning", "config", "default_livox.yaml"),
                    ("install", "lightning", "share", "lightning", "config", "default_livox.yaml")):
            p = os.path.join(ws, *rel)
            if os.path.isfile(p):
                return p
    return ""


def derive_model_lidar_topic(robot_type: str) -> dict:
    """按机型 profile 重派生点云主题到 ROS 侧两个消费端。

    点云主题的两个消费端都是**独立进程**（Fast-LIO 建图 / lightning 定位），不 import
    sbRos.config，机型热切换管不到它们，只能靠改它们读的配置文件来换源 ——
    这一段就是 start.sh 开机那次派生（4e-0b / 4e-6）的等价重跑，两边的目标文件与替换
    规则必须一致，否则「热切换过的机型」与「重启后 start.sh 派生的机型」会对不上。

      - Fast-LIO：base 在 ws_livox 的 install/share 里、colcon build 会重铺，故**派生副本**
        到 <ros_ws>/params/fast_lio.yaml（只替换 lid_topic 的值，base 本身不动）
      - lightning：配置真源在程序面 `<项目根>/config/lightning.yaml`（**不在**源码树，成品车
        没有 src/），由 loc_server 就地维护 system.map_path，派生副本会让 map_path 两处分裂，
        故**就地改** livox_lidar_topic 一行；值已一致就不写（不白动 mtime）

    只改文件、不重启进程：正在跑的建图 / 定位仍用旧源，端到端生效要重启主控
    （故调用方在 configWrite 响应里回 `restart_required`）。

    Returns:
        {"ok": bool, "written": [文件], "detail": str} —— 不抛异常：
        点云主题派生失败不该让 configWrite 整体失败（机型本身已经切好了）。
    """
    report = {"ok": False, "written": [], "detail": ""}
    try:
        topic = resolve_model(robot_type)["profile"]["lidar_topic"]
    except Exception as e:
        report["detail"] = f"机型 {robot_type} 的点云主题解析失败: {e}"
        return report

    notes = []

    # ① Fast-LIO —— 派生副本
    ws_livox = _find_ws()
    base = os.path.join(ws_livox, *_FL_BASE_REL) if ws_livox else ""
    ros_ws = _find_ros_ws()
    if not ros_ws:
        notes.append("未找到 sbRosPackage 工作区（~/ros_ws），跳过 Fast-LIO 派生")
    elif not base or not os.path.isfile(base):
        notes.append(f"未找到 Fast-LIO 基础配置（{base}），跳过 Fast-LIO 派生")
    else:
        try:
            with open(base, "r", encoding="utf-8") as f:
                new_text, _ = _sub_yaml_scalar(f.read(), "lid_topic", topic)
            if new_text is None:
                notes.append(f"Fast-LIO 基础配置里没有 lid_topic 键，派生副本未生效: {base}")
            else:
                out_dir = os.path.join(ros_ws, "params")
                os.makedirs(out_dir, exist_ok=True)
                try:
                    # 后端可能以 root 写、linaro 身份的节点读（同 robot_param_apply._params_dir）
                    os.chmod(out_dir, 0o777)
                except OSError:
                    pass
                out = os.path.join(out_dir, _FL_OUT_NAME)
                atomic_write_text(out, new_text)
                report["written"].append(out)
        except Exception as e:
            notes.append(f"Fast-LIO 派生失败: {e}")

    # ② lightning —— 就地改
    lt_yaml = _lightning_yaml()
    if not lt_yaml:
        notes.append("未找到 lightning 配置（程序面 config/lightning.yaml 与 ~/hl_ws 都缺），"
                     "跳过点云主题下发")
    else:
        try:
            with open(lt_yaml, "r", encoding="utf-8") as f:
                new_text, old = _sub_yaml_scalar(f.read(), "livox_lidar_topic", topic)
            if new_text is None:
                notes.append(f"lightning 配置里没有 livox_lidar_topic 键: {lt_yaml}")
            else:
                # Livox keeps only livox_lidar_topic. Remove a generic
                # PointCloud2 topic so no publisher-less subscriber survives.
                generic_text, generic_old = _sub_yaml_scalar(
                    new_text, "lidar_topic", "")
                if generic_text is not None:
                    new_text = generic_text
                if old != topic or generic_old not in (None, ""):
                    _write_text(lt_yaml, new_text)
                    report["written"].append(lt_yaml)
        except Exception as e:
            notes.append(f"lightning 点云主题下发失败: {e}")

    report["ok"] = not notes
    report["detail"] = " / ".join(notes)
    return report


# ──────────────────────────────────────────────────────────
#  对外入口
# ──────────────────────────────────────────────────────────

def apply_group(group_key: str, values: dict) -> dict:
    """写入该组参数对应文件并按需重启节点。返回报告，不抛异常。

    report = {group, ok, written:[文件], restarted:{livox, tilt}, detail}
    grinder_1_5_3（LIGHTNING_GROUP）只写 lightning.yaml、不重启节点，restarted 留空。
    """
    report = {"group": group_key, "ok": False, "written": [],
              "restarted": {"livox": None, "tilt": None}, "detail": ""}
    err = validate(values)
    if err:
        report["detail"] = err
        return report

    if group_key != LIGHTNING_GROUP:
        ws = _find_ws()
        if not ws:
            report["detail"] = "未找到 ws_livox 工作区（install/setup.bash）"
            return report

    try:
        if group_key == "grinder_1_5_1":
            report["written"] = _write_launch(ws, values)
        elif group_key == "grinder_1_5_2":
            report["written"] = _write_config(ws, values)
        elif group_key == LIGHTNING_GROUP:
            report["written"] = _write_lightning(values)
        else:
            report["detail"] = f"分组 {group_key} 不需要下发"
            return report
    except Exception as e:
        report["detail"] = f"写配置文件失败: {e}"
        log("params", "LIDAR_APPLY_FAIL", f"{group_key}: {e}")
        return report

    if not report["written"]:
        report["detail"] = "未找到可写入的雷达配置文件"
        return report

    if group_key == LIGHTNING_GROUP:
        # 生效时机：建图下次开始生效；定位在 0x1405 重定位（标原点）拉起进程或重启主控后生效
        report["ok"] = True
        report["detail"] = "已写入 lightning.yaml：建图下次开始生效；定位在标原点或重启主控后生效"
        log("params", "LIDAR_APPLY", f"{group_key}: files={len(report['written'])} (lightning no-restart)")
        return report

    livox_ok, livox_out = _restart_livox(ws)
    report["restarted"]["livox"] = livox_ok
    tilt_ok, tilt_out = _restart_tilt()
    report["restarted"]["tilt"] = tilt_ok

    report["ok"] = livox_ok and tilt_ok
    detail = []
    if not livox_ok:
        detail.append("Livox 驱动未起来: " + livox_out)
    if not tilt_ok:
        detail.append("倾斜矫正未起来: " + tilt_out)
    report["detail"] = " / ".join(detail)
    log("params", "LIDAR_APPLY", f"{group_key}: files={len(report['written'])} "
                                 f"livox={livox_ok} tilt={tilt_ok}"
                                 + (f" {report['detail']}" if report["detail"] else ""))
    return report
