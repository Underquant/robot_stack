# -*- coding: utf-8 -*-
"""机器人端路径 — 单一事实来源。

本包随 colcon 装在 ROS 工作区, **import 不到 sbCommon/sbRos**（见 sb_ros_log/log.py 说明），
所以这里自包含地实现一遍与后端**同口径**的路径解析, 供本包所有节点共用:

  * 目录类（data/maps/logs）: 环境变量 > config.yaml 键 > `${INSTALL_DIR}/<同名>`。
    与 `sbCommon.get_config_path`（env > config.yaml > 默认）**优先级一致**；
    默认落点也和 `sbRos.config`（`get_project_root()/<同名>`, 即安装根下）一致。
    历史上这里把 `~/sb/v2.0/logs` 与 `~/sb/v2.0/maps` 写死成字面量 —— 现场若改了
    config.yaml 的 dir_map/dir_log, 节点侧不会跟随, 于是同一份地图被两处指到不同目录
    （"map_path 分裂"），且没有任何报错。
  * lightning 定位配置: 见 lightning_yaml()。
  * 运行期状态文件（作业断点 / 续打进度）: 见 state_path()，落数据面。
  * 日志: log_path() 统一**先建目录再开文件** —— 原 common.py 三处 `open(...,"ab")`
    不建目录，车机上 logs/ 缺失（全新装机 / 被清理过）时直接抛 FileNotFoundError，
    把 0x1301 建图与 0x1302 保存整个打断。
"""
import os

from .atomic_io import atomic_write_text


# ── 安装根 与 config.yaml ──
INSTALL_DIR = os.environ.get("ROBOT_INSTALL_DIR") or "/opt/robot-controller"
_CONFIG_YAML = os.path.join(INSTALL_DIR, "config", "config.yaml")


def _config_yaml_key(key: str) -> str:
    """读 config.yaml 的顶层键（取不到返回空串）

    本包随 colcon 装在 ROS 工作区，**import 不到 sbCommon/sbRos**（见 sb_ros_log/log.py 说明），
    故不借 `get_config_path`，按本文件既有风格用行扫描 —— 只认顶格键，够用且不引入依赖。
    读不了 / 键缺失一律当"未配置"：这是启动路径，不能为一份可选覆盖项起不来。
    """
    try:
        with open(_CONFIG_YAML, "r", encoding="utf-8") as f:
            for line in f:
                if not line.strip() or line[:1].isspace() or line.lstrip().startswith("#"):
                    continue
                name, sep, value = line.partition(":")
                if sep and name.strip() == key:
                    return value.strip().strip('"').strip("'")
    except OSError:
        pass
    return ""


# ── 目录类路径（data/maps/logs）：与后端同口径 ──
# 优先级 env > config.yaml 键 > `${INSTALL_DIR}/<同名>`，与 sbCommon.get_config_path 一致；
# 默认落点也与 sbRos.config 的 `get_project_root()/<同名>`（= 安装根下）一致。
# 三处消费同一口径才不会再出现"节点写 A 目录、后端列 B 目录"这类静默分叉。
def _resolve_dir(env_var: str, key: str, default: str) -> str:
    for path in (os.environ.get(env_var) or "", _config_yaml_key(key), default):
        if path:
            return os.path.expanduser(path)
    return default


DATA_DIR_DEFAULT = os.path.join(INSTALL_DIR, "data")
MAPS_DIR_DEFAULT = os.path.join(INSTALL_DIR, "maps")
LOG_DIR_DEFAULT = os.path.join(INSTALL_DIR, "logs")


def data_dir() -> str:
    """数据面目录（config.yaml 的 dir_data；缺省 ${INSTALL_DIR}/data）"""
    return _resolve_dir("ROBOT_DATA_DIR", "dir_data", DATA_DIR_DEFAULT)


def maps_dir() -> str:
    """地图目录（config.yaml 的 dir_map；缺省 ${INSTALL_DIR}/maps）"""
    return _resolve_dir("ROBOT_MAP_DIR", "dir_map", MAPS_DIR_DEFAULT)


def logs_dir() -> str:
    """日志目录（config.yaml 的 dir_log；缺省 ${INSTALL_DIR}/logs）"""
    return _resolve_dir("ROBOT_LOG_DIR", "dir_log", LOG_DIR_DEFAULT)


# 模块级快照：进程存活期内 config.yaml 不会变，与改前（import 时读 env）语义一致。
# 日志与地图各有一处按模块常量消费（log_path / protocol.MAPS_DIR），保名不改调用方。
LOG_DIR = logs_dir()


def state_path(name: str) -> str:
    """运行期状态文件（作业断点 job_checkpoint.json / 续打进度 progress.json）的落点。

    统一落**数据面**（dir_data, 默认 ~/sb/v2.0/data）：它是运行期状态，不是地图产物；
    且该目录在 OTA 里被回收保留，重启/升级不丢（改前散在 `~/map/` —— 用户家目录根下，
    既不在部署布局表、也不在持久化与卸载清单里，无归属、易被清掉）。
    旧位置的一次性迁移见 deploy/update.sh 的 `_ensure_runtime_essentials`（作业状态文件迁移段）。
    """
    return os.path.join(data_dir(), name)


def ensure_dir(path: str) -> str:
    """确保目录存在并返回它(幂等)。建不出来时抛 OSError, 交给调用方定策略。"""
    os.makedirs(path, exist_ok=True)
    return path


def log_path(name: str) -> str:
    """返回 `<LOG_DIR>/<name>` 的绝对路径, 并确保 LOG_DIR 存在。

    只负责"建目录 + 给路径", 打开失败由调用方决定:
      * common.py 让它抛 —— 建图/保存拿不到日志就该失败, 而不是静默丢诊断;
      * loc_server 用 try 包住并退回 subprocess.DEVNULL (定位是常驻守护, 不能因此不拉起)。
    """
    return os.path.join(ensure_dir(LOG_DIR), name)


# ── 工作区探测（ws_livox / ros_ws）──
# 候选清单在本文件**只写一份**。改前 protocol.py、app/services/lidar_apply.py、
# app/utils/selfcheck.py 各抄一遍、start.sh 4e-0/4e-2/4e-5/4e-7 再各写一遍 for 循环 ——
# 顺序靠注释手工对齐，某处改漏不会报错，只表现为"那个节点找不到工作区起不来"。
# 本包随 colcon 装在 ROS 工作区，import 不到 app/services（受保护包亦不能反向依赖），
# 故跨 ROS 包边界无法再合一：app 侧的唯一实现是 app/services/node_restart.py（同一候选序），
# shell 侧是 start.sh 的 _probe_ws()。**三处改一处必须同步另外两处。**
WS_LIVOX_CANDIDATES = (
    os.path.expanduser("~/ws_livox"), "/home/linaro/ws_livox", "/home/ubuntu/ws_livox",
)
# 新位置 ~/ros_ws 优先、旧位置 ~/sb/v2.0/ros_ws（2026-10-14 前，数据面目录）兜底 ——
# 存量车未搬迁成功时不至于读不到参数（归位见 start.sh _ros_ws_relocate）。
ROS_WS_CANDIDATES = (
    os.path.expanduser("~/ros_ws"), "/home/linaro/ros_ws", "/home/ubuntu/ros_ws",
    os.path.expanduser("~/sb/v2.0/ros_ws"), "/home/linaro/sb/v2.0/ros_ws",
    "/home/ubuntu/sb/v2.0/ros_ws",
)


def find_workspace(candidates) -> str:
    """返回首个含 install/setup.bash 的候选目录（都不可用返回空串）"""
    for d in candidates:
        if os.path.isfile(os.path.join(d, "install", "setup.bash")):
            return d
    return ""


def find_ws_livox() -> str:
    """探测 ws_livox 工作区（候选序见 WS_LIVOX_CANDIDATES）"""
    return find_workspace(WS_LIVOX_CANDIDATES)


def find_ros_ws() -> str:
    """探测 sbRosPackage 工作区（候选序见 ROS_WS_CANDIDATES）"""
    return find_workspace(ROS_WS_CANDIDATES)


# ── ROS 节点参数文件（参数页下发）──
def node_params_path(env_var: str, filename: str) -> str:
    """节点参数文件落点：环境变量 > `<ROS_WS>/params/<filename>`。

    **与写入侧同口径**：app/services/robot_param_apply.py 的 write_params 也走
    app/services/node_restart.py::find_ros_ws()（同一候选序，旧位置 ~/sb/v2.0/ros_ws 兜底）。
    改前节点把 `~/ros_ws/params/` 写死，写入侧却按候选序落 —— 工作区被判在旧位置时，
    参数页保存成功、节点读不到，静默退回 declare 默认值（现场表现成"改了参数没反应"，
    与 lightning map_path 分裂同一个坑）。env 覆盖是排查用后门，保留。
    """
    return (os.environ.get(env_var)
            or os.path.join(find_ros_ws() or os.path.expanduser("~/ros_ws"),
                            "params", filename))


# ── Lightning 定位/建图配置（现场可写）──
# 真源已从**源码树** `~/hl_ws/src/lightning-lm-master/config/default_livox.yaml` 收敛到程序面
# `${INSTALL_DIR}/config/lightning.yaml` —— 与 config.yaml 同目录（该目录在 OTA 里整目录回收
# 保留），不再依赖成品镜像车上并不存在的 src/（缺它 = 定位进程 `YAML::BadFile` abort，现场实测）。
# 该文件由 loc_server 就地维护 `system.map_path`，由 start.sh 4e-6 就地改点云主题，
# 建图 `run_slam_online` 与定位 `run_loc_online` **共用这一份**（派生副本会让 map_path 分裂）。
# 解析口径必须与 **app/services/lidar_apply.py** 和 **start.sh 4e-6** 一致:
# 三处不同步 = 定位读不到配置 / 点云主题不生效，且没有任何报错。
LIGHTNING_YAML_DEFAULT = os.path.join(INSTALL_DIR, "config", "lightning.yaml")
# 历史位置，仅作兜底候选（老车尚未迁移 / 仍有现场改动的 map_path 时还要读它）
_LEGACY_LIGHTNING_YAML = os.path.expanduser(
    "~/hl_ws/src/lightning-lm-master/config/default_livox.yaml")
# 成品车只读兜底: 随 lightning 二进制一起装在 install 树里的出厂配置
_INSTALL_LIGHTNING_YAML = (
    os.path.expanduser("~/hl_ws/install/lightning/lib/lightning/config/default_livox.yaml"),
    os.path.expanduser("~/hl_ws/install/lightning/share/lightning/config/default_livox.yaml"),
)


def lightning_yaml() -> str:
    """当前 lightning 配置路径（优先级: 环境变量 > config.yaml > 默认落点 > 旧源码树 > install 成品）

    **真正存在**的候选才会被选中，所以老车迁移前后自动落到同一份：
      * 已迁移 → `${INSTALL_DIR}/config/lightning.yaml`；
      * 未迁移 → 旧源码树那份（维持改前行为，不因升级突然找不到配置）。
    都不可用时返回默认落点（不是空串）—— 调用方靠 `os.path.exists` 判"有没有"，
    路径指向真源才能让日志与现场排查落到同一处。
    """
    for path in (os.environ.get("ROBOT_LIGHTNING_YAML") or "",
                 _config_yaml_key("lightning_yaml"),
                 LIGHTNING_YAML_DEFAULT,
                 _LEGACY_LIGHTNING_YAML) + _INSTALL_LIGHTNING_YAML:
        if path and os.path.isfile(path):
            return path
    return LIGHTNING_YAML_DEFAULT
