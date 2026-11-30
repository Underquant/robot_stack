"""
参数下发服务 — 把「算法参数」（grinder_1_6_*）、「导航参数/停障设置」（grinder_1_4_2）
与「系统设置/通讯设置+底盘运动参数」（grinder_1_3_7 / grinder_1_3_8）渲染成车机 ROS
参数文件并重启对应节点，做到"保存即生效"、且重启/部署后不丢。

下发对象（节点启动时各自注入 --ros-args --params-file，见各节点 main()）:
    {ROS_WS}/params/path_follower.yaml          ← grinder_1_6_1 行走控制 + grinder_1_4_2 停障设置
    {ROS_WS}/params/segment_planner.yaml        ← grinder_1_6_2 规划参数
    {ROS_WS}/params/lidar_tilt_correction.yaml  ← grinder_1_6_3 雷达倾斜矫正
    {ROS_WS}/params/grinder_remote.yaml         ← grinder_1_3_7 通讯设置（底盘串口设备/波特率）
                                                  + grinder_1_3_8 底盘运动参数（减速比/轮径/轮距）

另有**单字段通道**（目标节点不在 NODE_GROUPS 的渲染体系里，故不整组渲染，见 _apply_odom_lidar_y）:
    {HL_WS}/install/…/config/odom_offset.yaml   ← grinder_1_6_3 的 lidar_y
    （odom_offset 属 hl_ws 工作区，由 start.sh 4e-1 以 --params-file 注入 —— 它不读
      {ROS_WS}/params/<node>.yaml，也不 declare 本组其它字段。）
    {ROS_WS}/params/simple_mapper.yaml          ← grinder_1_4_3 的建图参数
    （map_resolution 栅格分辨率 + map_z_min/map_z_max 投影高度带 +
      map_hit_threshold 障碍确认帧数 + map_max_range 射线最大长度。
      simple_mapper 是会话式进程，每次开始建图才由 common.start_mapping 拉起并读这份文件，
      故只落盘、不重启节点，见 apply_simple_mapper —— 也没进 NODE_GROUPS 的渲染/重启体系。）
    {ROS_WS}/params/fast_lio.yaml               ← grinder_1_4_6 的 3D 建图参数（FAST-LIO）
    + ws_livox 的 install base（start.sh 4e-0b 派生源）
    （filter_size_surf/filter_size_map 降采样 + det_range 量程 + pcd_save interval。
      FAST-LIO 同是会话式（fast_lio_launch 起建图现读），且配置文件是完整 FAST-LIO 配置
      而非渲染文件，故按行文本替换、两处同步，见 apply_fast_lio。）

为什么参数文件由节点自己读，而不是在启动命令里加 --params-file:
    启动点有 4 处以上（start.sh 4e-7/4e-2、pf_ctl.sh、seg_planner_ctl.sh、ltc_ctl.sh），
    要求它们永远同步不现实。2026-09-12 就因为"只有部署脚本带参数、start.sh 不带"，同一台
    车"部署启动"与"重启启动"跑在不同增益上（带宽 0.148 vs 0.097 rad/s，蛇形周期 42s vs
    65s）。放节点里则唯一来源、启动方式无关，原理上不可能再漂。

为什么是"写文件 + 重启"而不是 ros2 param set:
    path_follower / lidar_tilt_correction 没有 add_on_set_parameters_callback，参数只在
    节点启动时读一次，ros2 param set 只改 param server 的值、节点行为不变。
    segment_planner 只有 region_edge_margin / short_run_ratio 在函数内实时读，另三个
    （path_point_density / segment_reach_threshold / approach_min_dist_m）同样是启动时读。
    三组统一走「落盘 + 重启」，口径一致、不留"哪几个是热的"这种隐性知识。

重启脚本走 `bash -s`(stdin) 而不是 `bash -c`: pkill/pgrep 的模式串里有
install/robot_path_follower 这类字面量，出现在解释器 cmdline 里会自匹配
（start.sh _ensure_user 自匹配陷阱的同类问题，详见 lidar_apply.py 说明）。
"""

import glob
import os
import re

from sbkit import log, atomic_write_text
from sbkit.ros.config import LOG_DIR
from app.services.node_restart import (
    as_user as _as_user,
    run_script as _run,
    mklog as _mklog,
    brief as _brief,
    find_ros_ws as _find_ros_ws,
    find_hl_ws as _find_hl_ws,
    find_ws_livox as _find_ws_livox,
    source_chain as _source_chain,
)

# 需要下发（保存后随即重启节点生效）的分组 → 目标节点
# 注意：一个节点可以挂多个分组（path_follower 同时吃 1_6_1 行走控制与 1_4_2 停障设置），
# 此时节点只有一个参数文件，写入必须把同节点其它分组的当前值一起合并进去，
# 否则后保存的分组会把先前分组的参数整份覆盖掉（见 _node_values）。
NODE_GROUPS = {
    "grinder_1_6_1": "path_follower",
    "grinder_1_6_2": "segment_planner",
    "grinder_1_6_3": "lidar_tilt_correction",
    "grinder_1_4_2": "path_follower",
    # 通讯设置: 底盘 grinder_remote（hl_ws）的串口设备/波特率。
    "grinder_1_3_7": "grinder_remote",
    # 底盘运动参数: 同一个 grinder_remote 的差速运动学整定值（减速比/轮径/轮距）。
    # 与上面同节点 ⟹ 共用同一份参数文件，靠 _node_values 合并，别各写各的。
    "grinder_1_3_8": "grinder_remote",
}

# 各分组里"目标节点真正 declare 了"的字段白名单。未列出的字段照旧存参数页存档
# （t_sys_param 表，见 app/services/grinder_params.py）—— 改了只落盘、对车机无影响，
# 但不写进参数文件 —— 分组是给现场看的语义单元，
# 节点只认自己 declare 的参数，文件里多出未声明的参数会让 rcl 报错、整个节点起不来。
#   grinder_1_4_2（停障设置）5 个字段里 path_follower 只消费 2 个：
#     obstacle_threshold → 前方障碍检测距离(原硬编码 STOP_FRONT=2.0)
#     emergency_distance → 绕障放弃距离(原硬编码 _AVOID_ABORT_DIST=0.5)
#   decel_distance / laser_stop_switch / sonar_detect 车机侧无任何消费者，故不下发。
GROUP_FIELDS = {
    "grinder_1_4_2": ("obstacle_threshold", "emergency_distance"),
    #   grinder_1_3_7（通讯设置）两个字段参数页与节点不同名（见 _NODE_FIELD_ALIASES），
    #   这里用**参数页的 key**；写文件前统一改名成 grinder_remote declare 的 port/baud。
    "grinder_1_3_7": ("chassis_serial_port", "chassis_serial_baud"),
    #   grinder_1_3_8（底盘运动参数）四个字段节点都 declare 了，但**口径不同**：
    #   参数页填的是轮径（见 _NODE_FIELD_TRANSFORMS），这里同样用参数页的 key。
    "grinder_1_3_8": ("reduction_ratio", "wheel_diameter", "wheel_separation",
                      "drive_reverse", "use_imu_yaw", "imu_yaw_invert",
                      "imu_stale_timeout"),
    #   grinder_1_6_3（雷达倾斜矫正）里**只有 lidar_y 不是**目标节点的参数 ——
    #   lidar_y 属 odom_offset(hl_ws)，tilt 节点没 declare 它，写进 lidar_tilt_correction.yaml
    #   会让整个节点起不来；它走单字段通道 _apply_odom_lidar_y 写 odom_offset.yaml。
    #   仅列「两状态摆平」实际用到的字段；两状态恒定开启（无开关，节点 use_two_state 默认
    #   true）。节点另支持的逐帧动态/固定角字段（pitch_offset / roll_offset / roll_alpha /
    #   invert_pitch / invert_roll / use_fixed_pitch / fixed_pitch_deg / fixed_roll_deg）
    #   已从参数页移除，故不下发（节点走 declare 默认值）。
    "grinder_1_6_3": ("level_pitch_deg", "tilted_pitch_deg",
                      "pitch_threshold_deg", "hysteresis_deg", "pitch_alpha",
                      "lidar_x", "lidar_z"),
}

# 参数页字段名 → 节点 declare 的参数名。只对列出的分组生效（其余分组同名直通）：
# 参数页面向现场用更直白的中文语义命名（chassis_serial_port=底盘串口设备），
# 而 grinder_remote 早期已固定 declare('port'/'baud')，改节点源码会动到既有部署，
# 故在写参数文件这一步做映射，两边解耦。
_NODE_FIELD_ALIASES = {
    "grinder_1_3_7": {"chassis_serial_port": "port", "chassis_serial_baud": "baud"},
}

# 参数页字段名 → (节点 declare 的参数名, 值变换)。用于**两边口径不同**的字段 ——
# 只改名字的走上面的 _NODE_FIELD_ALIASES，这里多一步值换算。
#   grinder_1_3_8.wheel_diameter: 参数页按整车规格书口径填「轮径」，而 grinder_remote 的
#   差速解算用的是 wheel_radius（轮半径），故写文件前折半。折半漏了/折反了 = 车按 2 倍
#   速跑、轮速回报也差 2 倍，现场表现为"速度对不上"而不是报错，最难查。
#   值和参数页一样已经过 grinder_params._validate_value（number + 量程），这里不再校验。
_NODE_FIELD_TRANSFORMS = {
    "grinder_1_3_8": {"wheel_diameter": ("wheel_radius", lambda v: round(float(v) / 2.0, 6))},
}

# 「建图和定位设置」(grinder_1_4_3) 的建图参数 —— 目标 simple_mapper 是**会话式**
# 进程(每次开始建图才由 robot_actions.common.start_mapping 拉起, 非常驻), 故不重启任何
# 节点, 只把值落到 {ROS_WS}/params/simple_mapper.yaml; 起建图时 common.start_mapping 现读
# (见 robot_actions/protocol.py 的 simple_mapper_params) —— 参数页改完下次开始建图生效。
SIMPLE_MAPPER_GROUP = "grinder_1_4_3"
SIMPLE_MAPPER_NODE = "simple_mapper"
# 文件名与 robot_actions/protocol.py 的 SIMPLE_MAPPER_PARAMS_FILE 必须一致(两处不同步 =
# 下发不生效且无任何报错)。
SIMPLE_MAPPER_PARAMS_FILE = "simple_mapper.yaml"
# 参数页字段名 -> (节点参数名, 渲染类型)。类型必须与节点 declare 一致 —— hit_threshold 是 int,
# 落成 double 会让 rcl 类型不匹配、simple_mapper 起不来。可调集合须与
# robot_actions/protocol.py 的 SIMPLE_MAPPER_TUNABLE 一致(那边是节点参数名 -> 类型)。
_SIMPLE_MAPPER_FIELDS = {
    "map_resolution": ("resolution", float),
    "map_z_min": ("z_min", float),
    "map_z_max": ("z_max", float),
    "map_hit_threshold": ("hit_threshold", int),
    "map_max_range": ("max_range", float),
}

# 「3D建图参数(FAST-LIO)」(grinder_1_4_6) —— 目标 FAST-LIO 同为**会话式**进程(每次开始建图才
# 由 robot_actions 的 fast_lio_launch 拉起并现读 {ROS_WS}/params/fast_lio.yaml), 故只落盘、
# 不重启节点, 参数页改完下次开始建图生效。与 simple_mapper 不同: fast_lio.yaml 不是「只含
# 本组字段」的渲染文件, 而是 start.sh 4e-0b 从 base 派生的**完整** FAST-LIO 配置(外参/协方差
# 等几十项), fast_lio_launch 把它整个当 config_file 用 —— 不能整份渲染覆盖(缺参数 FAST-LIO
# 起不来), 只能按行文本替换本组 4 个值(保缩进/注释/其余参数, 见 apply_fast_lio)。
FAST_LIO_GROUP = "grinder_1_4_6"
# 文件名与 robot_actions/protocol.py 的 FAST_LIO_PARAMS_FILE、start.sh 4e-0b 的 _FL_OUT
# 必须一致(两处不同步 = 下发不生效且无任何报错)。
FAST_LIO_PARAMS_FILE = "fast_lio.yaml"
# base 是 start.sh 4e-0b 的派生源: 每次 start.sh 跑都从它 sed 全量复制出派生副本(只换
# lid_topic) —— 只改派生副本, 下次 start.sh 重派生时被 base 旧值整份盖掉, 故两处同步改。
_FAST_LIO_BASE_REL = ("install", "fast_lio", "share", "fast_lio", "config", "mid360.yaml")

# 参数页字段名 -> (yaml 键, 渲染类型)。四个键在 mid360.yaml 里都唯一出现一次
# (filter_size_surf/filter_size_map 在 ros__parameters 顶层, det_range 在 mapping: 下,
# interval 在 pcd_save: 下), 按「行首空白+键名+冒号」锚定、只替换数值部分, 行尾注释原样。
# 类型须与 FAST-LIO 的 declare 一致 —— interval 是 int, 落成 50.0 会让 rcl 类型不匹配。
_FAST_LIO_FIELDS = {
    "fastlio_filter_size_surf": ("filter_size_surf", float),
    "fastlio_filter_size_map": ("filter_size_map", float),
    "fastlio_det_range": ("det_range", float),
    "fastlio_pcd_interval": ("interval", int),
}

# 各组参数的 ROS 类型：number 一律渲染成浮点（三节点这些参数全是 double 声明），
# boolean/string 原样。渲染时保留 Python 类型即可 —— 写成 0.0 还是 0 会决定 rcl
# 解析成 double 还是 int，与 declare_parameter<T> 不匹配会直接报参数类型错误。

# 参数文件相对工作区（_find_ros_ws 返回的就是 .../ros_ws）的路径
_PARAMS_SUBDIR = ("params",)

# ──────────────────────────────────────────────────────────
#  工作区 / 参数目录
# ──────────────────────────────────────────────────────────

def _params_dir(ws: str) -> str:
    d = os.path.join(ws, *_PARAMS_SUBDIR)
    if not os.path.isdir(d):
        os.makedirs(d, exist_ok=True)
        # 参数文件由后端（可能以 root 运行）写、由 linaro 身份的节点读 ——
        # 目录留可读即可，与 node_restart.mklog 一致地放开权限，免得换个用户就写不进去
        try:
            os.chmod(d, 0o777)
        except OSError:
            pass
    return d


# ──────────────────────────────────────────────────────────
#  YAML 渲染
# ──────────────────────────────────────────────────────────

def _yaml_scalar(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v) if isinstance(v, float) else str(v)
    s = str(v)
    # 单引号里再出现单引号要成对转义（YAML 规则）；本分区无此场景，兜住即可
    return "'" + s.replace("'", "''") + "'"


def render_yaml(node: str, values: dict) -> str:
    """渲染 ROS 参数文件。节点名必须与 super().__init__(name) 一致，否则 rcl 不认。

    只写本组字段 —— 文件里出现节点未 declare 的参数会被 rcl 判为错误。
    """
    lines = [f"/{node}:", "  ros__parameters:"]
    lines += [f"    {k}: {_yaml_scalar(v)}" for k, v in sorted(values.items())]
    return "\n".join(lines) + "\n"


def write_params(node: str, values: dict) -> str:
    """原子落盘（先写 .tmp 再 os.replace），返回写入路径"""
    ws = _find_ros_ws()
    if not ws:
        raise RuntimeError("未找到 sbRosPackage 工作区（~/ros_ws/install/setup.bash）")
    path = os.path.join(_params_dir(ws), f"{node}.yaml")
    atomic_write_text(path, render_yaml(node, values))
    return path


def _node_values(node: str, group_key: str, values: dict) -> dict:
    """该节点参数文件的完整内容（同节点的每个分组各取一份，本次保存的分组用传入值）

    节点只有一个参数文件，同一节点的两个分组必须合并写 —— 否则保存停障设置会把行走
    控制的 16 个整定值整份抹掉（渲染是全量覆盖，不是增量更新）。
    """
    from app.services import grinder_params as gp
    out = {}
    for gk, n in NODE_GROUPS.items():
        if n != node:
            continue
        vals = values if gk == group_key else (gp.get_group_values(gk) or {})
        allowed = GROUP_FIELDS.get(gk)
        alias = _NODE_FIELD_ALIASES.get(gk, {})
        xform = _NODE_FIELD_TRANSFORMS.get(gk, {})
        for k, v in vals.items():
            if allowed is None or k in allowed:
                if k in xform:
                    nk, fn = xform[k]
                    out[nk] = fn(v)
                else:
                    out[alias.get(k, k)] = v
    return out


# ──────────────────────────────────────────────────────────
#  脚本执行 / 重启
# ──────────────────────────────────────────────────────────

def _restart_binary(ws: str, rel_bin: str, pkill_pats: list[str],
                    log_file: str, marker: str, token: str) -> tuple[bool, str]:
    """重启 install/ 下的裸可执行节点（path_follower / segment_planner 同款）"""
    binary = os.path.join(ws, rel_bin)
    if not os.path.isfile(binary):
        return False, f"未找到可执行文件 {binary}"
    # hl_ws 必须 source: path_follower 要 import human_tracker_ros2(/tracked_humans 停障源)
    cmd = ("{} && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && "
           "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && exec '{}'").format(
               _source_chain(ws, _find_hl_ws()), binary)
    kills = "".join(f"pkill -9 -f '{p}' 2>/dev/null || true\n" for p in pkill_pats)
    script = (
        kills
        + "sleep 1\n"
        # setsid + 三重定向: 新会话彻底脱离本脚本, 不继承调用方任何 fd
        + f"(setsid {_as_user(cmd)} >> '{_mklog(log_file)}' 2>&1 < /dev/null &)\n"
        + "for i in $(seq 1 10); do\n"
          "    sleep 1\n"
          f"    pgrep -f '{marker}' >/dev/null 2>&1 && break\n"
          "done\n"
          f"pgrep -f '{marker}' >/dev/null 2>&1 || echo {token}\n"
    )
    ran, out = _run(script)
    ok = ran and token not in out
    return ok, "" if ok else _brief(out)


def _restart_path_follower(ws: str) -> tuple[bool, str]:
    return _restart_binary(
        ws, "install/robot_path_follower/lib/robot_path_follower/path_follower",
        # 前两条是第三方旧变体(与本站点会同时发 /cmd_vel_auto, 必须一并清掉)
        ["path_follower_pid", "path_follower_heading",
         "install/robot_path_follower/lib/robot_path_follower/path_follower"],
        os.path.join(LOG_DIR, "ros", "path_follower.log"),
        "install/robot_path_follower", "PF_NOT_RUNNING",
    )


def _restart_segment_planner(ws: str) -> tuple[bool, str]:
    # 重启后不需要重发 /map_file: loc_server 持有持久 TRANSIENT_LOCAL 发布器,
    # 晚加入的订阅者会直接收到最后一次地图路径。
    return _restart_binary(
        ws, "install/robot_actions/bin/segment_planner",
        ["lib/boustrophedon_navigation/segment_planner",
         "ros2 run boustrophedon_navigation segment_planner",
         "install/robot_actions/bin/segment_planner"],
        os.path.join(LOG_DIR, "segment_planner.log"),
        "install/robot_actions/bin/segment_planner", "SEG_NOT_RUNNING",
    )


def _restart_tilt_correction(ws: str) -> tuple[bool, str]:
    # 与「雷达参数」分区共用同一份重启实现: 同一个节点只有一处重启逻辑, 避免两处漂移
    from app.services import lidar_apply
    return lidar_apply._restart_tilt()


_SERIAL_PORT_RE = re.compile(r"^\s*port:\s*'([^']*)'", re.M)


def _cfg_serial_port(path: str) -> str:
    """从刚写的 grinder_remote.yaml 取 port 值（用于放开该串口权限）"""
    try:
        with open(path, "r", encoding="utf-8") as f:
            m = _SERIAL_PORT_RE.search(f.read())
    except OSError:
        return ""
    return m.group(1) if m else ""


def _restart_grinder_remote(ws: str) -> tuple[bool, str]:
    """重启底盘 grinder_remote（hl_ws）并放开本次配置串口的权限。

    与 start.sh 4d 同一启动方式: hl_ws/install/grinder_remote/bin 下的绝对路径
    （ament_python 的 console_scripts 只装在 bin/，ros2 run 查 lib/ 会报 No executable），
    source 链只到 humble → hl_ws。**必须显式注入 --ros-args --params-file** ——
    与 path_follower 等不同，grinder_remote 自己不读参数文件（只 declare，唯一来源是
    启动命令），别处的写法在它身上不生效。
    """
    hl = _find_hl_ws()
    if not hl:
        return False, "未找到 hl_ws 工作区（install/setup.bash 缺失）"
    binary = os.path.join(hl, "install", "grinder_remote", "bin", "grinder_remote")
    if not os.path.isfile(binary):
        return False, f"未找到可执行文件 {binary}"
    cfg = os.path.join(_params_dir(ws), "grinder_remote.yaml")
    port = _cfg_serial_port(cfg)
    # 串口权限（换设备后原 chmod 失效）: root 直接 chmod，普通用户走免密 sudo，失败不阻塞
    chmod = ""
    if port:
        chmod = (f"if [ -e '{port}' ]; then chmod 666 '{port}' 2>/dev/null || "
                 f"sudo -n chmod 666 '{port}' 2>/dev/null || true; fi\n")
    cmd = ("source /opt/ros/humble/setup.bash && source '{}/install/setup.bash' && "
           "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && "
           "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && "
           "exec '{}' --ros-args --params-file '{}'").format(hl, binary, cfg)
    marker = "install/grinder_remote/bin/grinder_remote"
    kills = ("pkill -9 -f 'install/grinder_remote/bin/grinder_remote' 2>/dev/null || true\n"
             "pkill -9 -f 'ros2 run grinder_remote grinder_remote' 2>/dev/null || true\n")
    script = (
        kills + chmod + "sleep 1\n"
        # setsid + 三重定向: 新会话脱离本脚本, 不继承调用方任何 fd
        + "(setsid {} >> '{}' 2>&1 < /dev/null &)\n".format(
            _as_user(cmd), _mklog(os.path.join(LOG_DIR, "ros", "grinder_remote.log")))
        + "for i in $(seq 1 10); do\n"
          "    sleep 1\n"
          f"    pgrep -f '{marker}' >/dev/null 2>&1 && break\n"
          "done\n"
          f"pgrep -f '{marker}' >/dev/null 2>&1 || echo GRINDER_NOT_RUNNING\n"
    )
    ran, out = _run(script)
    ok = ran and "GRINDER_NOT_RUNNING" not in out
    return ok, "" if ok else _brief(out)


_RESTARTERS = {
    "path_follower": _restart_path_follower,
    "segment_planner": _restart_segment_planner,
    "lidar_tilt_correction": _restart_tilt_correction,
    "grinder_remote": _restart_grinder_remote,
}


# ──────────────────────────────────────────────────────────
#  单字段通道: grinder_1_6_3.lidar_y → odom_offset (hl_ws)
# ──────────────────────────────────────────────────────────
# 为什么不整组渲染: odom_offset 不属 sbRosPackage 工作区, 也不读 {ROS_WS}/params/<node>.yaml
# —— 它由 start.sh 4e-1 以 --params-file 注入 hl_ws 的 odom_offset.yaml 启动。那份 yaml 里
# 除 lidar_x/lidar_y 外还有 ema_alpha / jump_* / corr_* 以及整段现场标定历史注释, 整份覆盖
# 会把它们连注释一起抹掉(校准值就丢了)。所以这里**只替换 lidar_y 那一行的数值**, 其余原样。
_ODOM_CFG_REL = ("install", "boustrophedon_navigation", "share",
                 "boustrophedon_navigation", "config", "odom_offset.yaml")
_ODOM_CFG_SRC_REL = ("src", "boustrophedon_navigation", "config", "odom_offset.yaml")
_ODOM_LIDAR_X_RE = re.compile(r"^(\s*lidar_x:\s*)(-?[\d.]+)", re.M)
_ODOM_LIDAR_Y_RE = re.compile(r"^(\s*lidar_y:\s*)(-?[\d.]+)", re.M)
# 与 start.sh 4e-1 / _sync_odom_offset.py 同一个进程 marker
_ODOM_MARKER = "lib/boustrophedon_navigation/odom_offset"
ODOM_FILTER_GROUP = "grinder_1_6_4"
_ODOM_FILTER_FIELDS = {
    "ema_tau": "ema_alpha",
    "z_ema_tau": "z_ema_alpha",
    "jump_release_rate": "jump_release_rate",
    "corr_ramp_rate": "corr_ramp_rate",
}
_ODOM_NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


def odom_cfg_paths() -> list[str]:
    """hl_ws 里 odom_offset 的两份 yaml: install(运行期真正读的) + src(下次重编的源)"""
    hl = _find_hl_ws()
    if not hl:
        return []
    return [p for p in (os.path.join(hl, *_ODOM_CFG_REL),
                        os.path.join(hl, *_ODOM_CFG_SRC_REL))
            if os.path.isfile(p)]


def patch_odom_lidar_xy(lx: float | None = None, ly: float | None = None) -> tuple[bool, str]:
    """只改 hl_ws 两份 odom_offset.yaml 里的 lidar_x / lidar_y 数值（注释与其余参数不动）

    找不到对应行就报错返回、**不插入** —— 插错位置（落到别的参数块里）会让参数
    静默失效，比直接失败更难查。两个键可单独给也可一起给：雷达纠偏自动标定
    （app/services/lidar_offset_calib.py）一次给两个；参数页的 lidar_y 通道只给 y。
    """
    if lx is None and ly is None:
        return False, "未指定要改的键"
    paths = odom_cfg_paths()
    if not paths:
        return False, "未找到 hl_ws 的 odom_offset.yaml"
    done = []
    for p in paths:
        try:
            with open(p, "r", encoding="utf-8") as f:
                txt = f.read()
            new = txt
            for rex, val, name in ((_ODOM_LIDAR_X_RE, lx, "lidar_x"),
                                   (_ODOM_LIDAR_Y_RE, ly, "lidar_y")):
                if val is None:
                    continue
                new, n = rex.subn("\\g<1>" + ("%.4f" % val), new)
                if not n:
                    return False, f"{p} 里没有 {name} 行"
            if new != txt:
                atomic_write_text(p, new)
            done.append(p)
        except OSError as e:
            return False, f"{p} 写入失败: {e}"
    return True, ",".join(done)


def patch_odom_lidar_y(value: float) -> tuple[bool, str]:
    """参数页「雷达倾斜矫正」的 lidar_y 单字段通道（见 _apply_odom_lidar_y）"""
    return patch_odom_lidar_xy(ly=value)


def patch_odom_filter(values: dict) -> tuple[bool, str]:
    """Replace odom_offset filter time constants, preserving other YAML."""
    updates = {}
    for key in _ODOM_FILTER_FIELDS:
        if values.get(key) is not None:
            updates[key] = repr(round(float(values[key]), 6))
    if not updates:
        return False, "未指定要修改的里程计滤波参数"
    paths = odom_cfg_paths()
    if not paths:
        return False, "未找到 hl_ws 的 odom_offset.yaml"

    done = []
    for path in paths:
        try:
            with open(path, "r", encoding="utf-8") as f:
                text = f.read()
            new = text
            for key, value in updates.items():
                new_re = re.compile(
                    rf"^(\s*{re.escape(key)}:\s*){_ODOM_NUM}", re.M)
                new, count = new_re.subn(r"\g<1>" + value, new)
                if count:
                    continue
                legacy = _ODOM_FILTER_FIELDS[key]
                old_re = re.compile(
                    rf"^(\s*){re.escape(legacy)}:\s*{_ODOM_NUM}", re.M)
                new, count = old_re.subn(rf"\g<1>{key}: {value}", new)
                if not count:
                    return False, f"{path} 里没有 {key}（旧键 {legacy}）"
            if new != text:
                atomic_write_text(path, new)
            done.append(path)
        except (OSError, TypeError, ValueError) as e:
            return False, f"{path} 写入失败: {e}"
    return True, ",".join(done)


def clear_odom_pycache() -> tuple[bool, str]:
    """Remove stale odom_offset bytecode before restarting the node."""
    hl = _find_hl_ws()
    if not hl:
        return False, "未找到 hl_ws"
    pattern = os.path.join(
        hl, "install", "boustrophedon_navigation", "lib", "python*",
        "site-packages", "boustrophedon_navigation", "__pycache__",
        "odom_offset.*.pyc")
    removed = []
    try:
        for path in glob.glob(pattern):
            os.remove(path)
            removed.append(path)
    except OSError as e:
        return False, f"清理 odom_offset pycache 失败: {e}"
    return True, ",".join(removed)


def restart_odom_offset() -> tuple[bool, str]:
    """重启 odom_offset（与 start.sh 4e-1 同一命令行，参数文件同 install 那份）"""
    cleared, detail = clear_odom_pycache()
    if not cleared:
        return False, detail
    hl = _find_hl_ws()
    cfg = os.path.join(hl, *_ODOM_CFG_REL) if hl else ""
    if not hl or not os.path.isfile(cfg):
        return False, f"未找到 hl_ws 的参数文件（{cfg or 'hl_ws 缺失'}）"
    # 用 ros2 run 而不是裸可执行: install/lib 下那个是 ament_python 的入口脚本, start.sh 也这么起
    cmd = ("source /opt/ros/humble/setup.bash && source '{}/install/setup.bash' && "
           "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && "
           "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && "
           "exec ros2 run boustrophedon_navigation odom_offset "
           "--ros-args --params-file '{}'").format(hl, cfg)
    kills = "".join(f"pkill -9 -f '{p}' 2>/dev/null || true\n"
                    for p in (_ODOM_MARKER, "ros2 run boustrophedon_navigation odom_offset"))
    script = (
        kills
        + "sleep 1\n"
        + "(setsid {} >> '{}' 2>&1 < /dev/null &)\n".format(
            _as_user(cmd), _mklog(os.path.join(LOG_DIR, "ros", "odom_offset.log")))
        + "for i in $(seq 1 10); do\n"
          "    sleep 1\n"
          f"    pgrep -f '{_ODOM_MARKER}' >/dev/null 2>&1 && break\n"
          "done\n"
          f"pgrep -f '{_ODOM_MARKER}' >/dev/null 2>&1 || echo ODOM_NOT_RUNNING\n"
    )
    ran, out = _run(script)
    ok = ran and "ODOM_NOT_RUNNING" not in out
    return ok, "" if ok else _brief(out)


def _apply_odom_lidar_y(report: dict, group_key: str, values: dict) -> None:
    """grinder_1_6_3 的 lidar_y 单独下发（与 tilt 那条通道各管各的，互不阻塞）

    失败只写 report["detail"]（并落一条日志），由 apply_group 末尾统一判定 ok。
    """
    if group_key != "grinder_1_6_3" or "lidar_y" not in values:
        return
    y = float(values["lidar_y"])
    part = {"patched": "", "restarted": None, "detail": ""}
    report["odom"] = part
    ok, detail = patch_odom_lidar_y(y)
    if not ok:
        part["detail"] = detail
    else:
        part["patched"] = detail
        part["restarted"], out = restart_odom_offset()
        if not part["restarted"]:
            part["detail"] = f"odom_offset 未起来: {out}"
    if part["detail"]:
        report["detail"] = (report["detail"] + " " if report["detail"] else "") + \
                           f"lidar_y 下发失败: {part['detail']}"
    log("params", "ODOM_LIDAR_Y", f"lidar_y={y} patched={part['patched']} "
                                  f"restarted={part['restarted']}"
                                  + (f" {part['detail']}" if part["detail"] else ""))


# ──────────────────────────────────────────────────────────
#  「里程计滤波」的滤波时间常数 → odom_offset.yaml
# ──────────────────────────────────────────────────────────

def apply_odom_filter(group_key: str, values: dict) -> dict:
    """Apply odom_offset filter constants from the App parameter group."""
    report = {"group": group_key, "node": "odom_offset", "ok": False,
              "written": "", "restarted": None, "detail": ""}
    ok, detail = patch_odom_filter(values)
    if not ok:
        report["detail"] = detail
        return report
    report["written"] = detail
    report["restarted"], out = restart_odom_offset()
    if not report["restarted"]:
        report["detail"] = f"odom_offset 未起来: {out}"
    report["ok"] = report["restarted"] and not report["detail"]
    log("params", "ODOM_FILTER", f"{group_key}: file={detail} "
                                  f"restarted={report['restarted']}"
                                  + (f" {report['detail']}" if report["detail"] else ""))
    return report


# ──────────────────────────────────────────────────────────
#  「建图和定位设置」的建图投影高度带 → simple_mapper
# ──────────────────────────────────────────────────────────

def apply_simple_mapper(group_key: str, values: dict) -> dict:
    """把建图投影高度带落到 {ROS_WS}/params/simple_mapper.yaml（**不重启节点**）

    simple_mapper 非常驻：每次开始建图才由 common.start_mapping 拉起并读这份文件，
    故这里只落盘 —— 参数页改完下次开始建图生效，也就不受「作业/导航/建图中禁止下发」限制
    （见 routes/sweep_params.py 的 _RESTART_GROUPS）。

    report 口径同 apply_group（group/node/ok/written/restarted/detail），
    restarted 恒为 None（无节点可重启）。
    """
    report = {"group": group_key, "node": SIMPLE_MAPPER_NODE, "ok": False,
              "written": "", "restarted": None, "detail": ""}
    try:
        vals = {}
        for page_key, (node_key, typ) in _SIMPLE_MAPPER_FIELDS.items():
            v = values.get(page_key)
            if v is None:
                continue
            # int 字段必须落成整数, 否则 simple_mapper declare 的是 int 会类型不匹配起不来
            vals[node_key] = int(round(float(v))) if typ is int else round(float(v), 4)
        if not vals:
            report["detail"] = "没有要写入的参数"
            return report
        # 节点名 SIMPLE_MAPPER_NODE → write_params 落 <node>.yaml，即 SIMPLE_MAPPER_PARAMS_FILE
        report["written"] = write_params(SIMPLE_MAPPER_NODE, vals)
    except Exception as e:
        report["detail"] = f"写参数文件失败: {e}"
        log("params", "SIMPLE_MAPPER_FAIL", f"{group_key}: {e}")
        return report
    report["ok"] = True
    log("params", "SIMPLE_MAPPER", f"{group_key}: file={report['written']} {vals}")
    return report


# ──────────────────────────────────────────────────────────
#  「3D建图参数(FAST-LIO)」→ fast_lio.yaml（派生副本 + base 两处同步）
# ──────────────────────────────────────────────────────────

def _fast_lio_paths() -> list[str]:
    """要同步改的两处：运行期生效的派生副本 + start.sh 4e-0b 重派生用的 base"""
    out = []
    ws = _find_ros_ws()
    if ws:
        p = os.path.join(ws, "params", FAST_LIO_PARAMS_FILE)
        if os.path.isfile(p):
            out.append(p)
    livox = _find_ws_livox()
    if livox:
        p = os.path.join(livox, *_FAST_LIO_BASE_REL)
        if os.path.isfile(p):
            out.append(p)
    return out


def apply_fast_lio(group_key: str, values: dict) -> dict:
    """把 3D 建图参数按行文本替换进 FAST-LIO 配置（**不重启节点**）

    FAST-LIO 会话式：每次开始建图才由 robot_actions 的 fast_lio_launch 拉起并现读
    {ROS_WS}/params/fast_lio.yaml，故只落盘 —— 参数页改完下次开始建图生效，不受
    「作业/导航/建图中禁止下发」限制（同 simple_mapper，见 param_apply.RESTART_GROUPS）。

    配置文件是完整 FAST-LIO 配置而非渲染文件，故读原文 → 按行替换 4 个值 → 原子写回；
    派生副本与 base 两处同步改（start.sh 重派生会从 base 整份盖掉副本，见 _FAST_LIO_BASE_REL）。
    report 口径同 apply_group，written 为逗号分隔的多份路径，restarted 恒为 None。
    """
    report = {"group": group_key, "node": "fast_lio", "ok": False,
              "written": "", "restarted": None, "detail": ""}
    pairs = []
    for page_key, (yaml_key, typ) in _FAST_LIO_FIELDS.items():
        v = values.get(page_key)
        if v is None:
            continue
        # int 字段必须落成整数文本，float 保留小数形式（rcl 按文本形态判参数类型）
        rendered = str(int(round(float(v)))) if typ is int else repr(round(float(v), 4))
        pairs.append((re.compile(r"^(\s*" + yaml_key + r":\s*)[-\d.]+", re.M),
                      rendered, yaml_key))
    if not pairs:
        report["detail"] = "没有要写入的参数"
        return report
    paths = _fast_lio_paths()
    if not paths:
        report["detail"] = "未找到 FAST-LIO 配置（params/fast_lio.yaml 与 ws_livox base 都不在）"
        return report
    done = []
    for p in paths:
        try:
            with open(p, "r", encoding="utf-8") as f:
                txt = f.read()
            new = txt
            for rex, rendered, name in pairs:
                new, n = rex.subn("\\g<1>" + rendered, new)
                # 找不到对应行就报错返回、**不插入** —— 插错位置（落到别的参数块里）会让
                # 参数静默失效，比直接失败更难查（与 patch_odom_lidar_xy 同一策略）
                if not n:
                    report["detail"] = f"{p} 里没有 {name} 行"
                    log("params", "FAST_LIO_FAIL", f"{group_key}: {report['detail']}")
                    return report
            if new != txt:
                atomic_write_text(p, new)
            done.append(p)
        except OSError as e:
            report["detail"] = f"{p} 写入失败: {e}"
            log("params", "FAST_LIO_FAIL", f"{group_key}: {report['detail']}")
            return report
    report["ok"] = True
    report["written"] = ",".join(done)
    log("params", "FAST_LIO", f"{group_key}: files={report['written']} "
                              f"{[(k, r) for _, r, k in pairs]}")
    return report


# ──────────────────────────────────────────────────────────
#  对外入口
# ──────────────────────────────────────────────────────────

def apply_group(group_key: str, values: dict) -> dict:
    """渲染该节点参数文件并重启目标节点。返回报告，不抛异常。

    values 是该分组的全部字段值；写入前按 GROUP_FIELDS 过滤、并与同节点其它分组的
    当前值合并（见 _node_values）。

    report = {group, node, ok, written, restarted, detail[, odom]}
    odom 只有 grinder_1_6_3 才有（lidar_y 那条单字段通道的结果，见 _apply_odom_lidar_y）；
    ok 同时要求目标节点重启成功、且上面两条通道都没有失败明细。
    """
    report = {"group": group_key, "node": "", "ok": False,
              "written": "", "restarted": None, "detail": ""}
    if group_key == ODOM_FILTER_GROUP:
        return apply_odom_filter(group_key, values)
    node = NODE_GROUPS.get(group_key)
    if node is None:
        report["detail"] = f"分组 {group_key} 不需要下发"
        return report
    report["node"] = node
    if not values:
        report["detail"] = "没有要写入的参数"
        return report

    # lidar_y 的目标节点是 hl_ws 的 odom_offset，与本组其余字段不在同一个参数文件里；
    # 先走这条通道 —— 即便下面写 tilt 的参数文件失败，lidar_y 也已落到车上。
    _apply_odom_lidar_y(report, group_key, values)

    try:
        report["written"] = write_params(node, _node_values(node, group_key, values))
    except Exception as e:
        report["detail"] = (report["detail"] + " " if report["detail"] else "") + \
                           f"写参数文件失败: {e}"
        log("params", "NODE_APPLY_FAIL", f"{group_key}: {e}")
        return report

    ws = _find_ros_ws()
    ok, out = _RESTARTERS[node](ws)
    report["restarted"] = ok
    if not ok:
        report["detail"] = (report["detail"] + " " if report["detail"] else "") + \
                           f"{node} 未起来: {out}"
    report["ok"] = ok and not report["detail"]
    log("params", "NODE_APPLY", f"{group_key}({node}): file={report['written']} "
                                f"restarted={ok}"
                                + (f" {report['detail']}" if report["detail"] else ""))
    return report
