"""
研磨机参数设置服务 — 19 组工艺/系统/导航/雷达/算法参数（含 _fieldMeta 元信息）与持久化。

结构（对应需求 6.1 参数设置）:
    分区(Part) → 分组(Group) → 字段(Field)
    字段类型: number / boolean / selection / string

机型差异: 参数表按机型模板分岔 —— 模板清单见 PARTS_TEMPLATES，键 = 机型 profile 的
    params_prefix（config/models/<机型>.yaml），当前只有 grinder 一套。
    另一处差异是**研磨头数**（同文件的 _disc_speed_fields）：单头/双头/三头机型的
    「上装功能设置」里可调的盘转速字段个数不同，由 profile 的 heads 决定。
    第三处差异是**参数默认值**（profile 的 defaults，经 sbRos.config.MODEL_DEFAULTS 现读）：
    雷达偏差（lidar_x / lidar_z）与避障距离（obstacle_threshold / decel_distance /
    emergency_distance）三款机型不同，取值来自机型文件而非本文件硬编码。

持久化: DB 全量镜像 —— 表 t_sys_param（一行一参数）+ t_sys_param_group（一行一分组），
    见 sbCommon/commonDb/entities/sys_param.py / sys_param_group.py（表名列名与 Ros3 同名表逐字对齐）。
    每个可存档字段都落一行（含组内序号 / 取值量程 / 默认值），读时按字段类型还原；
    只读展示字段（derived，见 _ro_str）不入库 —— 值每次读取时现算（当前雷达型号 / 当前点云主题）。
读策略: DB 镜像值与默认值合并，缺失字段用默认值。老版本的 {DATA_DIR}/grinder_params.json
    升级上来时**一次性迁移**：DB 为空则按旧 JSON 口径导入一次，此后不再读该文件。

部分分区不是纯存档，保存后会下发到车机：
  * 雷达参数（lidar）— 由 app/services/lidar_apply.py 写进 ws_livox 的 launch/config 文件
    并重启 Livox 驱动 + 倾斜矫正节点。
  * 算法参数（algo）— 由 app/services/robot_param_apply.py 渲染成 {ROS_WS}/params/<node>.yaml
    并重启对应节点（path_follower / segment_planner / lidar_tilt_correction）。
  * 通讯设置（system/grinder_1_3_7）与底盘运动参数（system/grinder_1_3_8）— 同
    robot_param_apply，两组**合并**写 {ROS_WS}/params/grinder_remote.yaml 并重启底盘
    grinder_remote（前者是串口设备/波特率，后者是减速比/轮径/轮距；start.sh 4d 开机读同一份文件）。
另有两条单字段通道（见 robot_param_apply.NODE_GROUPS / GROUP_FIELDS）：
  * 导航参数/停障设置（grinder_1_4_2）的 obstacle_threshold、emergency_distance
    → 同一份 params/path_follower.yaml。
  * 导航参数/建图和定位设置（grinder_1_4_3）的 ndt_confidence_threshold
    → 后端开始导航门槛，由 sbRos/utils/grinder_utils.can_start_navigation 按次直读。
    同组的 map_z_min/map_z_max（投影高度带）、map_hit_threshold（障碍确认帧数）、
    map_max_range（射线最大长度）→ robot_param_apply 落 {ROS_WS}/params/simple_mapper.yaml，
    起建图时由 robot_actions.common.start_mapping 现读。
  * 导航参数/3D建图参数(FAST-LIO)（grinder_1_4_6）的 fastlio_* 四项
    → robot_param_apply.apply_fast_lio 按行文本替换落 {ROS_WS}/params/fast_lio.yaml
    派生副本 + ws_livox 的 base 两处（FAST-LIO 会话式，起建图现读，不重启节点）。
"""

import os
import threading
from typing import Any

from sbkit.ros import config as ros_config
from sbkit.ros.config import DATA_DIR, LIDAR_DEFAULT_IP, LIDAR_NAME
from sbkit.ros.vendors.grinder.vfd_hw import VFD_SPEED_MAX
from sbkit import log, SysParamEntity, SysParamGroupEntity
from sbkit.common import ParameterCompleter, validate_parameter_value
from sbkit.commonDb import db
from sbkit.common.io.json_io import read_json

# 老版本的 JSON 存档路径 —— 现已改为 DB 全量镜像；只在 DB 为空时做一次性迁移读取，见
# _migrate_legacy_json。
_LEGACY_JSON = os.path.join(DATA_DIR, "grinder_params.json")

_lock = threading.Lock()
_params_cache: dict[str, dict[str, Any]] | None = None


# ──────────────────────────────────────────────────────────
#  字段构造辅助（number / boolean / selection / string）
# ──────────────────────────────────────────────────────────

def _num(key, label, default, unit="", min_=None, max_=None,
         step=None, precision=2, editable=True, note=""):
    f = {"key": key, "type": "number", "label": label, "default": default,
         "unit": unit, "min": min_, "max": max_, "step": step,
         "precision": precision, "editable": editable}
    if note:
        f["note"] = note
    return f


def _bool(key, label, default, editable=True, note=""):
    f = {"key": key, "type": "boolean", "label": label, "default": default,
         "editable": editable}
    if note:
        f["note"] = note
    return f


def _sel(key, label, default, options, editable=True, note="", derived=False):
    """options: [{"value": "...", "label": "..."}]

    derived=True: 读时取默认值、不落盘、不接受客户端传值（语义同 _ro_str）。
    用于「值已锁定、旧存档里的旧值必须作废」的选择字段。
    """
    f = {"key": key, "type": "selection", "label": label, "default": default,
         "options": options, "editable": editable}
    if note:
        f["note"] = note
    if derived:
        f["derived"] = True
    return f


def _str(key, label, default="", max_length=200, editable=True, options=None):
    """options: 可选的候选项（[{"value","label"}]）。

    **类型仍是 string，不做白名单校验** —— 用于「下拉 + 可手填」的场景（如底盘串口设备，
    串口是热插拔的，纯 selection 会在设备未插入时把存档值当非法值丢弃，见 _load_merged）。
    参数页按 type 渲染，string 字段忽略 options；候选项只供设备配置页的选择弹窗使用。
    """
    f = {"key": key, "type": "string", "label": label, "default": default,
         "maxLength": max_length, "editable": editable}
    if options:
        f["options"] = options
    return f


def _ro_str(key, label, value):
    """只读展示字段 —— 值由后端读取时现算，**不落盘**

    与 _str(..., editable=False) 不是一回事：那种是「可存档、只是页面不让改」（如 calibrated），
    值就是存档本身。本字段存下来只会过期 —— 换了雷达型号或机型之后，存档里的旧值会盖住新值，
    页面显示的就是错的链路；而它恰恰是现场查「建图收不到点云」时唯一要看的东西，
    显示一个过期的正确值比显示空更坏。故打 derived 标记：
    _load_merged 不吃镜像值、_sync_mirror 不落库、save_group 不接受客户端传值。
    """
    return {"key": key, "type": "string", "label": label, "default": value,
            "maxLength": 64, "editable": False, "derived": True}


def _group(key, label, columns, fields):
    return {"key": key, "label": label, "columns": columns, "fields": fields}


# 现场调参会直接影响安全停车、底盘标度、2D/3D 同源或长通道定位的参数。
# App 用该元信息显示「重点」徽标；只是分类提示，不改变可编辑/校验规则。
IMPORTANT_FIELD_KEYS = frozenset({
    "grinder_1_3_7.chassis_serial_port",
    "grinder_1_3_7.chassis_serial_baud",
    "grinder_1_3_8.reduction_ratio",
    "grinder_1_3_8.wheel_diameter",
    "grinder_1_3_8.wheel_separation",
    "grinder_1_3_8.drive_reverse",
    "grinder_1_3_8.use_imu_yaw",
    "grinder_1_3_8.imu_yaw_invert",
    "grinder_1_4_2.obstacle_threshold",
    "grinder_1_4_2.emergency_distance",
    "grinder_1_4_3.ndt_confidence_threshold",
    "grinder_1_4_3.map_resolution",
    "grinder_1_4_3.map_z_min",
    "grinder_1_4_3.map_z_max",
    "grinder_1_4_3.map_max_range",
    "grinder_1_5_2.lidar_ip",
    "grinder_1_5_2.extrinsic_roll",
    "grinder_1_5_2.extrinsic_pitch",
    "grinder_1_5_2.extrinsic_yaw",
    "grinder_1_5_2.extrinsic_x",
    "grinder_1_5_2.extrinsic_y",
    "grinder_1_5_2.extrinsic_z",
    "grinder_1_5_3.with_g2p5",
    "grinder_1_5_3.grid_map_resolution",
    "grinder_1_5_3.range_max",
    "grinder_1_5_3.loc_range_max",
    "grinder_1_5_3.floor_height",
    "grinder_1_5_3.min_th_floor",
    "grinder_1_5_3.max_th_floor",
    "grinder_1_5_3.force_2d",
    "grinder_1_5_3.auto_corridor_enabled",
    "grinder_1_5_3.auto_corridor_degeneracy_threshold",
    "grinder_1_5_3.auto_corridor_trigger_frames",
    "grinder_1_5_3.auto_corridor_release_frames",
    "grinder_1_5_3.auto_corridor_longitudinal_weight",
    "grinder_1_5_3.auto_corridor_lateral_weight",
    "grinder_1_5_3.min_init_confidence",
    "grinder_1_5_3.update_lidar_loc_score",
    "grinder_1_6_1.crab_deg",
    "grinder_1_6_1.curv_deg_per_m",
    "grinder_1_6_3.lidar_x",
    "grinder_1_6_3.lidar_y",
    "grinder_1_6_3.lidar_z",
})


_NET_CLASS = "/sys/class/net"


def _wired_ifaces() -> list[str]:
    """本机物理有线网口名（/sys/class/net 里 type=1 且无 wireless 子目录）

    「雷达网口」选择项的候选项。读不到（非 Linux 开发机 / 无权限）返回空表 ——
    该字段就只剩「自动识别」一项，不影响其余参数页渲染。
    """
    try:
        names = sorted(os.listdir(_NET_CLASS))
    except OSError:
        return []
    out = []
    for name in names:
        if name == "lo" or os.path.isdir(os.path.join(_NET_CLASS, name, "wireless")):
            continue
        try:
            with open(os.path.join(_NET_CLASS, name, "type"), "r") as f:
                if int(f.read().strip()) != 1:
                    continue
        except (OSError, ValueError):
            continue
        out.append(name)
    return out


def _net_iface_field():
    """「雷达网口」字段 —— auto = 按雷达网段自动识别，指定则钉死该网口。

    只被环境自检消费（app/utils/selfcheck.py 的 _check_lidar_net）：现场确认过网口名后
    填上，自检就按它判定 —— 同车队的车雷达挂的网口不同（eth0 / eth1 都有），
    写死任一个都会对另一类车误报。候选项取本机现有有线网口，避免现场把网口名写错。
    """
    options = [{"value": "auto", "label": "自动识别"}]
    options += [{"value": n, "label": n} for n in _wired_ifaces()]
    return _sel("lidar_net_iface", "雷达网口", "auto", options,
                note="留空自动；指定后环境自检按该网口判定")


_TTY_CLASS = "/sys/class/tty"


def _serial_ports() -> list[str]:
    """本机真实串口设备路径（/sys/class/tty 下有 device 子目录的 ttyS*/ttyUSB*/ttyACM*/ttyAMA*）

    「底盘串口设备」选择弹窗的候选项。只认存在 /dev/<name> 且有 device 的（排除虚拟控制台
    tty0..ttyN）；读不到（非 Linux 开发机 / 无权限）返回空表，字段仍可手动填写。
    """
    try:
        names = os.listdir(_TTY_CLASS)
    except OSError:
        return []
    out = []
    for name in sorted(names):
        if not name.startswith(("ttyS", "ttyUSB", "ttyACM", "ttyAMA")):
            continue
        if not os.path.exists(os.path.join(_TTY_CLASS, name, "device")):
            continue
        dev = "/dev/" + name
        if os.path.exists(dev):
            out.append(dev)
    return out


def _serial_port_options() -> list[dict]:
    return [{"value": p, "label": p} for p in _serial_ports()]


# ──────────────────────────────────────────────────────────
#  分区 / 分组 / 字段定义
# ──────────────────────────────────────────────────────────

_OPT_COVERAGE = [
    {"value": "boustrophedon", "label": "弓字形"},
    {"value": "spiral", "label": "螺旋形"},
    {"value": "edge", "label": "沿边"},
]


def _disc_speed_fields() -> list[dict]:
    """磨盘转速字段 —— 有几个盘可调由机型出厂头数（profile 的 heads）决定。

    单头机型只给一套转速：key 沿用 left_disc_speed（App 的 _fieldMeta 与
    参数页存档（t_sys_param 表 / 老 JSON 文件）的历史引用都挂在它上面，换 key 会读不到旧值），
    只是标签显示为「磨盘转速」—— 现场不会看到一个没接线的「右盘」字段去调。

    上限与 VFD 转速指令同一量程（唯一来源 sbRos/utils/grinder_hw.py，
    见 app/routes/vfd.py 与 App 滑条），不要在此另写数字。
    """
    fields = [_num("left_disc_speed", "磨盘转速" if ros_config.MODEL_HEADS == 1 else "左盘转速",
                   1200, "rpm", 0, VFD_SPEED_MAX, 50, 0)]
    if ros_config.MODEL_HEADS >= 2:
        fields.append(_num("right_disc_speed", "右盘转速", 1200, "rpm", 0, VFD_SPEED_MAX, 50, 0))
    if ros_config.MODEL_HEADS >= 3:
        fields.append(_num("front_disc_speed", "前盘转速", 1200, "rpm", 0, VFD_SPEED_MAX, 50, 0))
    return fields


# grinder 机型模板。分组 key 沿用历史的 grinder_* 命名 —— 已被 App 的 _fieldMeta、
# 参数页存档（t_sys_param 表，老版本为 {DATA_DIR}/grinder_params.json）、robot_param_apply.NODE_GROUPS
# 引用，**不得改名**。
def _grinder_parts() -> list[dict]:
    """研磨参数表模板 —— **每次取模板时现算**，因为有三处随机型变：

      - `disc_count` 的默认值 = 出厂头数（profile 的 heads）
      - 磨盘转速字段集：单头只有一套、双头两套、三头三套
      - 只读展示的「当前点云主题」= profile 的 lidar_topic

    模板正文是静态的，但那三处必须在调用 `_parts()` 时才求值 —— 若在 import 期构建成
    常量，机型热切换（MQTT configWrite 的 robot_type）后 App 参数页仍按旧机型渲染：
    盘数不对、点云主题显示的是已经换掉的那一路，现场正好据此判断「建图收不到点云」。
    """
    return [
        # ─────────── 1-2 工艺参数 ───────────
        {"key": "process", "label": "工艺参数", "groups": [
            _group("grinder_1_2_1", "作业时底盘设置", 2, [
                _num("accel_start", "起步加速度", 1.5, "m/s²", 0.1, 5.0, 0.1),
                _num("max_speed", "最高行走速度", 1.0, "m/s", 0.1, 3.0, 0.1),
                _num("decel", "减速度", 1.5, "m/s²", 0.1, 5.0, 0.1),
                _num("steering_speed", "转向角速度", 45, "°/s", 1, 180, 1, 0),
                _num("min_turn_radius", "最小转弯半径", 0.5, "m", 0.1, 2.0, 0.01),
                # 真值不由本页决定: 作业时由 App 作业页速度滑杆经 0x1507 作业参数 →
                # /work_speed 话题覆盖(见 path_follower.py 的订阅)。本页仅存档，故置灰 + 标注。
                _num("work_speed", "作业速度", 0.3, "m/s", 0.05, 1.0, 0.01,
                     note="实际值由作业页下发"),
                _num("feed_speed", "进给速度", 0.1, "m/s", 0.01, 0.5, 0.01),
                _num("lift_height", "底盘离地高度保护", 0.03, "m", 0.0, 0.1, 0.001, 3),
                _num("contact_pressure_min", "接触压力下限", 50, "N", 0, 200, 5, 0),
                _num("contact_pressure_max", "接触压力上限", 150, "N", 0, 300, 5, 0),
                _num("obstacle_height", "越障高度", 2.0, "cm", 0, 10, 0.5, 1),
                _num("slope_angle_limit", "爬坡角度限制", 10, "°", 0, 30, 1, 0),
                _num("roll_angle_limit", "横滚角限制", 5.0, "°", 0, 15, 0.5, 1),
                _bool("laser_stop_enable", "启用激光停障", True),
                _bool("bumper_enable", "启用接触式防撞条", True),
                _num("laser_stop_distance", "激光停障距离", 0.8, "m", 0.1, 3.0, 0.01),
            ]),
            _group("grinder_1_2_2", "作业功能设置", 2, [
                _bool("disc_speed_link", "磨盘启停联动", True),
                _bool("auto_water", "自动加水", False),
                _bool("dust_suction", "吸尘开关", False),
                _sel("head_pressure_gear", "研磨头压力档位", "auto", [
                    {"value": "auto", "label": "自动"},
                    {"value": "1", "label": "档位1"},
                    {"value": "2", "label": "档位2"},
                    {"value": "3", "label": "档位3"},
                ]),
                _sel("coverage_mode", "作业覆盖模式", "boustrophedon", _OPT_COVERAGE),
                _num("path_overlap", "路径重叠率", 20, "%", 0, 80, 5, 0),
            ]),
        ]},
        # ─────────── 1-3 系统设置 ───────────
        {"key": "system", "label": "系统设置", "groups": [
            _group("grinder_1_3_1", "系统参数", 1, [
                _sel("log_level", "日志级别", "INFO", [
                    {"value": "DEBUG", "label": "DEBUG"},
                    {"value": "INFO", "label": "INFO"},
                    {"value": "WARN", "label": "WARN"},
                    {"value": "ERROR", "label": "ERROR"},
                ]),
                _num("heartbeat_interval", "心跳间隔", 10, "s", 1, 120, 1, 0),
                _num("auto_sleep", "自动休眠时间(0=关闭)", 30, "min", 0, 180, 5, 0),
                _bool("screen_always_on", "屏幕常亮", False),
                _sel("system_language", "系统语言", "zh", [
                    {"value": "zh", "label": "中文"},
                    {"value": "en", "label": "English"},
                ]),
            ]),
            _group("grinder_1_3_2", "上装功能设置", 2, [
                # 磨盘数量默认 = 出厂头数（profile 的 heads）；仍可现场调小
                # （只开其中 N 个盘作业），故不加 editable=False。
                # 选项**只列到本机型头数**：单头机不该出现「4盘」这种接不上线的选项。
                _sel("disc_count", "磨盘数量", ros_config.MODEL_HEADS, [
                    {"value": n, "label": "%d盘" % n}
                    for n in range(1, ros_config.MODEL_HEADS + 1)
                ]),
                *_disc_speed_fields(),
                _num("grind_pressure", "研磨压力", 80, "N", 0, 300, 10, 0),
                _sel("disc_lift_mode", "磨盘升降模式", "auto", [
                    {"value": "auto", "label": "自动"},
                    {"value": "manual", "label": "手动"},
                    {"value": "segmented", "label": "分段"},
                ]),
                _bool("disc_auto_compensate", "磨盘自动补偿", True),
                _num("disc_down_pressure", "降盘到位压力阈值", 60, "N", 0, 200, 10, 0),
                _bool("main_brush_enable", "启用主刷", True),
                _bool("side_brush_enable", "启用边刷", False),
                _num("main_brush_speed", "主刷转速", 800, "rpm", 0, 2000, 50, 0),
                _num("main_brush_pressure", "主刷压力", 30, "N", 0, 100, 5, 0),
                _bool("water_link", "洒水联动", False),
                _bool("fan_enable", "启用风机", False),
                _sel("fan_gear", "风机档位", "mid", [
                    {"value": "low", "label": "低"},
                    {"value": "mid", "label": "中"},
                    {"value": "high", "label": "高"},
                    {"value": "adaptive", "label": "自适应"},
                ]),
                _bool("squeegee_enable", "启用吸扒", False),
                _num("squeegee_pressure", "吸扒下降压力", 20, "N", 0, 100, 5, 0),
                _sel("water_mode", "洒水模式", "off", [
                    {"value": "off", "label": "关闭"},
                    {"value": "mist", "label": "雾化"},
                    {"value": "spray", "label": "喷洒"},
                    {"value": "stream", "label": "直射"},
                ]),
                _num("water_amount", "洒水量", 3.0, "L/min", 0, 10, 0.5, 1),
                _bool("vibrator_enable", "启用振动器", False),
                _num("vibrator_strength", "振动强度", 60, "%", 0, 100, 10, 0),
                _bool("spray_enable", "药剂喷洒", False),
                _num("spray_ratio", "药剂比例", 5, "%", 0, 20, 1, 0),
            ]),
            _group("grinder_1_3_3", "步进设置", 1, [
                _num("stepper_pulses", "步进电机脉冲数", 3200, "脉冲", 100, 100000, 100, 0),
                _sel("stepper_direction", "步进方向", "cw", [
                    {"value": "cw", "label": "顺时针"},
                    {"value": "ccw", "label": "逆时针"},
                ]),
                _num("stepper_accel", "步进加速度", 500, "脉冲/s²", 10, 5000, 10, 0),
                _num("stepper_max_speed", "步进最大转速", 1000, "脉冲/s", 50, 10000, 50, 0),
                _sel("stepper_subdivision", "细分系数", 16, [
                    {"value": 1, "label": "1"},
                    {"value": 2, "label": "2"},
                    {"value": 4, "label": "4"},
                    {"value": 8, "label": "8"},
                    {"value": 16, "label": "16"},
                    {"value": 32, "label": "32"},
                ]),
            ]),
            _group("grinder_1_3_4", "底盘保护设置", 2, [
                _num("collision_threshold", "防撞阈值", 3, "级", 1, 5, 1, 0),
                _num("tilt_angle", "倾翻角度", 10, "°", 1, 30, 1, 0),
                _num("obstacle_height_protect", "越障高度", 2.0, "cm", 0, 10, 0.5, 1),
                _num("wading_depth", "涉水深度", 5, "mm", 0, 30, 1, 0),
                _num("collision_sensitivity", "碰撞灵敏度", 3, "级", 1, 5, 1, 0),
                _sel("bumper_response", "防撞条响应等级", "mid", [
                    {"value": "low", "label": "低"},
                    {"value": "mid", "label": "中"},
                    {"value": "high", "label": "高"},
                ]),
            ]),
            _group("grinder_1_3_5", "磨盘检测统计", 1, [
                _num("disc_total_hours", "磨盘累计使用时间", 0, "h", 0, 100000, 1, 0),
                _num("disc_life_warning", "剩余寿命预警阈值", 50, "h", 1, 500, 1, 0),
                _num("disc_wear_stat", "磨损量统计", 0, "%", 0, 100, 1, 0, editable=False),
                _bool("disc_abnormal_current", "电流异常检测", True),
                _str("disc_replace_records", "更换记录", "", 1000),
            ]),
            _group("grinder_1_3_6", "作业导航设置", 2, [
                _sel("nav_coverage_mode", "作业覆盖模式", "boustrophedon", _OPT_COVERAGE),
                _num("nav_path_overlap", "路径重叠率", 20, "%", 0, 80, 5, 0),
                _num("nav_turn_radius", "转弯半径", 0.6, "m", 0.2, 2.0, 0.01),
                # 避障策略: 口径 2026-09-28 已变 —— 绕障停用, 剩下的「停障开 / 停障关」
                # 由**作业页**的「避障」行设置, 事实来源是执行端 /obstacle_status,
                # 经 MQTT set_obstacle → region_server 0x1508 下发, **不经过本参数页**。
                # 本字段既不在 robot_param_apply.GROUP_FIELDS、也不驱动 0x1508（旧版
                # 现场选「绕障」等于没保存），故置为只读+不落盘（derived）纯展示:
                # 旧存档里存过的 detour 一律作废, 页面读到的恒为停障。
                _sel("obstacle_strategy", "避障策略", "stop",
                     [{"value": "stop", "label": "停障（开关在作业页）"}],
                     editable=False, derived=True,
                     note="停障开/关在作业页设置；绕障已停用，本页只作展示"),
                _sel("work_direction", "作业方向", "horizontal", [
                    {"value": "horizontal", "label": "横向"},
                    {"value": "vertical", "label": "纵向"},
                ]),
            ]),
            # 通讯设置：底盘 grinder_remote（众辰遥控器 Modbus RTU）的串口设备与波特率。
            # 保存后由 robot_param_apply 渲染 {ROS_WS}/params/grinder_remote.yaml 并重启底盘节点；
            # start.sh 4d 开机也读同一份文件注入 --params-file —— 现场换串口/换遥控器只改这里，
            # 不必上 SSH 改 start.sh（原先是写死 /dev/ttyS3 @19200）。
            # 串口设备候选项 = 本机现有真实串口（_serial_ports）—— 现场不必记设备名，
            # 直接从下拉里选；但仍是 string 类型（可手填），串口热插拔/未插入时存档值不会被丢。
            _group("grinder_1_3_7", "通讯设置", 2, [
                _str("chassis_serial_port", "底盘串口设备", "/dev/ttyS3", 64,
                     options=_serial_port_options()),
                _sel("chassis_serial_baud", "底盘串口波特率", 19200, [
                    {"value": 9600, "label": "9600"},
                    {"value": 19200, "label": "19200"},
                    {"value": 38400, "label": "38400"},
                    {"value": 57600, "label": "57600"},
                    {"value": 115200, "label": "115200"},
                ]),
            ]),
            # 底盘运动参数：底盘节点 grinder_remote（hl_ws）的差速运动学整定值。
            # 与上一组「通讯设置」(grinder_1_3_7) 是**同一节点的两组参数** —— 保存后由
            # robot_param_apply 合并写进同一份 {ROS_WS}/params/grinder_remote.yaml 再重启底盘，
            # 两组必须都保留（合并逻辑见 robot_param_apply._node_values，别各写各的把它冲掉）。
            #
            # 口径：节点 declare 的是 wheel_radius（轮半径），本页按**整车规格书口径填轮径**，
            # 下发时折半（robot_param_apply._NODE_FIELD_TRANSFORMS）。三个数值都是差速解算基准：
            # 填错 = 车按错的速度跑、轮速回报整体差一个倍数。
            # drive_reverse 是同组的**方向**约定（不是数值）：换底盘布局后出现"指令前进、
            # 车却后退"时由现场自己勾选纠正，语义与边界见 grinder_remote.py 的 declare 注释
            # （只反前进、不反原地转向）。
            # 默认值与 grinder_remote.py 的 declare 默认严格一致（0.15m 半径 / 0.80m 轮距 /
            # 125.0 减速比 / 方向正常 false）—— 不落盘时车机行为与出厂完全相同。
            _group("grinder_1_3_8", "底盘运动参数", 2, [
                _num("reduction_ratio", "驱动轮减速比", 125.0, "", 1.0, 500.0, 0.1, 2,
                     note="电机转数 : 轮转数，按电机/减速箱铭牌填"),
                _num("wheel_diameter", "驱动轮直径", 0.30, "m", 0.05, 1.0, 0.001, 3,
                     note="整车规格书的轮径；下发时折半为节点用的轮半径"),
                _num("wheel_separation", "轮距", 0.80, "m", 0.10, 2.0, 0.001, 3,
                     note="左右驱动轮中心距，差速解算用"),
                _bool("drive_reverse", "前进方向反转", False),
                _bool("use_imu_yaw", "使用 IMU 角速度", True,
                      note="开启后转向角速度优先取 /livox/imu；轮速反馈为零或轻微打滑时仍能识别真实转向"),
                _bool("imu_yaw_invert", "IMU 转向方向反转", True,
                      note="手动左转时若 /wheel_vel.angular.z 为负再保持开启；为正则关闭"),
                _num("imu_stale_timeout", "IMU 反馈超时", 0.2, "s", 0.05, 1.0, 0.05, 2,
                     note="超过该时间没有 IMU 数据则自动回退左右轮速差"),
                # 反馈寄存器换算系数：同属 grinder_remote，与上面几项一起写进同一份参数文件。
                #   电压寄存器 0x401D/0x401E 原始值是 0.1V 单位（2400 => 240.0V），默认 0.1；
                #   电流寄存器 0x401F/0x4020 现场实测无需换算，默认 1.0。
                # 换驱动器批次后按实测值改这两个系数即可，App 上显示的就是换算后的 V / A。
                _num("volt_scale", "电压换算系数", 0.1, "", 0.001, 10.0, 0.01, 3,
                     note="左/右电机电压 = 寄存器原始值 × 系数（默认 0.1，即原始值为 0.1V 单位）"),
                _num("current_scale", "电流换算系数", 1.0, "", 0.001, 10.0, 0.01, 3,
                     note="左/右电机电流 = 寄存器原始值 × 系数（现场实测无需换算，默认 1.0）"),
                _ro_str("imu_topic", "IMU 反馈话题（只读）", "/livox/imu"),
            ]),
        ]},
        # ─────────── 1-4 导航参数 ───────────
        {"key": "navigation", "label": "导航参数", "groups": [
            _group("grinder_1_4_1", "路径规划参数", 2, [
                _sel("planner_algo", "规划器算法", "DWA", [
                    {"value": "DWA", "label": "DWA"},
                    {"value": "TEB", "label": "TEB"},
                    {"value": "Regulated", "label": "Regulated"},
                ]),
                _num("inflation_radius", "膨胀半径", 0.35, "m", 0.05, 1.0, 0.01),
                _num("smoothness", "平滑度", 60, "%", 0, 100, 5, 0),
                _num("plan_retries", "重试次数", 5, "次", 0, 20, 1, 0),
                _sel("path_preference", "路径偏好", "balanced", [
                    {"value": "shortest", "label": "最短路径"},
                    {"value": "smooth", "label": "平滑路径"},
                    {"value": "balanced", "label": "均衡"},
                ]),
            ]),
            # 停障设置：obstacle_threshold、emergency_distance 下发到车机
            # （robot_param_apply.NODE_GROUPS 的 grinder_1_4_2），保存后写
            # {ROS_WS}/params/path_follower.yaml 并重启 path_follower。
            # 三项默认值**按机型**取 profile 的 defaults（ros_config.MODEL_DEFAULTS）——
            # 三款机型车体尺寸不同，停障距离不同；量程须容得下机型文件里的取值，
            # 否则「恢复默认值」会被 _validate_value 拒掉。
            # 后三项车机侧无消费者（见 robot_param_apply.GROUP_FIELDS），保存只落盘。
            _group("grinder_1_4_2", "停障设置", 2, [
                _num("obstacle_threshold", "障碍物距离阈值",
                     ros_config.MODEL_DEFAULTS["obstacle_threshold"], "m", 0.1, 5.0, 0.01),
                _num("decel_distance", "减速距离",
                     ros_config.MODEL_DEFAULTS["decel_distance"], "m", 0.1, 3.0, 0.01),
                _num("emergency_distance", "紧急停车距离",
                     ros_config.MODEL_DEFAULTS["emergency_distance"], "m", 0.05, 1.0, 0.01),
                _bool("laser_stop_switch", "激光停障启用", True),
                _bool("sonar_detect", "声呐近距检测", False),
            ]),
            # 建图和定位设置：字段按「先建图、后定位」排 —— 前六项是建图（建图速度 → 回环检测 →
            # 投影高度带 → 障碍确认帧数 → 射线最大长度），后三项是定位（匹配阈值 → 重定位策略 →
            # NDT 置信度阈值）。
            # ndt_confidence_threshold 由后端直接读（开始导航/自动作业的 NDT 置信度门槛
            # ≥ 该百分比，见 sbRos/utils/grinder_utils.can_start_navigation），保存后立即生效、
            # 不必重启节点；map_* 五项由 robot_param_apply 落到
            # {ROS_WS}/params/simple_mapper.yaml（起建图时现读，不重启节点）；其余字段只落盘。
            _group("grinder_1_4_3", "建图和定位设置", 1, [
                _num("mapping_speed", "建图速度", 0.4, "m/s", 0.05, 1.0, 0.01),
                _bool("loop_closure", "回环检测", True),
                _num("map_resolution", "simple_mapper栅格分辨率", 0.1, "m", 0.05, 0.2, 0.05, 2,
                     note="作为g2p5异常时的备用2D图；g2p5分辨率在Lightning参数组内单独设置"),
                # 建图投影高度带：1Hz 点云里 z 落在 [下界, 上界] 的点才投进 2D 栅格图。
                # 下界剔地面与磨盘低点，上界压高处结构干扰 —— 现场矮（层高/货架低）就把上界调小。
                # 目标 simple_mapper 每次开始建图才拉起，故保存后「下次开始建图」生效。
                _num("map_z_min", "建图投影高度下界", 0.2, "m", 0.0, 2.0, 0.05, 2,
                     note="低于该高度的点不投进2D地图（剔地面）"),
                _num("map_z_max", "建图投影高度上界", 2.0, "m", 0.1, 5.0, 0.1, 2,
                     note="高于该高度的点不投进2D地图（现场矮时调小）"),
                _num("map_hit_threshold", "建图障碍确认帧数", 3, "帧", 1, 10, 1, 0,
                     note="同一栅格连续命中该帧数才确认为障碍；调大更抗噪、调小障碍出得更快"),
                _num("map_max_range", "建图射线最大长度", 20.0, "m", 5.0, 30.0, 0.5, 1,
                     note="2D 射线填充的最远距离；过大会出现穿墙长线"),
                _num("match_threshold", "匹配阈值", 1.8, "", 0.1, 5.0, 0.1),
                _sel("relocalize_strategy", "重定位策略", "auto", [
                    {"value": "auto", "label": "自动"},
                    {"value": "manual", "label": "手动"},
                    {"value": "ndt", "label": "NDT"},
                ]),
                _num("ndt_confidence_threshold", "NDT置信度阈值", 80, "%", 50, 100, 1, 0),
            ]),
            # 3D 建图参数（FAST-LIO）：MID-360 的 3D 点云建图（产出 *.pcd），与上面 2D 建图
            # （simple_mapper 投影栅格图）不是同一条链。四项由 robot_param_apply.apply_fast_lio
            # 按行文本替换落 FAST-LIO 配置（{ROS_WS}/params/fast_lio.yaml 派生副本 + ws_livox
            # 的 base 两处同步）；FAST-LIO 同为会话式（起建图现读），保存后「下次开始建图」
            # 生效、不重启节点。
            _group("grinder_1_4_6", "3D建图参数(FAST-LIO)", 1, [
                _num("fastlio_filter_size_surf", "降采样·当帧点云", 0.1, "m", 0.05, 0.5, 0.05, 2,
                     note="当帧点云体素滤波边长；调小细节更多但更吃算力"),
                _num("fastlio_filter_size_map", "降采样·全局地图", 0.2, "m", 0.1, 1.0, 0.05, 2,
                     note="全局地图体素滤波边长；调小地图更密、更占内存"),
                _num("fastlio_det_range", "有效量程", 50.0, "m", 20.0, 70.0, 5.0, 0,
                     note="超过该距离的点不参与建图；空旷大场景调大"),
                _num("fastlio_pcd_interval", "PCD分段保存帧数", 50, "帧", 10, 200, 10, 0,
                     note="每多少帧雷达数据存一个 pcd 分段；调小单段更小、段数更多"),
            ]),
            _group("grinder_1_4_4", "爬坡设置", 2, [
                _num("max_climb_angle", "最大爬坡角度", 15, "°", 0, 30, 1, 0),
                _num("climb_speed_ratio", "爬坡降速比例", 50, "%", 0, 100, 5, 0),
                _bool("rollback_detect", "溜车检测", True),
                _bool("slope_hold", "坡道保持", False),
            ]),
            _group("grinder_1_4_5", "参数标定", 1, [
                _sel("odom_calib_status", "里程计标定状态", "pending", [
                    {"value": "pending", "label": "未标定"},
                    {"value": "done", "label": "已标定"},
                ], editable=False),
                _sel("imu_calib_status", "IMU标定状态", "pending", [
                    {"value": "pending", "label": "未标定"},
                    {"value": "done", "label": "已标定"},
                ], editable=False),
                _sel("lidar_ext_calib", "激光外参标定状态", "pending", [
                    {"value": "pending", "label": "未标定"},
                    {"value": "done", "label": "已标定"},
                ], editable=False),
                _num("wheel_base", "底盘轮距标定", 0.5, "m", 0.1, 2.0, 0.001, 3),
            ]),
        ]},
        # ─────────── 1-5 雷达参数（Livox MID360 驱动/硬件层，保存即下发） ───────────
        {"key": "lidar", "label": "雷达参数", "groups": [
            _group("grinder_1_5_1", "雷达驱动设置", 2, [
                _sel("xfer_format", "点云数据格式", 1, [
                    {"value": 0, "label": "PointCloud2"},
                    {"value": 1, "label": "Livox 自定义 (CustomMsg)"},
                ]),
                _sel("publish_freq", "点云发布频率", 10.0, [
                    {"value": 5.0, "label": "5 Hz"},
                    {"value": 10.0, "label": "10 Hz"},
                    {"value": 20.0, "label": "20 Hz"},
                    {"value": 50.0, "label": "50 Hz"},
                ]),
                _sel("multi_topic", "多雷达话题模式", 0, [
                    {"value": 0, "label": "共用话题"},
                    {"value": 1, "label": "每雷达独立话题"},
                ]),
                _str("frame_id", "点云坐标系", "livox_frame", 64),
            ]),
            _group("grinder_1_5_2", "雷达硬件设置", 2, [
                # 只读展示「本台实际是怎么配的」：现场查点云链断（建图收不到数据 / 定位不收敛）
                # 先看这两项 —— 型号决定驱动加载哪份 launch/config，点云主题决定建图/定位订阅
                # 哪一路。值分别取自 config.yaml 的 lidar_type 与机型 profile 的 lidar_topic，
                # 都在别处改（改 config.yaml / 换机型），本页只展示、不落盘（见 _ro_str）。
                _ro_str("lidar_type", "当前雷达型号（只读）", LIDAR_NAME),
                _ro_str("lidar_topic", "当前点云主题（只读）", ros_config.MODEL_LIDAR_TOPIC),
                # 默认值取自 config.yaml 的 lidar_ip（**每台各自**，与雷达型号无关）。
                # 型号表只描述「型号 → launch/config 文件名」，IP 不进型号表：同型号装在
                # 不同车上 IP 可以不同，而型号表随包分发、升级时被整目录覆盖。
                # 留空时表单就显示空，由现场填 —— 好过照一个不存在的默认值去 ping：
                # 原硬编码 192.168.3.194 曾与现场实际网段不符，查故障时被误导过。
                _str("lidar_ip", "雷达 IP 地址", LIDAR_DEFAULT_IP, 64),
                # 只被环境自检消费（见 _net_iface_field）：钉死雷达所在网口，
                # 不改驱动 config、不动本机网络配置 —— 本字段本身不写任何车机文件
                # （本组保存仍会照常下发/重启 Livox，但与本字段无关）。
                _net_iface_field(),
                _sel("pcl_data_type", "点云坐标类型", 1, [
                    {"value": 1, "label": "笛卡尔坐标·高精度"},
                    {"value": 2, "label": "笛卡尔坐标·低精度"},
                    {"value": 3, "label": "球坐标"},
                ]),
                _sel("pattern_mode", "扫描模式", 0, [
                    {"value": 0, "label": "非重复扫描"},
                    {"value": 1, "label": "重复扫描"},
                    {"value": 2, "label": "重复扫描·低帧率"},
                ]),
                _num("extrinsic_roll", "安装外参 Roll", 0.0, "°", -180, 180, 0.01),
                _num("extrinsic_pitch", "安装外参 Pitch", 0.0, "°", -180, 180, 0.01),
                _num("extrinsic_yaw", "安装外参 Yaw", 0.0, "°", -180, 180, 0.01),
                _num("extrinsic_x", "安装外参 X", 0.0, "m", -10, 10, 0.001, 3),
                _num("extrinsic_y", "安装外参 Y", 0.0, "m", -10, 10, 0.001, 3),
                _num("extrinsic_z", "安装外参 Z", 0.0, "m", -10, 10, 0.001, 3),
            ]),
            _group("grinder_1_5_3", "Lightning建图定位参数", 2, [
                # lightning 建图/定位整定（2026-10-17 稀疏场地调参：200×200m 仅 ~10 根柱子，
                # 0.5m 体素把远处柱子合成 1 个废点）。保存即写程序面 config/lightning.yaml，
                # **不重启节点** —— 建图是会话式，下次建图生效；定位 run_loc_online 在标原点
                # （0x1405 重定位 pkill+拉起）或重启主控时重读配置。
                _bool("enable_wheel_odom", "轮式里程计", False,
                      note="定位是否融合轮速里程计；关闭后仅靠激光/IMU，下次标原点或重启定位时生效"),
                _num("point_filter_num", "点云采样跳点数", 2, "", 1, 10, 1, 0,
                     note="每 N 个点取 1 个，越小点越密、CPU 越高"),
                _num("filter_size_scan", "扫描降采样边长", 0.2, "m", 0.05, 1.0, 0.05, 2,
                     note="单帧点云体素降采样，越小特征保留越全"),
                _num("ivox_grid_resolution", "局部地图网格", 0.25, "m", 0.05, 1.0, 0.05, 2,
                     note="滑动局部地图的空间索引分辨率"),
                _num("height_min", "匹配高度下限", 0.2, "m", -1.0, 2.0, 0.05, 2,
                     note="低于此高度的点不参与建图/定位匹配，调低可放行地面与矮特征"),
                _num("range_max", "建图最远距离", 40.0, "m", 10.0, 70.0, 1.0, 1,
                     note="只影响建图：应覆盖厂房对侧墙，建议按最宽跨度/2 加 10m 余量；窄车间可减小"),
                _num("loc_range_max", "定位最远距离", 25.0, "m", 10.0, 60.0, 1.0, 1,
                     note="只影响定位：NDT 使用近处稳定点，通常比建图量程小；下次标原点或重启定位时生效"),
                # ── 定位匹配参数（lidar_loc / pgo 段，2026-10-17 空旷场地调优） ──
                # 保存即写程序面 config/lightning.yaml，不重启节点；
                # 建图下次开始生效，定位在标原点（0x1405 重定位）或重启主控时重读。
                _num("filter_intensity_min", "强度滤波下限", 0.0, "", 0.0, 100.0, 1.0, 1,
                     note="点云反射强度下限，低于此值的点被过滤。空旷场地地面/墙面反射率低，设 0 不过滤"),
                _bool("force_2d", "强制2D匹配", True,
                      note="平地开启可降维提稳定性；有上下坡的场地请关闭"),
                _bool("with_g2p5", "生成g2p5同源2D图", True,
                      note="下次建图生效；异常或错位图会被落盘质量闸门拒绝并保留simple_mapper"),
                _num("grid_map_resolution", "g2p5同源图分辨率", 0.1, "m", 0.05, 0.2, 0.05, 2,
                     note="g2p5栅格边长；建议与2D作业图保持0.1m，调小会增加内存与保存时间"),
                _bool("esti_floor", "g2p5动态估计地面", False,
                      note="固定地面、雷达水平时关闭；坡道或地面高度变化时再开启"),
                _num("lidar_height", "g2p5雷达高度", 0.0, "m", -1.0, 2.0, 0.01, 2,
                     note="雷达坐标系下的安装高度；当前建图坐标系通常为0"),
                _num("floor_height", "g2p5地面高度", 0.0, "m", -3.0, 1.0, 0.01, 2,
                     note="FAST-LIO点云地面高度；默认地面为z=0，与simple_mapper统一"),
                _num("min_th_floor", "g2p5障碍高度下限", 0.20, "m", 0.0, 2.0, 0.05, 2,
                     note="相对地面低于该高度的点不投进同源2D图"),
                _num("max_th_floor", "g2p5障碍高度上限", 2.0, "m", 0.05, 3.0, 0.05, 2,
                     note="相对地面高于该高度的点不投进同源2D图；过高会把天花板投成障碍"),
                _bool("auto_corridor_enabled", "长通道自动退化约束", True,
                      note="按NDT Hessian自动识别长直通道的弱方向；通道纵向主要信里程计，横向和yaw保留激光修正"),
                _num("auto_corridor_degeneracy_threshold", "通道退化判定阈值", 0.20, "", 0.01, 0.5, 0.01, 2,
                     note="平移Hessian最小/最大特征值之比低于此值才启用；越小越保守"),
                _num("auto_corridor_trigger_frames", "通道触发连续帧数", 3, "帧", 1, 30, 1, 0,
                     note="连续满足退化条件多少帧后启用；增大可减少短通道误触发"),
                _num("auto_corridor_release_frames", "通道释放连续帧数", 3, "帧", 1, 30, 1, 0,
                     note="连续不满足退化条件多少帧后退出；增大可避免路口反复切换"),
                _num("auto_corridor_longitudinal_weight", "通道纵向修正权重", 0.02, "", 0.0, 1.0, 0.01, 2,
                     note="沿通道方向的NDT修正比例，越低越依赖里程计预测"),
                _num("auto_corridor_lateral_weight", "通道横向修正权重", 0.3, "", 0.0, 1.0, 0.05, 2,
                     note="垂直通道方向的NDT修正比例，墙线横向约束通常较强"),
                _num("grid_search_angle_range", "初始化角度搜索范围", 360.0, "°", 0, 360, 10, 0,
                     note="标原点时的朝向搜索范围，空旷场地建议 360° 全向搜索"),
                _num("grid_search_angle_step", "初始化角度搜索步长", 30, "°", 5, 90, 5, 0,
                     note="搜索步长越小越准但越慢"),
                _num("lidar_loc_odom_th", "匹配解拒收阈值", 1.5, "m", 0.1, 5.0, 0.1, 1,
                     note="激光匹配解与里程计预测差超过此值则拒收。空旷场地匹配噪声大，调大减少拒收"),
                _num("min_init_confidence", "初始化最低置信度", 1.0, "", 0.1, 5.0, 0.1, 1,
                     note="标原点成功的最低 NDT 分数。空旷场地天花板约 1.0，过高会初始化失败"),
                _num("update_err_h", "水平更新误差容忍", 0.5, "m", 0.05, 2.0, 0.05, 2,
                     note="位姿水平更新的误差容忍，放宽后 ESKF 更愿意接受匹配解"),
                _num("update_err_v", "垂直更新误差容忍", 0.5, "m", 0.05, 2.0, 0.05, 2,
                     note="位姿垂直更新的误差容忍"),
                _num("update_lidar_loc_score", "位姿更新最低分", 1.2, "", 0.1, 5.0, 0.1, 1,
                     note="NDT 分数低于此值不更新位姿。调小让低分匹配也能约束位姿，防止纯靠预测漂移"),
                _num("dr_pos_noise", "里程计位置噪声", 0.5, "m", 0.05, 2.0, 0.05, 2,
                     note="PGO 中轮式里程计位置观测的噪声，调小表示更信任短时递推"),
                _num("lidar_loc_ang_noise", "激光定位角度噪声", 1.5, "rad", 0.05, 5.0, 0.05, 2,
                     note="PGO 中激光定位角度观测的噪声，调大表示原地旋转时更不信任单帧角度跳变"),
                _num("lidar_loc_outlier_th", "PGO异常值阈值", 8.0, "", 1.0, 20.0, 0.5, 1,
                     note="PGO 图优化中激光定位边的异常值剔除阈值，稀疏场地匹配残差大需放宽"),
                _num("lidar_loc_pos_noise", "激光定位位置噪声", 0.6, "m", 0.05, 2.0, 0.05, 2,
                     note="ESKF 中激光定位的位置噪声，越大表示越不信任激光匹配、越依赖 IMU 预测"),
            ]),
        ]},
        # ─────────── 1-6 算法参数（三个 ROS 节点的整定值，保存即下发） ───────────
        # 字段 key 必须与节点 declare_parameter 的名字逐字一致：保存时按原样写进
        # {ROS_WS}/params/<node>.yaml，节点启动注入 --params-file 后由 declare_parameter 取值。
        # 故这里**不能**改名、不能加前缀（改名 = 文件里的参数无人声明，rcl 直接报错）。
        # 未列出的是不该让现场改的：ltc 的 imu_topic/cloud_in/cloud_out 是链路接线，
        # path_follower 的 vx / rotate_angular 由 0x1507 作业参数经话题实时覆盖
        # （见 path_follower.py 的 /work_speed、/work_turn_speed 订阅）。
        {"key": "algo", "label": "算法参数", "groups": [
            _group("grinder_1_6_1", "行走控制整定", 2, [
                _num("kp_heading", "航向比例增益 P", 0.35, "", 0.0, 2.0, 0.01, 2),
                _num("kd_heading", "航向微分增益 D", 0.15, "", 0.0, 1.0, 0.01, 2),
                _num("ki_heading", "横向积分增益 I", 0.015, "", 0.0, 0.2, 0.001, 3),
                _num("ki_limit", "积分上限", 0.030, "rad", 0.0, 0.2, 0.001, 3),
                _num("kp_lateral", "横向比例增益", 0.03, "", 0.0, 0.5, 0.001, 3),
                _num("crab_deg", "斜走角前馈", -2.5, "°", -10, 10, 0.01, 2),
                _num("curv_deg_per_m", "直行漂移前馈", 0.0, "°/m", -10, 10, 0.01, 2),
                _num("deadband_deg", "航向微死区", 0.1, "°", 0, 5, 0.01, 2),
                _num("cross_deadband", "横向软死区", 0.010, "m", 0, 0.2, 0.001, 3),
                _num("d_filter_tau", "D 项低通时间常数", 0.25, "s", 0, 2, 0.01, 2),
                _num("cross_filter_tau", "横向偏差低通时间常数", 1.0, "s", 0, 3, 0.01, 2),
                # 把上面的时间常数按速度折算成"等效距离": tau = min(时间常数, 距离/vx)。
                # 0=关闭(只用时间常数)。默认 0.04m ⟹ 0.03m/s 时仍是 1.0s, 0.13m/s 降到 0.31s。
                _num("cross_filter_dist_m", "横向低通等效距离", 0.04, "m", 0.0, 0.3, 0.005, 3),
                # 2026-10-19 现场: 实车 0.20~0.26m/s, 15mm 只容忍约 58ms 抖动,
                # 起步/短卡顿会误判成台阶; 与 path_follower.py declare 默认值同步为 0.05。
                _num("pose_step_max_m", "位姿单帧最大位移", 0.05, "m", 0.001, 1, 0.001, 3),
                _num("pose_hold_max_s", "位姿保持超时", 2.0, "s", 0, 5, 0.01, 2),
                # 高速行末滑行会让停车点越过规划端点，转向后形成下一行入行横偏。
                # 只在最后短距离线性降速；0 表示关闭，最低比例限制磨削量变化范围。
                # 默认按 200mm/s 最高档整定。
                _num("turn_decel_dist_m", "转弯前线减速距离", 0.30, "m",
                     0.0, 1.0, 0.01, 2),
                _num("turn_decel_min_scale", "转弯前最低速度比例", 0.22, "",
                     0.05, 1.0, 0.05, 2),
                _num("correct_max_angular", "纠偏最大角速度", 0.05, "rad/s", 0, 1, 0.001, 3),
                _num("angular_slew", "角速度变化率上限", 0.10, "rad/s²", 0, 2, 0.01, 2),
                _num("go_to_start_dist_m", "去起点到位距离", 0.30, "m", 0, 2, 0.01, 2),
                _num("realign_deg", "转向后重新对齐阈值", 2.0, "°", 0, 30, 0.1, 1),
                _num("turn_exit_deg", "转向对准退出阈值", 0.8, "°", 0, 10, 0.1, 1),
                _num("turn_adjust_angular", "斜插上线角速度", 0.10, "rad/s", 0, 1, 0.01, 2),
                _num("turn_adjust_speed_scale", "斜插上线速度系数", 1.5, "", 0.1, 5, 0.1, 1),
                # 与 path_follower declare 默认值一致(1.2)。原硬编码 0.6m, 修不动 7~11cm 的
                # 入行偏差(0.6 × tan(5.7°) = 6cm), 现场每次都撞"安全限制"。
                _num("turn_adjust_max_dist_m", "斜插上线最远距离", 1.2, "m", 0.2, 1.5, 0.05, 2),
                _num("turn_adjust_exit_deg", "斜插上线转到位阈值", 2.0, "°", 0, 30, 0.1, 1),
                _bool("pose_lag_comp_enabled", "定位时差补偿", True,
                      note="使用新鲜轮速把旧定位位姿外推到当前时刻"),
                _num("pose_lag_comp_max_s", "定位时差最大补偿时间", 0.60, "s",
                     0.0, 1.5, 0.05, 2,
                     note="限制旧位姿可向前补偿的最长时间，防止时间戳异常造成虚假位移"),
                _num("pose_lag_comp_max_m", "定位时差最大补偿距离", 0.12, "m",
                     0.0, 0.30, 0.01, 2,
                     note="限制轮速外推的最大位移；超过后保留源位姿并等待新定位"),
                _num("pose_lag_warn_s", "定位时差告警阈值", 0.20, "s",
                     0.0, 1.0, 0.01, 2,
                     note="位姿源时间落后超过该值时输出 POSE_LAG 诊断"),
                _num("row_entry_cross_m", "长线入口触发横偏", 0.010, "m", 0.001, 0.10, 0.001, 3,
                     note="进入长线时横偏超过该值，先斜插回线再进入直线控制"),
                _num("row_entry_accept_m", "长线回线验收横偏", 0.005, "m", 0.001, 0.05, 0.001, 3,
                     note="斜插回线后横偏降到该值，才开始原地对正车头"),
                _num("row_entry_heading_deg", "长线入口航向容差", 1.0, "°", 0.1, 10, 0.1, 1,
                     note="回线后车头与路径方向的夹角降到该值才进入直线跟随"),
                _num("end_point_tol_m", "段末到点容差", 0.008, "m", 0.003, 0.03, 0.001, 3,
                     note="按车体实际位置判断到达，不再只按沿路径里程判断"),
                _num("terminal_approach_m", "段末按点收口距离", 0.30, "m", 0.10, 0.80, 0.05, 2,
                     note="最后该距离内直接朝实际终点收敛，同时消除纵向和横向偏差"),
            ]),
            _group("grinder_1_6_2", "覆盖规划参数", 2, [
                _num("path_point_density", "路径点间距", 0.1, "m", 0.01, 1.0, 0.01, 2),
                _num("segment_reach_threshold", "段到位判定阈值", 0.10, "m", 0.01, 1.0, 0.01, 2),
                _num("approach_min_dist_m", "末段接近最小距离", 0.30, "m", 0, 2, 0.01, 2),
                _num("short_run_ratio", "碎段并入阈值比(×行距)", 1.0, "", 0, 5, 0.1, 1),
                _num("region_edge_margin", "选区边界内缩(-1=按作业宽自动)", -1.0, "m",
                     -1, 2, 0.01, 2),
            ]),
            _group("grinder_1_6_3", "雷达倾斜矫正", 2, [
                # 本组为「两状态摆平」专用（单头机型的建图/定位走倾斜矫正输出，见机型 profile
                # 的 lidar_topic）：平的建图补 level_pitch_deg（0°=直通）、抬磨盘后仰建图补
                # tilted_pitch_deg。8.7° 来自 2026-10-14 实测：平放 pitch=+2.0°、抬磨盘后
                # pitch=+10.7°，差值 8.7°（平放固有安装角 2° 不减，保证与现有平的建图一致）。
                # 阈值 6 / 迟滞 2 → 平(<4°)与仰(>8°)两侧都有余量。
                #
                # 无「模式开关」：两状态恒定开启（节点 use_two_state 的 declare 默认值即 true），
                # 平/仰自动判断，现场无需选模式。节点另支持「逐帧动态」「固定角」两模式，但在
                # 开磨机振动下会打偏定位（历史事故：原地转向虚动 21cm），故其字段（pitch_offset /
                # roll_offset / roll_alpha / invert_pitch / invert_roll / use_fixed_pitch /
                # fixed_pitch_deg / fixed_roll_deg）不暴露到参数页；如需临时改走车机上的
                # lidar_tilt_correction.yaml，节点代码三种模式与 declare 默认值均保留。
                _num("level_pitch_deg", "平着跑俯仰角", 0.0, "°", -90, 90, 0.01, 2),
                _num("tilted_pitch_deg", "倾斜跑俯仰角", 8.7, "°", -90, 90, 0.01, 2),
                _num("pitch_threshold_deg", "两状态切换阈值", 6.0, "°", 0, 90, 0.01, 2),
                _num("hysteresis_deg", "两状态切换迟滞", 2.0, "°", 0, 10, 0.01, 2),
                # 影响「平/仰」状态判定的平滑度（IMU pitch 的 EMA），一般不用动。
                _num("pitch_alpha", "俯仰角滤波系数", 0.1, "", 0.01, 1.0, 0.01, 2),
                # 默认值按机型取 profile 的 defaults（ros_config.MODEL_DEFAULTS）——
                # 各机型雷达安装位置不同，雷达偏差（IMU→雷达 X/Y/Z 偏移）也不同。
                # 去向分开：lidar_x / lidar_z 下发给本组的目标节点 lidar_tilt_correction；
                #           lidar_y 由 robot_param_apply 单字段补写 hl_ws 的 odom_offset.yaml
                #           并重启 odom_offset（该参数不在本节点 declare 的名单里，故不进本组
                #           的参数文件，见 robot_param_apply.GROUP_FIELDS）。
                _num("lidar_x", "IMU→雷达 X 偏移",
                     ros_config.MODEL_DEFAULTS["lidar_x"], "m", -5, 5, 0.0001, 4),
                _num("lidar_y", "IMU→雷达 Y 偏移",
                     ros_config.MODEL_DEFAULTS["lidar_y"], "m", -5, 5, 0.0001, 4),
                _num("lidar_z", "IMU→雷达 Z 偏移",
                     ros_config.MODEL_DEFAULTS["lidar_z"], "m", -5, 5, 0.0001, 4),
            ]),
            _group("grinder_1_6_4", "里程计偏移滤波", 2, [
                # odom_offset 位于 hl_ws，由 robot_param_apply 直接改写其
                # install/src 两处 odom_offset.yaml 并重启节点。
                # 使用时间常数后，50Hz / 30Hz 切换时等效平滑度不变。
                _num("ema_tau", "平面位置低通时间常数", 0.048, "s",
                     0.005, 2.0, 0.001, 3),
                _num("z_ema_tau", "高度低通时间常数", 0.149, "s",
                     0.005, 2.0, 0.001, 3),
                # 跳变释放与转向校正共用 0.15m/s 安全上限。分开保留两个页面字段，
                # 便于定位跳变和转向坐标回补分别诊断，但默认值必须保持一致。
                _num("jump_release_rate", "定位跳变释放速度", 0.15, "m/s",
                     0.05, 0.5, 0.01, 2),
                _num("corr_ramp_rate", "转向校正释放速度", 0.15, "m/s",
                     0.05, 0.5, 0.01, 2),
            ]),
        ]},
    ]


# 参数表模板：键 = 机型 profile 的 params_prefix（config/models/<机型>.yaml）。
# 机型差异只在这里分岔；调用方（build_field_meta / get_default_values / _all_groups）
# 一律走 _parts() 取当前机型那一套，不感知模板名。
# 值是**构建函数**而不是现成列表：模板里有随机型变的字段（见 _grinder_parts），
# 必须在取模板时才求值，机型热切换后 App 参数页才跟着变。
PARTS_TEMPLATES = {
    "grinder": _grinder_parts,
}


def _parts() -> list[dict]:
    """当前机型的参数表模板（模板名 = 机型 profile 的 params_prefix）

    `PARAMS_PREFIX` 是**现读** `sbRos.config` 的模块属性：机型热切换后立刻是新值，
    `PARTS_TEMPLATES` 里对应的构建函数也随之现算最新机型的那套字段。
    """
    try:
        return PARTS_TEMPLATES[ros_config.PARAMS_PREFIX]()
    except KeyError:
        raise RuntimeError("机型 profile 的 params_prefix=%r 没有对应参数表模板（可选: %s）"
                           % (ros_config.PARAMS_PREFIX, ", ".join(sorted(PARTS_TEMPLATES))))


# ──────────────────────────────────────────────────────────
#  元信息构建（_fieldMeta 格式，供前端动态渲染）
# ──────────────────────────────────────────────────────────

def _field_to_meta(f: dict, group_key: str = "") -> dict:
    meta = {"key": f["key"], "type": f["type"], "label": f["label"],
            "editable": f.get("editable", True)}
    if f"{group_key}.{f['key']}" in IMPORTANT_FIELD_KEYS:
        meta["important"] = True
    if f.get("unit"):
        meta["unit"] = f["unit"]
    if f.get("min") is not None:
        meta["min"] = f["min"]
    if f.get("max") is not None:
        meta["max"] = f["max"]
    if f.get("step") is not None:
        meta["step"] = f["step"]
    if f.get("precision") is not None:
        meta["precision"] = f["precision"]
    if f.get("maxLength") is not None:
        meta["maxLength"] = f["maxLength"]
    if f.get("options"):
        meta["options"] = f["options"]
    if f.get("note"):
        meta["note"] = f["note"]
    return meta


def build_field_meta() -> dict:
    """返回 {partKey: {label, groups:[...]}}，与 _fieldMeta 定义说明.md 一致"""
    sections = {}
    for part in _parts():
        groups = []
        for g in part["groups"]:
            groups.append({
                "groupLabel": g["label"],
                "groupColumns": g["columns"],
                "fields": [_field_to_meta(f, g["key"]) for f in g["fields"]],
            })
        sections[part["key"]] = {"label": part["label"], "groups": groups}
    return sections


# ──────────────────────────────────────────────────────────
#  值管理（默认值 / 读取 / 保存 / 校验）
# ──────────────────────────────────────────────────────────

def _all_groups() -> dict[str, dict]:
    """{group_key: group_def}"""
    result = {}
    for part in _parts():
        for g in part["groups"]:
            result[g["key"]] = g
    return result


def get_group_def(group_key: str) -> dict | None:
    return _all_groups().get(group_key)


def find_field(key: str) -> tuple[str, dict] | None:
    """按字段 key 反查 `(分组键, 字段定义)` —— 供 `paramWrite` 的 key → 分组解析

    同机型内字段 key **跨分组唯一**（协议 10 § 参数上报：`changed` 用参数 `key`、不带分组前缀），
    故这里只按 key 命中，命中不到即「不在本机型参数集内」（协议 05 § paramWrite：跳过）。
    """
    for gk, g in _all_groups().items():
        for f in g["fields"]:
            if f["key"] == key:
                return gk, f
    return None


def get_default_values() -> dict[str, dict[str, Any]]:
    """{group_key: {field_key: default}}"""
    values = {}
    for part in _parts():
        for g in part["groups"]:
            values[g["key"]] = {f["key"]: f["default"] for f in g["fields"]}
    return values


def _derived_keys(group_key: str) -> set[str]:
    """本组里「读时现算、不落盘」的字段 key（见 _ro_str）"""
    g = _all_groups().get(group_key) or {}
    return {f["key"] for f in g.get("fields", []) if f.get("derived")}


def _to_text(value: Any) -> str:
    """参数值 → 落库文本（bool 用 true/false，其余 str()；None → 空串）"""
    if isinstance(value, bool):
        return "true" if value else "false"
    return "" if value is None else str(value)


def _from_text(field: dict, text: Any) -> Any:
    """落库文本 → 参数值（按参数模板的字段类型还原，与 _num/_bool/_sel/_str 对称）

    选择型按选项值还原成它原本的类型（int / float / str 三款都有）；文本不在当前选项里
    （机型切换后选项变了）时原样给回字符串，交给 _load_merged 的合法性过滤丢弃。
    """
    t = field["type"]
    s = "" if text is None else str(text)
    if t == "boolean":
        return s.strip().lower() in ("true", "1")
    if t == "number":
        try:
            # 保留整/浮点形态：'1200' → int、'0.35' → float（落库文本由 _to_text 生成）
            return int(s) if ("." not in s and "e" not in s.lower()) else float(s)
        except ValueError:
            return field.get("default")
    if t == "selection":
        for o in field.get("options") or []:
            if _to_text(o["value"]) == s:
                return o["value"]
        return s
    return s


def _group_order() -> list[tuple[str, str]]:
    """[(分组键, 分组名)]，顺序 = 分区在模板里的先后、分区内分组的先后（即分组序号）"""
    out = []
    for part in _parts():
        for g in part["groups"]:
            out.append((g["key"], g["label"]))
    return out


def _ensure_groups() -> None:
    """分组字典落库（分组键 / 中文名 / 分组序号），并清理模板里已不存在的分组行"""
    order = _group_order()
    existing = {r.group_key: r for r in db().find_all(SysParamGroupEntity, limit=1000)}
    for i, (gk, label) in enumerate(order):
        row = existing.get(gk) or SysParamGroupEntity()
        row.group_key, row.name, row.sort = gk, label, i
        db().save(row)
    keep = {gk for gk, _ in order}
    for gk in list(existing):
        if gk not in keep:
            db().delete_by(SysParamGroupEntity, group_key=gk)


def _sync_mirror(values: dict[str, dict[str, Any]]) -> None:
    """把当前**全量**参数值写进 DB 镜像：补齐新字段 / 更新值 / 改元信息，并清理陈旧行

    `values` 必须是全量（{分组: {字段: 值}}，见 load_params），否则 keep 集会缺项 ——
    没带上的字段会被当成陈旧行删掉。只读展示字段（derived）不入库：值随机型现算，
    存下来只会在型号/机型改动后盖住新值（同老 JSON 版本的剔除口径）。
    """
    _ensure_groups()
    existing = {r.namespace: r for r in db().find_all(SysParamEntity, limit=100000)}
    keep: set[str] = set()
    for part in _parts():
        for g in part["groups"]:
            gk = g["key"]
            gvals = values.get(gk) or {}
            for i, f in enumerate(g["fields"]):
                if f.get("derived"):
                    continue
                fk = f["key"]
                keep.add(fk)
                row = existing.get(fk) or SysParamEntity()
                row.namespace = fk
                row.group_key = gk
                row.sort = i
                row.type = f["type"]
                row.value = _to_text(gvals.get(fk, f["default"]))
                row.default_value = _to_text(f["default"])
                row.is_array = 0
                row.lower_bound = "" if f.get("min") is None else str(f["min"])
                row.upper_bound = "" if f.get("max") is None else str(f["max"])
                db().save(row)
    for ns in list(existing):
        if ns not in keep:
            db().delete_by(SysParamEntity, namespace=ns)


def _write_db(values: dict[str, dict[str, Any]]) -> None:
    """全量镜像落库（失败只记日志，不打断参数页 —— 值本身在内存缓存里，本轮读取不受影响）"""
    try:
        _sync_mirror(values)
    except Exception as e:
        log("params", "WRITE_FAIL", f"{e}")


def _read_db() -> dict[str, dict[str, Any]]:
    """读 DB 镜像 → {分组: {字段: 值}}（只取参数模板里认识、且非 derived 的字段）"""
    rows = {r.namespace: r for r in db().find_all(SysParamEntity, limit=100000)}
    stored: dict[str, dict[str, Any]] = {}
    for part in _parts():
        for g in part["groups"]:
            fields = {}
            for f in g["fields"]:
                if f.get("derived"):
                    continue
                row = rows.get(f["key"])
                if row is None:
                    continue
                fields[f["key"]] = _from_text(f, row.value)
            if fields:
                stored[g["key"]] = fields
    return stored


def _migrate_legacy_json() -> dict[str, dict[str, Any]]:
    """一次性迁移：DB 为空时，把老版本的 {DATA_DIR}/grinder_params.json 当值来源

    老版本（JSON 存档）升级上来时现场改过的值不能丢：首次读到空表即按旧 JSON 口径导入，
    随即由 _sync_mirror 落成 DB 行；此后 DB 非空，本函数不再生效。
    """
    if db().count(SysParamEntity) > 0:
        return {}
    data = read_json(_LEGACY_JSON)
    return data if isinstance(data, dict) else {}


def _load_merged() -> dict[str, dict[str, Any]]:
    """合并默认值与 DB 镜像值（调用方必须持有 _lock），并把结果刷进 DB 镜像

    derived 字段只取默认值（= 每次导入时现算的那个值），不吃镜像值：
    旧版本存过的值一律当过期处理，否则型号/机型改完后页面会一直显示旧链路。

    选择型字段同理丢弃「已不在当前选项里」的存档值：选项是随机型变的（如 disc_count
    只列到本机型头数），3头机存过的 disc_count=3 切到 1头机后就是个选不中的值。

    首次运行（DB 为空）时顺带把默认值/迁移值写进 DB —— 全量镜像借此补齐，之后读的就是镜像。
    """
    stored = _read_db() or _migrate_legacy_json()
    completion = ParameterCompleter(_parts()).complete(stored)
    merged = completion.values
    if completion.invalid:
        detail = "; ".join(
            f"{issue.group}.{issue.key}: {issue.message}"
            for issue in completion.invalid
        )
        log("params", "COMPLETE_INVALID", detail)
    _write_db(merged)
    return merged


def load_params() -> dict[str, dict[str, Any]]:
    """读取全量参数值（DB 镜像值 + 默认值合并，保证字段完整）"""
    global _params_cache
    with _lock:
        if _params_cache is None:
            _params_cache = _load_merged()
        return {gk: dict(fields) for gk, fields in _params_cache.items()}


def get_group_values(group_key: str) -> dict[str, Any] | None:
    return load_params().get(group_key)


def _validate_value(field: dict, value: Any) -> str | None:
    """校验单个字段值，返回错误信息（None=通过）"""
    return validate_parameter_value(field, value)


def save_group(group_key: str, values: dict[str, Any]) -> tuple[dict, str | None]:
    """校验并保存一组参数。成功返回 (更新后的组值, None)；失败返回 (None, 错误信息)"""
    group = get_group_def(group_key)
    if group is None:
        return None, f"未知参数分组: {group_key}"

    field_map = {f["key"]: f for f in group["fields"]}
    # 只允许出现本组的字段
    for fk in values:
        if fk not in field_map:
            return None, f"参数 {fk} 不属于分组 {group['label']}"

    cleaned: dict[str, Any] = {}
    for f in group["fields"]:
        if f.get("derived"):
            # 只读展示字段：不接受客户端传值，直接填回现算值 —— 这组值要回给前端
            # 更新界面，缺了它页面上的只读项会空掉（存档侧由 _sync_mirror 剔除）
            cleaned[f["key"]] = f["default"]
            continue
        if f["key"] in values:
            err = _validate_value(f, values[f["key"]])
            if err:
                return None, err
            val = values[f["key"]]
            # number 统一转 float 并按精度取整，避免前端误传字符串
            if f["type"] == "number" and not isinstance(val, bool):
                prec = f.get("precision", 2)
                val = round(float(val), prec)
            cleaned[f["key"]] = val

    global _params_cache
    with _lock:
        if _params_cache is None:
            _params_cache = _load_merged()
        _params_cache[group_key] = cleaned
        _write_db(_params_cache)
        result = {gk: dict(v) for gk, v in _params_cache.items()}[group_key]
    log("params", "SAVE", f"{group['label']}: {len(cleaned)} 项")
    return result, None


def reset_group(group_key: str | None = None) -> dict[str, dict[str, Any]]:
    """恢复默认值。group_key=None 时重置全部。返回更新后的全量值"""
    defaults = get_default_values()
    global _params_cache
    with _lock:
        if _params_cache is None:
            _params_cache = _load_merged()
        if group_key is None:
            current = {gk: dict(v) for gk, v in get_default_values().items()}
            _params_cache = current
        elif group_key in _params_cache:
            _params_cache[group_key] = dict(get_default_values()[group_key])
            current = {gk: dict(v) for gk, v in _params_cache.items()}
        else:
            raise KeyError(group_key)
        _write_db(_params_cache)
        result = {gk: dict(v) for gk, v in current.items()}
    log("params", "RESET", "全部" if group_key is None else group_key)
    return result
