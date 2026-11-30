"""ROS 配置 — 优先读取 config.yaml，环境变量可覆盖"""

import os
import re

from ..common.config.config_utils import (
    get_config, get_config_int, get_config_path, get_config_bool, get_project_root,
)
from ..common import log

# 工程根目录 —— config.yaml 与 config/models/ 都在其 config/ 下。
# 由 sbkit.common.config.config_utils.get_project_root() 提供
# （调用方可用 set_project_root() 注入）；
# 库内不再按自身文件层级推算，避免以非标准目录布局被引用时指错。
_PROJECT_ROOT = get_project_root()
_CONFIG_FILE = os.path.join(_PROJECT_ROOT, "config", "config.yaml")


def set_config_file(path: str) -> None:
    """注入 config.yaml 的绝对路径（默认 <工程根>/config/config.yaml）。

    测试与「库以非标准目录布局被引用」时使用；调用方须在 init_config() 之前调用。
    """
    global _CONFIG_FILE
    _CONFIG_FILE = os.path.abspath(path)


def config_file() -> str:
    """当前生效的 config.yaml 路径。"""
    return _CONFIG_FILE


DEVICE_ID = get_config("device_id", "", "ROBOT_DEVICE_ID")
ROBOT_NAME = get_config("robot_name", "", "ROBOT_NAME")
# 机型（robot_type）—— config.yaml 里的这一行是**基准值**（出厂/现场人工定），
# 运行期可经 MQTT `configWrite` 改，改后由 apply_robot_type 写回这一行（见文件尾）。
ROBOT_TYPE = get_config("robot_type", "", "ROBOT_TYPE")
ROBOT_MODEL = get_config("robot_model", "", "ROBOT_MODEL")

# ── 机型 profile（config/models/<机型>.yaml）──
# 机型差异全部由声明式 profile 承载，这里只做解析，不在此写任何 if。
# 解析失败（机型文件缺失 / 键拼错）直接抛异常 —— 型号写错宁可起不来，
# 也不能退化成「按错误型号启动」：那会表现成点云链断、车不动，现场无从定位。
from ..models import (
    apply_profile, current_profile, current_robot_type,
    resolve_lidar, resolve_model, rollback_profile,
)


def _assign(robot_type: str, model: dict) -> None:
    """把机型 profile 落成模块常量 —— 初始化与热切换共用这一份赋值，避免两处漂移"""
    global ROBOT_TYPE, _MODEL, PARAMS_PREFIX, ENABLED_MODULES, MODEL_HEADS, MODEL_LIDAR_TOPIC, MODEL_DEFAULTS
    ROBOT_TYPE = robot_type
    _MODEL = model
    PARAMS_PREFIX = model["profile"]["params_prefix"]      # 参数表模板（参数页分区与字段名）
    ENABLED_MODULES = tuple(model["profile"]["modules"])   # 业务模块集（云端模块注册表）
    MODEL_HEADS = model["heads"]                           # 作业头数（参数页字段与只读展示）
    # 建图/定位读哪一路点云（当前各机型均为 /livox/lidar 驱动原始点云，不经倾斜矫正）。
    # 消费端一是启动脚本（按它派生 SLAM 配置，那些进程不 import 本模块）；
    # 二是参数页「雷达参数」分区的只读展示，现场查「建图收不到点云」时看的就是它。
    MODEL_LIDAR_TOPIC = model["profile"]["lidar_topic"]
    # 机型参数默认值（雷达偏差 / 避障距离等随机型变的默认值）—— 消费端是参数页，
    # 随 robot_type 热切换立即生效。
    # 拷贝一份：调用方拿到的是本模块常量，不该反向改到 profile 上。
    MODEL_DEFAULTS = dict(model["profile"]["defaults"])


# ── 机型派生常量的空态 ──
# 库允许「尚未配置机型」：导入成功、常量留空，配置与 fail-fast 策略交调用方。
_MODEL: dict = {}
PARAMS_PREFIX = ""
ENABLED_MODULES: tuple = ()
MODEL_HEADS = 0
MODEL_LIDAR_TOPIC = ""
MODEL_DEFAULTS: dict = {}

# ── 雷达型号派生常量的空态 ──
_LIDAR: dict = {}
LIDAR_NAME = ""
LIDAR_LAUNCH = ""
LIDAR_CONFIG = ""


def init_config(robot_type: str = None, lidar_type: str = None) -> dict:
    """由调用方在启动时调用一次 —— 把机型 / 雷达 profile 落成模块常量。

    Args:
        robot_type: 机型名；None 时取 config.yaml 的 `robot_type`。
        lidar_type: 雷达型号；None 时取 config.yaml 的 `lidar_type`。

    Returns:
        机型摘要 `{robot_type, heads, modules, params_prefix, lidar_topic}`；
        机型未配置时返回 `{}`。

    Raises:
        机型 / 雷达型号非法（profile 文件缺失、键拼错、型号名未知）时**直接抛**
        —— 与 `resolve_model` 的 fail-fast 一致。**是否把「未配置」当致命错误，
        由调用方决定**：库内遇到空机型只是不初始化，不抛。
    """
    global ROBOT_LIDAR, ROBOT_TYPE, _LIDAR
    robot_type = robot_type or ROBOT_TYPE
    if robot_type:
        _assign(robot_type, resolve_model(robot_type))
        apply_profile(robot_type)          # 同步 sbkit.models 的当前态
    lidar_type = lidar_type or ROBOT_LIDAR or get_config("lidar_type", "", "ROBOT_LIDAR_TYPE")
    if lidar_type:
        ROBOT_LIDAR = lidar_type
        _LIDAR = resolve_lidar(lidar_type)
        _reassign_lidar()
    return _model_summary(robot_type, _MODEL) if robot_type else {}


def _reassign_lidar() -> None:
    """把 _LIDAR 落成模块常量 —— 与 _assign 同为「单一赋值点」"""
    global LIDAR_NAME, LIDAR_LAUNCH, LIDAR_CONFIG
    LIDAR_NAME = ROBOT_LIDAR
    LIDAR_LAUNCH = _LIDAR["launch"]
    LIDAR_CONFIG = _LIDAR["config"]


# ── 雷达型号（**与机型无关**，按台装配决定）──
# 写在 config.yaml 的 lidar_type，型号差异见 config/models/lidars.yaml。
# 不能挂到机型 profile 上：同一机型会装不同型号的雷达（见 models.py 顶部说明）。
# 原实现在导入期解析 resolve_lidar(...)，库内改为 init_config() 时解析。
ROBOT_LIDAR = get_config("lidar_type", "", "ROBOT_LIDAR_TYPE") or ""

# ── 雷达 IP（**每台各自**，与型号无关）──
# 不进型号表的原因同 lidar_type：同一型号装在不同车上 IP 可以不同，而
# config/models/ 是随包分发、安装/升级都会被整目录覆盖的出厂固定内容
# （见 deploy/install.sh、deploy/update.sh），放进去每次升级都会冲掉现场值。
# 这里只作为参数页「雷达 IP 地址」的初始值（参数页实现，由上层工程提供）；
# 真正生效的是驱动 config json 里的 lidar_configs[0].ip（由 App 保存时写入）。
# 留空 = 表单留空由现场填 —— 老 config.yaml 升级上来就是这种，不设占位默认值。
# 末尾 `or ""` 归一成字符串：yaml 写成 `lidar_ip:`（冒号后留空）会解析成 None，
# 直接塞进参数页前端拿到的是 null 而不是空串。
LIDAR_DEFAULT_IP = get_config("lidar_ip", "", "ROBOT_LIDAR_IP") or ""

# ── 模拟模式开关：true=无真实设备，使用模拟数据 ──
SIMULATION_MODE = get_config_bool("simulation_mode", True, "ROBOT_SIMULATION_MODE")

# ── 设备唯一编号（15 位、前缀 90）──
# 优先取 config.yaml 的 device_no（协议 05 § configWrite：平台可远程下发，**一机一号**，
# 权威来源即该指令）；未下发过时按硬件指纹派生（generate_device_no）。
# 它同时是 MQTT 主题前缀（`/sys/{device_no}/…`）与 Client ID 组成段，故远程改值后要按新编号
# 重连 —— 落盘在 set_device_no，重连在 sbkit.commonIot.set_device_no（见 sbkit.cloud 的配置处理器）。
from ..commonIot.device_no import generate_device_no
DEVICE_NO = get_config("device_no", "", "ROBOT_DEVICE_NO") or generate_device_no()

DATA_DIR = get_config_path("dir_data", os.path.join(_PROJECT_ROOT, "data"), "ROBOT_DATA_DIR")
MAP_SAVE_DIR = get_config_path("dir_map", os.path.join(_PROJECT_ROOT, "maps"), "ROBOT_MAP_DIR")
LOG_DIR = get_config_path("dir_log", os.path.join(_PROJECT_ROOT, "logs"), "ROBOT_LOG_DIR")
ROS_LOG_DIR = os.path.join(LOG_DIR, "ros")

# ── 版本号（硬编码，编译为 .so 后不可篡改）──
# 只允许 semver 主体，不带任何 `-xxx` 后缀：平台 /check 与协议 09 的刷写确认都拿它
# 做版本比较，带后缀会被当成另一个版本（吃过亏：2.0.163-s1 比 2.0.163 高，
# 于是已是最新还被判「发现新版本」，且车机自己把目标版本判成降级而拒收）。
def _read_app_version() -> str:
    """Resolve the host application version from VERSION or an override."""
    value = os.environ.get("ROBOT_APP_VERSION", "").strip()
    if value:
        return value
    try:
        with open(os.path.join(_PROJECT_ROOT, "VERSION"), encoding="utf-8") as f:
            return f.readline().strip() or "0.0.0"
    except OSError:
        return "0.0.0"


APP_VERSION = _read_app_version()

# ── AI 服务 API Key（为空时从 config.yaml 读取，仍为空则 AI 功能降级）──
AI_API_KEY = ""

# ── MQTT 配置（协议 07 § 协议登记的配置键）──
# 域名与端口是**协议登记键**（示例值即生产地址），改环境只改这两行；
# 鉴权凭据由平台按台分配，预置在本地配置。
MQTT_HOST = get_config("platform_mqtt_host", "iot.subei88.com", "PLATFORM_MQTT_HOST")
MQTT_PORT = get_config_int("platform_mqtt_port", 1883, "PLATFORM_MQTT_PORT")
MQTT_USERNAME = get_config("platform_mqtt_user", "", "PLATFORM_MQTT_USER")
MQTT_PASSWORD = get_config("platform_mqtt_pass", "", "PLATFORM_MQTT_PASS")
MQTT_TOPIC_PREFIX = f"robot/{DEVICE_NO}"

# ── status 推送节拍（协议 07 § 协议登记的配置键）──
# 两个键都是**协议登记键**（示例值即协议值）：慢节拍 = 无建图 / 无任务 / 无导航 / 无升级；
# 快节拍 = 建图中 / 有任务 / 有导航 / 升级中任一成立（协议 06 § status）。
# 设备侧旧的 `report_interval_s` 与之冲突，按协议**已废弃**，不得再作节拍来源。
STATUS_INTERVAL_SLOW_S = get_config_int("platform_heartbeat_slow_sec", 10, "PLATFORM_HEARTBEAT_SLOW_SEC")
STATUS_INTERVAL_FAST_MS = get_config_int("platform_heartbeat_fast_ms", 1000, "PLATFORM_HEARTBEAT_FAST_MS")

# ── 平台 HTTP 域名（协议 10 § 端点与鉴权）──
# 设备调平台 HTTP 端点用的**唯一**域名：必须 `https://` 的 scheme + host、**不带路径**。
# 其下所有路径由协议固定（签到 / 日志上报 / OTA 四端点 / 地图存档直传），设备不拼路径
# （唯二例外是平台在报文里现给的 OTA 取包直链与地图 upload_url）。
# 留空 = 关闭全部 HTTP 能力（日志只入库不上报、签到不跑），不当故障处理。
PLATFORM_HTTP_HOST = str(
    get_config("platform_http_host", "", "ROBOT_PLATFORM_HTTP_HOST") or "").rstrip("/")

# ── 出厂密钥（协议 10 § 签到换令牌）──
# **平台当前不校验签名**：设备自报 device_no 即可签到换令牌，故本键通常留空。
# 它是为将来平台加固留的能力：设备凭密钥对「编号|Unix 秒|随机串」做 HMAC-SHA256 签名
# （`sign` 只是推导值）。**不随报文传输**，也不得写进日志。
#
# 填值位置（一机一密）：下面这一行 —— 随源码编译进 .so，出厂后不可篡改、不落配置文件；
# 这是协议允许的唯一「凭据写进源码」例外（一机一密 / 不轮换 / 真实值不入仓库，
# 见 .doc/MQTT协议/01-连接与主题.md § 安全「凭据落点」）。
# 留空则退回 env `ROBOT_PLATFORM_DEVICE_SECRET` / config.yaml 的 `platform_device_secret`
# （试验台换值不必重编译）。密钥为空时签到请求**连 `sign` 字段都不发**。
_BURNED_DEVICE_SECRET = ""
PLATFORM_DEVICE_SECRET = _BURNED_DEVICE_SECRET or get_config(
    "platform_device_secret", "", "ROBOT_PLATFORM_DEVICE_SECRET")

# ── 手动控制速度上限（m/s, rad/s）──
# 用途：App / WebSocket 手动指令的**硬性 sanity 上限**（robot_ops.validate_speed）。
# 与 MQTT 侧的平台策略上限（云端平台策略上限 max_linear_speed /
# max_angular_speed，默认 1.0、平台可调 0.05~2.0）是**两层不同语义**，不要互相引用：
#   - 本处 5.0 只拦"明显离谱"的报文字面值，防异常值直接下到底盘；
#   - 平台上限是云端下发策略，按台/按场景在 2.0 以内收紧。
MAX_LINEAR = 5.0
MAX_ANGULAR = 5.0

# ── 手动指令看门狗（协议 03 § move：基线 1000ms 未收到新的 move/stop 即自动停车）──
# 超时值属设备侧配置，平台不感知。**实际值取 config.yaml 的 manual_cmd_timeout_ms（本机 3000ms，
# 须大于 App 摇杆 2s 保活，见该键注释）**；此处 1000 只是键缺失时的兜底，正常运行不生效。
MANUAL_CMD_TIMEOUT_MS = get_config_int("manual_cmd_timeout_ms", 1000, "MANUAL_CMD_TIMEOUT_MS")

# ── 固件升级门槛（协议 09 / 07 § 协议登记的配置键）──
# 这三项是**现场固定门槛**，不在 configWrite 白名单内（远程改小门槛会把设备刷成砖）；
# 需要按机型差异化时改协议登记表并随协议版本发布。
FIRMWARE_MIN_BATTERY_PCT = get_config_int(
    "platform_firmware_min_battery_pct", 60, "PLATFORM_FIRMWARE_MIN_BATTERY_PCT")
FIRMWARE_MIN_FREE_MB = get_config_int(
    "platform_firmware_min_free_mb", 500, "PLATFORM_FIRMWARE_MIN_FREE_MB")
FIRMWARE_UPGRADE_TIMEOUT_S = get_config_int(
    "platform_firmware_upgrade_timeout_s", 1800, "PLATFORM_FIRMWARE_UPGRADE_TIMEOUT_S")
# 刷写脚本（设备侧实现钩子，协议 09 § apply）：入参 $1=固件包本地路径、$2=目标版本、
# $3=包体 sha256（平台声明，可空）；脚本负责「刷入 + 重启主控服务」，退出码 0 表示已受理刷写。
# 默认实现随包分发（deploy/ota/apply.sh），内部复用自带升级脚本 deploy/update.sh --local，
# 并自行用 systemd-run 脱离服务 cgroup（update.sh 会重启本服务）。
# 缺失 / 非 0 退出 → apply 落 failed（协议不规定刷写方式，由现场部署决定）。
# 注意：以 `bash <脚本>` 调用，不要求可执行位（包由 Windows 构建机打 tar，权限位不可靠）。
FIRMWARE_APPLY_SCRIPT = get_config(
    "firmware_apply_script", "/opt/robot-controller/deploy/ota/apply.sh", "FIRMWARE_APPLY_SCRIPT")

# ── 地图数据常量 ──
MapPointsFileName = "map_points.json"
MapAreasFileName = "map_areas.json"
MapBoundaryFileName = "map_boundary.json"


class MapPointType:
    """标注点类型"""
    CHARGING = 1
    SHELF = 2
    POI = 3
    DOCKING = 4
    CUSTOM = 5


class MapAreaType:
    """分区类型"""
    FORBIDDEN = "FORBIDDEN"
    WORKING = "WORKING"
    CHARGING = "CHARGING"
    PARKING = "PARKING"
    CUSTOM = "CUSTOM"


# ══════════════════════════════════════════════════════════════
#  机型热切换（协议 05 § configWrite 的 robot_type）
#
#  机型原先是「出厂选型」，现改为**可远程配置**（MQTT / App 下发）。切换不是改一个字符串：
#  本模块的机型派生常量、云端模块注册表、action 分派表、
#  以及 ROS 侧的点云主题全部由它派生，必须一起换，且不允许出现「半新半旧」——
#  型号选错的代价是点云链断、车动不了。
# ══════════════════════════════════════════════════════════════

# 机型派生量的重建回调（见 on_robot_type_change）。初始化时由各派生量自己登记：
#   sbkit.cloud 的模块注册表
#   sbkit.cloud 的 action 分派表
_ROBOT_TYPE_HOOKS: list = []


def on_robot_type_change(hook) -> None:
    """登记机型派生量的重建回调（初始化期调用，签名 `hook(robot_type)`）

    只有从 profile 派生的**结构量**需要登记重建；直接读本模块常量的消费端
    （参数页、推送外层字段等）不需要 —— 它们每次现读即是最新值。
    """
    _ROBOT_TYPE_HOOKS.append(hook)


def _model_summary(robot_type: str, model: dict) -> dict:
    """机型摘要（apply_robot_type 的返回值；也是平台侧读回的整体视图）"""
    if not model:
        return {"robot_type": "", "heads": 0, "modules": [], "params_prefix": "", "lidar_topic": ""}
    profile = model["profile"]
    return {
        "robot_type": robot_type,
        "heads": model["heads"],
        "modules": list(profile["modules"]),
        "params_prefix": profile["params_prefix"],
        "lidar_topic": profile["lidar_topic"],
    }


def apply_robot_type(robot_type: str) -> dict:
    """热切换机型 —— 解析 profile、刷新常量、重建派生量、写回 config.yaml 的机型行。

    Returns:
        新机型摘要 `{robot_type, heads, modules, params_prefix, lidar_topic}`

    机型不合法（profile 缺失 / 键拼错 / 引用了未实现的业务模块）抛异常，且**状态不变**：
    本模块常量、已登记的派生量、config.yaml 一起回滚到切换前。

    为什么写回 config.yaml：点云主题由启动脚本在**开机时**直接读它派生，
    不经后端；不写回则「下发机型 → 重启 → 点云主题又回到旧机型」，现场表现为建图收不到点云。
    只改 robot_type 那一行的值，行尾注释与文件其余内容原样保留。

    点云主题**不影响**本函数的成败：新主题对 ROS 侧两个消费端文件的落地（下一次建图 /
    下一次重定位即用新源）由调用方注入的 LidarApplyProtocol 实现负责（见 ../protocols.py），
    正在跑的建图 / 定位进程换源要重启主控，故调用方在响应里回 `restart_required`。
    """
    global ROBOT_TYPE, _MODEL, PARAMS_PREFIX, ENABLED_MODULES, MODEL_HEADS, MODEL_LIDAR_TOPIC, MODEL_DEFAULTS
    model = resolve_model(robot_type)   # 先解析：失败即抛，此时尚未改动任何状态
    if robot_type == ROBOT_TYPE:
        return _model_summary(robot_type, model)

    old = (ROBOT_TYPE, _MODEL, PARAMS_PREFIX, ENABLED_MODULES, MODEL_HEADS, MODEL_LIDAR_TOPIC, MODEL_DEFAULTS)
    old_profile, old_type = current_profile(), current_robot_type()
    _assign(robot_type, model)                        # 落本模块常量
    apply_profile(robot_type)                         # 落 sbkit.models 当前态
    try:
        for hook in _ROBOT_TYPE_HOOKS:
            hook(robot_type)
        _write_config_yaml_robot_type(robot_type)
    except Exception:
        ROBOT_TYPE, _MODEL, PARAMS_PREFIX, ENABLED_MODULES, MODEL_HEADS, MODEL_LIDAR_TOPIC, MODEL_DEFAULTS = old
        rollback_profile(old_profile, old_type)
        for hook in _ROBOT_TYPE_HOOKS:
            try:
                hook(old[0])
            except Exception as e:   # 尽力而为：旧机型此前一直可用，正常回不去才会走到这
                log("config", "ERROR", f"机型回滚失败（回到 {old[0]}）: {e}")
        raise
    log("config", "MODEL", f"机型已切换: {old[0]} → {robot_type}")
    return _model_summary(robot_type, model)


# config.yaml 的 `<key>:` 行：值允许双引号 / 单引号 / 裸值，行尾注释单独捕获保留
def _yaml_value_re(key: str):
    return re.compile(
        r'^(\s*%s\s*:)[ \t]*(?:"[^"]*"|\'[^\']*\'|[^#\s]*)([ \t]*(?:#.*)?)$' % re.escape(key),
        re.MULTILINE)


def _replace_config_yaml(new_text: str) -> None:
    """原子替换 config.yaml（同目录 .tmp → os.replace）"""
    tmp = _CONFIG_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(new_text)
    try:
        os.replace(tmp, _CONFIG_FILE)
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def write_config_key(key: str, value: str) -> None:
    """把 `<key>:` 行的值写回 config.yaml（只改值，行尾注释与其余内容原样保留）

    供「设备侧动态换发的值」落盘 —— 目前只有签到换来的访问令牌（协议 10 § 签到换令牌：
    拿到 token 写入本地配置 `platform_log_token`，进程重启不重签）。
    缺行时追加在文件末尾：这些键在随包分发的 config.yaml 里都有，
    只有从老版本升级上来的现场文件可能缺行，缺行不该让换令牌落空。

    注意 `get_config` 的 yaml 是按进程缓存一次的，写回**不会**刷新它 ——
    调用方需自行持有新值（见上层工程的平台签到实现）。
    """
    with open(_CONFIG_FILE, "r", encoding="utf-8") as f:
        text = f.read()
    new_text, count = _yaml_value_re(key).subn(
        lambda m: '%s "%s"%s' % (m.group(1), value, m.group(2)), text, count=1)
    if count == 0:
        sep = "" if text.endswith("\n") else "\n"
        new_text = '%s%s%s: "%s"\n' % (text, sep, key, value)
    _replace_config_yaml(new_text)


def _write_config_yaml_robot_type(robot_type: str) -> None:
    """把机型写回 config.yaml 的 robot_type 行（只改值，行尾注释与其余内容原样保留）"""
    with open(_CONFIG_FILE, "r", encoding="utf-8") as f:
        text = f.read()
    new_text, count = _yaml_value_re("robot_type").subn(
        lambda m: '%s "%s"%s' % (m.group(1), robot_type, m.group(2)), text, count=1)
    if count == 0:
        # 写不回去 = 重启后点云主题回到旧机型，正是最难查的那类故障，故整体失败（触发回滚）
        raise ValueError("%s 里没有 robot_type 行，机型无法写回" % _CONFIG_FILE)
    _replace_config_yaml(new_text)


# ══════════════════════════════════════════════════════════════
#  设备编号热切换（协议 05 § configWrite 的 device_no）
#
#  编号的事实来源是 config.yaml 的 `device_no:` 行（出厂为空，远程下发后写回），
#  与 robot_type 同类：不写回则「下发编号 → 重启 → 又回到硬件指纹编号」，
#  平台侧档案（sn）与设备对不上。故写路径 = 落盘 + 刷新本模块常量。
#
#  **不含 MQTT 重连** —— 换号后要清会话、按新前缀重订阅，属 MQTT 层职责，
#  由调用方在其后调 sbkit.commonIot.set_device_no（见 sbkit.cloud 的配置处理器）。
# ══════════════════════════════════════════════════════════════

def set_device_no(device_no: str) -> None:
    """写回设备编号 —— 落 config.yaml 的 `device_no:` 行并刷新本模块常量与主题前缀。

    缺行时追加（老版本升级上来的现场文件可能没有这一行，缺行不该让下发落空）。
    `get_config` 的 yaml 是按进程缓存一次的，写回**不会**刷新它 —— 故这里显式更新常量。
    """
    global DEVICE_NO, MQTT_TOPIC_PREFIX
    write_config_key("device_no", device_no)
    DEVICE_NO = device_no
    MQTT_TOPIC_PREFIX = f"robot/{device_no}"
