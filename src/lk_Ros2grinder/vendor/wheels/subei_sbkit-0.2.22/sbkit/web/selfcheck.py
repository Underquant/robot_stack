"""环境自检 — 一次性汇总「通讯链路 / 传感器与底盘 / ROS 服务 / 站点数据与系统资源」

设计约束:
  - 无副作用：不发 ROS 指令、不改机器人状态（地图列表缓存按 list_maps 既有逻辑按需重建）
  - 单项隔离：任一检查项抛异常只降级为该项 fail，绝不中断整体返回
  - 同步探测（/proc 扫描、磁盘、温度、日志 tail）由调用方用 asyncio.to_thread 卸载，
    不占用事件循环

报文口径为 **v2（分析级）**（协议 10 § 自检结果上报）：每项带 `code` / `metric` /
`observed_at` / `age_ms` / `impact` / `skip_reason`，整份带 `device` / `context` /
`summary.blocking` / `summary.signature` / `categories[].elapsed_ms`。
"""

import hashlib
import ipaddress
import json
import os
import platform
import re
import shutil
import socket
import threading
import time

import psutil

from ..commonIot import get_link_status
from ..ros import (
    APP_VERSION, DEVICE_ID, DEVICE_NO, LOG_DIR, MAP_SAVE_DIR, ROBOT_MODEL,
    ROBOT_TYPE, SIMULATION_MODE,
    build_status_data, list_maps, robot_msg, robot_state, ros_lifecycle,
)
from ..ros.config import LIDAR_CONFIG, LIDAR_DEFAULT_IP
from ..ros.state.robot_msg import TOPIC_ODOM_BASE, TOPIC_TF
from ..ros_pkg.robot_actions.robot_actions.paths import find_ws_livox
from ..common.runtime.process_probe import find_matching_processes
from ..common.runtime.logging import log_exception

PASS, WARN, FAIL, SKIP = "pass", "warn", "fail", "skip"

IMPACT_NONE, IMPACT_DEGRADED, IMPACT_BLOCKED = "none", "degraded", "blocked"

# 检查项集与码表版本（协议 10 § device.checker_version）：增删检查项 / 改判级阈值必须递增
CHECKER_VERSION = "2026.10.2"

_NET_CLASS = "/sys/class/net"

# 驱动 config 的落点：工作区候选序的唯一来源见 node_restart.find_ws_livox（app 侧唯一一份）
_LIDAR_CFG_REL = ("install", "livox_ros_driver2", "share", "livox_ros_driver2", "config")
# 雷达网段前缀：出厂网络按 /24 配（本机 host .50 与雷达 .135 同在 192.168.3.0/24）
_LIDAR_PREFIX = 24

# 话题「持续收发」判定窗口（robot_msg.refresh 的同一口径）
_TOPIC_STALE_S = 5.0
# 点云心跳的新鲜度上限：心跳周期 2s，超过 15s 视为中断
_HEARTBEAT_STALE_S = 15.0

# 机器人节点进程 → 判定用的命令行正则（与 start.sh 的 _ensure_user 模式一致）
_ROS_NODES = [
    ("node_loc", "定位程序", r"run_loc_online"),
    ("node_follower", "路径跟随", r"robot_path_follower|path_follower"),
    ("node_planner", "分段规划", r"bin/segment_planner"),
    ("srv_mapping", "建图服务", r"bin/mapping_server"),
    ("srv_loc", "定位服务", r"bin/loc_server"),
    ("srv_nav", "导航服务", r"bin/nav_server"),
    ("srv_region", "区域服务", r"bin/region_server"),
    ("node_human", "行人追踪", r"detector_node|tracker_node"),
]

_SENSOR_NODES = [
    ("livox", "激光雷达驱动", r"livox_ros_driver2|livox_lidar_publisher"),
    ("tilt", "雷达倾斜矫正", r"lidar_tilt_correction"),
    ("odom_off", "里程计偏移", r"odom_offset"),
]


def register_sensor_nodes(nodes) -> None:
    """追加机型专属的受检节点（`(key, 中文名, 匹配正则)` 三元组列表）。

    - 完全相同的条目重复注册：静默跳过（支持生命周期重入 / 测试多次启动）。
    - 同名 key 但名称或正则不同：抛错 —— 自检项重名会让结果互相覆盖，
      表面只显示一条、实际漏检另一条。
    """
    existing = {k: (n, p) for k, n, p in _SENSOR_NODES}
    for item in nodes or []:
        if len(item) != 3:
            raise ValueError(f"节点项必须是 (key, 名称, 正则) 三元组：{item!r}")
        key, name, pattern = item
        if key in existing:
            if existing[key] == (name, pattern):
                continue  # 幂等：完全相同的条目重复注册，跳过
            raise RuntimeError(f"自检节点重复注册（定义不一致）：{key}")
        existing[key] = (name, pattern)
        _SENSOR_NODES.append((key, name, pattern))


# 机型差异由调用方注入。未注入时，对应检查项自动省略或在自适应模式下运行。
_LIDAR_IFACE_PROVIDER = None
_TASK_ID_PROVIDER = None
_SELFCHECK_STATE_SINK = None
_CHASSIS_SERIAL_CONFIG = None


def _set_callback(name: str, value) -> None:
    if value is not None and not callable(value):
        raise TypeError(f"{name} must be callable or None")


def set_lidar_iface_provider(provider) -> None:
    """注入「雷达网口」参数读取器；返回空串或 ``auto`` 表示自动识别。"""
    _set_callback("lidar iface provider", provider)
    global _LIDAR_IFACE_PROVIDER
    _LIDAR_IFACE_PROVIDER = provider


def set_task_id_provider(provider) -> None:
    """注入当前任务号读取器；返回 ``None`` 表示当前无任务。"""
    _set_callback("task id provider", provider)
    global _TASK_ID_PROVIDER
    _TASK_ID_PROVIDER = provider


def set_selfcheck_state_sink(sink) -> None:
    """注入自检台账落盘函数，签名为 ``sink(categories, checker_version)``。"""
    _set_callback("selfcheck state sink", sink)
    global _SELFCHECK_STATE_SINK
    _SELFCHECK_STATE_SINK = sink


def set_chassis_serial_check(
    *,
    name: str,
    process_pattern: str,
    topic: str,
    process_label: str = "设备驱动",
) -> None:
    """启用底盘串口检查；进程正则和反馈话题由机型工程提供。"""
    values = {
        "name": str(name or "").strip(),
        "process_pattern": str(process_pattern or "").strip(),
        "topic": str(topic or "").strip(),
        "process_label": str(process_label or "").strip(),
    }
    if not all(values.values()):
        raise ValueError("chassis serial check values must not be blank")
    global _CHASSIS_SERIAL_CONFIG
    _CHASSIS_SERIAL_CONFIG = values


def clear_selfcheck_extensions() -> None:
    """清空所有机型注入，供测试隔离和嵌入式重建配置使用。"""
    global _LIDAR_IFACE_PROVIDER, _TASK_ID_PROVIDER
    global _SELFCHECK_STATE_SINK, _CHASSIS_SERIAL_CONFIG
    _LIDAR_IFACE_PROVIDER = None
    _TASK_ID_PROVIDER = None
    _SELFCHECK_STATE_SINK = None
    _CHASSIS_SERIAL_CONFIG = None


# 关键话题 → 中文名（取 robot_msg 的实时收发状态）
_KEY_TOPICS = [
    ("odom_base", TOPIC_ODOM_BASE, "底盘里程计"),
    ("tf", TOPIC_TF, "车体位置姿态"),
]

# 关键进程停掉的后果：定位 / 跟随 / 规划 / 导航停 → 不能作业；
# 建图 / 区域 / 行人追踪停 → 功能缺失但仍可作业
_NODE_IMPACT = {
    "node_loc": IMPACT_BLOCKED,
    "node_follower": IMPACT_BLOCKED,
    "node_planner": IMPACT_BLOCKED,
    "srv_loc": IMPACT_BLOCKED,
    "srv_nav": IMPACT_BLOCKED,
    "srv_mapping": IMPACT_DEGRADED,
    "srv_region": IMPACT_DEGRADED,
    "node_human": IMPACT_DEGRADED,
    "livox": IMPACT_BLOCKED,
    "tilt": IMPACT_BLOCKED,
    "odom_off": IMPACT_DEGRADED,
    "chassis_serial": IMPACT_DEGRADED,
}

# 本次自检的开始时刻：`_item()` 据此算 `age_ms`（各检查函数都不接参，故用模块级）
_run_started = 0.0


# ════════════════ 基础工具 ════════════════

def _fmt_dt(ts: float = None) -> str:
    """设备端点时刻口径 = `yyyy-MM-dd HH:mm:ss`（协议 10 § 待确认事项 L9）"""
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ts if ts is not None else time.time()))


def _metric(value, unit, warn_at=None, fail_at=None, direction="high"):
    """可量化指标（协议 10 § items[].metric）：阈值随报文上报，平台不重算"""
    m = {"value": value, "unit": unit, "direction": direction}
    if warn_at is not None:
        m["warn_at"] = warn_at
    if fail_at is not None:
        m["fail_at"] = fail_at
    return m


def _to_float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _item(key, name, status, value, detail="", hint="",
          code="", metric=None, impact=IMPACT_NONE, skip_reason="",
          observed_at=None, age_ms=None, since="", evidence=None, related=None):
    """单条检查项（协议 10 § items[]）

    v2 必填：`observed_at` / `impact`，以及 `warn` / `fail` 项的 `code`、
    `skip` 项的 `skip_reason`。`code` 只对 `warn` / `fail` 生效（其余状态恒空串，
    见 00 § 自检项码）；`metric` / `evidence` / `related` 可选，无值时不写键。
    """
    now = time.time()
    level = WARN if status == WARN else (FAIL if status == FAIL else None)
    item = {
        "key": key,
        "name": name,
        "status": status,
        "code": code if level else "",
        "observed_at": observed_at if observed_at is not None else _fmt_dt(now),
        "age_ms": int(age_ms if age_ms is not None else max(0.0, now - _run_started) * 1000),
        "impact": impact,
        "skip_reason": skip_reason if status == SKIP else "",
        "value": value,
        "detail": detail,
        "hint": hint,
    }
    if metric:
        item["metric"] = metric
    if evidence:
        item["evidence"] = evidence
    if since:
        item["since"] = since
    if related:
        item["related"] = related
    return item


def _fmt_uptime(seconds) -> str:
    try:
        s = int(seconds or 0)
    except (TypeError, ValueError):
        return "-"
    d, s = divmod(s, 86400)
    h, s = divmod(s, 3600)
    m, _ = divmod(s, 60)
    if d:
        return f"{d}天{h}小时{m}分"
    if h:
        return f"{h}小时{m}分"
    return f"{m}分"


def _tail(path: str, size: int = 4096) -> str:
    """读取文件末尾若干字节（解码失败用 replace，不抛异常）"""
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        length = f.tell()
        f.seek(max(0, length - size))
        return f.read().decode("utf-8", "replace")


def _newest_valid(*paths):
    """返回存在且 mtime 最新的路径及其 mtime；都不存在返回 (None, -1)"""
    best, best_m = None, -1.0
    for p in paths:
        try:
            m = os.path.getmtime(p)
        except OSError:
            continue
        if m > best_m:
            best, best_m = p, m
    return best, best_m


def _ipv4_of(iface: str) -> str:
    for a in psutil.net_if_addrs().get(iface, []) or []:
        if a.family == socket.AF_INET:
            return a.address
    return ""


# ════════════════ 通讯链路 ════════════════

def _check_backend(ctx):
    port = os.environ.get("ROBOT_SERVER_PORT", "8000")
    uptime = (ctx["status"].get("uptime") or {}).get("total", 0)
    return _item("backend", "后端服务", PASS, "运行中",
                 f"服务端口 {port} · 已连续运行 {_fmt_uptime(uptime)}"
                 f" · 设备 {DEVICE_ID}",
                 metric=_metric(int(uptime or 0), "s"))


def _check_lan(ctx):
    stats = psutil.net_if_stats()
    addrs = psutil.net_if_addrs()
    active = []
    for name, s in stats.items():
        if name == "lo" or not s.isup:
            continue
        ip = _ipv4_of(name)
        if ip:
            active.append(f"{name} {ip}")
    if active:
        return _item("lan", "局域网接口", PASS, f"{len(active)} 个在线", "，".join(sorted(active)),
                     metric=_metric(len(active), "个"))
    return _item("lan", "局域网接口", FAIL, "没有可用网络",
                 "所有网口都没有连接，或者还没有配置 IP 地址",
                 "网线可能没插好或交换机断电，插好后点右上角刷新重新自检",
                 code="NET_WEAK", impact=IMPACT_BLOCKED,
                 metric=_metric(0, "个"))


def _lidar_ref_ip() -> str:
    """雷达网段的参照地址：优先「驱动要绑定的本机 IP」，其次 config.yaml 的雷达 IP。

    驱动能否起来只看本机有没有雷达网段的地址 —— host_ip 不落在任何网口上时，
    Livox SDK 绑定失败（Init lds lidar fail），而进程还活着，只看进程会误判成正常。
    """
    ws = find_ws_livox()
    if not ws:
        return LIDAR_DEFAULT_IP
    path = os.path.join(ws, *_LIDAR_CFG_REL, LIDAR_CONFIG)
    try:
        with open(path, "r", encoding="utf-8") as f:
            cfg = json.load(f)
    except (OSError, ValueError):
        return LIDAR_DEFAULT_IP
    host = str((cfg.get("host_net_info") or {}).get("host_ip") or "").strip()
    return host or LIDAR_DEFAULT_IP


def _ifaces_in_subnet(ip: str) -> list:
    """持有与 ip 同网段 IPv4 的网口名（读不到网卡信息返回空表）"""
    try:
        net = ipaddress.ip_network(f"{ip}/{_LIDAR_PREFIX}", strict=False)
    except ValueError:
        return []
    out = []
    for name, addrs in (psutil.net_if_addrs() or {}).items():
        if name == "lo":
            continue
        for a in addrs or []:
            if a.family != socket.AF_INET:
                continue
            try:
                if ipaddress.ip_address(a.address) in net:
                    out.append(name)
                    break
            except ValueError:
                continue
    return out


def _wired_ifaces() -> list:
    """物理有线网口名（/sys 里 type=1 且没有 wireless 子目录）"""
    try:
        names = os.listdir(_NET_CLASS)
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


def _lidar_net_state(iface: str, s, ref_ip: str = ""):
    ip = _ipv4_of(iface)
    speed = f" · {s.speed}Mb/s" if s.speed else ""
    want = f"（雷达网段 {ref_ip}）" if ref_ip else ""
    metric = _metric(s.speed or 0, "Mbps")
    if s.isup and ip:
        return _item("lidar_net", "雷达网络", PASS, "已连接", f"{iface} {ip}{speed}",
                     metric=metric)
    if s.isup:
        return _item("lidar_net", "雷达网络", WARN, "没有 IP 地址",
                     f"{iface} 已启用，但没有分配到 IP 地址{want}",
                     "网卡地址可能没配置好，请联系我们检查",
                     code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED, metric=metric)
    return _item("lidar_net", "雷达网络", FAIL, "网线未连接",
                 f"{iface} 网口收不到信号，看起来是网线没插好{want}",
                 "把雷达网线插紧后点右上角刷新重新自检即可",
                 code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED, metric=metric)


def _lidar_pinned_iface() -> str:
    """参数页「雷达网口」的值；空 / ``auto`` = 自动识别。"""
    provider = _LIDAR_IFACE_PROVIDER
    if provider is None:
        return ""
    try:
        value = str(provider() or "").strip()
    except Exception as exc:
        log_exception("selfcheck", exc, "lidar iface provider")
        return ""
    return "" if value in ("", "auto") else value


def _check_lidar_net(ctx):
    """雷达网络 — 按「本机有没有雷达网段的地址」判定，不写死网卡名。

    车机机型不同、雷达挂的网口不同（本车队两种都有：eth1 / 只有 eth0），写死网卡名
    会对好车误报 fail。参数页「雷达网口」可把网口钉死（现场已确认网口名时），
    留「自动识别」则按雷达网段反查。
    """
    stats = psutil.net_if_stats()
    pinned = _lidar_pinned_iface()
    if pinned:
        s = stats.get(pinned)
        if s is None:
            return _item("lidar_net", "雷达网络", FAIL, f"没有 {pinned} 网口",
                         f"车机上找不到名为 {pinned} 的网卡",
                         "网卡名称可能和配置不一致，请联系我们确认",
                         code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED)
        return _lidar_net_state(pinned, s)

    ref_ip = _lidar_ref_ip()
    if not ref_ip:
        return _item("lidar_net", "雷达网络", SKIP, "无法判定",
                     "读不到雷达网口配置，无法确认雷达挂在哪个网口",
                     "请先在雷达参数里填好雷达 IP 地址，再重新自检",
                     skip_reason="unsupported")

    for iface in _ifaces_in_subnet(ref_ip):
        s = stats.get(iface)
        if s is not None and s.isup:
            return _lidar_net_state(iface, s, ref_ip)

    # 网段内没有地址：优先报「接着线但没配地址」的网口，比笼统说"没插网线"有用
    empty = [n for n in _wired_ifaces()
             if stats.get(n) is not None and stats[n].isup and not _ipv4_of(n)]
    if empty:
        return _item("lidar_net", "雷达网络", FAIL, f"{empty[0]} 没有 IP 地址",
                     f"{empty[0]} 已连通，但没有雷达网段 {ref_ip} 的地址",
                     "雷达网口的地址没配好，请联系我们检查网络配置",
                     code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED)
    return _item("lidar_net", "雷达网络", FAIL, "网线未连接",
                 f"没有网口配有雷达网段 {ref_ip} 的地址",
                 "把雷达网线插紧后点右上角刷新重新自检即可",
                 code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED)


def _check_mqtt(ctx):
    """云端 MQTT 链路 — 只报连接状态/订阅数，不对外展示 broker 地址（host:port）"""
    link = get_link_status() or {}
    offline_s = link.get("offline_seconds") or 0
    if link.get("connected"):
        subs = len(link.get("subscriptions") or [])
        return _item("mqtt", "云端 MQTT 链路", PASS, "已连接",
                     f"订阅 {subs} 个主题",
                     metric=_metric(0, "s"))
    detail_parts = []
    if offline_s:
        detail_parts.append(f"已离线 {int(offline_s)}s")
    if link.get("fail_count"):
        detail_parts.append(f"失败 {link['fail_count']} 次")
    if link.get("last_error"):
        detail_parts.append(str(link["last_error"]))
    return _item("mqtt", "云端 MQTT 链路", FAIL, "未连接", " · ".join(detail_parts),
                 "机器人暂时连不上云端，可能是 4G 信号弱或网络不通，"
                 "一般不影响现场作业，联网后会自动重连",
                 code="MQTT_OFFLINE", impact=IMPACT_DEGRADED,
                 metric=_metric(int(offline_s), "s"))


def _check_clients(ctx):
    """上位机连接 — 信息项：数量只进 value / metric，不产生 warn / fail（协议 12 § 检查项台账）"""
    n = ctx["status"].get("client_count", 0) or 0
    detail = "App / 网页端在线数" if n else "当前没有 App 或网页端在线（不影响车机运行）"
    return _item("clients", "上位机连接", PASS, f"{n} 个", detail,
                 metric=_metric(int(n), "个"))


def _check_chassis_serial(ctx):
    """底盘串口 — 设备驱动与反馈话题是否同时正常。

    进程匹配和反馈话题来自 ``set_chassis_serial_check``。只看进程会把
    「进程活着但串口没通」误判为正常，因此两路证据都必须存在。
    """
    cfg = _CHASSIS_SERIAL_CONFIG
    if cfg is None:
        raise RuntimeError("chassis serial check is not configured")
    if ctx["sim"]:
        return _item("chassis_serial_comm", cfg["name"], SKIP, "模拟模式",
                     "当前为模拟模式，未连接真实硬件", skip_reason="simulation")
    hits = find_matching_processes(cfg["process_pattern"])
    if hits is None:
        return _item("chassis_serial_comm", cfg["name"], SKIP, "无法探测",
                     "当前环境不支持进程检查", skip_reason="unsupported")
    if not hits:
        return _item("chassis_serial_comm", cfg["name"], FAIL, "未运行",
                     f"{cfg['process_label']}没有在运行，设备通讯已中断",
                     "重启后端服务后一般可以恢复；若反复出现请联系我们",
                     code="NODE_INIT_FAILED", impact=IMPACT_BLOCKED)
    entry = robot_msg.get_topic(cfg["topic"]) or {}
    rx, tx = entry.get("rx_count", 0), entry.get("tx_count", 0)
    last_rx = _to_float(entry.get("last_rx")) or 0.0
    age = max(0.0, time.time() - last_rx) if last_rx else None
    observed_at = _fmt_dt(last_rx) if last_rx else ""
    metric = _metric(round(age, 1), "s",
                     warn_at=_TOPIC_STALE_S, fail_at=_TOPIC_STALE_S * 4) if age is not None else None
    age_ms = int(age * 1000) if age is not None else None
    if entry.get("responsive"):
        return _item("chassis_serial_comm", cfg["name"], PASS, "正常",
                     f"设备反馈在回传 · 收 {rx} / 发 {tx}",
                     observed_at=observed_at, age_ms=age_ms, metric=metric)
    return _item("chassis_serial_comm", cfg["name"], WARN, "没有数据",
                 f"{cfg['process_label']}在运行，但收不到反馈，串口通讯可能没通",
                 "检查设备串口线是否插紧、串口设备是否正确，再重新自检",
                 code="DATA_STALE", impact=IMPACT_DEGRADED,
                 observed_at=observed_at, age_ms=age_ms, metric=metric)


def _check_comm(ctx):
    items = [
        _check_backend(ctx),
        _check_lan(ctx),
        _check_lidar_net(ctx),
        _check_mqtt(ctx),
        _check_clients(ctx),
    ]
    if _CHASSIS_SERIAL_CONFIG is not None:
        items.append(_check_chassis_serial(ctx))
    return items


# ════════════════ ROS 服务 ════════════════

def _check_ros_runtime(ctx):
    try:
        healthy = bool(ros_lifecycle.is_ros_healthy())
    except Exception as e:
        return _item("ros_runtime", "车机通讯", FAIL, "通讯异常",
                     f"读取车机状态时出错：{type(e).__name__}: {e}",
                     "车机内部通讯出现异常，建议重启后端服务后再自检",
                     code="ROS_CRASH", impact=IMPACT_BLOCKED)
    reason = ctx["status"].get("robot_status_reason", "")
    rmw = os.environ.get("RMW_IMPLEMENTATION", "默认")
    transports = os.environ.get("FASTDDS_BUILTIN_TRANSPORTS", "")
    detail = f"通讯中间件 {rmw}" + (f" · {transports}" if transports else "")
    if healthy:
        return _item("ros_runtime", "车机通讯", PASS, "正常", detail)
    return _item("ros_runtime", "车机通讯", FAIL, "通讯异常",
                 f"{reason or '尚未初始化'} · {detail}",
                 "车机内部通讯还没就绪，建议重启后端服务后再自检",
                 code="ROS_CRASH", impact=IMPACT_BLOCKED)


def _check_process(key, name, pattern, ctx):
    impact = _NODE_IMPACT.get(key, IMPACT_NONE)
    if ctx["sim"]:
        return _item(key, name, SKIP, "模拟模式", "当前为模拟模式，未连接真实硬件",
                     skip_reason="simulation")
    hits = find_matching_processes(pattern)
    if hits is None:
        return _item(key, name, SKIP, "无法探测", "当前环境不支持进程检查",
                     skip_reason="unsupported")
    if hits:
        return _item(key, name, PASS, "运行中", f"进程号 {hits[0][0]}")
    return _item(key, name, FAIL, "未运行", "车机上没有找到这个程序的进程",
                 "重启后端服务后一般可以恢复；若反复出现请联系我们",
                 code="NODE_INIT_FAILED", impact=impact)


def _check_ros(ctx):
    items = [_check_ros_runtime(ctx)]
    mapping = bool(getattr(robot_state, "is_mapping", False))
    ctx["mapping"] = mapping
    procs = {}
    for key, name, pattern in _ROS_NODES:
        # 建图期间定位进程会让位关闭，属正常状态
        if key == "node_loc" and mapping and not ctx["sim"]:
            item = _item(key, name, SKIP, "建图中",
                         "建图期间定位程序会暂时关闭，这是正常现象",
                         skip_reason="unsupported")
        else:
            item = _check_process(key, name, pattern, ctx)
        procs[key] = item
        items.append(item)
    # 定位进程的判定结果留给「雷达与底盘」用：/tf、/odom_base 都是它的下游
    ctx["proc_items"] = procs
    return items


# ════════════════ 传感器与底盘 ════════════════

def _log_evidence(path: str, size: int = 4096, excerpt: int = 512):
    """日志 tail → `items[].evidence`（协议 10：只内联文本，禁止二进制 / base64）"""
    try:
        total = os.path.getsize(path)
        text = _tail(path, size)
    except OSError:
        return None
    if not text:
        return None
    return [{"kind": "log_tail",
             "ref": f"{os.path.basename(path)}@{max(0, total - size)}",
             "excerpt": text[-excerpt:]}]


def _check_cloud_flow(ctx):
    """点云数据流：由雷达倾斜矫正节点的 2s 心跳日志（IMU N 帧 | 点云 M 帧）判定

    心跳里的帧数是**累计值**（C++ 侧 pc_count_ 只增不减），所以「最后值非 0」并不代表
    数据还在流 —— 雷达断流后心跳照打，只是计数冻结。必须比对相邻心跳是否在增长，
    否则会把「雷达已断、点云 0 帧」误报成正常。
    """
    if ctx["sim"]:
        return _item("lidar_flow", "点云数据流", SKIP, "模拟模式",
                     "当前为模拟模式，未连接真实雷达", skip_reason="simulation")
    log_path, mtime = _newest_valid(
        os.path.join(LOG_DIR, "ros", "lidar_tilt_correction.log"),
        os.path.join(LOG_DIR, "lidar_tilt_correction.log"),
    )
    if not log_path:
        return _item("lidar_flow", "点云数据流", WARN, "没有日志",
                     "没有找到雷达数据日志，可能是雷达程序没启动",
                     "重启后端服务后重新自检；若仍没有请联系我们",
                     code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED)
    age = max(0.0, time.time() - mtime)
    observed_at = _fmt_dt(mtime)
    age_ms = int(age * 1000)
    age_metric = _metric(round(age, 1), "s",
                         warn_at=_HEARTBEAT_STALE_S, fail_at=_HEARTBEAT_STALE_S * 4)
    tail = _tail(log_path)
    frames = re.findall(r"点云\s*(\d+)\s*帧", tail)
    last = frames[-1] if frames else None
    if last is None:
        return _item("lidar_flow", "点云数据流", WARN, "没有心跳",
                     f"日志 {int(age)} 秒前更新过，但没有点云帧计数",
                     "雷达数据可能不完整，建议重启后端服务后重新自检",
                     code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED,
                     observed_at=observed_at, age_ms=age_ms, metric=age_metric)
    if last == "0":
        return _item("lidar_flow", "点云数据流", FAIL, "没有点云",
                     f"最近一次心跳显示点云 0 帧（{int(age)} 秒前）",
                     "雷达没有回传数据，请检查雷达电源和网线是否接好，再重新自检",
                     code="LIDAR_NO_DATA", impact=IMPACT_BLOCKED,
                     observed_at=observed_at, age_ms=age_ms,
                     metric=_metric(0, "帧"), evidence=_log_evidence(log_path))
    if age > _HEARTBEAT_STALE_S:
        return _item("lidar_flow", "点云数据流", WARN, "心跳停止",
                     f"最近一次心跳在 {int(age)} 秒前，当时点云 {last} 帧",
                     "雷达数据中断了，建议重启后端服务后重新自检",
                     code="DATA_STALE", impact=IMPACT_BLOCKED,
                     observed_at=observed_at, age_ms=age_ms, metric=age_metric,
                     evidence=_log_evidence(log_path))
    # 计数冻结 = 心跳还在，但没有新点云进来（累计帧数连续多次不变）
    stalled = 0
    for v in reversed(frames):
        if v != last:
            break
        stalled += 1
    frames_metric = _metric(int(last), "帧")
    if stalled >= 2:
        return _item("lidar_flow", "点云数据流", FAIL, "没有点云",
                     f"连续 {stalled} 次心跳（至少 {max((stalled - 1) * 2, 2)} 秒）点云帧数都停在 "
                     f"{last} 帧，雷达没有新数据进来（{int(age)} 秒前仍在刷新心跳）",
                     "雷达没有回传数据，请检查雷达电源和网线是否接好，再重新自检",
                     code="DATA_STALE", impact=IMPACT_BLOCKED,
                     observed_at=observed_at, age_ms=age_ms, metric=frames_metric,
                     evidence=_log_evidence(log_path))
    return _item("lidar_flow", "点云数据流", PASS, "正常",
                 f"累计点云 {last} 帧 · 日志 {int(age)} 秒前更新",
                 observed_at=observed_at, age_ms=age_ms, metric=frames_metric)


def _check_topic(key, topic, name, ctx):
    if ctx["sim"]:
        return _item(key, name, SKIP, "模拟模式", "当前为模拟模式，未连接真实硬件",
                     skip_reason="simulation")
    entry = robot_msg.get_topic(topic)
    if not entry:
        return _item(key, name, WARN, "未登记", f"车机状态表里没有 {topic} 这一项",
                     code="TOPIC_STALL", impact=IMPACT_DEGRADED)
    rx, tx = entry.get("rx_count", 0), entry.get("tx_count", 0)
    sub_type = entry.get("sub_type") or "-"
    last_rx = _to_float(entry.get("last_rx")) or 0.0
    age = max(0.0, time.time() - last_rx) if last_rx else None
    observed_at = _fmt_dt(last_rx) if last_rx else ""
    age_ms = int(age * 1000) if age is not None else None
    metric = _metric(round(age, 1), "s",
                     warn_at=_TOPIC_STALE_S, fail_at=_TOPIC_STALE_S * 4) if age is not None else None
    if entry.get("responsive"):
        return _item(key, name, PASS, "正常", f"{topic} · 收 {rx} / 发 {tx}",
                     observed_at=observed_at, age_ms=age_ms, metric=metric)
    if rx or tx:
        return _item(key, name, WARN, "已中断",
                     f"{topic} · 收 {rx} / 发 {tx}，已超过 5 秒没有新数据",
                     "数据刚刚中断，稍等几秒后点右上角刷新重试",
                     code="TOPIC_STALL", impact=IMPACT_DEGRADED,
                     observed_at=observed_at, age_ms=age_ms, metric=metric)
    return _item(key, name, FAIL, "没有数据", f"{topic}（{sub_type}）",
                 "一直没有收到这项数据，可能是上游程序没启动，"
                 "建议重启后端服务后重新自检",
                 code="TOPIC_STALL", impact=IMPACT_BLOCKED, metric=metric)


def _check_chassis(ctx):
    bms = ((ctx["status"].get("chassis_fb") or {}).get("bms_fb") or {})
    soc, volt = bms.get("soc"), bms.get("voltage")
    if soc or volt:
        return _item("chassis_fb", "底盘反馈", PASS, f"电量 {soc}%",
                     f"电压 {volt}V · 电流 {bms.get('current')}A",
                     metric=_metric(_to_float(soc), "%", warn_at=20, fail_at=10,
                                    direction="low"))
    return _item("chassis_fb", "底盘反馈", WARN, "没有数据",
                 "没有收到电池数据，可能是底盘通讯线松动",
                 "检查底盘通讯线是否插紧，然后重新自检",
                 code="DATA_STALE", impact=IMPACT_DEGRADED)


def _check_vfd(ctx):
    vfd = ctx["status"].get("vfd") or {}
    rpm, volt = vfd.get("disc_rpm"), vfd.get("bus_voltage_v")
    if rpm or volt:
        return _item("vfd", "磨盘变频反馈", PASS, f"{rpm} 转/分", f"母线电压 {volt}V",
                     metric=_metric(_to_float(rpm), "rpm"))
    return _item("vfd", "磨盘变频反馈", WARN, "没有数据",
                 "没有收到磨盘电机的数据，可能是上装通讯异常",
                 "检查上装通讯线是否接好，然后重新自检",
                 code="DATA_STALE", impact=IMPACT_DEGRADED)


def _check_ndt(ctx):
    # 建图中定位程序主动让位（见 _check_ros），置信度必然缺失，不计告警
    if ctx.get("mapping"):
        return _item("ndt", "定位置信度", SKIP, "建图中",
                     "建图期间定位程序让位关闭，不会产生定位置信度",
                     "结束建图并重新定位后再自检", skip_reason="unsupported")
    conf = ctx["status"].get("ndt_confidence") or {}
    percent = conf.get("confidence_percent")
    if percent is None:
        return _item("ndt", "定位置信度", WARN, "没有数据", "还没有收到定位可信度数据",
                     "机器人可能刚启动，稍等片刻后点右上角刷新重试",
                     code="DATA_STALE", impact=IMPACT_DEGRADED)
    metric = _metric(_to_float(percent), "%", warn_at=60, fail_at=90, direction="low")
    if conf.get("start_navigation_allowed"):
        return _item("ndt", "定位置信度", PASS, f"{percent}%",
                     f"匹配分 {conf.get('raw_score')} · 已达到启动导航的要求",
                     metric=metric)
    return _item("ndt", "定位置信度", WARN, f"{percent}%",
                 f"匹配分 {conf.get('raw_score')} · 还没有达到启动导航的要求",
                 "当前定位不够准，建议重新标定原点或执行一次重定位",
                 code="LOC_UNSTABLE", impact=IMPACT_DEGRADED, metric=metric)


def _not_localized(ctx):
    """定位程序在跑，但还没定位成功（NDT 原始分为 0：lightning 还没拿到初始位姿）"""
    conf = ctx["status"].get("ndt_confidence") or {}
    raw = _to_float(conf.get("raw_score"))
    return raw is not None and raw <= 0.0


def _downstream_cause(ctx, cloud, key, procs):
    """关键话题没有数据时找上游根因，返回 (detail, hint)；上游正常返回 None（仍按异常报）。

    /tf 由定位程序（run_loc_online）发布，/odom_base 由里程计偏移（odom_offset）读 /tf
    后发布：定位没就绪时这两项「没有数据」是必然结果，根因已在「定位程序 / 点云数据流 /
    里程计偏移 / 定位置信度」各自报过。这里降级为告警并指向根因，避免同一次故障在
    页面上变成多条异常。
    """
    loc = (ctx.get("proc_items") or {}).get("node_loc")
    if loc and loc["status"] == FAIL:
        return ("定位程序（run_loc_online）没有在运行，这条数据没有发布方",
                "先按「定位程序」一项处理：重启后端服务后重新自检")
    if loc and loc["status"] == SKIP and ctx.get("mapping"):
        return ("建图期间定位程序会让位关闭，这条数据暂时没有发布方",
                "结束建图并重新定位后再自检")
    if cloud["status"] in (WARN, FAIL):
        if key == "tf":
            return ("雷达没有点云，定位程序暂时不发布 /tf（车体位置姿态）",
                    "先按「点云数据流」的提示恢复雷达数据，再重新自检")
        return ("雷达没有点云，定位程序不发布 /tf，里程计偏移也算不出 /odom_base",
                "先按「点云数据流」的提示恢复雷达数据，再重新自检")
    if _not_localized(ctx):
        if key == "tf":
            return ("还没有定位成功（定位置信度 0），定位程序暂不发布 /tf（车体位置姿态）",
                    "到自动作业页重新定位 / 标定原点后再自检")
        return ("还没有定位成功（定位置信度 0），没有 /tf，里程计偏移算不出 /odom_base",
                "到自动作业页重新定位 / 标定原点后再自检")
    if key == "odom_base":
        odom_off = (procs or {}).get("odom_off")
        if odom_off and odom_off["status"] == FAIL:
            return ("里程计偏移（odom_offset）没有在运行，算不出 /odom_base",
                    "先按「里程计偏移」一项处理：重启后端服务后重新自检")
    return None


def _check_sensor(ctx):
    items = []
    procs = {}
    for key, name, pattern in _SENSOR_NODES:
        item = _check_process(key, name, pattern, ctx)
        procs[key] = item
        items.append(item)
    cloud = _check_cloud_flow(ctx)
    items.append(cloud)
    for key, topic, name in _KEY_TOPICS:
        item = _check_topic(key, topic, name, ctx)
        # /tf、/odom_base 缺数据时先找上游根因：定位未就绪是连锁现象，不是本项自身故障
        if item["status"] == FAIL:
            cause = _downstream_cause(ctx, cloud, key, procs)
            if cause:
                detail, hint = cause
                item = _item(key, name, WARN, "暂无数据", detail, hint,
                             code="TOPIC_STALL", impact=IMPACT_DEGRADED,
                             observed_at=item.get("observed_at"),
                             age_ms=item.get("age_ms"),
                             metric=item.get("metric"))
        items.append(item)
    items.append(_check_chassis(ctx))
    items.append(_check_vfd(ctx))
    items.append(_check_ndt(ctx))
    return items


# ════════════════ 站点数据与系统资源 ════════════════

def _check_maps(ctx):
    maps = list_maps() or {}
    count = maps.get("count", 0) or 0
    root = robot_state.map_save_path or MAP_SAVE_DIR
    if count:
        return _item("maps", "地图数据", PASS, f"{count} 张", f"存放位置 {root}",
                     metric=_metric(int(count), "张"))
    return _item("maps", "地图数据", WARN, "还没有地图", f"存放位置 {root}",
                 "需要先建图并保存，之后才能开始作业",
                 code="MAP_MISSING", impact=IMPACT_BLOCKED,
                 metric=_metric(0, "张"))


def _check_selected_map(ctx):
    name = robot_state.selected_map
    if name:
        return _item("selected_map", "当前地图", PASS, name,
                     robot_state.selected_map_display_name or name)
    return _item("selected_map", "当前地图", WARN, "还没选择", "当前没有选中任何作业地图",
                 "请到地图页选择一张地图",
                 code="MAP_MISSING", impact=IMPACT_BLOCKED)


def _check_origin(ctx):
    if getattr(robot_state, "origin_required", False):
        return _item("origin", "原点标定", WARN, "待标定", "当前地图还没有标定原点",
                     "请到自动作业页标定原点，标定后才能正常启动作业",
                     code="ORIGIN_MISSING", impact=IMPACT_DEGRADED)
    return _item("origin", "原点标定", PASS, "已标定", "原点已就绪")


def _check_region(ctx):
    poly = robot_state.region_polygon or []
    if len(poly) >= 3:
        return _item("region", "作业区域", PASS, f"{len(poly)} 个顶点", "已框选作业区域",
                     metric=_metric(len(poly), "个"))
    return _item("region", "作业区域", WARN, "还没框选", "当前还没有框选作业区域",
                 "请到自动作业页框选需要作业的区域",
                 code="AREA_MISSING", impact=IMPACT_BLOCKED,
                 metric=_metric(len(poly), "个"))


def _check_path(ctx):
    pts = robot_state.full_path_pts or []
    if pts:
        return _item("path", "路径方案", PASS, f"{len(pts)} 个点",
                     f"当前方案 {robot_state.path_variant}",
                     metric=_metric(len(pts), "个"))
    return _item("path", "路径方案", WARN, "还没生成", "当前还没有生成作业路径",
                 "框选作业区域后生成路径方案即可",
                 code="PATH_MISSING", impact=IMPACT_DEGRADED,
                 metric=_metric(0, "个"))


def _check_disk(ctx):
    target = MAP_SAVE_DIR if os.path.isdir(MAP_SAVE_DIR) else "/"
    usage = shutil.disk_usage(target)
    percent = round(usage.used / usage.total * 100)
    free_gb = round(usage.free / (1024 ** 3), 1)
    detail = f"{target} · 剩余 {free_gb}GB"
    metric = _metric(percent, "%", warn_at=85, fail_at=93)
    if percent >= 93:
        return _item("disk", "磁盘空间", FAIL, f"已用 {percent}%", detail,
                     "磁盘快满了，建议清理旧日志和不再使用的地图，否则可能保存失败",
                     code="DISK_HIGH", impact=IMPACT_BLOCKED, metric=metric)
    if percent >= 85:
        return _item("disk", "磁盘空间", WARN, f"已用 {percent}%", detail,
                     "磁盘空间偏紧，建议抽空清理旧日志",
                     code="DISK_HIGH", impact=IMPACT_DEGRADED, metric=metric)
    return _item("disk", "磁盘空间", PASS, f"已用 {percent}%", detail, metric=metric)


def _check_memory(ctx):
    percent = round(psutil.virtual_memory().percent)
    metric = _metric(percent, "%", warn_at=85, fail_at=95)
    if percent >= 95:
        return _item("memory", "内存占用", FAIL, f"已用 {percent}%", "内存快用满了",
                     "建议重启后端服务释放内存后再自检",
                     code="MEM_HIGH", impact=IMPACT_BLOCKED, metric=metric)
    if percent >= 85:
        return _item("memory", "内存占用", WARN, f"已用 {percent}%", "内存占用偏高",
                     "可继续使用，建议抽空重启一次后端服务",
                     code="MEM_HIGH", impact=IMPACT_DEGRADED, metric=metric)
    return _item("memory", "内存占用", PASS, f"已用 {percent}%", metric=metric)


def _check_cpu_temp(ctx):
    base = "/sys/class/thermal"
    if not os.path.isdir(base):
        return _item("cpu_temp", "CPU 温度", SKIP, "无法读取", "当前环境读不到温度传感器",
                     skip_reason="unsupported")
    temps = []
    for name in os.listdir(base):
        if not name.startswith("thermal_zone"):
            continue
        try:
            with open(os.path.join(base, name, "temp"), "r") as f:
                temps.append(int(f.read().strip()) / 1000.0)
        except (OSError, ValueError):
            continue
    if not temps:
        return _item("cpu_temp", "CPU 温度", SKIP, "无传感器", "没有读到温度传感器",
                     skip_reason="no_hardware")
    top = round(max(temps), 1)
    detail = f"共 {len(temps)} 个温度传感器"
    metric = _metric(top, "°C", warn_at=70, fail_at=85)
    if top >= 85:
        return _item("cpu_temp", "CPU 温度", FAIL, f"{top}°C", detail,
                     "车机温度偏高，请检查散热风扇是否正常、通风口有没有被挡住",
                     code="SOC_TEMP_HIGH", impact=IMPACT_BLOCKED, metric=metric)
    if top >= 70:
        return _item("cpu_temp", "CPU 温度", WARN, f"{top}°C", detail,
                     "温度偏高但还能正常工作，建议留意散热情况",
                     code="SOC_TEMP_HIGH", impact=IMPACT_DEGRADED, metric=metric)
    return _item("cpu_temp", "CPU 温度", PASS, f"{top}°C", detail, metric=metric)


def _check_load(ctx):
    getloadavg = getattr(os, "getloadavg", None)
    if getloadavg is None:
        return _item("load", "系统负载", SKIP, "无法读取", "当前环境读不到系统负载",
                     skip_reason="unsupported")
    load1 = round(getloadavg()[0], 2)
    cores = os.cpu_count() or 1
    ratio = load1 / cores
    percent = round(ratio * 100)
    detail = f"最近 1 分钟 {load1}，共 {cores} 核"
    metric = _metric(percent, "%", warn_at=100, fail_at=200)
    if ratio >= 2.0:
        return _item("load", "系统负载", FAIL, f"{percent}%", detail,
                     "车机比较卡，可能有程序异常占用资源，建议重启后端服务",
                     code="CPU_HIGH", impact=IMPACT_DEGRADED, metric=metric)
    if ratio >= 1.0:
        return _item("load", "系统负载", WARN, f"{percent}%", detail,
                     "负载稍高，一般不影响使用，可继续观察",
                     code="CPU_HIGH", impact=IMPACT_DEGRADED, metric=metric)
    return _item("load", "系统负载", PASS, f"{percent}%", detail, metric=metric)


def _clock_synced() -> bool:
    return os.path.exists("/run/systemd/timesync/synchronized")


def _check_time_sync(ctx):
    now = _fmt_dt()
    if _clock_synced():
        return _item("time_sync", "时间同步", PASS, "已同步", f"当前时间 {now}")
    if os.path.isdir("/run/systemd/timesync"):
        return _item("time_sync", "时间同步", WARN, "还没同步", f"当前时间 {now}",
                     "车机时间还没和网络对齐，时间不准会影响日志排查，建议检查网络",
                     code="CLOCK_UNSYNC", impact=IMPACT_DEGRADED)
    return _item("time_sync", "时间同步", SKIP, "无法判断", f"当前时间 {now}",
                 skip_reason="unsupported")


def _check_site(ctx):
    return [
        _check_maps(ctx),
        _check_selected_map(ctx),
        _check_origin(ctx),
        _check_region(ctx),
        _check_path(ctx),
        _check_disk(ctx),
        _check_memory(ctx),
        _check_cpu_temp(ctx),
        _check_load(ctx),
        _check_time_sync(ctx),
    ]


# ════════════════ 环境快照（device / context）════════════════

def _device_block() -> dict:
    """设备环境快照（协议 10 § device）—— 归因用：同一条 fail 在哪个版本 / 机型上"""
    return {
        "model": ROBOT_MODEL or ROBOT_TYPE,
        "app_version": APP_VERSION,
        "firmware": APP_VERSION,   # 本机无独立主控固件，online 的 firmware 即 App 版本
        "os": f"{platform.system()} {platform.release()}".strip(),
        "chassis_type": ROBOT_TYPE,
        "checker_version": CHECKER_VERSION,
    }


def _current_task_id() -> str:
    """当前执行中的任务号；无任务为空串（协议 10 § context.task_id 不省略键）"""
    provider = _TASK_ID_PROVIDER
    if provider is None:
        return ""
    try:
        tid = provider()
        return str(tid) if tid is not None else ""
    except Exception as exc:
        log_exception("selfcheck", exc, "task id provider")
        return ""


def _context_block(status: dict) -> dict:
    """自检开始时刻的运行上下文快照（协议 10 § context）

    定位 / 任务类结论必须能和「正在建图 / 无任务 / 未选图」区分开，
    所以位姿、地图、任务、电量、网络、时钟都在**同一时刻**取一份。
    """
    st = status or {}
    uptime = (st.get("uptime") or {}).get("total")
    pose = st.get("map_pose") or {}
    bms = (robot_state.get_chassis_fb_snapshot() or {}).get("bms_fb") or {}
    link = get_link_status() or {}
    soc = bms.get("soc")
    try:
        soc = int(soc) if soc is not None else None
    except (TypeError, ValueError):
        soc = None
    return {
        "robot_mode": st.get("robot_mode") or "",
        "robot_status": st.get("robot_status") or "",
        "uptime_s": int(uptime) if uptime is not None else None,
        "task_id": _current_task_id(),
        "selected_map": st.get("selected_map") or "",
        "selected_map_display_name": st.get("selected_map_display_name") or "",
        "pose": {
            "x": _to_float(pose.get("x")) or 0.0,
            "y": _to_float(pose.get("y")) or 0.0,
            "yaw_deg": _to_float(pose.get("yaw_deg")) or 0.0,
        } if pose.get("available") else None,
        "soc": soc,
        "network": {
            "wifi_rssi": None,          # 本机未采集 WiFi 信号强度
            "mobile_net": "none",
            "mobile_rsrp": None,
            "rtt_ms": None,
            "dns_ms": None,
            "mqtt_connected": bool(link.get("connected")),
        },
        "clock": {"synced": _clock_synced(), "skew_ms": None},
    }


def _signature(items) -> str:
    """故障签名（协议 10 § summary.signature）：warn / fail 项按 key 升序拼 `key:code` 后取 SHA-1 前 12 位"""
    parts = sorted(f"{it.get('key')}:{it.get('code') or ''}"
                   for it in items if it.get("status") in (WARN, FAIL))
    if not parts:
        return ""
    return hashlib.sha1("\n".join(parts).encode("utf-8")).hexdigest()[:12]


# ════════════════ 汇总 ════════════════

_CATEGORIES = [
    ("comm", "网络与连接", _check_comm),
    ("ros", "车机程序", _check_ros),
    ("sensor", "雷达与底盘", _check_sensor),
    ("site", "作业数据与车机资源", _check_site),
]


# 一次只允许一个自检在跑：开机自检 / 平台 selfcheck/run / App「系统自检」 / 一键修复复检
# 全部经 run_selfcheck 这一个入口，共用同一把非阻塞锁。并发跑没有意义 —— 同一份自检台账
# （selfcheck_state）会被两遍写、平台侧还会收到两份时间交错的 session。
_run_lock = threading.Lock()
_run_busy_since = 0.0


class SelfcheckBusy(RuntimeError):
    """已有自检在进行中（调用方据此回「请稍后重试」，不要排队等）"""


def is_running() -> bool:
    """当前是否有自检正在执行"""
    return _run_lock.locked()


def running_for_s() -> float:
    """本次自检已运行秒数（没有在跑则为 0）"""
    return time.time() - _run_busy_since if _run_busy_since else 0.0


def busy_error() -> SelfcheckBusy:
    """构造「已有自检在进行中」异常（调用方统一用它，措辞与已运行时长保持一致）"""
    return SelfcheckBusy(f"已有自检进行中（已运行 {running_for_s():.0f} 秒），本次不再并发执行")


def run_selfcheck() -> dict:
    """执行一次自检；**已有自检在跑**时抛 `SelfcheckBusy`，其余异常照旧内部吞掉

    并发保护放在这里而不是各调用方：入口有开机自检 / 平台 MQTT / 本地 App / 一键修复
    四条，锁必须落在这四条的唯一汇聚点上。
    """
    global _run_busy_since
    if not _run_lock.acquire(blocking=False):
        raise busy_error()
    _run_busy_since = time.time()
    try:
        return _run_all()
    finally:
        _run_busy_since = 0.0
        _run_lock.release()


def _run_all() -> dict:
    """执行全部自检项，返回聚合结果（永不抛异常）"""
    global _run_started
    started_ts = time.time()
    _run_started = started_ts
    started_at = _fmt_dt(started_ts)

    # 一次性构建状态快照：cpu/内存/底盘/VFD/NDT/地图选择等多项共用，避免重复取数
    status = {}
    try:
        status = build_status_data() or {}
    except Exception as e:
        status = {"_error": f"{type(e).__name__}: {e}"}
    ctx = {"status": status, "sim": bool(SIMULATION_MODE)}

    categories = []
    all_items = []
    total = passed = warned = failed = skipped = 0
    for key, name, builder in _CATEGORIES:
        cat_started = time.time()
        try:
            items = builder(ctx) or []
        except Exception as e:
            # 分类级降级（协议 12 § 分类级降级）：只把本类降成一条 fail 项，key = 分类键
            items = [_item(key, name, FAIL, "检查出错",
                           f"这一类检查没能完成：{type(e).__name__}: {e}",
                           "点右上角刷新重试；若一直出错请联系我们",
                           code="CHECK_FAILED", impact=IMPACT_BLOCKED)]
        cat = {"key": key, "name": name,
               "elapsed_ms": int((time.time() - cat_started) * 1000),
               "pass": 0, "warn": 0, "fail": 0, "skip": 0, "items": items}
        for it in items:
            st = it.get("status")
            total += 1
            if st == PASS:
                passed += 1
                cat["pass"] += 1
            elif st == WARN:
                warned += 1
                cat["warn"] += 1
            elif st == FAIL:
                failed += 1
                cat["fail"] += 1
            else:
                skipped += 1
                cat["skip"] += 1
        categories.append(cat)
        all_items.extend(items)

    # 优先级 fail > warn > pass > skip；skip ≠ 通过（全部未判定时才是 skip）
    if failed:
        level = FAIL
    elif warned:
        level = WARN
    elif passed:
        level = PASS
    else:
        level = SKIP

    # since / related（协议 10 § items[].since / related）：整份台账一次读写、一次落盘
    sink = _SELFCHECK_STATE_SINK
    if sink is not None:
        try:
            sink(categories, CHECKER_VERSION)
        except Exception as exc:
            # 台账是辅助数据，缺了照常上报自检结果
            log_exception("selfcheck", exc, "selfcheck state sink")

    finished_ts = time.time()
    return {
        "report_version": 2,
        "timestamp": _fmt_dt(finished_ts),
        "started_at": started_at,
        "finished_at": _fmt_dt(finished_ts),
        "elapsed_ms": int((finished_ts - started_ts) * 1000),
        "simulation": bool(SIMULATION_MODE),
        "device_id": DEVICE_ID,
        "device_no": DEVICE_NO,
        "device": _device_block(),
        "context": _context_block(status),
        "summary": {
            "total": total, "pass": passed, "warn": warned,
            "fail": failed, "skip": skipped, "level": level,
            "blocking": any(it.get("impact") == IMPACT_BLOCKED for it in all_items),
            "signature": _signature(all_items),
        },
        "categories": categories,
    }
