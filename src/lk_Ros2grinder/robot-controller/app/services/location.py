"""设备定位（GPS 优先，回退免费蜂窝/WiFi 网络定位）

用途：签到报文（协议 10 § 签到换令牌）的 `lat` / `lng` —— **可选字段**，
取到就带上、取不到就不传（协议：缺省 = 不改该字段，禁止用 0 占位）。

取数顺序（「有哪个用哪个」）：
  1. GPS：Quectel EC800K 的 GNSS 直读 NMEA（`AT+QGPS=1` + `AT+QGPSCFG="nmeasrc",1`
     后从 NMEA 口解析 GGA/RMC）；`gps_enabled: false` 可关，`gps_nmea_port` 可覆盖串口。
  2. 本场站基站表：MCC-MNC-TAC-CellID → 已标定 WGS84 坐标，零接口费且最稳。
  3. 腾讯位置服务：蜂窝 + WiFi 融合查询（需 tencent_key，受账号配额限制）。
  4. OpenCelliD：MCC/MNC/TAC/CellID 查询，1000 credits/天（需 opencellid_key）。
  5. beaconDB：免费的 MLS 兼容接口，蜂窝 + WiFi 一起查询，实验服务、无 SLA。
  6. 高德：仅在 `network_location_provider` 显式列出 `amap` 时调用。

  腾讯的 Key 可由平台签到下发（`data.location.provider=tencent` + `.key`），
  优先于 `config.yaml` 的 `tencent_key`；高德只认本地 `amap_key`（平台只下发 tencent），
  见 app/services/location_credentials.py。

  Quectel EC800K 通过 `AT+QENG="servingcell"` 读取 MCC/MNC/TAC/CellID/RSRP；
  `cell_enabled: false` 可关，`cell_modem_port` 可覆盖串口（默认自动探测
  `/dev/ttyUSB2`、`/dev/ttyUSB1`）。GNSS 也走同一颗模组，无需 gpsd。

坐标系：协议 `lat` / `lng` 定义为 **WGS84**。GNSS 输出即 WGS84，直接用；
OpenCelliD / beaconDB 返回 WGS84；腾讯 / 高德返回 **GCJ-02**，统一换算成 WGS84。

设计约束：
  * 全程**不抛异常** —— 定位失败绝不能让签到中断（返回 None 即可）；
  * 结果带 60s 缓存 —— 签到每 60s 一轮，且 401 重签会在短时间内连发，
    缓存可避免反复扫 WiFi / 开串口；
  * 服务小区未变化时直接复用上次网络定位结果（落盘 `data/last_location.json`，
    默认 6h 内有效）—— 车停着不动就不必反复消耗第三方定位配额。
"""

import http.client
import csv
import json
import math
import os
import time
import urllib.parse
import urllib.request

from sbkit import (
    LocationResolver,
    get_config,
    log,
    parse_nmea_fix,
    scan_wifi_access_points,
)

# ── GPS（EC800K GNSS，直读 NMEA；不依赖 gpsd）──
# ttyUSB1 通常是 NMEA 口，ttyUSB0/2 在部分固件/枚举顺序下也会出 NMEA。
_NMEA_PORTS = ("/dev/ttyUSB1", "/dev/ttyUSB0", "/dev/ttyUSB2")
_NMEA_TIMEOUT_S = 1.5
# 一个 NMEA 口都没探到时，隔这么久再试（避免每次签到白等串口超时）
_NMEA_RETRY_S = 300.0
_nmea_port = ""
_nmea_probe_at = 0.0
_gnss_state = ""          # "" 未判定 / "ready" 已开 / "unsupported" 模组没有 GNSS

# ── 高德「智能硬件定位 2.0」（POST，form 表单）──
# 文档：https://lbs.amap.com/api/webservice/guide/api-advanced/hardware-location
_AMAP_HOST = "restapi.amap.com"
_AMAP_IOT_PATH = "/v5/position/IoT"
_AMAP_TIMEOUT_S = 4.0
_AMAP_MAX_MACS = 30          # 平台上限：2~30 个

# ── 免费蜂窝位置查询 ──
_OPENCELLID_URL = "https://opencellid.org/cell/get"
_BEACONDB_URL = "https://api.beacondb.net/v1/geolocate"
_TENCENT_URL = "https://apis.map.qq.com/ws/location/v1/network"
_CELL_LOOKUP_TIMEOUT_S = 6.0
_USER_AGENT = "subei-robot-controller/location"

# ── WiFi 扫描（nmcli）──
_WIFI_SCAN_TIMEOUT_S = 6.0

# ── 蜂窝基站（Quectel EC800K AT 串口）──
# ttyUSB2 是 EC800K 的 AT 口；ttyUSB1 在部分固件/枚举顺序下也可响应 AT。
_CELL_PORTS = ("/dev/ttyUSB2", "/dev/ttyUSB1")
_CELL_AT_TIMEOUT_S = 2.0

# 结果缓存：见模块头部说明
_CACHE_TTL_S = 60.0
_cache = None
_cache_at = 0.0

# 位置复用：服务小区没变 = 网络定位结果不会变，直接沿用上次结果
_REUSE_MAX_AGE_S = 6 * 3600.0
_REUSE_FILE = "last_location.json"

def get_position():
    """→ `(lat, lng)`（WGS84）或 `None`（取不到定位）

    **不抛异常**：任何内部错误都吞掉并按「无定位」处理 —— 调用方（签到）不能因定位中断。
    """
    global _cache, _cache_at
    now = time.monotonic()
    if _cache_at and now - _cache_at < _CACHE_TTL_S:
        return _cache

    fix = LocationResolver(
        (
            ("gps", _from_gps),
            ("network", _from_network),
        )
    ).resolve()
    pos = fix.tuple if fix else None

    _cache = pos
    _cache_at = now
    if pos:
        log("location", "INFO", f"定位成功: lat={pos[0]:.6f}, lng={pos[1]:.6f}")
    return pos


# ──────────────── GPS（EC800K GNSS，直读 NMEA）────────────────

def _from_gps():
    """开 GNSS 后读一条有效的 NMEA 定位（GGA/RMC）→ `(lat, lng)`；未定位返回 None。"""
    global _nmea_port, _nmea_probe_at
    if not _as_bool(get_config("gps_enabled", True)):
        return None

    now = time.monotonic()
    if not _nmea_port:
        if now - _nmea_probe_at < _NMEA_RETRY_S:
            return None
        if not str(get_config("gps_nmea_port", "") or "").strip() and not _configure_gnss():
            return None

    for port in _nmea_ports():
        try:
            fix = _read_nmea_fix(port)
        except OSError as e:
            log("location", "DEBUG", f"GNSS 串口不可用({port})，跳过: {e}")
            continue
        if fix:
            if port != _nmea_port:
                _nmea_port = port
                log("location", "INFO", f"GNSS NMEA 口: {port}")
            return fix

    if not _nmea_port:
        # 一个口都没读到 NMEA：说明模组没出 NMEA（没开 GNSS / 无天线），
        # 退避一段时间再试，避免每次签到都白等串口超时。
        _nmea_probe_at = now
    return None


def _nmea_ports():
    configured = str(get_config("gps_nmea_port", "") or "").strip()
    if configured:
        return (configured,)
    if _nmea_port:
        return (_nmea_port,) + tuple(p for p in _NMEA_PORTS if p != _nmea_port)
    return _NMEA_PORTS


def _configure_gnss():
    """打开模组 GNSS 与 NMEA 输出；模组不支持 GNSS 时缓存结论，后续不再试。

    `AT+QGPS=1` 已开会回 504（视为成功）；返回 ERROR 说明该固件没有 GNSS 功能。
    `gps_nmea_port` 显式配置（外接 GPS 模块）时不会走到这里。
    """
    global _gnss_state
    if _gnss_state == "ready":
        return True
    if _gnss_state == "unsupported":
        return False
    answered = False
    for port in _at_ports():
        try:
            response = _at_exchange(port, "AT+QGPS=1").upper()
        except OSError as e:
            log("location", "DEBUG", f"GNSS 开启失败({port})，跳过: {e}")
            continue
        answered = True
        if "ERROR" in response and "504" not in response:
            continue
        try:
            _at_exchange(port, 'AT+QGPSCFG="nmeasrc",1')
        except OSError as e:
            log("location", "DEBUG", f"GNSS NMEA 配置失败({port})，按默认输出: {e}")
        _gnss_state = "ready"
        log("location", "INFO", f"已开启 GNSS（{port}）")
        return True
    if answered:
        _gnss_state = "unsupported"
        log("location", "INFO", "模组不支持 GNSS（AT+QGPS 报错），跳过 GPS")
    return False


def _read_nmea_fix(port: str):
    """从 NMEA 串口读最多 `_NMEA_TIMEOUT_S` 秒，返回第一条有效定位。"""
    # Linux-only imports 放在函数内：仓库测试可在 Windows 上导入本模块。
    import select
    import termios

    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    old = None
    try:
        old = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)

        deadline = time.monotonic() + _NMEA_TIMEOUT_S
        buf = b""
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.12)
            if not ready:
                continue
            try:
                buf += os.read(fd, 4096)
            except BlockingIOError:
                continue
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                fix = _parse_nmea(line)
                if fix:
                    return fix
        return None
    finally:
        if old is not None:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, old)
            except OSError:
                pass
        os.close(fd)


# ──────────────── 蜂窝基站（4G LBS）────────────────

def _from_cell_modem():
    """读 Quectel EC800K 当前 LTE 服务小区 → bts 参数；取不到返回 None。"""
    if not _as_bool(get_config("cell_enabled", True)):
        return None
    for port in _at_ports():
        try:
            response = _at_exchange(port, 'AT+QENG="servingcell"')
            cell = _parse_quectel_servingcell(response)
            if cell:
                return cell
        except OSError as e:
            log("location", "DEBUG", f"4G 基站串口不可用({port})，跳过: {e}")
    return None


def _at_ports():
    configured = str(get_config("cell_modem_port", "") or "").strip()
    return (configured,) if configured else _CELL_PORTS


def _at_exchange(port: str, command: str) -> str:
    """在临时独占的 AT 串口上执行一条只读命令，退出时恢复原串口参数。"""
    # Linux-only imports 放在函数内：仓库测试可在 Windows 上导入本模块。
    import fcntl
    import select
    import termios

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    old = None
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
        os.write(fd, (command + "\r").encode("ascii"))

        deadline = time.monotonic() + _CELL_AT_TIMEOUT_S
        data = b""
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.12)
            if not ready:
                continue
            try:
                data += os.read(fd, 8192)
            except BlockingIOError:
                continue
            upper = data.upper()
            if b"\nOK\r\n" in upper or b"ERROR\r\n" in upper:
                break
        return data.decode("utf-8", "replace")
    finally:
        if old is not None:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, old)
            except OSError:
                pass
        os.close(fd)


def _parse_quectel_servingcell(response: str):
    """EC800K `AT+QENG="servingcell"` → 标准化的 LTE 服务小区。

    EC800K 的 TAC 以十六进制字符串返回（本机实测为 `52A4`），CellID 为十进制。
    该命令在无 SIM / 限制服务时仍可能返回完整的 NSA/LTE 小区参数，因此不依赖 CEREG。
    """
    for line in response.splitlines():
        if not line.startswith("+QENG:"):
            continue
        try:
            fields = next(csv.reader([line.split(":", 1)[1].lstrip()]))
            if len(fields) < 15 or fields[0].strip().lower() != "servingcell":
                continue
            if fields[2].strip().upper() != "LTE":
                continue
            mcc = int(fields[4])
            mnc = int(fields[5])
            cellid = int(fields[6])
            pci = int(fields[7])
            earfcn = int(fields[8])
            band = int(fields[9])
            tac = int(fields[12].strip(), 16)
            rsrp = int(float(fields[13]))
        except (IndexError, StopIteration, TypeError, ValueError):
            continue
        if not (100 <= mcc <= 999 and 0 <= mnc <= 999):
            continue
        if not (1 <= cellid <= 268435455 and 0 <= tac <= 65535):
            continue
        # 高德要求 0 ~ -113 dBm；正数信号按 Quectel 公式换算成 dBm。
        signal = rsrp * 2 - 113 if rsrp > 0 else rsrp
        if not (-113 <= signal <= 0):
            continue
        return {
            "mcc": mcc,
            "mnc": mnc,
            "tac": tac,
            "cellid": cellid,
            "signal": signal,
            "network": "LTE",
            "pci": pci,
            "earfcn": earfcn,
            "band": band,
        }
    return None


def _parse_nmea(line: bytes):
    """NMEA GGA / RMC → `(lat, lng)`；无定位 / 报文不完整 / 校验错返回 None

    RMC 只看定位状态（`A` 有效）；
    GGA 只看定位质量（0 = 无效，1/2/6 等为有效）。
    """
    fix = parse_nmea_fix(line)
    return fix.tuple if fix else None


# ──────────────── 免费网络定位编排 ────────────────

def _from_network():
    cell = _from_cell_modem()
    pos = _recall(cell)
    if pos:
        return pos
    pos = _from_network_live(cell)
    if pos:
        _remember(cell, pos)
    return pos


def _recall(cell):
    """同一服务小区的上次定位结果 → `(lat, lng)`；小区变了 / 过期 / 无记录返回 None。"""
    if not cell:
        return None
    try:
        with open(_remember_path(), "r", encoding="utf-8") as handle:
            data = json.load(handle)
        if data.get("cell") != _cell_key(cell):
            return None
        lat, lng = float(data["lat"]), float(data["lng"])
        age = time.time() - float(data["at"])
    except FileNotFoundError:
        return None
    except (OSError, KeyError, TypeError, ValueError) as e:
        log("location", "DEBUG", f"上次定位读取失败，重新取: {e}")
        return None
    if not (-90 <= lat <= 90 and -180 <= lng <= 180) or (lat == 0 and lng == 0):
        return None
    if not (0 <= age <= _reuse_max_age_s()):
        return None
    log("location", "DEBUG", f"服务小区未变化，复用上次定位（{int(age)}s 前）")
    return lat, lng


def _remember(cell, pos) -> None:
    """落盘本次网络定位结果，供小区未变化时复用；失败只记 DEBUG。"""
    if not cell or not pos:
        return
    record = {
        "cell": _cell_key(cell),
        "lat": round(float(pos[0]), 6),
        "lng": round(float(pos[1]), 6),
        "at": int(time.time()),
    }
    try:
        path = _remember_path()
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as handle:
            json.dump(record, handle)
        os.replace(tmp, path)
    except OSError as e:
        log("location", "DEBUG", f"上次定位落盘失败: {e}")


def _remember_path() -> str:
    data_dir = str(get_config("dir_data", "/home/linaro/sb/v2.0/data") or "").strip()
    return os.path.join(data_dir, _REUSE_FILE)


def _reuse_max_age_s() -> float:
    try:
        return float(get_config("location_reuse_max_age_s", _REUSE_MAX_AGE_S))
    except (TypeError, ValueError):
        return _REUSE_MAX_AGE_S


def _from_network_live(cell):
    mmac = None
    macs = None

    for provider in _provider_order():
        if provider == "local":
            if cell:
                pos = _from_local_cell(cell)
                if pos:
                    log("location", "INFO", "本场站基站表命中")
                    return pos
        elif provider == "tencent":
            if not _tencent_key():
                continue
            if mmac is None:
                mmac, macs = _scan_wifi()
            pos = _from_tencent(cell, mmac, macs)
            if pos:
                return pos
        elif provider == "opencellid":
            if cell:
                pos = _from_opencellid(cell)
                if pos:
                    return pos
        elif provider == "beacondb":
            if mmac is None:
                mmac, macs = _scan_wifi()
            if cell or mmac or macs:
                pos = _from_beacondb(cell, mmac, macs)
                if pos:
                    return pos
        elif provider == "amap":
            if not _amap_key():
                continue
            if mmac is None:
                mmac, macs = _scan_wifi()
            pos = _from_amap_network(cell, mmac, macs)
            if pos:
                return pos
        else:
            log("location", "DEBUG", f"未知网络定位提供方，已跳过: {provider}")

    if not cell and not mmac and not macs:
        log("location", "DEBUG", "无 4G 小区与 WiFi 信息，跳过网络定位")
    return None


def _provider_order():
    raw = str(
        get_config(
            "network_location_provider",
            "local,tencent,opencellid,beacondb",
        )
        or ""
    )
    seen = set()
    providers = []
    for item in raw.replace(";", ",").split(","):
        provider = item.strip().lower()
        if provider and provider not in seen:
            seen.add(provider)
            providers.append(provider)
    # 平台签到时只下发 tencent；若用户配置的列表没有它，也要把它排在 local 之后、
    # 其它免费兜底之前。
    from app.services.location_credentials import get_active_provider
    active = get_active_provider()
    if active and active not in seen:
        providers.insert(1 if providers and providers[0] == "local" else 0, active)
    return providers


def _cell_key(cell: dict) -> str:
    return "%d-%02d-%d-%d" % (
        cell["mcc"], cell["mnc"], cell["tac"], cell["cellid"]
    )


def _from_local_cell(cell: dict):
    """查 `data/cell_locations.json` 中的本场站基站坐标。"""
    path = str(get_config("cell_location_file", "") or "").strip()
    if not path:
        data_dir = str(
            get_config("dir_data", "/home/linaro/sb/v2.0/data") or ""
        ).strip()
        path = os.path.join(data_dir, "cell_locations.json")
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        cells = data.get("cells", data) if isinstance(data, dict) else {}
        record = cells.get(_cell_key(cell))
        if not isinstance(record, dict):
            return None
        lat = float(record["lat"])
        lng = float(record["lng"])
    except FileNotFoundError:
        return None
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as e:
        log("location", "WARN", f"本场站基站表读取失败: {e}")
        return None
    if not (-90 <= lat <= 90 and -180 <= lng <= 180) or (lat == 0 and lng == 0):
        log("location", "WARN", f"本场站基站表坐标非法: {_cell_key(cell)}")
        return None
    return lat, lng


def _from_tencent(cell, mmac: str, macs):
    key = _tencent_key()
    if not key:
        return None
    try:
        from sbkit.ros.config import DEVICE_NO
    except ImportError:
        DEVICE_NO = str(get_config("device_no", "") or "")
    payload = _tencent_payload(key, str(DEVICE_NO or "unknown-device"), cell, mmac, macs)
    if "cellinfo" not in payload and "wifiinfo" not in payload:
        return None
    data = _post_json(_TENCENT_URL, payload)
    if not isinstance(data, dict):
        return None
    try:
        status = int(data.get("status"))
    except (TypeError, ValueError):
        status = -1
    if status != 0:
        log("location", "WARN", f"腾讯网络定位未成功(status={status})")
        return None
    location = (data.get("result") or {}).get("location")
    position = _position_from_mapping(location)
    if not position:
        return None
    return _gcj02_to_wgs84(*position)


def _tencent_key() -> str:
    """平台签到下发值优先(`location.provider=tencent`)；未下发时回退 config.yaml。"""
    from app.services.location_credentials import get_key
    return get_key("tencent")


def _amap_key() -> str:
    """本地 config.yaml 的 amap_key（平台只下发 tencent，高德仅作现场自配兜底）。"""
    return str(get_config("amap_key", "") or "").strip()


def _tencent_payload(key: str, device_id: str, cell, mmac: str, macs) -> dict:
    payload = {"key": key, "device_id": device_id}
    if cell:
        payload["cellinfo"] = [{
            "mcc": cell["mcc"],
            "mnc": cell["mnc"],
            "lac": cell["tac"],
            "cellid": cell["cellid"],
            "rss": cell["signal"],
        }]
    points = _wifi_points(mmac, macs)
    if points:
        payload["wifiinfo"] = points
    return payload


def _wifi_points(mmac: str, macs):
    points = []
    for raw in ([mmac] if mmac else []) + list(macs or []):
        parts = str(raw).split(",", 3)
        if len(parts) < 2:
            continue
        try:
            points.append({
                "mac": parts[0],
                "rssi": int(float(parts[1])),
            })
        except ValueError:
            continue
    return points[:_AMAP_MAX_MACS]


def _from_opencellid(cell: dict):
    key = str(get_config("opencellid_key", "") or "").strip()
    if not key:
        return None
    query = urllib.parse.urlencode({
        "key": key,
        "mcc": cell["mcc"],
        "mnc": cell["mnc"],
        "lac": cell["tac"],
        "cellid": cell["cellid"],
        "radio": cell.get("network") or "LTE",
        "format": "json",
    })
    payload = _get_json(_OPENCELLID_URL + "?" + query)
    if not isinstance(payload, dict):
        return None
    if payload.get("error"):
        # 不在日志里复述响应正文：鉴权失败时服务会回显 Key。
        log("location", "WARN", f"OpenCelliD 查询未成功(code={payload.get('code', '-')})")
        return None
    return _position_from_mapping(payload)


def _from_beacondb(cell, mmac: str, macs):
    payload = _beacondb_payload(cell, mmac, macs)
    if not payload.get("cellTowers") and not payload.get("wifiAccessPoints"):
        return None
    data = _post_json(_BEACONDB_URL, payload)
    if not isinstance(data, dict):
        return None
    return _position_from_mapping(data.get("location"))


def _beacondb_payload(cell, mmac: str, macs) -> dict:
    payload = {"considerIp": False}
    if cell:
        payload.update({
            "homeMobileCountryCode": cell["mcc"],
            "homeMobileNetworkCode": cell["mnc"],
            "radioType": str(cell.get("network") or "LTE").lower(),
            "cellTowers": [{
                "cellId": cell["cellid"],
                "locationAreaCode": cell["tac"],
                "mobileCountryCode": cell["mcc"],
                "mobileNetworkCode": cell["mnc"],
                "signalStrength": cell["signal"],
                "radioType": str(cell.get("network") or "LTE").lower(),
            }],
        })
    points = [
        {
            "macAddress": point["mac"],
            "signalStrength": point["rssi"],
        }
        for point in _wifi_points(mmac, macs)
    ]
    if points:
        payload["wifiAccessPoints"] = points[:_AMAP_MAX_MACS]
    return payload


def _get_json(url: str):
    request = urllib.request.Request(url, headers={"User-Agent": _USER_AGENT})
    try:
        with urllib.request.urlopen(request, timeout=_CELL_LOOKUP_TIMEOUT_S) as response:
            return json.loads(response.read().decode("utf-8"))
    except (OSError, ValueError) as e:
        log("location", "WARN", f"网络定位查询失败({type(e).__name__})")
        return None


def _post_json(url: str, payload: dict):
    request = urllib.request.Request(
        url,
        data=json.dumps(payload).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "User-Agent": _USER_AGENT,
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(request, timeout=_CELL_LOOKUP_TIMEOUT_S) as response:
            return json.loads(response.read().decode("utf-8"))
    except (OSError, ValueError) as e:
        log("location", "DEBUG", f"网络定位查询未返回位置({type(e).__name__})")
        return None


def _position_from_mapping(data):
    if not isinstance(data, dict):
        return None
    try:
        lat = float(data["lat"] if "lat" in data else data["latitude"])
        lng = float(data["lon"] if "lon" in data else data["lng"] if "lng" in data else data["longitude"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (-90 <= lat <= 90 and -180 <= lng <= 180) or (lat == 0 and lng == 0):
        return None
    return lat, lng


def _from_amap_network(cell=None, mmac: str = "", macs=None):
    key = _amap_key()
    if not key:
        return None
    if cell is None:
        cell = _from_cell_modem()
    if mmac is None:
        mmac, macs = _scan_wifi()

    if cell:
        fields = _amap_cell_fields(key, cell, mmac or "", macs)
        pos, error = _amap_position(fields, "4G基站")
        if pos:
            return pos
        # 同一 Key 的权限错误对 WiFi 请求也一样，不再做一次无效外网请求。
        if error == "INSUFFICIENT_PRIVILEGES":
            return None

    if not mmac and len(macs or []) < 2:
        log("location", "DEBUG", "蜂窝与 WiFi 信息均不足，跳过高德网络定位")
        return None
    fields = _amap_wifi_fields(key, mmac or "", macs)
    pos, _error = _amap_position(fields, "WiFi")
    return pos


def _amap_cell_fields(key: str, cell: dict, mmac: str = "", macs=None) -> dict:
    """高德 2.0 蜂窝请求字段；可附带 WiFi 提高精度。"""
    fields = {"key": key, "accesstype": "2", "output": "json"}
    fields.update({
        "accesstype": "1",
        "cdma": "0",
        "network": str(cell.get("network") or "LTE"),
        "bts": ",".join(str(cell[k]) for k in (
            "mcc", "mnc", "tac", "cellid", "signal"
        )) + ",0",
    })
    if mmac:
        fields["mmac"] = mmac
    if macs:
        fields["macs"] = "|".join(macs[:_AMAP_MAX_MACS])
    return fields


def _amap_wifi_fields(key: str, mmac: str, macs) -> dict:
    fields = {"key": key, "accesstype": "2", "output": "json"}
    if mmac:
        fields["mmac"] = mmac
    if macs:
        fields["macs"] = "|".join(macs[:_AMAP_MAX_MACS])
    return fields


def _amap_position(fields: dict, source: str):
    """→ (`(lat,lng)` 或 None, 高德 info)；任何失败都在调用方按无定位处理。"""
    data = _post_form(_AMAP_HOST, _AMAP_IOT_PATH, fields)
    if not isinstance(data, dict) or str(data.get("status")) != "1":
        info = data.get("info") if isinstance(data, dict) else ""
        info = str(info or "无响应 / 报文非法")
        log("location", "WARN", f"高德{source}定位未成功: {info}")
        return None, info

    loc = str(((data.get("position") or {}) if isinstance(data.get("position"), dict) else {}).get("location") or "")
    parts = loc.split(",")
    if len(parts) != 2:
        return None, "响应缺少 position.location"
    try:
        lng_gcj, lat_gcj = float(parts[0]), float(parts[1])
    except ValueError:
        return None, "position.location 非数字"
    return _gcj02_to_wgs84(lat_gcj, lng_gcj), "OK"


def _scan_wifi():
    """扫周围 WiFi → `(mmac, macs)`

    `mmac` = 已连热点条目（`mac,signal,ssid,fresh`），取不到为空串；
    `macs` = 周围热点条目列表（同格式），仅保留合法 mac。
    用 nmcli（NetworkManager）而非 iw：无需 root，且与机型默认网络栈一致。
    """
    return scan_wifi_access_points(
        iface=str(get_config("wifi_sta_iface", "") or "").strip(),
        timeout=_WIFI_SCAN_TIMEOUT_S,
    )


def _post_form(host, path, fields):
    """HTTPS POST `application/x-www-form-urlencoded` → 响应 JSON（dict）或 None

    不复用 platform_http：那是**平台端点**的传输层（域名受 platform_http_host 约束），
    高德是第三方服务，两者口径不该混。
    """
    body = urllib.parse.urlencode(fields).encode("utf-8")
    conn = http.client.HTTPSConnection(host, 443, timeout=_AMAP_TIMEOUT_S)
    try:
        conn.request("POST", path, body=body, headers={
            "Content-Type": "application/x-www-form-urlencoded; charset=utf-8",
            "Content-Length": str(len(body)),
        })
        resp = conn.getresponse()
        raw = resp.read()
        status = resp.status
    finally:
        conn.close()
    if status != 200:
        return None
    try:
        return json.loads(raw.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None


# ──────────────── 坐标系换算：GCJ-02 → WGS84 ────────────────
# 高德用 GCJ-02（火星坐标），协议 lat/lng 用 WGS84，需换算（约 1~2 m 级近似）。
_A = 6378245.0
_EE = 0.00669342162296594323


def _gcj02_to_wgs84(lat, lng):
    if _out_of_china(lat, lng):
        return lat, lng
    dlat = _transform_lat(lng - 105.0, lat - 35.0)
    dlng = _transform_lng(lng - 105.0, lat - 35.0)
    radlat = lat / 180.0 * math.pi
    magic = math.sin(radlat)
    magic = 1 - _EE * magic * magic
    sqrtmagic = math.sqrt(magic)
    dlat = (dlat * 180.0) / ((_A * (1 - _EE)) / (magic * sqrtmagic) * math.pi)
    dlng = (dlng * 180.0) / (_A / sqrtmagic * math.cos(radlat) * math.pi)
    mglat = lat + dlat
    mglng = lng + dlng
    return lat * 2 - mglat, lng * 2 - mglng


def _out_of_china(lat, lng):
    return not (73.66 < lng < 135.05 and 3.86 < lat < 53.55)


def _transform_lat(x, y):
    ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(y * math.pi) + 40.0 * math.sin(y / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (160.0 * math.sin(y / 12.0 * math.pi) + 320 * math.sin(y * math.pi / 30.0)) * 2.0 / 3.0
    return ret


def _transform_lng(x, y):
    ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(x * math.pi) + 40.0 * math.sin(x / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (150.0 * math.sin(x / 12.0 * math.pi) + 300.0 * math.sin(x / 30.0 * math.pi)) * 2.0 / 3.0
    return ret


def _as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ("1", "true", "yes", "on")
