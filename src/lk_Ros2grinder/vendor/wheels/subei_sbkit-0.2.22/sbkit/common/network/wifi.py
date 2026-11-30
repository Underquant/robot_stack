"""NetworkManager WiFi station/hotspot management for Linux robot controllers.

The device hot-spot and station interfaces are explicit constructor arguments.
Product-specific SSID prefixes stay in the calling application.
"""

from __future__ import annotations

import logging
import math
import os
import re
import subprocess
from collections.abc import Callable, Mapping, Sequence
from typing import Any

logger = logging.getLogger(__name__)


class WifiManagerError(RuntimeError):
    """Expected WiFi operation failure with an HTTP-friendly status code."""

    def __init__(self, message: str, *, status_code: int = 500) -> None:
        super().__init__(message)
        self.status_code = status_code


class NetworkManagerWifi:
    """Read and mutate a NetworkManager AP + concurrent STA setup."""

    def __init__(
        self,
        *,
        ap_iface: str = "wlan0",
        sta_iface: str = "wlan1",
        connection_prefix: str = "sb-sta-",
        hotspot_pattern: str = r"^(?:hl|mow)_\d{15}$",
        uplink_kinds: Mapping[str, tuple[str, str]] | None = None,
        uplink_pref_file: str = "/opt/robot-controller/uplink_pref",
        net_ap_script: str = "/opt/robot-controller/deploy/net_ap.sh",
        command_runner: Callable[..., tuple[int, str, str]] | None = None,
        command_timeout: float = 20.0,
        scan_timeout: float = 40.0,
        connect_timeout: float = 90.0,
    ) -> None:
        timeouts = []
        for name, value in (
            ("command_timeout", command_timeout),
            ("scan_timeout", scan_timeout),
            ("connect_timeout", connect_timeout),
        ):
            number = float(value)
            if not math.isfinite(number) or number <= 0:
                raise ValueError(f"{name} must be a finite number > 0")
            timeouts.append(number)
        self.ap_iface = ap_iface
        self.sta_iface = sta_iface
        self.connection_prefix = connection_prefix
        self.hotspot_re = re.compile(hotspot_pattern, re.IGNORECASE)
        self.command_timeout = timeouts[0]
        self.scan_timeout = timeouts[1]
        self.connect_timeout = timeouts[2]
        self.uplink_pref_file = uplink_pref_file
        self.net_ap_script = net_ap_script
        self._runner = command_runner or self._default_runner
        defaults = {
            sta_iface: ("wifi", "现场 WiFi"),
            "usb0": ("4g", "4G"),
            "eth0": ("ethernet", "有线"),
            "eth1": ("ethernet", "有线"),
        }
        defaults.update(uplink_kinds or {})
        self.uplink_kinds = defaults

    def _uplink_kind(self, dev: str) -> tuple[str, str]:
        """按接口名判定出网方式。

        4G 不写死 usb0：dongle 重新枚举可能变成 usb1 / wwan0 / enx* / ppp*，
        写死会让界面把正在走 4G 的车显示成「无（未出网）」。
        """
        if not dev:
            return "none", "无（未出网）"
        if dev == self.sta_iface:
            return "wifi", "现场 WiFi"
        if dev.startswith(("usb", "wwan", "enx", "ppp")):
            return self.uplink_kinds.get(dev, ("4g", "4G"))
        if dev.startswith("eth"):
            return self.uplink_kinds.get(dev, ("ethernet", "有线"))
        return self.uplink_kinds.get(dev, ("none", "无（未出网）"))

    @staticmethod
    def _default_runner(
        cmd: Sequence[str],
        timeout: float,
    ) -> tuple[int, str, str]:
        try:
            result = subprocess.run(
                list(cmd),
                capture_output=True,
                text=True,
                timeout=timeout,
            )
        except FileNotFoundError:
            return 127, "", f"{cmd[0]} 不存在"
        except subprocess.TimeoutExpired:
            return 124, "", f"命令超时（{timeout:g}s）"
        except OSError as exc:
            return 126, "", f"{cmd[0]} 执行失败: {exc}"
        return (
            result.returncode,
            (result.stdout or "").strip(),
            (result.stderr or "").strip(),
        )

    def _run(self, cmd: Sequence[str], *, timeout: float | None = None):
        return self._runner(
            cmd,
            self.command_timeout if timeout is None else timeout,
        )

    def _nmcli(self, *args: str, timeout: float | None = None):
        return self._run(("nmcli", *args), timeout=timeout)

    def iface_exists(self, name: str) -> bool:
        return os.path.isdir(os.path.join("/sys/class/net", name))

    def ensure_sta_vif(self) -> bool:
        if self.iface_exists(self.sta_iface):
            return True
        if not self.iface_exists(self.ap_iface):
            return False
        rc, _, err = self._run(
            ("iw", "dev", self.ap_iface, "interface", "add", self.sta_iface, "type", "managed")
        )
        if rc != 0:
            logger.warning("创建 station 接口 %s 失败: %s", self.sta_iface, err)
            return False
        logger.info("已创建 station 接口 %s", self.sta_iface)
        return self.iface_exists(self.sta_iface)

    def _con_field(self, name: str, fields: str) -> list[str]:
        rc, out, _ = self._nmcli("-g", fields, "con", "show", name)
        if rc != 0:
            return []
        return [line.strip() for line in out.splitlines()]

    def wifi_connections(self) -> list[tuple[str, str, str]]:
        rc, out, _ = self._nmcli("-t", "-f", "NAME,TYPE", "con", "show")
        if rc != 0:
            return []
        result = []
        for line in out.splitlines():
            if not line.endswith(":802-11-wireless"):
                continue
            name = line.rsplit(":", 1)[0]
            fields = self._con_field(
                name,
                "connection.interface-name,802-11-wireless.ssid",
            )
            result.append(
                (
                    name,
                    fields[0] if fields else "",
                    fields[1] if len(fields) > 1 else "",
                )
            )
        return result

    def station_connections(self) -> list[tuple[str, str, bool]]:
        return self._station_connections(self.wifi_connections())

    def _station_connections(
        self,
        connections: Sequence[tuple[str, str, str]],
    ) -> list[tuple[str, str, bool]]:
        result = []
        for name, iface, ssid in connections:
            if iface != self.sta_iface:
                continue
            auto = self._con_field(name, "connection.autoconnect")
            result.append((name, ssid, bool(auto and auto[0] == "yes")))
        return result

    def station_connection_for(self, ssid: str) -> str:
        return next(
            (name for name, con_ssid, _ in self.station_connections() if con_ssid == ssid),
            "",
        )

    def _con_field_by_dev(self, iface: str, fields: str) -> list[str]:
        rc, out, _ = self._nmcli("-t", "-f", fields, "dev", "show", iface)
        if rc != 0:
            return []
        values = []
        for line in out.splitlines():
            head, _, tail = line.partition(":")
            if head.split("[")[0] in fields.split(","):
                values.append(tail.strip())
        return values

    def active_station_connection(self) -> str:
        fields = self._con_field_by_dev(self.sta_iface, "GENERAL.CONNECTION")
        return fields[0] if fields else ""

    def device_state(self, iface: str) -> int:
        values = self._con_field_by_dev(iface, "GENERAL.STATE")
        match = re.match(r"^(\d+)", values[0]) if values else None
        return int(match.group(1)) if match else -1

    def _iw_link(self, iface: str) -> dict[str, Any]:
        rc, out, _ = self._run(("iw", "dev", iface, "link"))
        info: dict[str, Any] = {}
        if rc != 0:
            return info
        signal = re.search(r"signal:\s*(-?\d+)\s*dBm", out)
        rate = re.search(r"tx bitrate:\s*([0-9.]+\s*\S+)", out)
        if signal:
            info["signal"] = int(signal.group(1))
        if rate:
            info["rate"] = rate.group(1).strip()
        return info

    def default_route(self) -> tuple[str, str]:
        rc, out, _ = self._run(("ip", "route", "show", "default"))
        if rc != 0:
            return "", ""
        for line in out.splitlines():
            fields = line.split()
            if "dev" not in fields:
                continue
            dev = fields[fields.index("dev") + 1]
            gateway = (
                fields[fields.index("via") + 1] if "via" in fields else ""
            )
            return dev, gateway
        return "", ""

    def uplink_pref(self) -> str:
        """Read the manual uplink preference (``auto`` / ``wifi`` / ``4g``)."""
        try:
            with open(self.uplink_pref_file, encoding="utf-8") as handle:
                value = handle.read().strip()
        except OSError:
            return "auto"
        return value if value in ("auto", "wifi", "4g") else "auto"

    def set_uplink_pref(self, mode: str) -> None:
        """Apply a manual uplink preference without restarting the hotspot."""
        if mode not in ("auto", "wifi", "4g"):
            raise WifiManagerError(
                "出网策略只支持 auto / wifi / 4g",
                status_code=400,
            )
        rc, out, err = self._run(
            ("bash", self.net_ap_script, "--uplink-pref", mode),
            timeout=150.0,
        )
        if rc != 0:
            detail = (err or out).strip()[-300:]
            raise WifiManagerError(f"切换出网策略失败: {detail}")

    def status(self) -> dict[str, Any]:
        connections = self.wifi_connections()
        ap_ssid = next(
            (
                ssid
                for name, _iface, ssid in connections
                if name == "sb-ap"
            ),
            "",
        )
        addrs = self._con_field_by_dev(self.ap_iface, "IP4.ADDRESS")
        ap_addr = addrs[0].split("/")[0] if addrs else ""

        sta_exists = self.iface_exists(self.sta_iface)
        connection = self.active_station_connection() if sta_exists else ""
        sta_ssid = ""
        if connection:
            fields = self._con_field(connection, "802-11-wireless.ssid")
            sta_ssid = fields[0] if fields else ""
        sta_active = sta_exists and self.device_state(self.sta_iface) == 100
        sta_addr = ""
        if sta_active:
            sta_addrs = self._con_field_by_dev(self.sta_iface, "IP4.ADDRESS")
            sta_addr = sta_addrs[0].split("/")[0] if sta_addrs else ""

        saved = [
            {
                "name": name,
                "ssid": ssid,
                "active": name == connection,
                "autoconnect": autoconnect,
            }
            for name, ssid, autoconnect in self._station_connections(connections)
        ]
        dev, gateway = self.default_route()
        kind, label = self._uplink_kind(dev)
        link = self._iw_link(self.sta_iface) if sta_active else {}
        return {
            "ap": {
                "iface": self.ap_iface,
                "active": self.device_state(self.ap_iface) == 100,
                "ssid": ap_ssid,
                "address": ap_addr,
            },
            "sta": {
                "iface": self.sta_iface,
                "exists": sta_exists,
                "active": sta_active,
                "connection": connection,
                "ssid": sta_ssid,
                "address": sta_addr,
                "signal": link.get("signal", 0),
                "rate": link.get("rate", ""),
                "saved": bool(sta_ssid)
                and any(item["ssid"] == sta_ssid for item in saved),
            },
            "uplink": {
                "iface": dev,
                "gateway": gateway,
                "kind": kind,
                "label": label,
            },
            "uplink_pref": self.uplink_pref(),
            "saved": saved,
        }

    def scan(self, *, rescan: bool = True) -> dict[str, Any]:
        if not self.iface_exists(self.sta_iface):
            return {
                "iface": self.sta_iface,
                "networks": [],
                "message": (
                    f"{self.sta_iface} 不存在，无法扫描"
                    "（可执行 deploy/net_ap.sh 重建，或先连接一次）"
                ),
            }
        args = [
            "-t",
            "--escape",
            "no",
            "-f",
            "IN-USE,SSID,SIGNAL,SECURITY",
            "dev",
            "wifi",
            "list",
            "ifname",
            self.sta_iface,
        ]
        if rescan:
            args.extend(("--rescan", "yes"))
        rc, out, err = self._nmcli(*args, timeout=self.scan_timeout)
        if rc != 0:
            raise WifiManagerError(
                f"扫描失败: {err or 'nmcli 返回码 ' + str(rc)}"
            )
        saved_ssids = {
            ssid
            for _name, ssid, _auto in self._station_connections(
                self.wifi_connections()
            )
        }
        best: dict[str, dict[str, Any]] = {}
        for line in out.splitlines():
            head, sep, rest = line.partition(":")
            tail = rest.rsplit(":", 2)
            if not sep or len(tail) != 3:
                continue
            ssid, signal_raw, security = tail
            ssid = ssid.strip()
            if not ssid or self.hotspot_re.match(ssid):
                continue
            try:
                signal = int(signal_raw)
            except ValueError:
                signal = 0
            item = {
                "ssid": ssid,
                "signal": signal,
                "security": security.strip(),
                "secure": bool(security.strip()),
                "in_use": head.strip() == "*",
                "saved": ssid in saved_ssids,
            }
            if ssid not in best or signal > best[ssid]["signal"]:
                best[ssid] = item
        networks = sorted(
            best.values(),
            key=lambda item: (not item["in_use"], -item["signal"]),
        )
        return {"iface": self.sta_iface, "networks": networks, "message": ""}

    def validate_credentials(self, ssid: str, password: str) -> None:
        if not ssid or len(ssid) > 32:
            raise WifiManagerError("WiFi 名称需为 1~32 个字符", status_code=400)
        if ssid.startswith("-"):
            raise WifiManagerError("WiFi 名称不能以 '-' 开头", status_code=400)
        if self.hotspot_re.match(ssid):
            raise WifiManagerError("不能连接本机设备热点", status_code=400)
        if password and not 8 <= len(password) <= 63:
            raise WifiManagerError(
                "WiFi 密码需为 8~63 个字符（开放网络留空）",
                status_code=400,
            )

    def connect(
        self,
        ssid: str,
        password: str = "",
        *,
        hidden: bool = False,
    ) -> str:
        self.validate_credentials(ssid, password)
        if not self.ensure_sta_vif():
            raise WifiManagerError(
                f"无线网卡 {self.sta_iface} 不可用，无法连接现场 WiFi"
            )
        name = self.station_connection_for(ssid)
        if not name:
            name = f"{self.connection_prefix}{ssid}"
            command = [
                "con",
                "add",
                "type",
                "wifi",
                "ifname",
                self.sta_iface,
                "con-name",
                name,
                "ssid",
                ssid,
                "connection.autoconnect",
                "yes",
            ]
            if password:
                command.extend(
                    (
                        "wifi-sec.key-mgmt",
                        "wpa-psk",
                        "wifi-sec.psk",
                        password,
                        "wifi-sec.psk-flags",
                        "0",
                    )
                )
            if hidden:
                command.extend(("802-11-wireless.hidden", "yes"))
            rc, _, err = self._nmcli(*command)
            if rc != 0:
                raise WifiManagerError(f"新建 WiFi 配置失败: {err}")

        settings = [
            "con",
            "mod",
            name,
            "connection.interface-name",
            self.sta_iface,
            "connection.autoconnect",
            "yes",
            "802-11-wireless.ssid",
            ssid,
        ]
        if password:
            settings.extend(
                (
                    "wifi-sec.key-mgmt",
                    "wpa-psk",
                    "wifi-sec.psk",
                    password,
                    "wifi-sec.psk-flags",
                    "0",
                )
            )
        if hidden:
            settings.extend(("802-11-wireless.hidden", "yes"))
        rc, _, err = self._nmcli(*settings)
        if rc != 0:
            raise WifiManagerError(f"更新 WiFi 配置失败: {err}")
        rc, _, err = self._nmcli(
            "con",
            "up",
            name,
            "ifname",
            self.sta_iface,
            timeout=self.connect_timeout,
        )
        if rc != 0:
            raise WifiManagerError(f"连接 {ssid} 失败: {err}")
        return name

    def disconnect(self, ssid: str = "", *, forget: bool = False) -> str:
        name = (
            self.station_connection_for(ssid)
            if ssid
            else self.active_station_connection()
        )
        if not name:
            suffix = f"「{ssid}」的" if ssid else ""
            raise WifiManagerError(
                f"没有找到{suffix}已保存的现场 WiFi",
                status_code=400,
            )
        if forget:
            rc, _, err = self._nmcli("con", "delete", name)
            if rc != 0:
                raise WifiManagerError(f"删除 WiFi 配置失败: {err}")
            return name
        if (
            self.device_state(self.sta_iface) == 100
            and self.active_station_connection() == name
        ):
            rc, _, err = self._nmcli("con", "down", name)
            if rc != 0:
                raise WifiManagerError(f"断开 WiFi 失败: {err}")
        rc, _, err = self._nmcli(
            "con",
            "mod",
            name,
            "connection.autoconnect",
            "no",
        )
        if rc != 0:
            raise WifiManagerError(f"关闭自动连接失败: {err}")
        return name


__all__ = ["NetworkManagerWifi", "WifiManagerError"]
