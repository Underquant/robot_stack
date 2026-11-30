"""
设备唯一编号生成器

生成规则：
  - 15 位数字
  - 前缀 "90"
  - 后 13 位由硬件信息（MachineGUID / machine-id / MAC）哈希派生产生
  - 同一硬件上每次运行结果一致

支持平台：
  - Windows（HKLM\\SOFTWARE\\Microsoft\\Cryptography\\MachineGuid）
  - Linux（/etc/machine-id 或 /var/lib/dbus/machine-id）
  - macOS（/var/lib/dbus/machine-id）
  - 通用后备方案：首张网卡 MAC 地址的 MD5

使用方式：
  from sbkit.commonIot.device_no import generate_device_no, get_device_no
"""

import hashlib
import os
import platform
import struct

from ..common.config.config_utils import (
    get_config_path as _get_config_path,
    get_project_root,
)

_CACHE_FILE = None
_CACHED_NO = None


# ══════════════════════════════════════════════════════════════
#  硬件 UUID 采集
# ══════════════════════════════════════════════════════════════

def _get_uuid_linux() -> str | None:
    """从 Linux machine-id 获取硬件 UUID"""
    for path in ("/etc/machine-id", "/var/lib/dbus/machine-id"):
        try:
            with open(path, "r") as f:
                val = f.read().strip()
                if val:
                    return val
        except (FileNotFoundError, PermissionError, OSError):
            continue
    return None


def _get_uuid_windows() -> str | None:
    """从 Windows 注册表获取 MachineGUID"""
    try:
        import winreg
        key = winreg.OpenKey(
            winreg.HKEY_LOCAL_MACHINE,
            r"SOFTWARE\Microsoft\Cryptography",
        )
        val, _ = winreg.QueryValueEx(key, "MachineGuid")
        return val.strip()
    except Exception:
        pass

    # fallback: PowerShell
    try:
        import subprocess
        out = subprocess.check_output(
            ["powershell", "-NoProfile", "-Command",
             "(Get-CimInstance -Class Win32_ComputerSystemProduct).UUID"],
            stderr=subprocess.DEVNULL, timeout=5, text=True,
        )
        val = out.strip()
        if val:
            return val
    except Exception:
        pass

    return None


def _get_uuid_macos() -> str | None:
    """macOS 的 hardware UUID"""
    try:
        import subprocess
        out = subprocess.check_output(
            ["/usr/sbin/ioreg", "-rd1", "-c", "IOPlatformExpertDevice"],
            stderr=subprocess.DEVNULL, timeout=5, text=True,
        )
        for line in out.splitlines():
            if "IOPlatformUUID" in line:
                parts = line.split('"')
                if len(parts) >= 4:
                    return parts[3]
    except Exception:
        pass
    return None


def _get_mac_address() -> str | None:
    """获取首个非环回网卡 MAC 地址作为后备方案"""
    import uuid
    mac = uuid.getnode()
    if mac is not None and mac != 0:
        return mac_to_str(mac)
    return None


def mac_to_str(mac_int: int) -> str:
    """将整数 MAC 转为 xx:xx:xx:xx:xx:xx 格式"""
    return ":".join(f"{(mac_int >> (5 - i) * 8) & 0xff:02x}" for i in range(6))


# ══════════════════════════════════════════════════════════════
#  编号生成
# ══════════════════════════════════════════════════════════════

def _collect_hardware_fingerprint() -> str:
    """收集各类硬件指纹，拼接为一个字符串"""
    pieces = []

    system = platform.system()
    pieces.append(f"sys={system}")

    # 节点名
    node = platform.node()
    if node:
        pieces.append(f"node={node}")

    # 平台版本
    release = platform.release()
    if release:
        pieces.append(f"rel={release}")

    if system == "Linux":
        uuid = _get_uuid_linux()
        if uuid:
            pieces.append(f"uuid={uuid}")
    elif system == "Windows":
        uuid = _get_uuid_windows()
        if uuid:
            pieces.append(f"uuid={uuid}")
    elif system == "Darwin":
        uuid = _get_uuid_macos()
        if uuid:
            pieces.append(f"uuid={uuid}")

    # 后备：MAC 地址
    mac = _get_mac_address()
    if mac:
        pieces.append(f"mac={mac}")

    # 至少确保有内容
    if not pieces:
        pieces.append(f"fallback={os.urandom(8).hex()}")

    return "|".join(pieces)


def _derive_13_digit_number(fingerprint: str) -> str:
    """
    从指纹字符串派生 13 位数字

    流程：
      1. SHA-256 哈希指纹
      2. 取前 8 字节解析为 64 位无符号整数
      3. 取模 10^13 保证不超过 13 位
      4. 左补零到 13 位
    """
    digest = hashlib.sha256(fingerprint.encode("utf-8")).digest()
    # 取前 8 字节（64 位整数）
    num = struct.unpack(">Q", digest[:8])[0]
    # 限制到 13 位以内
    num %= 10 ** 13
    # 补零到 13 位
    return f"{num:013d}"


def generate_device_no() -> str:
    """
    生成 15 位硬件绑定设备编号（格式: 90 + 13位数字）

    返回值示例: "901234567890123"
    """
    global _CACHED_NO, _CACHE_FILE

    if _CACHED_NO is not None:
        return _CACHED_NO

    # 尝试从缓存文件读取（避免每次启动都重新计算）
    # 用项目 data/ 目录下的 .device_no 文件缓存
    _data_dir = _get_config_path("dir_data", os.path.join(get_project_root(), "data"))
    _CACHE_FILE = os.path.join(_data_dir, ".device_no")
    if os.path.isfile(_CACHE_FILE):
        try:
            with open(_CACHE_FILE, "r") as f:
                val = f.read().strip()
                if val and val.startswith("90") and len(val) == 15 and val.isdigit():
                    _CACHED_NO = val
                    return _CACHED_NO
                elif val and len(val) == 15 and val.isdigit():
                    # 已有编号但不以 90 开头 → 保留原值
                    _CACHED_NO = val
                    return _CACHED_NO
        except (FileNotFoundError, PermissionError, OSError):
            pass

    # 重新生成
    fingerprint = _collect_hardware_fingerprint()
    suffix = _derive_13_digit_number(fingerprint)
    device_no = f"90{suffix}"

    # 写入缓存文件
    try:
        os.makedirs(_data_dir, exist_ok=True)
        with open(_CACHE_FILE, "w") as f:
            f.write(device_no)
    except (PermissionError, OSError):
        pass

    _CACHED_NO = device_no
    return device_no


def get_device_no() -> str:
    """获取缓存的设备编号，等价于 generate_device_no()"""
    return generate_device_no()
