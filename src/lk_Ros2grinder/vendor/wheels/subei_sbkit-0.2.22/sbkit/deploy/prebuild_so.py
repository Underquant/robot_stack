#!/usr/bin/env python3
"""在车机上预编译 Cython .so 并拉回本地 —— 供「二进制包」打包使用。

背景：build.py 默认打的是**源码包**（包内 184 个明文 .py），车机收到后现场 Cython
编译成 .so 再删源码。这条路只在"编译成功"时才不留明文：cython_build.py 编译失败或
依赖缺失一律 exit(1)，update.sh 据此回滚，所以「编译失败 → 明文源码留在车上却报升级
成功」这个窗口已经不存在了。

本脚本把编译挪到发版流程里：借车机（aarch64 + 对应 Python 版本）编译**当前源码**一次，
产物拉回 dist/prebuilt-so/<版本>/，随后 build.py --from-prebuilt 打出只含 .so 的包，
车机侧不再编译后端 —— 发版更快，也少掉"车机上有没有 gcc / Cython"这个变量。

主包之外，sbRosPackage 下那 3 个 ament_python 包（sb_ros_log / robot_actions /
robot_path_follower）的业务 .py 也在同一次编译里编成 aarch64 .so（走 deploy/ros2/
cython_build_ros.py，与车机 update.sh 的保护步骤同一份脚本），包内不留明文；另两个
ament_cmake 包（interface_package / lidar_tilt_correction）的 .action / .cpp 是 ROS
构建系统的输入，编不了也替代不了，只能以源码随包，由车机 colcon 生成/编译。

用法:
  python deploy/prebuild_so.py                  # 按当前 VERSION 编译并拉回 + 自动打二进制包
  python deploy/prebuild_so.py --bump patch     # 先升版本再编译（该版本尚无预编产物，bump 这一步出的是源码包，
                                                #   随后被同名二进制包覆盖，不留回退件）
  python deploy/prebuild_so.py --no-pack        # 只拉回 .so，不自动打二进制包
  python deploy/prebuild_so.py --robot ROBOT_C  # 换机型（默认 deploy/config.py 的 CURRENT_ROBOT）
  python deploy/prebuild_so.py --keep           # 保留车机上的编译目录，便于排障
  python deploy/prebuild_so.py --publish        # 打完后把三件套传平台登记 OTA（默认不上传）
  python deploy/prebuild_so.py --ota-check      # 只问平台「这台车该不该升」（不编译、不触发）
  python deploy/prebuild_so.py --ota-upgrade    # 让平台给车机下发升级（⚠️ 会真的升车机）
  python deploy/prebuild_so.py --bump patch --publish --ota-upgrade   # 编→打→传→下发 一条龙

平台 OTA 三步（域名取 config/config.yaml 的 platform_http_host，路径 /api/RosDeviceOta/* 由协议 10 固定）:
  upload  传包并登记「待下发」记录   （--publish）
  check   问平台该设备有无可升级版本 （--ota-check，只读）
  upgrade 让平台给设备下发升级       （--ota-upgrade）
check / upgrade 都要 deviceNo + **车机当前版本**（不是本地要发的新版本，见 _read_device_version）。

产物:
  dist/prebuilt-so/<版本>/*.cpython-3XX-<arch>-linux-gnu.so   已 strip -g
  dist/prebuilt-so/<版本>/sbRosPackage/<包>/<模块>.cpython-*.so  ROS2 侧（同上，已 strip）
  dist/prebuilt-so/<版本>/PREBUILD.json                       构建元数据 + 每文件 sha256

注意：编译在车机的 ~/.so-build/ 下进行，与 /opt/robot-controller（生产目录）完全隔离 ——
不放生产目录会改变 .so 里嵌的编译路径字符串，这只影响 traceback 里显示的文件名，不影响运行。
"""
import argparse
import glob
import hashlib
import io
import json
import os
import re
import socket
import struct
import subprocess
import sys
import tarfile
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from datetime import datetime

sys.dont_write_bytecode = True
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")

import paramiko  # noqa: E402

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)

# 本文件落位后不在 sbkit 包内（资产树，装在 <工程>/deploy/），无法用相对导入。
# 工程根由环境变量 ROBOT_PROJECT_ROOT 注入，缺省回退到本文件上溯两层（<工程>/deploy/ → <工程>）。
_ENV_ROOT = os.environ.get("ROBOT_PROJECT_ROOT", "")


def project_root(cli_root: str = None) -> str:
    """工程根：命令行参数 > 环境变量 ROBOT_PROJECT_ROOT > 本文件上溯两层（历史默认）"""
    return os.path.abspath(cli_root or _ENV_ROOT or
                           os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


PROJECT_ROOT = project_root()
import config as _config  # noqa: E402
from cython_build import ROS_PROTECTED_PKGS, all_protected_modules  # noqa: E402

CURRENT_ROBOT = _config.CURRENT_ROBOT

# 车机侧 ROS2 源码保护脚本（compile 时上传到编译目录就地用；与 update.sh 用的是同一份）
_ROS_CYTHON = os.path.join(_SCRIPT_DIR, "ros2", "cython_build_ros.py")

_VALID_ROBOTS = ("ROBOT_A", "ROBOT_B", "ROBOT_C")
_VALID_BUMPS = ("major", "minor", "patch")


def _read_platform_http_host() -> str:
    """读 config/config.yaml 的 platform_http_host —— 平台 HTTP 域名的唯一来源

    与设备侧同源（sbkit.ros.config.PLATFORM_HTTP_HOST，协议 10 § 协议登记的配置键）：
    域名之下路径全由协议固定，本脚本不自行拼域名。口径与 build.py::read_robot_type 一致
    （去行内注释、剥引号、去尾斜杠）。
    """
    path = os.path.join(PROJECT_ROOT, "config", "config.yaml")
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        # 读不到 = 当「未配置」处理，交给 main() 里的守卫在真的要用平台接口时报错
        return ""
    m = re.search(r"(?m)^\s*platform_http_host\s*:\s*(.*)$", text)
    # 去掉行内 YAML 注释（该键后面常带说明），否则注释会被当成域名的一部分
    val = (m.group(1).split("#", 1)[0] if m else "").strip()
    if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
        val = val[1:-1]
    return val.strip().rstrip("/")


# 平台 HTTP 域名。必须 https：http 会被平台 307 跳到 https。
# 留空 = 关闭全部 HTTP 能力（协议 10 册），此时平台侧三步在 main() 里被守卫挡住。
PLATFORM_HTTP_HOST = _read_platform_http_host()
_PLATFORM_OTA_BASE = f"{PLATFORM_HTTP_HOST}/api/RosDeviceOta" if PLATFORM_HTTP_HOST else ""
PLATFORM_OTA_URL = f"{_PLATFORM_OTA_BASE}/upload"
PLATFORM_OTA_CHECK_URL = f"{_PLATFORM_OTA_BASE}/check"
PLATFORM_OTA_UPGRADE_URL = f"{_PLATFORM_OTA_BASE}/upgrade"
_PUBLISH_ATTEMPTS = 3

# 编译所需的最小源码集（与 build.py 打进包的一致；config/ 不参与编译，不带）
# 新主控的 Python 库是单个 sbkit 包（8 个子包在其内），不再有 app/sbCommon/sbRos/sbRosMqtt。
_SOURCE_ITEMS = ["setup.py", "VERSION", "sbkit"]

_ELF_MACHINE_AARCH64 = 0xB7
_ELF_MACHINE_NAMES = {0x03: "x86", 0x3E: "x86_64", 0xB7: "aarch64", 0x28: "arm"}

# 编译期回显过滤：114 个模块的 gcc/Cython 输出有几千行，终端只回显关键行，
# 其余整行进 dist/prebuild_so.log（不丢诊断信息，也不冲掉终端上下文）。
# (?<!-W) 是为了不把每条 gcc 命令行里的 -Werror=format-security 当成错误回显。
_INTEREST_RE = re.compile(r"building '|Cythonizing|(?<!-W)error|Error|ERROR|Traceback|failed")


def _log(msg, console=True):
    line = f"[prebuild] {msg}"
    if not console:
        fh = getattr(sys.stdout, "file", None)
        if fh is not None:
            fh.write(line + "\n")
            fh.flush()
        return
    print(line, flush=True)


def _die(msg):
    print(f"[ERROR]   {msg}", flush=True)
    sys.exit(1)


class _Tee:
    """终端 + 日志文件双写（日志落 dist/prebuild_so.log）"""

    def __init__(self, path):
        self.file = open(path, "w", encoding="utf-8", buffering=1)

    def write(self, data):
        self.file.write(data)
        self.file.flush()
        try:
            sys.__stdout__.write(data)
        except UnicodeEncodeError:
            enc = sys.__stdout__.encoding or "utf-8"
            sys.__stdout__.write(data.encode(enc, errors="replace").decode(enc))
        sys.__stdout__.flush()

    def flush(self):
        self.file.flush()

    def close(self):
        self.file.close()


# ── SSH ──

def _connect(robot):
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    last = None
    for attempt in range(1, 4):
        try:
            ssh.connect(robot["host"], robot["port"], robot["user"], robot["password"], timeout=15)
            return ssh
        except Exception as e:  # noqa: BLE001
            last = e
            if attempt < 3:
                _log(f"SSH 连接失败（第 {attempt} 次），5s 后重试: {e}")
                time.sleep(5)
    _die(f"SSH 连接 {robot['host']} 失败: {last}")


def _exec(ssh, cmd, timeout=120):
    _stdin, stdout, stderr = ssh.exec_command(cmd, timeout=timeout)
    out = stdout.read().decode("utf-8", errors="replace")
    err = stderr.read().decode("utf-8", errors="replace")
    rc = stdout.channel.recv_exit_status()
    return out, err, rc


def _run(ssh, cmd, timeout=120, quiet=False):
    """执行远端命令，失败即终止"""
    out, err, rc = _exec(ssh, cmd, timeout=timeout)
    if rc != 0:
        _die(f"远端命令失败 (rc={rc}): {cmd}\n{err.strip()}")
    if not quiet and out.strip():
        for line in out.strip().splitlines():
            _log(f"  | {line}")
    return out


def _run_stream(ssh, cmd, idle_timeout):
    """执行远端命令并回显 stdout+stderr（用于耗时编译）

    idle_timeout 是**空闲**超时（多久没有任何输出算卡死），不是总时长。
    只回显关键行，其余整行进日志文件 —— 114 个模块的编译输出几千行，全打出来只会
    冲掉终端上下文。完整日志见 dist/prebuild_so.log。
    """
    chan = ssh.get_transport().open_session()
    chan.settimeout(idle_timeout)
    chan.exec_command(cmd + " 2>&1")
    lines = []
    folded = 0
    try:
        for raw in chan.makefile("rb", -1):
            line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            lines.append(line)
            if _INTEREST_RE.search(line):
                _log(f"  | {line}")
            else:
                _log(f"  | {line}", console=False)
                folded += 1
                if folded % 300 == 0:
                    _log(f"  | ... 已折叠 {folded} 行非关键输出（完整日志见 dist/prebuild_so.log）")
    except (socket.timeout, OSError) as e:
        _die(f"编译输出 {idle_timeout}s 无新内容，判定卡死: {e}")
    rc = chan.recv_exit_status()
    chan.close()
    return rc, "\n".join(lines)


def _remote_home(ssh):
    """远端家目录的绝对路径

    `_run` 走 sshd 的 shell，`$HOME` 会被展开；但 `_upload_bytes` / `_download` 走 **SFTP**，
    SFTP 协议不做变量展开 —— 把 "$HOME/..." 交给它会按字面量在根下找一个名为 `$HOME` 的
    目录，得到 FileNotFoundError: [Errno 2]。2026-09-24 踩到：ROS2 侧编译因此整轮失败
    （主包那步用的是 /tmp 绝对路径，所以看不出问题）。凡是要交给 SFTP 的路径，都必须先
    经这里换成绝对路径。
    """
    sftp = paramiko.SFTPClient.from_transport(ssh.get_transport())
    try:
        return sftp.normalize(".")
    finally:
        sftp.close()


def _upload_bytes(ssh, data, remote_path):
    sftp = paramiko.SFTPClient.from_transport(ssh.get_transport())
    try:
        with sftp.file(remote_path, "wb") as fh:
            fh.write(data)
    finally:
        sftp.close()


def _download(ssh, remote_path, local_path):
    sftp = paramiko.SFTPClient.from_transport(ssh.get_transport())
    try:
        sftp.get(remote_path, local_path)
    finally:
        sftp.close()


def _read_device_no(ssh, robot):
    """读车机的硬件设备编号 —— 平台建档用的 key

    取 data/.device_no（中控首次启动时由 generate_device_no() 按硬件指纹生成并落盘的
    15 位编号）。注意这不是 config 里的 device_id（car_001/car_002），也不是 App 里的
    业务号；平台按它校验设备是否建档，传错会被直接拒。

    管道末端是 tr，rc 恒为 0 —— 换机器 / 还没首次启动时文件不存在，这里必须退化成空串
    让调用方走「请用 --device-no 指定」的提示，而不是被 _run 当远端命令失败直接终止
    （那会把后面真正要编译的流程一并带崩）。
    """
    for d in (robot["data_dir"], os.path.join(robot["install_dir"], "data")):
        out = _run(ssh, f"cat {d}/.device_no 2>/dev/null | tr -d '\\r'", quiet=True).strip()
        if out:
            return out
    return ""


def _read_device_version(ssh, robot):
    """读**车机上正在跑的**版本 —— 平台 /check 与 /upgrade 的 version 参数

    别拿本地 VERSION 顶上：平台是拿它跟目标版本比「该不该升」，传本地版本（发完版就等于
    目标版本）会得到「当前版本已是 X」，升级根本不下发。管道末端是 tr，rc 恒为 0，
    所以文件不存在时只是空输出，不会触发 _run 的失败终止。
    """
    version = _run(ssh, f"cat {robot['install_dir']}/VERSION 2>/dev/null | tr -d '\\r'",
                   quiet=True).strip()
    if not version:
        _die(f"未能从车机读到当前版本: {robot['install_dir']}/VERSION")
    return version


# ── 本地：组源码包 ──

def _tar_filter(tarinfo):
    """排除字节码/编译产物（远端要的是干净的 .py 源码树）"""
    parts = tarinfo.name.split("/")
    if "__pycache__" in parts:
        return None
    if tarinfo.name.endswith((".pyc", ".pyo", ".so", ".c")):
        return None
    return tarinfo


def _pack_sources():
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz") as tar:
        for item in _SOURCE_ITEMS:
            path = os.path.join(PROJECT_ROOT, item)
            if not os.path.exists(path):
                _die(f"源码项缺失: {item}")
            tar.add(path, arcname=item, filter=_tar_filter)
    return buf.getvalue()


# ── 校验 ──

def _elf_machine(path):
    """读 ELF header 的 e_machine（偏移 18，小端 2 字节）"""
    with open(path, "rb") as f:
        head = f.read(20)
    if len(head) < 20 or head[:4] != b"\x7fELF":
        return None
    return struct.unpack("<H", head[18:20])[0]


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _expected_modules():
    """受保护模块清单（相对 .py 路径）—— 与车机删源码用同一份，避免漂移

    含 ROS2 侧那 3 个 ament_python 包的模块：它们同样要预编成 .so（包内不留明文），
    少编一个，build.py 打二进制包时就该报错，而不是悄悄带着明文 .py 出厂。
    """
    return all_protected_modules(PROJECT_ROOT)


def _pack_ros_sources():
    """组 ROS2 侧源码包（只含 3 个 ament_python 包）

    interface_package / lidar_tilt_correction 是 ament_cmake（.action 生成 + C++ 编译），
    Cython 编不了，也不在这个包内 —— 它们始终以源码随 OTA 包由车机 colcon 处理。
    """
    buf = io.BytesIO()
    added = set()
    with tarfile.open(fileobj=buf, mode="w:gz") as tar:
        for rel in ROS_PROTECTED_PKGS:              # sbRosPackage/<pkg>/<pkg>
            pkg_root = os.path.dirname(rel)         # sbRosPackage/<pkg>
            if pkg_root in added:
                continue
            path = os.path.join(PROJECT_ROOT, *pkg_root.split("/"))
            if not os.path.isdir(path):
                _die(f"ROS 源码项缺失: {pkg_root}")
            tar.add(path, arcname=pkg_root, filter=_tar_filter)
            added.add(pkg_root)
    return buf.getvalue()


def _build_ros(ssh, version, dist_dir, so_dir, idle_timeout):
    """在编译机上把 ROS2 侧 3 个 ament_python 包预编成 .so，拉回并入 so_dir

    与主包共用同一台编译机（同一 python / glibc / EXT_SUFFIX），但编译方式不同：ROS 包用
    deploy/ros2/cython_build_ros.py（车机 update.sh 保护步骤用的就是它，两边口径一致），
    不走 setup.py build_ext —— 这些包各有一套 setup.py，没有统一的根 setup.py 可用。
    拉回的 .so 在 so_dir 内保持 sbRosPackage/<pkg>/<pkg>/<mod>.cpython-*.so 的相对路径，
    正好对上 build.py 的 apply_prebuilt_so 按「相对 PROJECT_ROOT 的模块路径」配对。
    返回远端编译目录（供清理）。
    """
    if not os.path.isfile(_ROS_CYTHON):
        _die(f"缺少 ROS2 源码保护脚本: {_ROS_CYTHON}")

    # 绝对路径: 下面 cython_build_ros.py 要经 SFTP 上传, SFTP 不展开 $HOME(见 _remote_home)
    remote_ros = f"{_remote_home(ssh)}/.so-build-ros/{version}"
    remote_tar = f"/tmp/so-ros-src-{int(time.time())}.tar.gz"
    remote_out = f"/tmp/so-ros-out-{version}.tar.gz"

    _log(f"ROS2 侧编译目录: {remote_ros}（只含 3 个 ament_python 包）")
    _run(ssh, f"rm -rf {remote_ros} && mkdir -p {remote_ros}")

    src_tar = _pack_ros_sources()
    _upload_bytes(ssh, src_tar, remote_tar)
    _log(f"  | ROS 源码 {len(src_tar)/1024:.0f} KB")
    _run(ssh, f"cd {remote_ros} && tar xzf {remote_tar} && rm -f {remote_tar}")
    with open(_ROS_CYTHON, "rb") as f:
        _upload_bytes(ssh, f.read(), f"{remote_ros}/cython_build_ros.py")

    pkgs = " ".join(f"{remote_ros}/{rel}" for rel in ROS_PROTECTED_PKGS)
    _log("ROS2 侧 Cython 编译中...")
    t0 = time.time()
    rc, _out = _run_stream(ssh, f"cd {remote_ros} && python3 cython_build_ros.py {pkgs}",
                           idle_timeout=idle_timeout)
    if rc != 0:
        _die(f"ROS2 侧 Cython 编译失败 (rc={rc})，编译目录保留在 {remote_ros} 供排障")
    _log(f"ROS2 侧编译完成，耗时 {time.time()-t0:.0f}s")

    _run(ssh, f"cd {remote_ros} && find . -name '*.cpython-*.so' -exec strip -g {{}} +")
    n_so = int(_run(ssh, f"cd {remote_ros} && find . -name '*.cpython-*.so' | wc -l",
                    quiet=True).strip() or 0)
    if n_so == 0:
        _die(f"ROS2 侧没编出任何 .so（见 {remote_ros}）")
    _log(f"  | {n_so} 个 .so")

    _run(ssh, f"cd {remote_ros} && find . -name '*.cpython-*.so' -print0 "
              f"| tar czf {remote_out} --null -T -")
    local_tar = os.path.join(dist_dir, f".so-ros-out-{version}.tar.gz")
    _download(ssh, remote_out, local_tar)
    _run(ssh, f"rm -f {remote_out}")
    with tarfile.open(local_tar, "r:gz") as tar:
        try:
            tar.extractall(so_dir, filter="data")
        except TypeError:  # Python < 3.12 无 filter 参数
            tar.extractall(so_dir)
    os.remove(local_tar)
    return remote_ros


def _check_artifacts(so_dir, ext_suffix, machine_name):
    """校验拉回的 .so 覆盖全部受保护模块、架构与 ABI tag 正确"""
    expected = _expected_modules()
    found = {}
    for path in glob.glob(os.path.join(so_dir, "**", "*.so"), recursive=True):
        rel = os.path.relpath(path, so_dir).replace(os.sep, "/")
        if not rel.endswith(ext_suffix):
            _die(f"ABI tag 不符（期望 *{ext_suffix}）: {rel}")
        found[rel[: -len(ext_suffix)] + ".py"] = path

    missing = [m for m in expected if m not in found]
    extra = [m for m in found if m not in expected]
    if missing:
        _die(f"预编产物缺少 {len(missing)} 个模块的 .so: {', '.join(missing[:8])}"
             + (" ..." if len(missing) > 8 else ""))
    if extra:
        _log(f"[WARN] 预编产物多出 {len(extra)} 个不在受保护清单里的 .so: {', '.join(extra[:5])}")

    expected_elf = _ELF_MACHINE_AARCH64 if machine_name == "aarch64" else None
    for mod_py, path in sorted(found.items()):
        machine = _elf_machine(path)
        name = _ELF_MACHINE_NAMES.get(machine, f"unknown({machine})")
        if name != machine_name:
            _die(f"架构不符: {mod_py} 是 {name}，期望 {machine_name}")
        if expected_elf is not None and machine != expected_elf:
            _die(f"架构不符: {mod_py}")
    return found


# ── 主流程 ──

def _read_version():
    with open(os.path.join(PROJECT_ROOT, "VERSION"), encoding="utf-8") as f:
        return f.read().strip()


def _legacy_args(legacy_model):
    """把 --legacy-model 透给 build.py（只换包内声明的单值 robot_type，白名单不变）"""
    return ["--legacy-model", legacy_model] if legacy_model else []


def _bump_version(bump, legacy_model=None):
    """调 build.py 自增版本（版本号逻辑只有一份，不在这里手抄）

    build.py 这时还没有本版本的预编产物，顺带出的是一份源码包 —— 它跟随后的二进制包
    **同名**（robot-controller-v<版本>.tar.gz），_pack_binary() 会把它覆盖掉，所以不要
    指望在 dist/ 里留下源码回退件；真要回退走车机端 update.sh --rollback（用 BACKUP_DIR）。
    """
    _log(f"调用 build.py --bump {bump} 自增版本...")
    cmd = [sys.executable, "-B", os.path.join(PROJECT_ROOT, "build.py"), "--bump", bump]
    r = subprocess.run(cmd + _legacy_args(legacy_model), cwd=PROJECT_ROOT)
    if r.returncode != 0:
        _die("build.py 版本自增失败")


def _pack_binary(legacy_model=None):
    """打二进制包（复用 build.py，版本号不变）"""
    _log("调用 build.py --from-prebuilt 打二进制包...")
    cmd = [sys.executable, "-B", os.path.join(PROJECT_ROOT, "build.py"), "--from-prebuilt"]
    r = subprocess.run(cmd + _legacy_args(legacy_model), cwd=PROJECT_ROOT)
    if r.returncode != 0:
        _die("build.py 打二进制包失败")


def _upload_ota_package(version, device_no):
    """把三件套上传到平台，登记一条「待下发」的 OTA 记录（--publish 才走这里）

    平台会校验上传的包与 .sha256 自声明值是否一致（响应里的 packageSha256 /
    declaredSha256），这里再比对一次本地值，避免半截包被当成好的登记上去。
    """
    pkg = os.path.join(PROJECT_ROOT, "dist", f"robot-controller-v{version}.tar.gz")
    parts = [pkg, pkg + ".sha256", pkg + ".sig"]
    for p in parts:
        if not os.path.isfile(p):
            _die(f"待上传文件缺失: {p}")

    boundary = "----sbota" + uuid.uuid4().hex
    body = bytearray()

    def _part_header(disposition):
        body.extend(f"--{boundary}\r\n{disposition}\r\n\r\n".encode())

    _part_header('Content-Disposition: form-data; name="deviceNo"')
    body.extend(device_no.encode() + b"\r\n")
    for p in parts:
        _part_header(f'Content-Disposition: form-data; name="files"; '
                     f'filename="{os.path.basename(p)}"\r\n'
                     f"Content-Type: application/octet-stream")
        with open(p, "rb") as f:
            body.extend(f.read())
        body.extend(b"\r\n")
    body.extend(f"--{boundary}--\r\n".encode())

    _log(f"上传平台: {PLATFORM_OTA_URL}")
    _log(f"  | deviceNo={device_no}，{len(body)/1048576:.1f} MB（三件套）")
    req = urllib.request.Request(
        PLATFORM_OTA_URL, data=bytes(body), method="POST",
        headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
    )

    # 平台偶发 TLS 层断连（实测首次大包约一半概率 SSLEOFError，紧接着重连就通），
    # 一次失败就让整轮编译白跑，故重试。业务拒绝（HTTP 200 + success=false）不重试
    # —— 那是确定性答复（如「设备未建档」），重试只是白等。
    payload = None
    reason = ""
    for attempt in range(1, _PUBLISH_ATTEMPTS + 1):
        try:
            with urllib.request.urlopen(req, timeout=600) as resp:
                payload = json.loads(resp.read().decode("utf-8", "replace"))
            break
        except urllib.error.HTTPError as e:
            detail = e.read().decode("utf-8", "replace")[:300]
            reason = f"HTTP {e.code} {detail}"
        except Exception as e:
            reason = f"{type(e).__name__}: {e}"
        _log(f"  | 第 {attempt}/{_PUBLISH_ATTEMPTS} 次失败: {reason}")
        if attempt < _PUBLISH_ATTEMPTS:
            time.sleep(5)
    if payload is None:
        _die(f"平台上传失败（重试 {_PUBLISH_ATTEMPTS} 次）: {reason}")

    if not payload.get("success"):
        _die(f"平台拒绝上传: {payload.get('message')}")

    data = payload.get("data") or {}
    local_sha = _sha256(pkg)
    if data.get("packageSha256") and data["packageSha256"] != local_sha:
        _die(f"平台侧 sha256 与本地不一致: 平台 {data['packageSha256']} / 本地 {local_sha}")
    _log(f"  | otaNo={data.get('otaNo')} 目标版本={data.get('targetVersion')} "
         f"状态={data.get('upgradeStatusName')} isNew={data.get('isNew')}")
    _log(f"  | 包地址: {data.get('packageUrl')}")
    _log(f"  | sha256 校验一致: {local_sha}")


def _http_json(target, verb):
    """单次调用 → (解析后的 JSON, HTTP 状态码, 失败原因)；JSON 为 None 表示这次没成"""
    req = urllib.request.Request(target, data=b"" if verb == "POST" else None, method=verb)
    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            return json.loads(resp.read().decode("utf-8", "replace")), None, ""
    except urllib.error.HTTPError as e:
        return None, e.code, f"HTTP {e.code} {e.read().decode('utf-8', 'replace')[:300]}"
    except Exception as e:  # noqa: BLE001
        return None, None, f"{type(e).__name__}: {e}"


def _ota_call(url, device_no, version, method="GET"):
    """调平台 OTA 接口（deviceNo / version 走 query）→ 解析后的 JSON

    三个坑都是实测踩出来的，别再「顺手改掉」：
      - 无 body 的 POST 会被前置网关拒成 411（要求 Content-Length），故 POST 一律带零长 body；
      - 接口文档给的方法不可信（/check 文档写 POST，实际只收 GET → 405），故首次 405 换另一种方法再试一次；
      - 404 是**路由不存在**（平台未部署该接口），换方法重试无意义，直接终止并说清楚。
    """
    target = f"{url}?{urllib.parse.urlencode({'deviceNo': device_no, 'version': version})}"
    verbs = [method, "POST" if method == "GET" else "GET"]
    code, reason = None, ""
    for idx, verb in enumerate(verbs):
        for attempt in range(1, _PUBLISH_ATTEMPTS + 1):
            payload, code, reason = _http_json(target, verb)
            if payload is not None:
                return payload
            if code == 404:
                _die(f"平台接口不存在（404，平台侧可能还没部署）: {target}")
            if code == 405:
                if idx + 1 < len(verbs):
                    _log(f"  | {verb} 被拒（405），换 {verbs[idx + 1]} 再试")
                break
            _log(f"  | {verb} 第 {attempt}/{_PUBLISH_ATTEMPTS} 次失败: {reason}")
            if attempt < _PUBLISH_ATTEMPTS:
                time.sleep(5)
    _die(f"平台接口调用失败（{reason}）: {target}")


def _ota_check(device_no, version):
    """问平台该设备有没有可升级版本（--ota-check）—— 只读，不触发任何升级动作"""
    payload = _ota_call(PLATFORM_OTA_CHECK_URL, device_no, version, method="GET")
    data = payload.get("data") or {}
    _log(f"平台检测: {payload.get('msg')}")
    _log(f"  | deviceNo={data.get('deviceNo')} 当前={data.get('currentVersion')} "
         f"目标={data.get('targetVersion')}")
    _log(f"  | hasUpgrade={data.get('hasUpgrade')} force={data.get('force')} "
         f"otaNo={data.get('otaNo')} upgradeStatus={data.get('upgradeStatus')}")
    if data.get("hasUpgrade"):
        _log(f"  | 包: {data.get('packageName')} {data.get('packageSize')}B")
        _log(f"  | sha256: {data.get('sha256')}")
        # 下载走一次性 ticket，过期要重新 check 换一张，所以别把这条 URL 存档
        _log(f"  | 下载: {data.get('url')}（{data.get('expiresAt')} 过期）")
    return payload


def _ota_upgrade(device_no, version):
    """让平台给该设备下发升级（--ota-upgrade）

    ⚠️ 这一步**真的会把车机升上去**（主控重启、数分钟内不可用），所以不并入 --publish，
    必须显式加 --ota-upgrade。version 与 /check 同口径 —— 传车机当前版本。
    """
    payload = _ota_call(PLATFORM_OTA_UPGRADE_URL, device_no, version, method="POST")
    _log(f"平台下发: {payload.get('msg')}")
    data = payload.get("data")
    if data:
        _log(f"  | {json.dumps(data, ensure_ascii=False)}")
    return payload


def main():
    parser = argparse.ArgumentParser(description="在车机上预编译 Cython .so 并拉回本地")
    parser.add_argument("--bump", choices=_VALID_BUMPS, help="先自增版本（major/minor/patch）再编译")
    parser.add_argument("--robot", choices=_VALID_ROBOTS, help="编译用的机型（默认 config.py 的 CURRENT_ROBOT）")
    parser.add_argument("--jobs", type=int, default=4, help="远端并行编译度（默认 4，与 cython_build 一致）")
    parser.add_argument("--timeout", type=int, default=1800, help="远端编译空闲超时秒数（默认 1800）")
    parser.add_argument("--keep", action="store_true", help="保留车机上的编译目录（默认删）")
    parser.add_argument("--no-pack", action="store_true", help="只拉回 .so，不自动打二进制包")
    parser.add_argument("--publish", action="store_true",
                        help="打完后把三件套上传平台登记 OTA（默认不上传）")
    parser.add_argument("--ota-check", action="store_true",
                        help="调平台 /check 问该设备有无可升级版本（只读；单独使用时跳过编译）")
    parser.add_argument("--ota-upgrade", action="store_true",
                        help="调平台 /upgrade 让平台给车机下发升级（⚠️ 会真的升车机；单独使用时跳过编译）")
    parser.add_argument("--device-no", help="平台设备编号（默认从车机 data/.device_no 读取）")
    parser.add_argument("--legacy-model",
                        help="只换包内声明的单值 robot_type，用于引导**尚未升级的老固件车**"
                             "（老 p09 只做等值比对，不认 robot_types 白名单）：现场有几种老固件机型就出几次，"
                             "如 --legacy-model robot_grinder_2h。白名单不变，所以引导包同时也是通用包。"
                             "出第二种机型不必重编：本轮的 .so 在 dist/prebuilt-so/<本轮版本>/，"
                             "再跑 python build.py --version <新版本> "
                             "--so-dir dist/prebuilt-so/<本轮版本> --legacy-model <机型>")
    args = parser.parse_args()

    if args.publish and args.no_pack:
        parser.error("--publish 要上传打包产物，不能与 --no-pack 同用")

    # 平台侧三步都要域名（平台 HTTP 能力关闭时不能走）；本地编译打包不受影响，故只在这三个开关下拦
    if (args.publish or args.ota_check or args.ota_upgrade) and not _PLATFORM_OTA_BASE:
        parser.error("config/config.yaml 未配置 platform_http_host（留空 = 关闭全部 HTTP 能力），"
                     "无法执行 --publish / --ota-check / --ota-upgrade")

    dist_dir = os.path.join(PROJECT_ROOT, "dist")
    os.makedirs(dist_dir, exist_ok=True)
    tee = _Tee(os.path.join(dist_dir, "prebuild_so.log"))
    old_stdout = sys.stdout
    sys.stdout = tee
    try:
        # --ota-check / --ota-upgrade 是**平台侧动作**，跟本次编译无关：单独用时跳过一次编译
        # （编一版要几分钟，对一次查询或下发纯属白等）；要和发版连跑就带上 --bump / --publish。
        if (args.ota_check or args.ota_upgrade) and not (args.bump or args.publish):
            _do_ota_only(args)
        else:
            _do_main(args, dist_dir)
    finally:
        sys.stdout.flush()
        sys.stdout = old_stdout
        tee.close()


def _do_ota_only(args):
    """只做平台侧动作（--ota-check / --ota-upgrade），不重编 .so"""
    robot = CURRENT_ROBOT if not args.robot else getattr(_config, args.robot)
    print("=" * 60, flush=True)
    print("  平台 OTA（本轮不做本地构建）", flush=True)
    print("=" * 60, flush=True)

    ssh = _connect(robot)
    try:
        device_no = args.device_no or _read_device_no(ssh, robot)
        if not device_no:
            _die("未能从车机读到设备编号（data/.device_no），请用 --device-no 指定")
        car_version = _read_device_version(ssh, robot)
    finally:
        ssh.close()
    _log(f"平台设备编号: {device_no}")
    _log(f"车机当前版本: {car_version}")

    if args.ota_check:
        _ota_check(device_no, car_version)
    if args.ota_upgrade:
        _ota_upgrade(device_no, car_version)


def _do_main(args, dist_dir):
    robot = CURRENT_ROBOT if not args.robot else getattr(_config, args.robot)
    started = time.time()
    device_no = args.device_no or ""
    car_version = ""

    if args.bump:
        _bump_version(args.bump, args.legacy_model)

    version = _read_version()
    so_dir = os.path.join(dist_dir, "prebuilt-so", version)

    print("=" * 60, flush=True)
    print(f"  预编译 Cython .so  v{version}", flush=True)
    print("=" * 60, flush=True)
    _log(f"编译机: {robot['user']}@{robot['host']}:{robot['port']}")

    ssh = _connect(robot)
    try:
        # 平台侧动作（--publish / --ota-*）要 deviceNo：趁 ssh 在手先取，缺了就现在失败（别等编译几分钟才报）
        if (args.publish or args.ota_check or args.ota_upgrade) and not device_no:
            device_no = _read_device_no(ssh, robot)
            if not device_no:
                _die("未能从车机读到设备编号（data/.device_no），请用 --device-no 指定")
            _log(f"平台设备编号: {device_no}")

        # --ota-* 的 version 参数是**车机当前版本**，不是本轮要发的新版本
        if args.ota_check or args.ota_upgrade:
            car_version = _read_device_version(ssh, robot)
            _log(f"车机当前版本: {car_version}")

        # ── 远端环境自检：宁可在编译前失败，也不要在车机侧留半份源码 ──
        out = _run(ssh, "uname -m; python3 -VV; ldd --version | head -1; "
                        "python3 -c \"import sysconfig;print('EXT_SUFFIX='+sysconfig.get_config_var('EXT_SUFFIX'))\"; "
                        "python3 -c \"import Cython;print('CYTHON='+Cython.__version__)\"; "
                        "gcc --version | head -1; "
                        "df -Pk $HOME | awk 'NR==2{print \"AVAIL_MB=\" int($4/1024)}'", quiet=True)
        facts = {}
        for line in out.splitlines():
            line = line.strip()
            if not line:
                continue
            _log(f"  | {line}")
            if line.startswith("EXT_SUFFIX="):
                facts["ext_suffix"] = line.split("=", 1)[1]
            elif line.startswith("CYTHON="):
                facts["cython"] = line.split("=", 1)[1]
            elif line.startswith("AVAIL_MB="):
                facts["avail_mb"] = int(line.split("=", 1)[1])
        if "ext_suffix" not in facts:
            _die("未能取到远端 EXT_SUFFIX，检查远端 python3")
        # Cython 生成的 .c + gcc 的 .o 临时占用可观，空间不够就现在失败
        if facts.get("avail_mb", 0) < 1500:
            _die(f"编译机 $HOME 可用空间仅 {facts.get('avail_mb')} MB，不足 1500 MB，先清理")
        machine_name = "aarch64" if "aarch64" in facts["ext_suffix"] else "unknown"
        if machine_name != "aarch64":
            _die(f"车机 EXT_SUFFIX 非 aarch64: {facts['ext_suffix']}")
        facts["machine"] = machine_name
        facts["python"] = next((l.strip() for l in out.splitlines() if l.strip().startswith("Python ")), "")
        facts["glibc"] = next((l.strip() for l in out.splitlines() if "GLIBC" in l), "")

        remote_dir = f"$HOME/.so-build/{version}"
        remote_tar = f"/tmp/so-src-{int(time.time())}.tar.gz"
        remote_out = f"/tmp/so-out-{version}.tar.gz"

        _log(f"远端编译目录: {remote_dir}（与 {robot['install_dir']} 完全隔离）")
        _run(ssh, f"rm -rf {remote_dir} && mkdir -p {remote_dir}")

        _log("上传源码...")
        src_tar = _pack_sources()
        _upload_bytes(ssh, src_tar, remote_tar)
        _log(f"  | 源码包 {len(src_tar)/1024:.0f} KB")
        _run(ssh, f"cd {remote_dir} && tar xzf {remote_tar} && rm -f {remote_tar}")

        _log(f"Cython 编译中（-j{args.jobs}，这是唯一耗时步骤）...")
        t0 = time.time()
        rc, _out = _run_stream(
            ssh,
            f"cd {remote_dir} && PYTHONDONTWRITEBYTECODE=1 python3 -B setup.py build_ext --inplace -j {args.jobs}",
            idle_timeout=args.timeout,
        )
        if rc != 0:
            _die(f"远端 Cython 编译失败 (rc={rc})，编译目录保留在 {remote_dir} 供排障")
        _log(f"编译完成，耗时 {time.time()-t0:.0f}s")

        # setuptools 的 build/ 是纯中间产物：build/lib.*/ 下是同一批 .so 的副本、
        # build/temp.*/ 是 .o。--inplace 已把 .so 放回源码树原位，build/ 只带来两处麻烦
        # —— 体积翻倍（300M vs 19M）、校验时把副本误报成「多出的模块」，编译成功即清掉。
        _run(ssh, f"rm -rf {remote_dir}/build")

        _log("strip -g ...")
        _run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' -exec strip -g {{}} +")
        n_so = int(_run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' | wc -l", quiet=True).strip() or 0)
        size_mb = _run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' -printf '%s\\n' | "
                            "awk '{s+=$1} END {printf \"%.1f\", s/1048576}'", quiet=True).strip()
        _log(f"  | {n_so} 个 .so，{size_mb} MB")

        _log("拉回本地...")
        _run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' -print0 "
                  f"| tar czf {remote_out} --null -T -")
        local_tar = os.path.join(dist_dir, f".so-out-{version}.tar.gz")
        _download(ssh, remote_out, local_tar)
        _run(ssh, f"rm -f {remote_out}")

        if os.path.isdir(so_dir):
            for old in glob.glob(os.path.join(so_dir, "**", "*.so"), recursive=True):
                os.remove(old)
        os.makedirs(so_dir, exist_ok=True)
        with tarfile.open(local_tar, "r:gz") as tar:
            try:
                tar.extractall(so_dir, filter="data")
            except TypeError:  # Python < 3.12 无 filter 参数
                tar.extractall(so_dir)
        os.remove(local_tar)

        # ── ROS2 侧：3 个 ament_python 包的业务 .py 同样预编成 .so ──
        #    与主包同一次编译、同一个 so_dir：build.py --from-prebuilt 按同一份
        #    all_protected_modules 清单把两边的明文 .py 一起换成 .so。
        ros_remote = _build_ros(ssh, version, dist_dir, so_dir, args.timeout)

        _log("校验产物...")
        found = _check_artifacts(so_dir, facts["ext_suffix"], facts["machine"])
        total = sum(os.path.getsize(p) for p in found.values())
        _log(f"  | {len(found)} 个模块齐全，{total/1048576:.1f} MB（已 strip）")

        manifest = {
            "version": version,
            "built_at": datetime.now().astimezone().isoformat(),
            "build_host": robot["host"],
            "python": facts.get("python", ""),
            "glibc": facts.get("glibc", ""),
            "cython": facts.get("cython", ""),
            "ext_suffix": facts["ext_suffix"],
            "jobs": args.jobs,
            "elapsed_sec": round(time.time() - started, 1),
            "total_bytes": total,
            "files": {mod_py: {"so": os.path.basename(p), "size": os.path.getsize(p), "sha256": _sha256(p)}
                      for mod_py, p in sorted(found.items())},
        }
        with open(os.path.join(so_dir, "PREBUILD.json"), "w", encoding="utf-8", newline="\n") as f:
            json.dump(manifest, f, indent=2, ensure_ascii=False)
        _log(f"构建元数据: {os.path.join('dist', 'prebuilt-so', version, 'PREBUILD.json')}")

        if not args.keep:
            _run(ssh, f"rm -rf {remote_dir} {ros_remote}")
    finally:
        ssh.close()

    print("=" * 60, flush=True)
    _log(f"预编完成: dist/prebuilt-so/{version}/  （总耗时 {time.time()-started:.0f}s）")

    if args.no_pack:
        _log(f"下一步: python build.py --from-prebuilt   # 打 v{version} 二进制包")
    else:
        _pack_binary(args.legacy_model)

    if args.publish:
        _upload_ota_package(version, device_no)

    # 平台侧动作按 check → upgrade 的先后执行：先确认平台确实判了「有新版本」，
    # 再让它下发（--ota-check 单独用时到上面那一步为止，不会有任何副作用）。
    if args.ota_check:
        _ota_check(device_no, car_version)
    if args.ota_upgrade:
        _ota_upgrade(device_no, car_version)


if __name__ == "__main__":
    sys.exit(main())
