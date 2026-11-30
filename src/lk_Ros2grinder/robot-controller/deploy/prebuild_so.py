#!/usr/bin/env python3
"""在车机上全量编译 Cython .so 并拉回本地，随后出二进制包 —— 发版流水线的起点。

打包形态只有一种：**二进制包**。受保护模块（app / sbCommon / sbRos / sbRosMqtt 与
sbRosPackage 下 3 个 ament_python 包）一律由本脚本在编译机上全量编成 aarch64 .so，
包内不留明文 .py，车机侧不再编译后端；也没有"退回源码包"的开关。

全量的含义：每次 `rm -rf` 车机编译目录、重传全部源码、所有模块重编（-j 只是并行加速），
不复用上一次的 .o/.so —— 增量复用会把"某个模块没编进去"变成只有到车上才暴露的问题。

主包之外，另外两个 ament_cmake 包（interface_package / lidar_tilt_correction）的
.action / .cpp 是 ROS 构建系统的输入，编不了也替代不了，只能以源码随包，由车机 colcon
生成/编译 —— 这是整条链上唯一在车机发生的编译动作。

用法:
  python deploy/prebuild_so.py                  # 按当前 VERSION 全量编译 + 拉回 + 出二进制包
  python deploy/prebuild_so.py --bump patch     # 先升版本（只改版本号，不出包）再全量编译
  python deploy/prebuild_so.py --no-pack        # 只拉回 .so，不自动出包
  python deploy/prebuild_so.py --with-hl-ws     # 顺带拉回 hl_ws/install + ws_livox/install + usr-local/（Livox-SDK2），随 OTA 包内嵌下发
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
  dist/prebuilt-so/<版本>/*.cpython-3XX-<arch>-linux-gnu.so   已 strip --strip-unneeded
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
PROJECT_ROOT = os.path.dirname(_SCRIPT_DIR)
sys.path.insert(0, _SCRIPT_DIR)
import config as _config  # noqa: E402
import ws_fingerprint  # noqa: E402
from cython_build import ROS_PROTECTED_PKGS, all_protected_modules  # noqa: E402

CURRENT_ROBOT = _config.CURRENT_ROBOT

# 车机侧 ROS2 源码保护脚本（compile 时上传到编译目录就地用；与 update.sh 用的是同一份）
_ROS_CYTHON = os.path.join(_SCRIPT_DIR, "ros2", "cython_build_ros.py")

# CURRENT_ROBOT 也是合法取值：ota_release.py 用它当默认值透传过来（指向 config.py 当前配置）
_VALID_ROBOTS = ("CURRENT_ROBOT", "ROBOT_A", "ROBOT_B", "ROBOT_C", "ROBOT_D")
_VALID_BUMPS = ("major", "minor", "patch")


def _read_platform_http_host() -> str:
    """读 config/config.yaml 的 platform_http_host —— 平台 HTTP 域名的唯一来源

    与设备侧同源（sbRos.config.PLATFORM_HTTP_HOST，协议 10 § 协议登记的配置键）：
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
_SOURCE_ITEMS = ["setup.py", "VERSION", "app", "business", "sbRosMqtt"]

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


def _run_detached_compile(robot, remote_dir, version, jobs, timeout):
    """在车机上把「cythonize + build_ext」放进 setsid 独立会话跑，本地只轮询 rc 标记。

    为什么需要：现场车机走 WiFi 热点，gcc 一上来链路就容易被踢（2026-10-25 连续两次
    都在刚进入 build_ext 的瞬间报 `Socket exception ... (10054)`）。编译进程原本挂在
    SSH 会话上，链路一断就前功尽弃、还得从头再来。setsid 后进程脱离会话，断线只影响
    轮询 —— 重连接着等就行。

    返回远端 build_ext 的退出码（超时返回 -1）。
    """
    tag = f"so-build-{version}"
    logf = f"/tmp/{tag}.log"
    marker = f"/tmp/{tag}.rc"
    body = (f"cd {remote_dir} && "
            "PYTHONDONTWRITEBYTECODE=1 python3 -B setup.py cythonize && "
            f"PYTHONDONTWRITEBYTECODE=1 python3 -B setup.py build_ext --inplace -j {jobs}")
    ssh = _connect(robot)
    try:
        _run(ssh, f"rm -f {logf} {marker}")
        # 全部 fd 重定向，否则 sshd 会等子进程关掉通道、远端进程挂不住
        _run(ssh, f"setsid nohup bash -c '{body} > {logf} 2>&1; echo $? > {marker}' "
                  "> /dev/null 2>&1 < /dev/null &", timeout=60)
    finally:
        ssh.close()

    t0 = time.time()
    shown = ""
    while True:
        if time.time() - t0 > timeout:
            _log(f"  | 轮询超时（{timeout}s），编译可能仍在车机上跑: {logf}")
            return -1
        time.sleep(20)
        try:
            poll = paramiko.SSHClient()
            poll.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            poll.connect(robot["host"], robot["port"], robot["user"],
                         robot["password"], timeout=15)
        except Exception:  # noqa: BLE001
            continue      # 链路抖了一下，编译在车机上照跑，继续等
        try:
            out, _err, _rc = _exec(
                poll, f"cat {marker} 2>/dev/null; tail -n 1 {logf} 2>/dev/null", timeout=30)
        except Exception:  # noqa: BLE001
            continue
        finally:
            try:
                poll.close()
            except Exception:  # noqa: BLE001
                pass
        lines = [l.strip() for l in out.splitlines() if l.strip()]
        if lines and lines[0].isdigit():
            tail = lines[1] if len(lines) > 1 else ""
            _log(f"  | 编译结束 rc={lines[0]}  {tail[:120]}")
            return int(lines[0])
        tail = lines[0] if lines else ""
        if tail and tail != shown:
            _log(f"  | {tail[:160]}")
            shown = tail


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


def _strip_sos(ssh, remote_dir):
    """远端 .so 去局部符号（strip --strip-unneeded）+ 去编译器指纹（.comment）

    原先只做 strip -g（仅删调试段），symtab 原样保留 —— Cython 生成的
    `__pyx_doc_<模块>_<行号>_<函数名>` 等局部符号会随包出厂，逆向者 nm 一跑就拿到
    「函数清单 + 源码行号」（实测 lifespan.so 留 713 个局部符号）。--strip-unneeded 只保留
    动态加载必需的符号，PyInit_* 在 .dynsym 里，import 不受影响。
    .comment 里是 GCC 版本指纹，strip 不动它，用 objcopy 单独去；对没有该段的文件会告警，
    用 || true 兜住，不让它把整轮编译拖失败。
    注意 objcopy **必须逐文件**（-exec ... {} \\;），不能像 strip 那样用 {} + 批量：
    strip 接受多文件，而 objcopy 的用法是 `objcopy [选项] 输入 [输出]`，一次塞进多个文件会报
    「用法」错误并整体失败（.comment 一个都删不掉，且 rc 非 0 被 || true 吞掉，无声）。
    """
    _run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' -exec strip --strip-unneeded {{}} +")
    _run(ssh, f"cd {remote_dir} && find . -name '*.cpython-*.so' -exec objcopy "
              f"--remove-section=.comment {{}} \\; 2>/dev/null || true")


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


# ── 本地：组源码归档（上传给编译机用，不是发布物）──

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
    """组 ROS2 侧源码归档（只含 3 个 ament_python 包）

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

    _strip_sos(ssh, remote_ros)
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


# ── 编译机侧：收集 /usr/local 下的第三方库（Livox-SDK2 / Pangolin）到 stage/usr-local ──
#  __STAGE__ 由调用方替换成 stage 根目录。
#  · Livox-SDK2 是硬性要求：livox_ros_driver2 运行期 dlopen liblivox_lidar_sdk_shared.so
#    （不是 DT_NEEDED），缺了驱动秒退；脚本末尾 test 不到就以非 0 退出，由调用方报错。
#  · Pangolin 可选：新镜像用 apt 的 ros-humble-pangolin，/usr/local 里有时才顺带带上。
_USR_LOCAL_COLLECT_SH = r"""#!/bin/bash
set -e
STAGE="__STAGE__"
mkdir -p "$STAGE/usr-local/lib" "$STAGE/usr-local/include"
for _f in /usr/local/lib/liblivox_lidar_sdk_shared.so /usr/local/lib/liblivox_lidar_sdk_static.a; do
    if [ -f "$_f" ]; then
        cp -aL "$_f" "$STAGE/usr-local/lib/"
    fi
done
for _h in livox_lidar_api.h livox_lidar_cfg.h livox_lidar_def.h; do
    if [ -f "/usr/local/include/$_h" ]; then
        cp -aL "/usr/local/include/$_h" "$STAGE/usr-local/include/"
    fi
done
for _f in /usr/local/lib/libpango_*.so*; do
    if [ -e "$_f" ]; then
        cp -aL "$_f" "$STAGE/usr-local/lib/"
    fi
done
if [ -d /usr/local/include/pangolin ]; then
    cp -aL /usr/local/include/pangolin "$STAGE/usr-local/include/"
fi
test -f "$STAGE/usr-local/lib/liblivox_lidar_sdk_shared.so"
"""


# ── 编译机侧：把 install 里的 .egg-link 落成实体（在 stage 副本上做，不动现场工作区）──
#  $1 = 现场 install 目录  $2 = stage 根（产物 $2/hl_ws/install）
#  只拷两个包，不拷 build/ 与源码树 —— 「只发 install 成品」这条口径靠这里成立。
_EGG_LINK_MATERIALIZE_SH = r"""#!/bin/bash
# .egg-link → 实体：拷 *.egg-info（元数据）与 top_level.txt 里列的包目录（代码）到同目录，
# 再删掉 egg-link 本身。缺元数据或缺代码都算失败 —— 宁可打包失败，也不要出个上车才炸的载荷。
set -u
SRC="$1"; STAGE="$2"
rm -rf "$STAGE"
mkdir -p "$STAGE/hl_ws" || exit 1
cp -a "$SRC" "$STAGE/hl_ws/install" || exit 1

n_ok=0; n_bad=0
find "$STAGE/hl_ws/install" -name '*.egg-link' -type f > "$STAGE/.egglinks"
while IFS= read -r link; do
    tgt=$(sed -n '1p' "$link" 2>/dev/null)
    d=$(dirname "$link")
    name=$(basename "$link" .egg-link)
    if [ -z "$tgt" ] || [ ! -d "$tgt" ]; then
        printf 'DANGLING %s -> %s\n' "$name" "${tgt:-<空>}"
        n_bad=$((n_bad + 1))
        continue
    fi
    egg=$(ls -d "$tgt"/*.egg-info 2>/dev/null | head -n 1)
    got_meta=0; got_code=0
    if [ -n "$egg" ] && [ -d "$egg" ]; then
        cp -a "$egg" "$d"/ && got_meta=1
        if [ -f "$egg/top_level.txt" ]; then
            while IFS= read -r top; do
                top=$(printf '%s' "$top" | tr -d ' \t\r')
                [ -n "$top" ] || continue
                if [ -e "$tgt/$top" ]; then
                    cp -a "$tgt/$top" "$d"/ && got_code=1
                else
                    printf 'NOCODE %s: 缺 %s\n' "$name" "$top"
                fi
            done < "$egg/top_level.txt"
        fi
    fi
    if [ "$got_meta" -eq 0 ] || [ "$got_code" -eq 0 ]; then
        printf 'INCOMPLETE %s -> %s (meta=%s code=%s)\n' "$name" "$tgt" "$got_meta" "$got_code"
        n_bad=$((n_bad + 1))
        continue
    fi
    rm -f "$link"
    # package.dsv 里还留着 3 行指向 ../../build/<包名>/share/<包名>/hook/pythonpath_develop.*
    # （develop 模式往 PYTHONPATH 塞 build/<包名> 的 hook）。build/ 不随包出厂，这几行会让
    # 车机上 local_setup.bash 打印 "not found: ..."，正是当初把真正故障掩盖住的那句噪声。
    # 代码已经落到 site-packages，该 hook 本就多余，直接删掉这几行。
    pkgroot=$(cd "$d/../../.." 2>/dev/null && pwd)
    dsv=$(ls "$pkgroot"/share/*/package.dsv 2>/dev/null | head -n 1)
    if [ -n "$dsv" ]; then
        before=$(wc -l < "$dsv")
        sed -i '/\/build\//d' "$dsv"
        after=$(wc -l < "$dsv")
        printf 'DSV %s  %s 行 -> %s 行\n' "${dsv#$STAGE/hl_ws/install/}" "$before" "$after"
    fi
    n_ok=$((n_ok + 1))
    printf 'OK %s -> %s\n' "$name" "$tgt"
done < "$STAGE/.egglinks"
rm -f "$STAGE/.egglinks"

left=$(find "$STAGE/hl_ws/install" -name '*.egg-link' -type f | wc -l)
printf 'SUMMARY ok=%s bad=%s left=%s\n' "$n_ok" "$n_bad" "$left"
[ "$n_bad" -eq 0 ] && [ "$left" -eq 0 ]
"""


def _newest_mtime(ssh, path, find_expr="", prune=()):
    """车机上某目录里最新文件的 mtime（epoch 秒）

    find_expr 非空时只算匹配的文件；prune 里的目录（构建产物）整棵跳过 ——
    hl_ws 是非标准布局（源码直接放工作区根下，没有 src/），ws_livox 才是 src/，
    所以判新鲜度只能扫整棵树再排除 install/build/log。
    """
    prefix = " ".join(f"-path '{d}' -prune -o" for d in prune)
    cond = f"\\( {find_expr} \\) -type f" if find_expr else "-type f"
    out = _run(ssh, f"find {path} {prefix} {cond} -printf '%T@\\n' 2>/dev/null "
                    "| sort -n | tail -1", quiet=True).strip()
    try:
        return float(out.splitlines()[-1]) if out else 0.0
    except ValueError:
        return 0.0


def _remote_ws_path(ssh, name):
    """在编译机上探测外部 ROS 工作区（含 install/setup.bash），找不到返回空串"""
    home = _remote_home(ssh)
    candidates = [f"{home}/{name}", f"/home/linaro/{name}", f"/home/ubuntu/{name}", f"/opt/{name}"]
    for cand in candidates:
        if _run(ssh, f"[ -f {cand}/install/setup.bash ] && echo {cand} || true",
                quiet=True).strip():
            return cand
    return ""


def _prev_payload_tar(version, need_ws):
    """在 dist/ws-payload 里找一份含 need_ws 全部成员的上一版归档（版本从高到低试）

    只认 tar.gz 里确实带 `<ws>/install/setup.bash` 的归档 —— 缺这个成员的包铺到车上
    等于把工作区换坏。找不到返回 None（调用方据此拒绝发版）。
    """
    payload_dir = os.path.join(PROJECT_ROOT, "dist", "ws-payload")
    if not os.path.isdir(payload_dir):
        return None
    candidates = []
    for name in os.listdir(payload_dir):
        m = re.fullmatch(r"v(\d+(?:\.\d+)*)\.tar\.gz", name)
        if not m or m.group(1) == version:
            continue
        try:
            key = tuple(int(x) for x in m.group(1).split("."))
        except ValueError:
            continue
        candidates.append((key, name))
    for _key, name in sorted(candidates, reverse=True):
        path = os.path.join(payload_dir, name)
        try:
            with tarfile.open(path, "r:gz") as tar:
                names = set(tar.getnames())
        except (OSError, tarfile.TarError):
            continue
        if all(f"{ws}/install/setup.bash" in names for ws in need_ws):
            return path
    return None


def _resolve_rebuilt(spec):
    """把 --rebuilt 解析成「本次真正重编过的工作区」集合（hl_ws / ws_livox）

    auto 按源码指纹判断，与 deploy/ota_release.py 的口径一致；手动跑时不用记上次编了哪份。
    """
    spec = (spec or "auto").strip().lower()
    if spec == "all":
        return {"hl_ws", "ws_livox"}
    if spec in ("none", ""):
        return set()
    if spec != "auto":
        items = {s.strip() for s in spec.split(",") if s.strip()}
        unknown = items - {"hl_ws", "ws_livox"}
        if unknown:
            _die(f"--rebuilt 取值无法识别: {'、'.join(sorted(unknown))}"
                 "（可用 hl_ws,ws_livox / all / none / auto）")
        return items
    targets, reason = ws_fingerprint.decide(PROJECT_ROOT)
    rebuilt = set()
    if "hl_ws" in targets:
        rebuilt.add("hl_ws")
    if "livox" in targets:
        rebuilt.add("ws_livox")
    _log(f"重编范围（源码指纹）: {','.join(sorted(rebuilt)) or '无'}（{reason}）")
    return rebuilt


def _remote_extract_member(ssh, remote_tar, stage, prev_stage, ws):
    """把上一版归档里的 <ws>/install 解到 prev_stage，再挪进 stage/<ws>/install"""
    _run(ssh, f"mkdir -p {prev_stage} && tar xzf {remote_tar} -C {prev_stage} {ws}/install")
    _run(ssh, f"rm -rf {stage}/{ws}/install && mkdir -p {stage}/{ws} "
              f"&& mv {prev_stage}/{ws}/install {stage}/{ws}/install")


def _pack_ws_payload(ssh, robot, version, dist_dir, allow_stale=False, rebuilt=None):
    """从编译机拉回 hl_ws/install + ws_livox/install 成品，供 build.py 内嵌进 OTA 包根级

    产物：dist/ws-payload/v<版本>.tar.gz（成员路径 `hl_ws/install/...` +
    `ws_livox/install/...` + `usr-local/...`）+ 同名 .json 清单
    （版本 / 大小 / sha256 / 来源）。
    build.py 打同版本包时按清单自动内嵌，车机侧 update.sh 解包后：
      · hl_ws/install 整份覆盖 ~/hl_ws/install（旧目录先备份，失败随主包回滚）；
      · ws_livox/install 整份覆盖 ~/ws_livox/install —— 雷达驱动（livox_ros_driver2）
        与 FAST-LIO 的二进制/配置都在这里，OTA 不带它，驱动与建图算法的改动就永远
        到不了已经在用的车（旧口径「只在缺失时补」只覆盖得到裸板首装）。
        现场标定值（雷达 config json / launch、FAST-LIO mid360.yaml）由 update.sh 回填。

    **必须在 _pack_binary() 之前调用**：清单晚于打包写出，包里就不含工作区成品
    （build.py 会直接报错「缺 v<版本> 的工作区载荷清单」，不会静默打出一个没载荷的包）。

    只打 install/：src/ 是编译机源码，既不必要也不该随包出厂（成品车历来只有 install）。

    **未重编的那一份不从编译机现场目录取**：编译机上的 install 会随重编、现场标定回填而
    变化，不是可复现的发版基准。`rebuilt` 是本次真正重编过的工作区；不在其中的那一份
    一律从 dist/ws-payload 里带 sha256 的上一版归档解出成员，归档里也没有就拒绝发版。

    **必须解引用软链（tar czhf）**：工作区若按 `colcon build --symlink-install` 构建，
    install/ 里大量是**绝对路径**软链（指向编译机 build/ 与 src/），照原样打包只有几 MB，
    到车机上全是断链 —— 落位“成功”但 lightning / 雷达驱动起不来。解引用后载荷是自包含实体文件。

    **`.egg-link` 必须落成实体（tar -h 解不掉它）**：setuptools develop 模式装的 Python
    包（`boustrophedon_navigation`、`grinder_remote`）在 install 的 site-packages 里只有
    一个**纯文本指针** `<包名>.egg-link`，内容是 `/home/linaro/hl_ws/build/<包名>` ——
    包代码本体和 `*.egg-info` 都在 `build/` 里。它既不是软链（`tar -h` / `find -type l`
    都碰不到），车机上也读不到 build/，于是 console script 包装器查包元数据直接抛
    `importlib.metadata.PackageNotFoundError: No package metadata was found for
    boustrophedon-navigation`，`simple_mapper` 退出码 1，点建图秒失败。
    2026-10-25 90 号车实测：v2.1.52 的 ws-payload 就是这种形态 —— 605 个成员全在
    install/ 下、0 软链，却仍含 2 个指向 build/ 的 egg-link，铺上去简单建图必挂。
    """
    rebuilt = set(rebuilt if rebuilt is not None else ("hl_ws", "ws_livox"))
    src = _remote_ws_path(ssh, "hl_ws") if "hl_ws" in rebuilt else ""
    if "hl_ws" in rebuilt and not src:
        _die("编译机上找不到可用的 hl_ws（~/hl_ws、/home/linaro/hl_ws、/home/ubuntu/hl_ws、"
             "/opt/hl_ws 都没有 install/setup.bash）")
    lv = _remote_ws_path(ssh, "ws_livox") if "ws_livox" in rebuilt else ""
    if "ws_livox" in rebuilt and not lv:
        _die("编译机上找不到可用的 ws_livox（install/setup.bash）—— OTA 包必须带雷达驱动/"
             "FAST-LIO 成品。先在编译机 colcon build ws_livox，或删掉本开关并显式 --no-ws-payload")

    # 未重编的那一份：只从上一版归档取（不从编译机现场目录捞）
    from_archive = [ws for ws in ("hl_ws", "ws_livox") if ws not in rebuilt]
    prev_tar = ""
    if from_archive:
        found = _prev_payload_tar(version, from_archive)
        if not found:
            _die(f"本次没有重编 {'、'.join(from_archive)}，dist/ws-payload 里也没有含该份的"
                 "上一版归档 —— 拒绝从编译机现场目录取未重编的成品（那样发出去的包不可复现）。"
                 "先在编译机重编（python deploy/rebuild_ws.py --all）再发版")
        prev_tar = found
        _log(f"{'、'.join(from_archive)} 未重编：成员取自上一版归档 {os.path.basename(found)}")

    _src_desc = []
    for _name, _path in (("hl_ws", src), ("ws_livox", lv)):
        _src_desc.append(f"{_name}={_path}/install" if _path
                         else f"{_name}=archive:{os.path.basename(prev_tar)}")
    _log("工作区载荷来源: " + " + ".join(_src_desc))

    # ── 新鲜度检查：install/ 不能比源码树旧 ──
    #   本函数只把编译机上现成的 install/ 打走，**不触发 colcon build**。现场改了
    #   hl_ws / ws_livox 源码却忘了重新构建时，打出去的是「新后端 + 旧定位/旧驱动」，
    #   而且全程没有任何提示。按 mtime 判一下：源码里最新的代码/配置比 install 里最新
    #   成员还新，就是没重编（install 由 colcon 拷贝/编译产生，正常应不早于源码）。
    #   源码树按「整棵树排除 install/build/log」算 —— hl_ws 没有 src/，包就放在根下。
    #   只认代码与构建配置：`*.txt` 不能算（FAST-LIO 会往 src/FAST_LIO_ROS2/Log/ 写
    #   运行日志，全是 .txt，一跑建图就比 install 新，天天误报）。
    _src_expr = ("-name '*.py' -o -name '*.cpp' -o -name '*.cc' -o -name '*.c' "
                 "-o -name '*.h' -o -name '*.hpp' -o -name '*.xml' -o -name '*.yaml' "
                 "-o -name '*.yml' -o -name '*.json' -o -name 'CMakeLists.txt'")
    _stale = []
    for _name, _path in ((n, p) for n, p in (("hl_ws", src), ("ws_livox", lv)) if p):
        _t_inst = _newest_mtime(ssh, f"{_path}/install")
        _t_src = _newest_mtime(ssh, _path, _src_expr,
                               prune=(f"{_path}/install", f"{_path}/build", f"{_path}/log",
                                      f"{_path}/.git", "*/Log", "*/log", "*/__pycache__"))
        if _t_src > _t_inst + 1:
            _stale.append(f"{_name}（源码比 install 新 {int(_t_src - _t_inst)} 秒）")
    if _stale:
        _msg = ("编译机上的工作区成品落后于源码: " + "、".join(_stale)
                + "。发出去就是「新后端 + 旧定位/旧驱动」，先在编译机 colcon build 再重跑")
        if not allow_stale:
            _die(_msg)
        _log("警告: " + _msg + "（--allow-stale-ws 已放行）")

    for name, path in ((n, p) for n, p in (("hl_ws", src), ("ws_livox", lv)) if p):
        n_link = int(_run(ssh, f"find {path}/install -type l | wc -l", quiet=True).strip() or 0)
        if n_link:
            _log(f"{name}/install 含 {n_link} 个软链（--symlink-install 构建），打包时解引用为实体文件")

    remote_tar = f"/tmp/ws-payload-{version}.tar.gz"
    stage = f"/tmp/ws-payload-stage-{version}"
    prev_stage = f"/tmp/ws-payload-prev-{version}"
    remote_prev = f"/tmp/ws-prev-{version}.tar.gz"

    # .egg-link 是纯文本指针（内容为 <构建机>/hl_ws/build/<包名>），tar -h 解引用不了它。
    # 在 stage 副本上把它落成实体，再从 stage 打包；现场工作区一律不动。
    n_egg = int(_run(ssh, f"find {src}/install -name '*.egg-link' -type f | wc -l",
                     quiet=True).strip() or 0) if src else 0
    _run(ssh, f"rm -rf {stage} {prev_stage} {remote_prev} && "
              f"mkdir -p {stage}/hl_ws {stage}/ws_livox")
    # 未重编的那一份：把上一版归档传到编译机，解到独立目录再挪进 stage —— 不能直接解到
    # stage（上面的 materialize 脚本会 rm -rf stage；也会盖掉本次刚重编的那份）。
    if prev_tar:
        _log(f"上传上一版归档到编译机（{os.path.getsize(prev_tar) / 1048576:.1f} MB）...")
        with open(prev_tar, "rb") as fh:
            _upload_bytes(ssh, fh.read(), remote_prev)

    if "hl_ws" in rebuilt:
        if n_egg:
            _log(f"hl_ws/install 含 {n_egg} 个 .egg-link（setuptools develop 装法），落成实体后再打包")
            remote_sh = f"/tmp/hl-ws-materialize-{version}.sh"
            _upload_bytes(ssh, _EGG_LINK_MATERIALIZE_SH.encode("utf-8"), remote_sh)
            out, _err, rc = _exec(ssh, f"bash {remote_sh} {src}/install {stage}", timeout=600)
            for line in out.strip().splitlines():
                _log(f"  | {line}")
            _run(ssh, f"rm -f {remote_sh}")
            if rc != 0:
                _run(ssh, f"rm -rf {stage} {prev_stage} {remote_prev}")
                _die("工作区载荷预处理失败：.egg-link 无法落成实体（见上面 DANGLING / INCOMPLETE 行）。"
                     "编译机上该包的 build/ 可能已被清掉，先在编译机 "
                     "colcon build --symlink-install --packages-select <包名> 重新生成，再重跑本脚本。")
        else:
            _run(ssh, f"cp -a {src}/install {stage}/hl_ws/install")
    else:
        _remote_extract_member(ssh, remote_prev, stage, prev_stage, "hl_ws")
        _log("hl_ws/install 取自上一版归档（本次未重编）")

    if "ws_livox" in rebuilt:
        # ws_livox 是 CMake 包（C++），install 里只有指向 build/ 的软链，没有 .egg-link；
        # 真出现的话 tar -h 也解不掉，先拦下来（否则车机上包元数据查不到、进程起不来）
        n_egg_lv = int(_run(ssh, f"find {lv}/install -name '*.egg-link' -type f | wc -l",
                            quiet=True).strip() or 0)
        if n_egg_lv:
            _run(ssh, f"rm -rf {stage} {prev_stage} {remote_prev}")
            _die(f"ws_livox/install 含 {n_egg_lv} 个 .egg-link（不该出现），先重新 colcon build ws_livox")
        # 注意：上面的 materialize 脚本会 `rm -rf $STAGE` 后只重建 hl_ws/，
        # 所以 ws_livox 的父目录必须在这里补建（否则 cp -a 找不到目标父目录）
        _run(ssh, f"mkdir -p {stage}/ws_livox")
        _run(ssh, f"cp -a {lv}/install {stage}/ws_livox/install")
    else:
        _remote_extract_member(ssh, remote_prev, stage, prev_stage, "ws_livox")
        _log("ws_livox/install 取自上一版归档（本次未重编）")

    # ── 第三方库 usr-local（Livox-SDK2 / Pangolin）──
    #   工作区成品除了系统库，还依赖 /usr/local 下的第三方库，而它们**不在** hl_ws /
    #   ws_livox 的 install 里。只打两个工作区就会出现「OTA 升级没事、卸载重装/裸板首装
    #   缺库」的错配（2026-10-26 90 号车卸载后重装实测）：
    #   · liblivox_lidar_sdk_shared.so —— livox_ros_driver2 **运行期 dlopen**（不是
    #     DT_NEEDED，`ldd` 一律查不出来）。缺了驱动秒退，livox.log 只有一行
    #     `Could not load library dlopen error: liblivox_lidar_sdk_shared.so`，
    #     点云/定位/自动作业全哑。
    #   · libpango_*.so —— lightning 的建图/定位动态链 Pangolin。新镜像用 apt 的
    #     ros-humble-pangolin（install_sysdeps.sh 的 ROS_PKGS 会装）；编译机若把
    #     Pangolin 装在 /usr/local 就顺带带上，没有 apt 源的裸板才不缺。
    #   车机侧落位见 update.sh「随包的 /usr/local 第三方库」段（cp -a usr-local/.
    #   /usr/local/ + ldconfig），OTA 与首装共用同一段逻辑。
    remote_usr_sh = f"/tmp/ws-usr-local-{version}.sh"
    _upload_bytes(ssh, _USR_LOCAL_COLLECT_SH.replace("__STAGE__", stage).encode("utf-8"),
                  remote_usr_sh)
    _out, _err, rc = _exec(ssh, f"bash {remote_usr_sh}", timeout=180)
    _run(ssh, f"rm -f {remote_usr_sh}")
    if rc != 0:
        _run(ssh, f"rm -rf {stage} {prev_stage} {remote_prev}")
        _die("编译机 /usr/local/lib 里没有 liblivox_lidar_sdk_shared.so（Livox-SDK2）—— "
             "雷达驱动运行期 dlopen 它，载荷不带就得靠镜像预置，卸载重装/裸板首装必缺，"
             "表现为驱动秒退、点云与定位全哑。先在编译机装上 Livox-SDK2"
             "（cd Ros2/livox/Livox-SDK2 && cmake -B build -DCMAKE_BUILD_TYPE=Release && "
             "cmake --build build -j4 && sudo cmake --install build && sudo ldconfig），再重跑本脚本")
    _n_usr = int(_run(ssh, f"find {stage}/usr-local -type f | wc -l",
                      quiet=True).strip() or 0)
    _has_pango = _run(ssh, f"ls {stage}/usr-local/lib/libpango_core.so* 2>/dev/null | wc -l",
                      quiet=True).strip() != "0"
    _log(f"第三方库 usr-local: {_n_usr} 个文件（Pangolin "
         f"{'随包' if _has_pango else '不随包，由 apt ros-humble-pangolin 提供'}）")

    # -h：解引用软链。不带它，--symlink-install 的工作区会被打成几 MB 的断链
    # 成员名仍是 hl_ws/install/... 与 ws_livox/install/...（车机侧落位口径不变）
    _run(ssh, f"tar czhf {remote_tar} -C {stage} hl_ws/install ws_livox/install usr-local")
    _run(ssh, f"rm -rf {stage} {prev_stage} {remote_prev}")
    remote_size = int(_run(ssh, f"stat -c %s {remote_tar}", quiet=True).strip() or 0)
    if remote_size <= 0:
        _run(ssh, f"rm -f {remote_tar}")
        _die("编译机上的工作区载荷为空（hl_ws/install 或 ws_livox/install 目录异常）")

    out_dir = os.path.join(dist_dir, "ws-payload")
    os.makedirs(out_dir, exist_ok=True)
    local_tar = os.path.join(out_dir, f"v{version}.tar.gz")
    _log(f"拉回工作区载荷（{remote_size/1048576:.1f} MB）...")
    _download(ssh, remote_tar, local_tar)
    _run(ssh, f"rm -f {remote_tar}")
    if os.path.getsize(local_tar) != remote_size:
        _die(f"工作区载荷大小与编译机不一致（下载中断？）: {local_tar}")

    prev_name = os.path.basename(prev_tar) if prev_tar else ""
    meta = {
        "version": version,
        "file": os.path.basename(local_tar),
        "size": os.path.getsize(local_tar),
        "sha256": _sha256(local_tar),
        "source_host": robot["host"],
        "source_paths": {
            "hl_ws": f"{src}/install" if src else f"archive:{prev_name}",
            "ws_livox": f"{lv}/install" if lv else f"archive:{prev_name}",
            "usr_local": "/usr/local",
        },
        "rebuilt": sorted(rebuilt),
        "reused_from": prev_name,
        "usr_local": {"files": _n_usr, "pangolin": _has_pango},
        "built_at": datetime.now().astimezone().isoformat(),
    }
    with open(os.path.join(out_dir, f"v{version}.json"), "w",
              encoding="utf-8", newline="\n") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    _log(f"工作区载荷清单: dist/ws-payload/v{version}.json"
         f"（{meta['size']/1048576:.1f} MB, sha256={meta['sha256'][:12]}…）")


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


def _bump_version(bump):
    """调 build.py --bump 自增版本（版本号逻辑只有一份，不在这里手抄）

    build.py --bump 只改 VERSION / APP_VERSION 后退出，不出包 —— 出包统一由
    _pack_binary() 在全量编译之后做，dist/ 里不会出现"没编译过的半成品"。
    """
    _log(f"调用 build.py --bump {bump} 自增版本...")
    cmd = [sys.executable, "-B", os.path.join(PROJECT_ROOT, "build.py"), "--bump", bump]
    r = subprocess.run(cmd, cwd=PROJECT_ROOT)
    if r.returncode != 0:
        _die("build.py 版本自增失败")


def _pack_binary(legacy_model=None):
    """打二进制包（复用 build.py，版本号不变）"""
    _log("调用 build.py 打二进制包...")
    cmd = [sys.executable, "-B", os.path.join(PROJECT_ROOT, "build.py")]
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
    parser.add_argument("--detach", action="store_true",
                        help="在车机上用 setsid 独立会话编译、本地只轮询（现场 WiFi 链路不稳时用，断线不影响编译）")
    parser.add_argument("--keep", action="store_true", help="保留车机上的编译目录（默认删）")
    parser.add_argument("--no-pack", action="store_true", help="只拉回 .so，不自动打二进制包")
    parser.add_argument("--with-hl-ws", action="store_true",
                        help="同时从编译机拉回 hl_ws/install + ws_livox/install 成品与 usr-local/"
                             "（Livox-SDK2 运行库，编译机 /usr/local 里没有则直接失败）"
                             "（dist/ws-payload/v<版本>.tar.gz + .json 清单），"
                             "build.py 打同版本包时自动内嵌进 OTA 根级 ros-ws-payload.tar.gz，"
                             "车机升级时整份覆盖 ~/hl_ws/install 与 ~/ws_livox/install、"
                             "把 usr-local/ 铺到 /usr/local"
                             "（旧目录先备份、失败随主包回滚；现场雷达标定值与 FAST-LIO 调参回填）")
    parser.add_argument("--allow-stale-ws", action="store_true",
                        help="放行「工作区 install 比 src 旧」的检查（只确认过成品已是最新时用）")
    parser.add_argument("--rebuilt", default="auto",
                        help="本次在编译机上真正重编过的工作区：hl_ws,ws_livox / all / none / "
                             "auto（默认，按源码指纹判断）。不在其中的那一份从 dist/ws-payload "
                             "里上一版归档取成员，绝不从编译机现场目录捞；归档也没有就拒绝发版")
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
                             "换机型必须走完整一轮: python deploy/prebuild_so.py --bump patch "
                             "--legacy-model <机型>（APP_VERSION 烘在 .so 里，不能拿旧版本的 .so 换版本号重打）")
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
        _bump_version(args.bump)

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
        _log(f"  | 源码归档 {len(src_tar)/1024:.0f} KB")
        _run(ssh, f"cd {remote_dir} && tar xzf {remote_tar} && rm -f {remote_tar}")

        _log(f"Cython 编译中（-j{args.jobs}，这是唯一耗时步骤）...")
        t0 = time.time()
        # 先单线程 `setup.py cythonize` 生成 .c，再并行 build_ext：
        #   build_ext -j N 是用**线程池**并发调 cythonize() 的，而 cythonize 不是线程安全的
        #   （全局编译状态共享），并发时会随机抛 `CompileError: ... TypeError: 'NoneType'
        #   object is not iterable`，报错位置随调度漂移、单文件手工 cython 又能通过 ——
        #   2026-10-22 在 app/services/file_upload.py 上踩到。预先生成 .c 后 build_ext
        #   的 Cython 步骤变成 no-op，只剩 gcc 并行，速度快且结果稳定。
        if args.detach:
            _log(f"后台编译中（-j{args.jobs}，车机上 setsid 独立会话，断线不影响编译）...")
            rc = _run_detached_compile(robot, remote_dir, version, args.jobs, args.timeout)
            if rc != 0:
                _die(f"远端 Cython 编译失败 (rc={rc})，编译目录保留在 {remote_dir} 供排障")
            # 轮询期间可能断过线，原连接已废：换一条新的继续后面的拉取步骤
            try:
                ssh.close()
            except Exception:  # noqa: BLE001
                pass
            ssh = _connect(robot)
        else:
            rc, _out = _run_stream(
                ssh,
                f"cd {remote_dir} && PYTHONDONTWRITEBYTECODE=1 python3 -B setup.py cythonize",
                idle_timeout=args.timeout,
            )
            if rc != 0:
                _die(f"远端 Cython 预处理失败 (rc={rc})，编译目录保留在 {remote_dir} 供排障")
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

        _log("strip --strip-unneeded ...")
        _strip_sos(ssh, remote_dir)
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
        #    与主包同一次编译、同一个 so_dir：build.py 按同一份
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

        # ── 工作区载荷（hl_ws/install + ws_livox/install 成品）：先于打包写好清单，
        #    build.py 才会内嵌 ──
        if args.with_hl_ws:
            _pack_ws_payload(ssh, robot, version, dist_dir,
                             allow_stale=args.allow_stale_ws,
                             rebuilt=_resolve_rebuilt(args.rebuilt))

        if not args.keep:
            _run(ssh, f"rm -rf {remote_dir} {ros_remote}")
    finally:
        ssh.close()

    print("=" * 60, flush=True)
    _log(f"预编完成: dist/prebuilt-so/{version}/  （总耗时 {time.time()-started:.0f}s）")

    if args.no_pack:
        _log(f"下一步: python build.py   # 打 v{version} 二进制包")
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
