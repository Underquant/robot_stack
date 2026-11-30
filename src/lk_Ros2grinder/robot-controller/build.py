#!/usr/bin/env python3
import hashlib
import io
import json
import os
import re
import shutil
import subprocess
import tarfile
import tempfile
import argparse
import sys
from datetime import datetime, timezone

def log_info(msg):
    print(f"[INFO]    {msg}")

def log_success(msg):
    print(f"[SUCCESS] {msg}")

def log_error(msg):
    print(f"[ERROR]   {msg}")

def log_warning(msg):
    print(f"[WARNING] {msg}")

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, PROJECT_ROOT)
from deploy.cython_build import critical_modules, all_protected_modules
from deploy.config_packaging import (
    find_non_generic_identity_values,
    find_nonempty_secret_values,
    sanitize_config_file,
)
from deploy.installer.sbkit_lock import SbkitLockError, resolve_locked_sbkit_wheel
from deploy.installer.wheelhouse import WheelhouseError, validate_wheelhouse

_VERSION_FILE = os.path.join(PROJECT_ROOT, "VERSION")
_SIGNING_DIR = os.path.join(PROJECT_ROOT, "deploy", "signing")
_PRIVATE_KEY = os.path.join(_SIGNING_DIR, "private.pem")
_PUBLIC_KEY = os.path.join(_SIGNING_DIR, "public.pem")

# ── 版本自增 ──
def bump_version(version, part="patch"):
    """
    自增版本号：只接受纯 semver 主体（`2.0.0`→`2.0.1`），不接受 `-grinder-s1` 这类后缀
    —— 平台 OTA 与协议 09 都拿版本号做比较，带后缀会被判成另一个版本。
    """
    parts = version.split(".")
    if len(parts) != 3:
        log_warning(f"版本号格式异常 ({version})，跳过自增")
        return version
    try:
        major, minor, patch = int(parts[0]), int(parts[1]), int(parts[2])
    except ValueError:
        log_warning(f"版本号非数字 ({version})，跳过自增")
        return version
    if part == "major":
        major += 1; minor = 0; patch = 0
    elif part == "minor":
        minor += 1; patch = 0
    else:  # patch
        patch += 1
    return f"{major}.{minor}.{patch}"

def update_version_files(new_version):
    """更新工程 VERSION；sbkit.ros.config 在启动时读取该文件。"""
    # 更新 VERSION（newline="\n" 强制 LF：Windows 文本模式会把 \n 写成 \r\n，
    # 导致车机 cat VERSION 读出带 \r，健康检查版本比较失败而误回滚）
    with open(_VERSION_FILE, "w", newline="\n") as f:
        f.write(new_version + "\n")
    log_success(f"VERSION: {new_version}")




# ── 签名密钥 ──
def init_keys():
    """生成 RSA 4096 签名密钥对"""
    os.makedirs(_SIGNING_DIR, exist_ok=True)
    if os.path.exists(_PRIVATE_KEY):
        log_warning("密钥已存在，跳过生成")
        return
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.hazmat.primitives import serialization
    key = rsa.generate_private_key(public_exponent=65537, key_size=4096)
    with open(_PRIVATE_KEY, "wb") as f:
        f.write(key.private_bytes(
            encoding=serialization.Encoding.PEM,
            format=serialization.PrivateFormat.PKCS8,
            encryption_algorithm=serialization.NoEncryption(),
        ))
    with open(_PUBLIC_KEY, "wb") as f:
        f.write(key.public_key().public_bytes(
            encoding=serialization.Encoding.PEM,
            format=serialization.PublicFormat.SubjectPublicKeyInfo,
        ))
    log_success(f"密钥对已生成: {_SIGNING_DIR}/")
    log_success(f"  私钥: {os.path.basename(_PRIVATE_KEY)}（勿公开）")
    log_success(f"  公钥: {os.path.basename(_PUBLIC_KEY)}")

def sign_file(file_path):
    """使用 RSA 私钥签名指定文件，生成 .sig 文件"""
    if not os.path.exists(_PRIVATE_KEY):
        log_warning("私钥不存在，跳过签名")
        return
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import padding
    with open(file_path, "rb") as f:
        data = f.read()
    with open(_PRIVATE_KEY, "rb") as f:
        private_key = serialization.load_pem_private_key(f.read(), password=None)
    signature = private_key.sign(data, padding.PKCS1v15(), hashes.SHA256())
    sig_path = file_path + ".sig"
    with open(sig_path, "wb") as f:
        f.write(signature)
    log_success(f"签名文件: {os.path.basename(sig_path)}")

def generate_manifest(src_dir):
    """生成 MANIFEST.json：所有文件的 SHA256 + 构建元数据"""
    manifest = {
        "version": VERSION,
        "build_time": datetime.now(timezone.utc).isoformat(),
        "git_commit": "",
        "files": [],
    }
    try:
        r = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            capture_output=True, text=True, cwd=PROJECT_ROOT,
        )
        if r.returncode == 0:
            manifest["git_commit"] = r.stdout.strip()
    except Exception:
        pass
    for root, dirs, files in os.walk(src_dir):
        for fname in sorted(files):
            path = os.path.join(root, fname)
            rel = os.path.relpath(path, src_dir)
            h = hashlib.sha256()
            with open(path, "rb") as fh:
                for chunk in iter(lambda: fh.read(65536), b""):
                    h.update(chunk)
            manifest["files"].append({
                "path": rel.replace("\\", "/"),
                "sha256": h.hexdigest(),
            })
    manifest_path = os.path.join(src_dir, "MANIFEST.json")
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    log_success(f"构建清单: {len(manifest['files'])} 个文件")

def read_robot_type():
    """取本机型 —— 与设备侧 sbRos.config.ROBOT_TYPE 同源（config/config.yaml 的 robot_type）"""
    path = os.path.join(PROJECT_ROOT, "config", "config.yaml")
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError as e:
        log_warning(f"读取 config.yaml 失败（{e}），机型按默认值")
        return "robot_grinder_3h"
    m = re.search(r"(?m)^\s*robot_type\s*:\s*(.*)$", text)
    # 去掉行内 YAML 注释（config.yaml 的 robot_type 后带机型说明），否则会把
    # `robot_grinder_3h"   # 研磨机: 单头/双头/三头` 整段当成机型名，写进包内声明的
    # 单值就成了废字符串 —— 老固件拿这个单值做等值比对，必然判「不匹配」回 4608。
    val = (m.group(1).split("#", 1)[0] if m else "").strip()
    if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
        val = val[1:-1]
    return val.strip() or "robot_grinder_3h"

def read_supported_models():
    """本包适用的机型白名单 —— 就是包内实际携带的机型 profile

    机型差异的唯一收口处是 config/models/<robot_type>.yaml（文件名 = 机型名，见
    sbRos/config/models.py），而打包时这个目录是整目录带上的，所以「包支持哪些机型」
    = 这个目录里有哪些 profile。lidars.yaml 是雷达型号表、与机型无关（按台装配决定），
    不算机型，必须排除 —— 混进去会让白名单里多一个永远匹配不上的名字。
    """
    models_dir = os.path.join(PROJECT_ROOT, "config", "models")
    try:
        names = sorted(
            os.path.splitext(f)[0]
            for f in os.listdir(models_dir)
            if f.lower().endswith((".yaml", ".yml")) and f != "lidars.yaml"
        )
    except OSError as e:
        log_warning(f"读取机型 profile 目录失败（{e}），白名单退化为单机型")
        return []
    return names


def write_firmware_manifest(build_dir, legacy_model=None):
    """生成**包内声明** firmware_manifest.json（协议 09 § 包内声明：版本与适用机型）

    必须落在 tar **根级**（与 `robot-controller/` 同级）—— 设备侧
    sbRosMqtt/src/p09_firmware_handler.py:_read_manifest 只按根级成员名匹配，
    放进 `robot-controller/` 里会被判「缺少包内声明」而回 4601。

    通用包（一份包通行所有机型），两个键各管一段：
      * `robot_types`：适用机型白名单，设备侧判「本机机型在不在这个集合里」。
        载荷本身与机型无关（机型差异全在 config/models/*.yaml 与各台自己的
        config/config.yaml::robot_type），所以白名单可以就是"包里带的全部 profile"。
      * `robot_type`：保留的单值，只对**尚未升级的老固件**有意义 —— 老 p09 不认
        robot_types、仍是等值比对，所以通用包能被老固件接受的前提只有"正好是单值
        这一种机型"那一批车；其它车型得先升到认 robot_types 的新固件，之后才谈通用。

    legacy_model（`--legacy-model <机型>`）就是为这个引导口准备的：老固件只认单值，
    而一个包只有一个单值，所以现场有几种老固件机型就得引导几次。它**只换单值**，
    白名单照旧三个机型 —— 引导包同时也是通用包，升完这台车之后所有包都能上。
    不传则取构建机 config.yaml 的 robot_type（原行为）。
    """
    single = (legacy_model or read_robot_type()).strip()
    models = read_supported_models() or [single]
    if single not in models:
        # 老固件只用单值比对、能装上，但装完新固件按白名单判会拒 —— 这里先说清
        log_warning(f"引导机型 {single} 不在白名单 {','.join(models)} 内，"
                    f"该包只能被老固件接受、装完的新固件会拒绝它")
    path = os.path.join(build_dir, "firmware_manifest.json")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        json.dump({"version": VERSION, "robot_type": single, "robot_types": models},
                  f, ensure_ascii=False, indent=2)
    guide = f"（引导老固件机型 {single}）" if legacy_model else "（单值取构建机 config.yaml）"
    log_success(f"包内声明: version={VERSION} robot_type={single} "
                f"robot_types={','.join(models)}{guide}，共 {len(models)} 个机型")
    return path

def apply_prebuilt_so(src_dir, so_dir):
    """用预编 .so 替换受保护模块的明文 .py（打二进制包）

    受保护模块清单和车机上「删源码」用的是同一份规则（cython_build.all_protected_modules
    = 主包 critical_modules + ROS2 侧 ros_protected_modules），sbCommon 四个子包也按这份
    清单逐文件换成 .so —— 不在这里手抄第二份清单。
    ROS2 侧那 3 个 ament_python 包（sb_ros_log / robot_actions / robot_path_follower）
    的包内业务 .py 同样在这里被换成 aarch64 .so，由车机 colcon install 搬进 site-packages；
    interface_package / lidar_tilt_correction 是 CMake 包，.action / .cpp 仍以源码随包。
    返回 (放入的 .so 个数, 总字节)。
    """
    protected = set(all_protected_modules(PROJECT_ROOT))

    so_files = {}   # 模块 .py 相对路径 → 预编 .so 绝对路径
    for root, _dirs, files in os.walk(so_dir):
        for f in sorted(files):
            if not f.endswith(".so") or ".cpython-" not in f:
                continue
            stem = f.split(".cpython-", 1)[0]
            rel_dir = os.path.relpath(root, so_dir).replace(os.sep, "/")
            rel_mod = f"{stem}.py" if rel_dir == "." else f"{rel_dir}/{stem}.py"
            so_files[rel_mod] = os.path.join(root, f)

    missing = sorted(protected - set(so_files))
    if missing:
        log_error(f"预编目录缺少 {len(missing)} 个模块的 .so: {', '.join(missing[:8])}"
                  + (" ..." if len(missing) > 8 else ""))
        log_error("请重新运行 deploy/prebuild_so.py 生成完整预编产物")
        exit(1)
    extra = sorted(set(so_files) - protected)
    if extra:
        log_warning(f"预编目录有 {len(extra)} 个不在受保护清单里的 .so，已忽略: {', '.join(extra[:5])}")

    removed = 0
    for mod_py in sorted(protected):
        py_path = os.path.join(src_dir, mod_py)
        if os.path.isfile(py_path):
            os.remove(py_path)
            removed += 1

    total = 0
    for mod_py in sorted(protected):
        src = so_files[mod_py]
        base = os.path.basename(src)
        ext = base[len(base.split(".cpython-", 1)[0]):]     # ".cpython-310-aarch64-linux-gnu.so"
        dst = os.path.splitext(os.path.join(src_dir, mod_py))[0] + ext
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(src, dst)
        total += os.path.getsize(dst)
    log_info(f"  移除受保护模块明文 .py: {removed} 个")
    return len(protected), total

_LIDARS_YAML = os.path.join(PROJECT_ROOT, "config", "models", "lidars.yaml")
# 外部工作区载荷 tar 内的成品路径（与 update.sh `_ensure_external_workspaces` 落位顶层同名）
_WS_LIVOX_SHARE = "ws_livox/install/livox_ros_driver2/share/livox_ros_driver2"
# 雷达型号文件（各型号 launch/config）的**仓库源**与**包内落点**。
# 与上面的 ros-ws-payload 不是一回事：那是工作区成品（几百 MB、内嵌在 OTA tar.gz 根级），
# 这是几个纯数据/脚本文件（几十 KB，随 OTA 包带、由 update.sh 的 _ensure_livox_models
# 补进车机 ~/ws_livox 里缺失的那一份）。
_LIVOX_SRC_DIR = os.path.join(PROJECT_ROOT, os.pardir, "livox", "ws_livox", "src",
                              "livox_ros_driver2")
_LIVOX_PKG_REL = os.path.join("deploy", "livox")
# lightning 配置（default_livox.yaml）的**仓库源**与**包内落点**：与雷达型号文件同理，
# 是几 KB 纯数据文件，随 OTA 包带。**包内落点必须是 deploy/lightning/**，不能放包内 config/
# —— config/ 升级时按「现场值保留」处理（update.sh :426-452 整目录回收旧备份），
# 包内 config/ 里放它会被现场旧份盖掉、也说不清哪份是真源。
# 车机侧真源是 $INSTALL_DIR/config/lightning.yaml，由 install.sh §6.0g /
# update.sh _ensure_lightning_yaml 从本文件（或旧 src / install 成品）补齐。
_LIGHTNING_SRC = os.path.join(PROJECT_ROOT, os.pardir, "hl_ws", "lightning-lm-master",
                              "config", "default_livox.yaml")
_LIGHTNING_PKG_REL = os.path.join("deploy", "lightning")
# 外部工作区载荷（hl_ws 预编译成品）里 lightning 配置的两个可能位置（tar 成员名）。
# 注意语义已变：这两个位置现在是**车机解析链的第 5 级兜底**（成品车只有 install 成品、
# 没有 src），不再是运行期真源（真源在车机 config/lightning.yaml）。校验仍保留 ——
# 它保证载荷自带一份可用兜底，且与本机 lightning 二进制同源。
_LIGHTNING_CFG_CANDIDATES = (
    "hl_ws/install/lightning/lib/lightning/config/default_livox.yaml",
    "hl_ws/install/lightning/share/lightning/config/default_livox.yaml",
)

# ── 外部工作区载荷（hl_ws/install + ws_livox/install 成品）：内嵌在 OTA tar.gz 根级 ──
# 车机侧 update.sh 解出 OTA 包后按这个**根级成员名**识别，整份覆盖 ~/hl_ws/install 与
# ~/ws_livox/install（旧目录先备份，失败随主包一起回滚；ws_livox 覆盖后回填现场标定值）。
# 名字固定、不随版本变。
_WS_PAYLOAD_MEMBER = "ros-ws-payload.tar.gz"
# 载荷来源：prebuild_so.py --with-hl-ws 从编译机拉回的文件 + 同名 .json 清单（版本/大小/sha256）
_WS_PAYLOAD_DIR = os.path.join(PROJECT_ROOT, "dist", "ws-payload")

# lightning 的 run_slam_online / run_loc_online 动态链接的 Pangolin 运行库（ldd 实测 5 个 +
# 传递依赖）。载荷里的 usr-local/lib 必须集齐，否则车机上 exit 127、建图与定位都起不来。
_PANGOLIN_RUNTIME_LIBS = (
    "libpango_core.so.0",
    "libpango_display.so.0",
    "libpango_plot.so.0",
    "libpango_vars.so.0",
    "libpango_opengl.so.0",
)


def _lidar_variants():
    """解析 `config/models/lidars.yaml`，返回 [(型号, launch 文件名, config 文件名)]。

    该表是扁平结构（`<型号>:` 下仅 `launch:` / `config:` 两键），无需 yaml 依赖，
    正则足够；解析不出任何完整型号时返回空表（调用方按「无可校验项」跳过）。
    """
    if not os.path.isfile(_LIDARS_YAML):
        return []
    variants, cur = [], None
    with open(_LIDARS_YAML, "r", encoding="utf-8") as f:
        for line in f:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            m = re.match(r"^([A-Za-z0-9_]+):\s*$", line)
            if m:
                cur = {}
                variants.append((m.group(1), cur))
                continue
            m = re.match(r"^\s+(launch|config):\s*(\S+)\s*$", line)
            if m and cur is not None:
                cur[m.group(1)] = m.group(2)
    return [(name, kv.get("launch"), kv.get("config"))
            for name, kv in variants if kv.get("launch") and kv.get("config")]


def validate_ws_payload(ws_payload):
    """校验外部工作区载荷（ros-ws-payload.tar.gz）是否完整，缺件则终止构建。

    防呆缘由：载荷只带**预编译成品**、不带源码，打包机上的工作区一旦缺文件，
    车机上会**静默缺件**且没有回退 —— 现场两次踩坑都在这里：
      · `ws_livox` 缺 `lidars.yaml` 映射的某型号 launch/config → 雷达驱动起不来
        （start.sh 按型号查名、查不到就报错跳过，不会退回其它型号）；
      · `hl_ws` 缺 lightning 的 `default_livox.yaml` → 该份是解析链第 5 级兜底；包内
        `deploy/lightning/` 还有一份出厂兜底，但载荷自带一份与本机 lightning 二进制同源的
        更稳（成品车只有 install 成品、没有 src）。
    故在发货前最后一道仓库可控关口卡住：载荷声明带了哪个工作区，就要求它集齐该带的东西。
    两个工作区现在都必须随包（见 _require_ws_livox_in_payload），故两边的 install 入口
    （setup.bash）都是硬要求。

    本载荷会内嵌进 OTA tar.gz 根级（车机侧整份覆盖 ~/hl_ws/install 与 ~/ws_livox/install），
    所以两边的 `install/setup.bash` 都是硬要求 —— 少了它车机上根本 source 不到新工作区。
    """
    if not os.path.isfile(ws_payload):
        log_error(f"--ws-payload 指向的文件不存在: {ws_payload}")
        exit(1)
    try:
        with tarfile.open(ws_payload, "r:gz") as tar:
            members = tar.getmembers()
            # .egg-link 是纯文本指针（内容是构建机上的绝对路径），必须读内容才知道指向哪
            egg_links = {}
            for m in members:
                if not m.isfile() or not m.name.endswith(".egg-link"):
                    continue
                key = m.name[2:] if m.name.startswith("./") else m.name
                try:
                    fh = tar.extractfile(m)
                    first = (fh.read().decode("utf-8", "replace").splitlines() or [""])[0]
                except (OSError, tarfile.TarError):
                    first = ""
                egg_links[key] = first.strip()
    except (tarfile.TarError, OSError) as e:
        log_error(f"--ws-payload 无法读取: {ws_payload}（{e}）")
        exit(1)
    names = {m.name[2:] if m.name.startswith("./") else m.name for m in members}

    has_livox = any(n == "ws_livox" or n.startswith("ws_livox/") for n in names)
    has_hl = any(n == "hl_ws" or n.startswith("hl_ws/") for n in names)
    if not has_livox and not has_hl:
        log_warning(f"载荷 {os.path.basename(ws_payload)} 内既无 ws_livox/ 也无 hl_ws/，"
                    f"无可校验项（请确认载荷结构符合预期）")
        return

    missing, checked = [], 0
    if has_livox:
        for name, launch, cfg in _lidar_variants():
            for kind, fname in (("launch", launch), ("config", cfg)):
                sub = "launch_ROS2" if kind == "launch" else "config"
                path = f"{_WS_LIVOX_SHARE}/{sub}/{fname}"
                checked += 1
                if path not in names:
                    missing.append(f"雷达型号 {name} 的 {kind}: {path}")
    if has_hl and not any(c in names for c in _LIGHTNING_CFG_CANDIDATES):
        checked += 1
        missing.append("lightning 定位配置: " + " 或 ".join(_LIGHTNING_CFG_CANDIDATES))
    if has_hl:
        # 内嵌进 OTA 后车机整份覆盖 hl_ws 里载荷带了的成员，setup.bash 不在就等于把工作区换坏
        checked += 1
        if "hl_ws/install/setup.bash" not in names:
            missing.append("工作区入口: hl_ws/install/setup.bash")
    if has_livox:
        # 同理：车机整份覆盖 ~/ws_livox/install，setup.bash 不在等于把雷达驱动换坏
        checked += 1
        if "ws_livox/install/setup.bash" not in names:
            missing.append("工作区入口: ws_livox/install/setup.bash")

    # ── 软链自洽：载荷里的绝对路径软链，指向的东西必须同在这份载荷里 ──
    # colcon `--symlink-install` 的产物把 install/ 里的索引、pythonpath、可执行件软链到
    # `<构建机>/hl_ws/build/...` 与 `<构建机>/hl_ws/<源码树>/...`（绝对路径）。只带 install/、
    # 不带它指向的 build/ 与源码树时，车机上这些软链全悬空：`local_setup.bash` 只打一行
    # "not found: ..."、返回值仍为 0，该包从 AMENT_PREFIX_PATH 静默消失，`ros2 run <pkg>`
    # 报 Package not found —— 点建图秒失败，日志里只有一行包找不到
    # （2026-10-25 90 号车 v2.1.54 首装实测，hl_ws 只有 3.1M 的 install/）。
    # 只判「指向本工作区（hl_ws / ws_livox）而载荷里没有」这一种：指向 /opt/ros、/usr 等
    # 系统路径的由车机底包提供，本就不该打进载荷。构建机家目录前缀（/home/linaro）在 tar
    # 成员名里不存在，比对前去掉。
    _ws_roots = ("hl_ws/", "ws_livox/")
    _build_homes = ("home/linaro/", "home/ubuntu/")
    dangling = []
    for m in members:
        if not m.issym() or not m.linkname.startswith("/"):
            continue
        rel = m.linkname.lstrip("/")
        home = next((h for h in _build_homes if rel.startswith(h)), "")
        if not home:
            continue
        rel = rel[len(home):]
        if not rel.startswith(_ws_roots):
            continue
        if rel not in names:
            dangling.append(f"{m.name} → {m.linkname}")
    if dangling:
        log_error(f"外部工作区载荷的软链不自洽（{os.path.basename(ws_payload)}），"
                  f"{len(dangling)} 个软链指向的内容不在载荷内:")
        for d in dangling[:10]:
            log_error(f"    - {d}")
        if len(dangling) > 10:
            log_error(f"    ...（另有 {len(dangling) - 10} 个）")
        log_error("  载荷要么打成自洽的 install 成品（deploy/prebuild_so.py --with-hl-ws，"
                  "打包时 tar czhf 解引用软链），要么把 build/ 与各源码树一起打进来；"
                  "只带 install/ 的整工作区包装到车上必悬空，建图/定位都起不来。")
        exit(1)

    # ── .egg-link 自洽：纯文本指针指向的目录必须同在这份载荷里 ──
    # 软链那一关过了不等于载荷自洽：setuptools develop 装的 Python 包
    # （boustrophedon_navigation / grinder_remote）在 install 的 site-packages 里只有
    # 一个 `<包名>.egg-link` **纯文本**文件，内容是 `<构建机>/hl_ws/build/<包名>` ——
    # 包代码与 *.egg-info 都在 build/ 里。它不是软链，`tar -h` 解引用不了它，`find -type l`
    # 也判不出来；只带 install/ 上车后 console script 包装器查包元数据即抛
    # `importlib.metadata.PackageNotFoundError: No package metadata was found for
    # boustrophedon-navigation` → simple_mapper 退出码 1 → 点建图秒失败
    # （2026-10-25 实测：v2.1.52 的 ws-payload 605 个成员全在 install/ 下、0 软链，
    #  却仍含 2 个指向 build/ 的 egg-link）。
    egg_broken = []
    for name, target in egg_links.items():
        rel = target.lstrip("/")
        for h in _build_homes:
            if rel.startswith(h):
                rel = rel[len(h):]
                break
        if not target or not (rel in names or (rel + "/") in names):
            egg_broken.append(f"{name} → {target or '(空)'}")
    if egg_broken:
        log_error(f"外部工作区载荷含 {len(egg_broken)} 个空转的 .egg-link"
                  f"（{os.path.basename(ws_payload)}），指向的内容不在载荷内:")
        for d in egg_broken[:10]:
            log_error(f"    - {d}")
        log_error("  .egg-link 是 setuptools develop 模式的纯文本指针，tar -h 解不掉；"
                  "车机上读不到 build/ 时 simple_mapper 会抛 PackageNotFoundError。"
                  "重跑 deploy/prebuild_so.py --with-hl-ws（会在打包前把它落成实体），"
                  "或把 build/ 一起打进载荷。")
        exit(1)

    # usr-local/ 里的第三方库：
    # · Livox-SDK2 的 liblivox_lidar_sdk_shared.so **必须有** —— livox_ros_driver2 在运行期
    #   dlopen 它（不是 DT_NEEDED，`ldd` 查不出来）。缺了驱动秒退，livox.log 只有一行
    #   `Could not load library dlopen error: liblivox_lidar_sdk_shared.so`，点云/定位/自动
    #   作业全哑；而 OTA 升级不删 /usr/local，一路都看不出来 —— 2026-10-26 90 号车
    #   卸载后重装实测。
    # · Pangolin 运行库：lightning 的 run_slam_online / run_loc_online 动态链接，缺了直接
    #   exit 127（libpango_plot.so => not found）。新镜像由 apt 的 ros-humble-pangolin 提供
    #   （install_sysdeps.sh 的 ROS_PKGS）；载荷带了就要求集齐 5 个（带一半等于没带）。
    has_usr_local = any(n == "usr-local" or n.startswith("usr-local/") for n in names)
    if has_usr_local:
        checked += 1
        if "usr-local/lib/liblivox_lidar_sdk_shared.so" not in names:
            missing.append("第三方库 Livox-SDK2 运行库: "
                           "usr-local/lib/liblivox_lidar_sdk_shared.so")
        _pango_shipped = [lib for lib in _PANGOLIN_RUNTIME_LIBS
                          if f"usr-local/lib/{lib}" in names]
        if _pango_shipped:
            for lib in _PANGOLIN_RUNTIME_LIBS:
                checked += 1
                if f"usr-local/lib/{lib}" not in names:
                    missing.append(f"第三方库 Pangolin 运行库: usr-local/lib/{lib}")
        else:
            log_warning("载荷未带 Pangolin（usr-local/lib/libpango_*.so）—— 依赖安装时走 apt 的 "
                        "ros-humble-pangolin；镜像与 apt 源都没有时 lightning 建图/定位会 exit 127")
    else:
        log_error("载荷未带 usr-local/（Livox-SDK2 运行库）—— 车机上 livox_ros_driver2 运行期"
                  " dlopen liblivox_lidar_sdk_shared.so，缺了驱动秒退、点云/定位/自动作业全哑；"
                  "卸载重装或裸板首装必现")
        log_error("  2.2.5 及更早的 prebuild 产物就是这样：只打了两个工作区")
        log_error("  补法: python deploy/prebuild_so.py --with-hl-ws（自动从编译机 /usr/local 收集）")
        log_error("  编译机上也没有该库时先装: cd Ros2/livox/Livox-SDK2 && "
                  "cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4 && "
                  "sudo cmake --install build && sudo ldconfig")
        log_error("  确实要发不带第三方库的包（目标车镜像已预置）就显式加 --no-ws-payload")
        exit(1)

    if missing:
        log_error(f"外部工作区载荷不完整（{os.path.basename(ws_payload)}），缺失以下 {len(missing)} 项:")
        for m in missing:
            log_error(f"    - {m}")
        log_error("载荷应为构建机 /home/linaro/{ws_livox,hl_ws}/install 的成品；"
                  "仓库源见 Ros2/livox/ws_livox、Ros2/hl_ws —— 请补齐后重打，"
                  "否则装出的车会缺件：雷达驱动起不来 / 定位进程 abort。")
        exit(1)
    log_success(f"外部工作区载荷完整性校验通过（{checked} 项：livox 各型号 launch/config + "
                f"lightning 配置 + 两个工作区的 install 入口"
                f"{' + usr-local 第三方库' if has_usr_local else ''}）")


def _sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _ws_payload_workspaces(path):
    """返回载荷内实际带有的工作区名集合（'hl_ws' / 'ws_livox'）。"""
    try:
        with tarfile.open(path, "r:gz") as tar:
            names = {n.lstrip("./") for n in tar.getnames()}
    except (tarfile.TarError, OSError) as e:
        log_error(f"工作区载荷无法读取: {path}（{e}）")
        exit(1)
    return {ws for ws in ("hl_ws", "ws_livox")
            if any(n == ws or n.startswith(ws + "/") for n in names)}


def _ws_payload_sidecar(version):
    return os.path.join(_WS_PAYLOAD_DIR, f"v{version}.json")


def _require_ws_livox_in_payload(path):
    """载荷必须自带 ws_livox 成品（livox_ros_driver2 雷达驱动 + FAST_LIO）。

    两层原因：
      · OTA 包内嵌的载荷在车机上会整份覆盖 ~/ws_livox/install —— Ros2/livox 里驱动 /
        建图算法的改动只存在于这份成品里，载荷不带就等于「新后端 + 老雷达驱动」，
        改了也到不了车（旧口径「只在车机缺 ws_livox 时铺底」只覆盖得到裸板首装）；
      · 裸板首装（--offline）colcon build 里 lidar_tilt_correction 要
        find_package(livox_ros_driver2)，它只存在于 ws_livox，少了必然回滚
        （2026-10-25 裸板实测）。
    """
    if "ws_livox" in _ws_payload_workspaces(path):
        return
    log_error(f"工作区载荷必须自带 ws_livox 成品（雷达驱动/FAST-LIO），但载荷内没有: {path}")
    log_error("  OTA 包内嵌载荷会整份覆盖车机 ~/ws_livox/install；不带就是新后端配老雷达驱动")
    log_error("  裸板首装还会卡在 colcon build：lidar_tilt_correction 缺 livox_ros_driver2")
    log_error("  补法: python deploy/prebuild_so.py --with-hl-ws（同时拉 hl_ws + ws_livox 成品）")
    log_error("  确实不要（目标车已有工作区）就显式加 --no-ws-payload")
    exit(1)


def resolve_ws_payload(version):
    """确定本次要内嵌进 OTA 包的工作区载荷（hl_ws/install + ws_livox/install 成品）。

    三种来源，优先级从高到低：
      1. `--no-ws-payload`：显式不要载荷（打小包时用）；
      2. `--ws-payload <tar.gz>`：显式指定文件（人工准备 / 历史载荷）；
      3. `dist/ws-payload/v<版本>.json` 清单存在：用 prebuild_so.py --with-hl-ws
         从编译机拉回的同版本载荷（两个工作区一起）。清单里的版本 / 大小 / sha256
         全部核对，对不上宁可终止，也不把旧载荷塞进新版本包（车机上会静默换回旧
         lightning / 旧雷达驱动）。
    """
    if args.no_ws_payload:
        if args.ws_payload:
            log_error("--ws-payload 与 --no-ws-payload 不能同时使用")
            exit(1)
        return None
    if args.ws_payload:
        validate_ws_payload(args.ws_payload)
        _require_ws_livox_in_payload(args.ws_payload)
        log_success(f"工作区载荷（显式指定）: {args.ws_payload}"
                    f"（{os.path.getsize(args.ws_payload)/1048576:.1f} MB，"
                    f"含 {'+'.join(sorted(_ws_payload_workspaces(args.ws_payload)))}）")
        return args.ws_payload

    sidecar = _ws_payload_sidecar(version)
    if not os.path.isfile(sidecar):
        # OTA 包一律要带工作区成品（hl_ws + ws_livox）：车机侧按内嵌载荷整份覆盖，
        # 不带就「新后端 + 老定位/老雷达驱动」。打小包是显式选择，见 --no-ws-payload。
        log_error(f"缺 v{version} 的工作区载荷清单（{os.path.relpath(sidecar, PROJECT_ROOT)}）"
                  f"—— OTA 包必须内嵌 hl_ws + ws_livox 成品")
        if args.offline:
            log_error("  裸板首装还会卡在 colcon build（lidar_tilt_correction 缺 livox_ros_driver2）")
        log_error("  补法: python deploy/prebuild_so.py --with-hl-ws，或 --ws-payload <完整载荷.tar.gz>")
        log_error("  确实不要（目标车已有工作区）就显式加 --no-ws-payload")
        exit(1)
    try:
        with open(sidecar, encoding="utf-8") as fh:
            meta = json.load(fh)
    except (OSError, ValueError) as exc:
        log_error(f"工作区载荷清单损坏: {sidecar}（{exc}）")
        exit(1)
    if str(meta.get("version")) != version:
        log_error(f"工作区载荷清单版本 {meta.get('version')!r} 与本次版本 {version} 不一致；"
                  f"先重新拉取: python deploy/prebuild_so.py --with-hl-ws")
        exit(1)
    path = os.path.join(_WS_PAYLOAD_DIR, os.path.basename(str(meta.get("file") or "")))
    if not os.path.isfile(path):
        log_error(f"工作区载荷缺失: {path}（先 python deploy/prebuild_so.py --with-hl-ws）")
        exit(1)
    if os.path.getsize(path) != int(meta.get("size", -1)):
        log_error(f"工作区载荷大小与清单不符: {path}")
        exit(1)
    if _sha256_file(path) != meta.get("sha256"):
        log_error(f"工作区载荷 SHA256 与清单不符: {path}")
        exit(1)
    validate_ws_payload(path)
    _require_ws_livox_in_payload(path)
    log_success(f"自动内嵌工作区载荷: {os.path.relpath(path, PROJECT_ROOT)}"
                f"（{os.path.getsize(path)/1048576:.1f} MB，"
                f"含 {'+'.join(sorted(_ws_payload_workspaces(path)))}）")
    return path


def _verify_embedded_ws_payload(fileobj, allow_links=False):
    """流式检查 OTA 包内嵌的载荷：能解开、两个工作区的 install 入口都在、且无断链。

    外层 tar.gz 的 sha256 / 签名已保证字节完整，这里只补结构校验 —— 载荷坏了
    车机上会「覆盖安装后 source 不到工作区」，那时才回滚代价太大。
    必备成员：`hl_ws/install/setup.bash` 与 `ws_livox/install/setup.bash`
    （车机侧两者都是整份覆盖，缺一个就会把对应工作区换坏）。
    软链单独拦：`--symlink-install` 的工作区照原样打包只有几 MB，到车机上全是
    指向编译机 build/、src/ 的断链 —— 装完看着成功，lightning 起不来。

    allow_links=True 用于「完整首装载荷」（hl_ws/ + ws_livox/ + usr-local/）：这种载荷
    整工作区落位到 /home/linaro，包内 build/ 也在，install/ 下指向 /home/linaro/... 的
    软链落位后是有效的（ws_livox/install 全是这种链）。放行三类：指向 /home/linaro/、
    指向 /opt/ros/（ROS 底包，preflight 已要求存在）、以及相对软链（usr-local/lib 里的
    libpango_*.so.0 → 同目录实体文件）。其余绝对路径仍按断链拦下。

    返回：缺失的必备成员列表（空列表 = 通过）。
    """
    required = ("hl_ws/install/setup.bash", "ws_livox/install/setup.bash")
    found = set()
    try:
        with tarfile.open(fileobj=fileobj, mode="r|gz") as inner:
            for member in inner:
                name = member.name.lstrip("./")
                # 只拦真软链；硬链（tar -h 对同内容成员的去重）目标在包内，落位后可用
                if member.issym():
                    _tgt = member.linkname
                    _ok_link = (
                        allow_links
                        and (not _tgt.startswith("/")
                             or _tgt.startswith("/home/linaro/")
                             or _tgt.startswith("/opt/ros/"))
                    )
                    if _ok_link:
                        continue
                    log_error(f"OTA 包内 {_WS_PAYLOAD_MEMBER} 含软链成员: {name} -> {member.linkname}")
                    log_error("载荷必须是解引用后的实体文件（prebuild_so.py --with-hl-ws 已用 tar -h）；"
                              "完整首装载荷除外，但软链只能是相对路径或指向 /home/linaro、/opt/ros。"
                              "重新拉取载荷后再打包")
                    exit(1)
                if name in required:
                    found.add(name)
    except (tarfile.TarError, OSError) as exc:
        log_error(f"OTA 包内 {_WS_PAYLOAD_MEMBER} 无法解开: {exc}")
        exit(1)
    # 必须扫完整份再判：命中两个 setup.bash 就提前 return，会让它们之后的软链成员漏检
    return [n for n in required if n not in found]


def collect_livox_model_files(src_dir):
    """把雷达型号表里每个型号的 launch/config 收进包内 `deploy/livox/<型号>/{launch_ROS2,config}/`

    为什么要进 OTA 包：`ws_livox/install` 虽随内嵌载荷整份覆盖，但**每个型号对应一对
    文件名**（见 config/models/lidars.yaml），型号文件缺件时驱动直接起不来。历史缺件两次都出在这里：
      · 缺 `config/<型号>_config.json` → App 保存雷达参数回「未找到可写入的雷达配置文件」
        （app/services/lidar_apply.py 的 _targets 找不到文件），同时驱动也读不到配置起不来；
      · 缺 `launch_ROS2/<launch>` → 驱动根本拉不起来（start.sh 按型号查名，查不到就跳过）。
    这两个文件是纯数据/脚本（几十 KB），拷到位即生效、不用 colcon build，故随 OTA 包发放，
    由 deploy/update.sh 的 `_ensure_livox_models` 按车上的 lidar_type **只补缺、不覆盖**
    （现场改过的雷达 IP / 安装外参就写在该 config json 里）。

    源文件缺失一律终止构建：这几 KB 是修现场缺件的唯一远程通道，
    「包打出来了但里面没带」比「打不出包」贵得多。
    """
    variants = _lidar_variants()
    if not variants:
        log_error(f"未能从 {_LIDARS_YAML} 解析出任何雷达型号，无法收集型号文件")
        exit(1)
    count = 0
    for name, launch, cfg in variants:
        for kind, fname in (("launch_ROS2", launch), ("config", cfg)):
            src = os.path.join(_LIVOX_SRC_DIR, kind, fname)
            if not os.path.isfile(src):
                log_error(f"雷达型号 {name} 的 {kind} 源文件缺失: {os.path.normpath(src)}")
                log_error(f"  仓库源应为: Ros2/livox/ws_livox/src/livox_ros_driver2/{kind}/{fname}")
                exit(1)
            dst = os.path.join(src_dir, _LIVOX_PKG_REL, name, kind, fname)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with open(src, "rb") as fh:
                data = fh.read()
            if b"\r\n" in data:
                # Windows 检出的源码带 CRLF；落车机的文件统一 LF（.py 进的是本清单外的路径，
                # 全局的 LF 转换只覆盖 .sh/.yaml/.yml/.template，故在此就地转）
                data = data.replace(b"\r\n", b"\n")
            with open(dst, "wb") as fh:
                fh.write(data)
            count += 1
    log_success(f"雷达型号文件入包: {count} 个（{len(variants)} 个型号 × launch/config）"
                f"← {os.path.normpath(_LIVOX_SRC_DIR)}")


def collect_lightning_config(src_dir):
    """把 lightning 的 default_livox.yaml 收进包内 `deploy/lightning/`（OTA 侧补 hl_ws 缺件用）。

    为什么要进 OTA 包：车机 lightning 配置的**真源**在程序面 `$INSTALL_DIR/config/lightning.yaml`
    （与 config.yaml 同目录，OTA 整目录回收保留）；老车 / 成品车要么缺 src 要么从没写过该文件
    —— 包内这一份是**出厂兜底**，由 deploy/install.sh §6.0g
    与 deploy/update.sh 的 `_ensure_lightning_yaml` 在**只补缺、不覆盖**的前提下取用。
    缺它的后果：成品镜像车（只有 install 成品、没有 src）定位进程 `YAML::BadFile` abort
    （2026-10-14 在 192.168.90.1 实测）。该文件是纯数据（几 KB），拷到位即生效、不用 colcon build。
    源文件缺失一律终止构建。
    """
    if not os.path.isfile(_LIGHTNING_SRC):
        log_error(f"lightning 配置源文件缺失: {os.path.normpath(_LIGHTNING_SRC)}")
        log_error("  仓库源应为: Ros2/hl_ws/lightning-lm-master/config/default_livox.yaml")
        exit(1)
    dst = os.path.join(src_dir, _LIGHTNING_PKG_REL, "default_livox.yaml")
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with open(_LIGHTNING_SRC, "rb") as fh:
        data = fh.read()
    if b"\r\n" in data:
        # 与 collect_livox_model_files 同理：Windows 检出的 CRLF 落车机统一转 LF
        data = data.replace(b"\r\n", b"\n")
    with open(dst, "wb") as fh:
        fh.write(data)
    log_success(f"lightning 配置入包: {_LIGHTNING_PKG_REL}/default_livox.yaml"
                f" ← {os.path.normpath(_LIGHTNING_SRC)}")


# OTA 包内必须存在的关键件：tar 内路径 → 缺了会怎样。
# 这些件缺一件，平台侧上传/登记**照常成功**，问题只在车机刷写时才暴露，故在此拦截。
_REQUIRED_IN_PKG = {
    "robot-controller/VERSION": "版本号（apply.sh 比目标版本、健康检查都比它）",
    "firmware_manifest.json": "包内声明（须落根级，p09 只按根级成员名匹配，缺它回 4601）",
    "robot-controller/main.py": "后端入口",
    "robot-controller/start.sh": "启动脚本（systemd ExecStart）",
    "robot-controller/stop.sh": "停止脚本",
    "robot-controller/deploy/update.sh": "升级主脚本（平台 OTA 刷写钩子调它）",
    "robot-controller/deploy/ota/apply.sh": "平台 MQTT 刷写钩子（协议 09 apply）",
    "robot-controller/deploy/lightning/default_livox.yaml":
        "lightning 定位配置**出厂兜底**（真源在车机 config/lightning.yaml，install.sh §6.0g / "
        "update.sh _ensure_lightning_yaml 补缺时取它；缺了则成品车定位进程 YAML::BadFile abort）",
    "robot-controller/deploy/installer/preflight.sh": "前置体检（.run 引导头安装前调它）",
    "robot-controller/deploy/headless.sh": "去桌面脚本（首装 / 一键包 --settle-headless 调它）",
    "robot-controller/deploy/ros2/cython_build_ros.py": "ROS2 侧源码保护（升级 ROS 段调它）",
}


def verify_package(pkg_path):
    """打包后自检：tar 内必含全部关键件，且包内 VERSION 与构建版本一致。

    防呆缘由：`deploy_files` 白名单里任一文件缺失时，build.py 只打一条 warning 继续，
    于是会打出一个「平台登记成功、车机刷写失败」的残包 —— 而这类问题只到车上才暴露。
    发错包比打不出包贵得多，故在发货前的最后一道仓库可控关口卡住。
    """
    with tarfile.open(pkg_path, "r:gz") as tar:
        names = {n.lstrip("./") for n in tar.getnames()}
        missing = [p for p in _REQUIRED_IN_PKG if p not in names]
        if missing:
            log_error(f"包内缺少 {len(missing)} 个关键件（平台登记会成功，车机刷写会失败）:")
            for p in missing:
                log_error(f"    - {p}（{_REQUIRED_IN_PKG[p]}）")
            exit(1)
        try:
            pkg_version = tar.extractfile("robot-controller/VERSION").read().decode("utf-8", "replace").strip()
        except KeyError:
            pkg_version = ""
        if pkg_version != VERSION:
            log_error(f"包内 VERSION({pkg_version or '空'}) 与构建版本({VERSION}) 不一致")
            exit(1)

        manifest_name = "robot-controller/MANIFEST.json"
        if manifest_name not in names:
            log_error(f"包内缺少 {manifest_name}，无法执行文件级完整性校验")
            exit(1)
        manifest = json.loads(tar.extractfile(manifest_name).read().decode("utf-8"))
        manifest_errors = []
        for entry in manifest.get("files", []):
            rel = entry.get("path", "")
            expected = entry.get("sha256", "")
            member_name = f"robot-controller/{rel.lstrip('./')}"
            member = tar.getmember(member_name) if member_name in names else None
            if member is None or not member.isfile():
                manifest_errors.append(f"{rel}: 缺失")
                continue
            actual = hashlib.sha256(tar.extractfile(member).read()).hexdigest()
            if actual != expected:
                manifest_errors.append(f"{rel}: 哈希不匹配")
        if manifest_errors:
            log_error(f"包内 MANIFEST 校验失败（{len(manifest_errors)} 项）")
            for item in manifest_errors[:20]:
                log_error(f"    - {item}")
            exit(1)
        if _WS_PAYLOAD_MEMBER in names:
            member = tar.getmember(_WS_PAYLOAD_MEMBER)
            if not member.isfile() or member.size <= 0:
                log_error(f"包内 {_WS_PAYLOAD_MEMBER} 不是有效文件")
                exit(1)
            _missing = _verify_embedded_ws_payload(tar.extractfile(member),
                                                   allow_links=WS_PAYLOAD_ALLOW_LINKS)
            if _missing:
                log_error(f"包内 {_WS_PAYLOAD_MEMBER} 缺: " + "、".join(_missing))
                log_error("（车机上会把对应工作区覆盖成不可用状态）")
                exit(1)
            log_success(f"包内工作区载荷自检通过: {_WS_PAYLOAD_MEMBER}"
                        f"（{member.size/1048576:.1f} MB，含 hl_ws + ws_livox 的 install 入口）")
        config_name = "robot-controller/config/config.yaml"
        if not args.include_build_config and config_name in names:
            config_bytes = tar.extractfile(config_name).read()
            unsafe_config = find_nonempty_secret_values(config_bytes)
            unsafe_config += find_non_generic_identity_values(config_bytes)
            if unsafe_config:
                log_error(
                    "包内 config.yaml 仍未脱敏: " + ", ".join(unsafe_config)
                )
                log_error("非受控发布请移除凭据；确需内部原样打包时显式传 --include-build-config")
                exit(1)
    log_success(
        f"包内关键件与 MANIFEST 自检通过（{len(_REQUIRED_IN_PKG)} 项关键件，"
        f"{len(manifest.get('files', []))} 个文件，VERSION={VERSION}）"
    )


def build_offline_installer(package_path, version):
    """生成自解压离线一键安装包 .run（引导头 + 载荷）

    文件布局（车机上 `tail -n +<marker行号>` 自解压）:
        deploy/installer/installer_header.sh 的全文
        __PAYLOAD_BELOW__
        payload.tar.gz   ← 内含 robot-controller-v<版本>.tar.gz / .sha256 / .sig

    引导头在车机上做: sha256 自校验 → preflight → update.sh --local。
    不在车机侧重写安装逻辑 —— update.sh 已含首次安装分支（铺文件 / 离线装依赖 /
    ROS2 侧 colcon build / 注册并启动服务 / 健康检查 / 失败回滚）。

    外部工作区载荷（hl_ws/install + ws_livox/install）不再单独放外层：它已经内嵌在 OTA 包
    robot-controller-v*.tar.gz 的根级 ros-ws-payload.tar.gz 里，update.sh 从
    **已解出的 OTA 包**里直接识别并落位 —— 同一份载荷只存一次，.run 不会翻倍。

    产物统一放 dist/installer/，与 dist/ 下的 tar.gz / .sig / .sha256 等 OTA 产物分开。
    """
    header_path = os.path.join(PROJECT_ROOT, "deploy", "installer", "installer_header.sh")
    if not os.path.isfile(header_path):
        log_error(f"缺少引导头模板: {header_path}")
        exit(1)
    with open(header_path, "rb") as f:
        header = f.read().replace(b"\r\n", b"\n")   # Windows CRLF 会让 shebang/awk 出问题
    if not header.endswith(b"\n"):
        header += b"\n"

    missing_payload_files = [
        package_path + suffix
        for suffix in ("", ".sha256", ".sig")
        if not os.path.isfile(package_path + suffix)
    ]
    if missing_payload_files:
        log_error("一键包缺少同版本 OTA 载荷，终止生成:")
        for path in missing_payload_files:
            log_error(f"    - {os.path.basename(path)}")
        exit(1)

    payload = io.BytesIO()
    with tarfile.open(fileobj=payload, mode="w:gz") as tar:
        for suffix in ("", ".sha256", ".sig"):
            src = package_path + suffix
            tar.add(src, arcname=os.path.basename(src))

    os.makedirs(INSTALLER_OUT_DIR, exist_ok=True)
    run_path = os.path.join(INSTALLER_OUT_DIR, f"robot-controller-installer-v{version}.run")
    with open(run_path, "wb") as f:
        f.write(header)
        f.write(b"__PAYLOAD_BELOW__\n")
        f.write(payload.getvalue())

    # .run 自身留一份 sha256：跨机拷贝 / U 盘搬运后核对用（车机上引导头自校验的是包体）
    with open(run_path, "rb") as f:
        run_sha = hashlib.sha256(f.read()).hexdigest()
    with open(run_path + ".sha256", "wb") as f:
        f.write(f"{run_sha}  {os.path.basename(run_path)}\n".encode("utf-8"))

    log_success(f"离线一键安装包: {os.path.basename(run_path)}"
                f"（{os.path.getsize(run_path)/1048576:.1f} MB）")
    return run_path


def verify_offline_installer(run_path, version):
    """Validate the self-extracting wrapper and its nested payloads."""

    with open(run_path, "rb") as fh:
        run_data = fh.read()
    marker = b"__PAYLOAD_BELOW__\n"
    positions = []
    start = 0
    while True:
        pos = run_data.find(marker, start)
        if pos < 0:
            break
        positions.append(pos)
        start = pos + len(marker)
    if len(positions) != 1:
        raise ValueError(f"自解压标记数量应为 1，实际 {len(positions)}")
    header = run_data[:positions[0]]
    if not header.startswith(b"#!/bin/bash\n") or b"\r\n" in header:
        raise ValueError("自解压引导头必须使用 LF 换行并以 #!/bin/bash 开始")

    sha_path = run_path + ".sha256"
    with open(sha_path, "rb") as fh:
        expected_run_sha = fh.read().decode("utf-8").split()[0]
    actual_run_sha = hashlib.sha256(run_data).hexdigest()
    if actual_run_sha != expected_run_sha:
        raise ValueError("一键包 SHA256 与旁路校验文件不一致")

    payload = run_data[positions[0] + len(marker):]
    expected_members = {
        f"robot-controller-v{version}.tar.gz",
        f"robot-controller-v{version}.tar.gz.sha256",
        f"robot-controller-v{version}.tar.gz.sig",
    }

    with tarfile.open(fileobj=io.BytesIO(payload), mode="r:gz") as outer:
        outer_names = {member.name for member in outer.getmembers()}
        missing = expected_members - outer_names
        if missing:
            raise ValueError(f"一键包载荷缺少: {', '.join(sorted(missing))}")
        inner_name = f"robot-controller-v{version}.tar.gz"
        inner = outer.extractfile(inner_name).read()
        checksum_line = outer.extractfile(inner_name + ".sha256").read().decode("utf-8")
        expected_sha = checksum_line.split()[0]
        actual_sha = hashlib.sha256(inner).hexdigest()
        if actual_sha != expected_sha:
            raise ValueError("内层 OTA SHA256 与载荷清单不一致")
        with tarfile.open(fileobj=io.BytesIO(inner), mode="r:gz") as ota:
            ota_names = {member.name.lstrip("./") for member in ota.getmembers()}
            wheels = [
                name for name in ota_names
                if "/deploy/installer/wheels/" in name and name.endswith(".whl")
            ]
            if not wheels:
                raise ValueError("内层 OTA 未包含离线 wheel")
    if not args.no_ws_payload and _WS_PAYLOAD_MEMBER not in ota_names:
        raise ValueError("一键安装包内层 OTA 未包含外部工作区载荷（ros-ws-payload.tar.gz）——"
                         "裸板首装会在 colcon build 阶段失败（缺 livox_ros_driver2）")
    log_success(
        f"一键包自检通过（外层={len(run_data)/1048576:.1f} MB，"
        f"内层={len(inner)/1048576:.1f} MB，wheel={len(wheels)}，"
        f"ROS载荷={'有' if _WS_PAYLOAD_MEMBER in ota_names else '无'}）"
    )

# ── 命令行参数 ──
parser = argparse.ArgumentParser(description="robot-controller 打包工具")
parser.add_argument("--bump", choices=["major", "minor", "patch"],
                    help="只自增版本号后退出，不打包（编译与打包是两步：先 bump，再 prebuild_so.py 全量编译）")
parser.add_argument("--version", "-v", help="指定要打包的版本号（该版本必须已有预编 .so）")
parser.add_argument("--init-keys", action="store_true", help="初始化 RSA 签名密钥对")
parser.add_argument("--include-build-config", action="store_true",
                    help="不脱敏包内 config/config.yaml；仅限受控内部包，默认会清空设备凭据")
parser.add_argument("--legacy-model",
                    help="只换包内声明的单值 robot_type（引导尚未升级的老固件车，现场有几种老固件机型就引导几次）；"
                         "适用机型白名单 robot_types 不变，默认取构建机 config/config.yaml 的 robot_type")
parser.add_argument("--offline", action="store_true",
                    help="打**离线一键安装包**：把 aarch64 依赖 wheel（deploy/installer/wheels/）一起打进包，"
                         "并在 dist/installer/ 额外生成自解压单文件 robot-controller-installer-v<版本>.run"
                         "（车机不联网、不需开发机即可一条命令装完自持部分）")
parser.add_argument("--wheels-dir",
                    help="离线 wheel 目录（默认 dist/installer/wheels/）；--offline 时使用")
parser.add_argument("--no-download-wheels", action="store_true",
                    help="--offline 时若 wheel 目录为空，不自动下载而是直接失败（CI 想锁定产物时用）")
parser.add_argument("--ws-payload",
                    help="外部工作区载荷（tar.gz，内含 hl_ws/install + ws_livox/install 的预编译成品"
                         " + usr-local/ 第三方库，不带源码）。内嵌进 OTA 包根级 ros-ws-payload.tar.gz，"
                         "车机升级时整份覆盖 ~/hl_ws/install 与 ~/ws_livox/install 并把 usr-local/ "
                         "铺到 /usr/local（旧目录先备份、失败随主包回滚，雷达/FAST-LIO 的现场标定值回填）。"
                         "缺 usr-local/lib/liblivox_lidar_sdk_shared.so 直接拒绝打包。不传时自动取 "
                         "dist/ws-payload/v<版本>.json 指向的同版本载荷（prebuild_so.py --with-hl-ws 产出）")
parser.add_argument("--no-ws-payload", action="store_true",
                    help="不内嵌工作区载荷（只打小包时用；OTA 包默认必须带 hl_ws + ws_livox 成品）")
args = parser.parse_args()

if args.init_keys:
    init_keys()
    exit(0)

if args.bump and args.version:
    log_error("--bump 与 --version 不能同时使用")
    exit(1)

# ── 读取 & 自增版本 ──
with open(_VERSION_FILE) as f:
    old_version = f.read().strip()

# --bump：只改版本号就退出。编译与打包是两步，这里不出任何包 ——
# 免得又出现一份「没编译过的源码包」在 dist/ 里被当成发布物。
if args.bump:
    VERSION = bump_version(old_version, args.bump)
    update_version_files(VERSION)
    log_info(f"版本自增: {old_version} → {VERSION} ({args.bump})")
    log_success(f"版本已置为 {VERSION}（未打包）")
    log_info("下一步（全量编译并在编译机上出包）: python deploy/prebuild_so.py")
    exit(0)

VERSION = args.version or old_version
if args.version and VERSION != old_version:
    log_info(f"指定版本: {old_version} → {VERSION}")

OUTPUT_DIR = os.path.join(PROJECT_ROOT, "dist")
PACKAGE_NAME = f"robot-controller-v{VERSION}.tar.gz"
PACKAGE_PATH = os.path.join(OUTPUT_DIR, PACKAGE_NAME)

# 预编 .so（deploy/prebuild_so.py 在编译机上全量编出）：只认 dist/prebuilt-so/<本次版本>/。
# 没有就失败 —— 不提供"退回源码包"的兜底：受保护模块以明文 .py 上车是硬禁止。
# 也不能跨版本复用：APP_VERSION 是编译期常量，烘在 sbRos/config 的 .so 里，
# 复用时包内 VERSION 是新的、进程自报旧版本，安装器健康检查会判不一致并回滚。
# 放在改 VERSION 之前：缺 .so 时直接退出，不留一个改了一半的版本号。
PREBUILT_DIR = os.path.join(OUTPUT_DIR, "prebuilt-so", VERSION)
if not os.path.isdir(PREBUILT_DIR):
    log_error(f"没有 v{VERSION} 的预编产物: {os.path.relpath(PREBUILT_DIR, PROJECT_ROOT)}")
    log_error("打包只出二进制包，先全量编译: python deploy/prebuild_so.py")
    exit(1)

# ── 工作区载荷（hl_ws/install + ws_livox/install 成品）：本次是否内嵌进 OTA 包 ──
#     放在改 VERSION / 拷文件之前：载荷缺失或不符时直接退出，不留半新版本号。
WS_PAYLOAD = resolve_ws_payload(VERSION)
# 载荷必带 ws_livox/ → 允许 install/ 下指向 /home/linaro/ 的软链（见 _verify_embedded_ws_payload）
WS_PAYLOAD_ALLOW_LINKS = bool(WS_PAYLOAD) and "ws_livox" in _ws_payload_workspaces(WS_PAYLOAD)

# ── 更新版本号（VERSION / config/__init__.py）──
update_version_files(VERSION)

# ── 预生成 .c 文件（PC 上 Cythonize，机器人只编译 gcc，省一半时间）──
log_info("预生成 Cython .c 文件...")
_r = subprocess.run(
    [sys.executable, "-B", "setup.py", "cythonize"],
    capture_output=True, text=True, cwd=PROJECT_ROOT,
)
# 受保护模块清单 = cython_build.critical_modules()（显式清单 + app/ 整包就地展开），
# 与车机上真正会被删源码的集合保持同一份，别在这里手抄第二份。
# 必须在 if 之前取：cythonize 失败时下面仍要按这份清单清理 .c，否则 NameError
_protected = critical_modules(PROJECT_ROOT)

if _r.returncode == 0:
    _cython_ok = 0
    for _mod in _protected:
        _c_path = os.path.splitext(os.path.join(PROJECT_ROOT, _mod))[0] + ".c"
        if os.path.isfile(_c_path):
            _c_size = os.path.getsize(_c_path)
            _cython_ok += 1
            log_info(f"  [OK]  {_mod} → .c ({_c_size/1024:.0f} KB)")
    if _cython_ok:
        log_info(f"预生成完成: {_cython_ok}/{len(_protected)} 成功")
    else:
        # setup.py 在 win32 上直接 sys.exit(0) 跳过（本机没有 gcc/MSVC），
        # 这时一个 .c 都不会有；.c 由车机侧 cython_build.py 自行 cythonize + gcc 编译，
        # 不是失败。旧代码此处硬写 len(CRITICAL_MODULES) 报「48 成功」，是假数字
        log_warning("预生成跳过（本机不支持 Cython），.c 将由车机侧生成")
else:
    log_warning(f"  [FAIL] 预生成失败: {_r.stderr.strip()}")

# 离线一键安装相关产物统一放 dist/installer/，与 dist/ 下的 OTA 包（tar.gz / .sig / .sha256）分开
INSTALLER_OUT_DIR = os.path.join(OUTPUT_DIR, "installer")

# ── 离线依赖 wheel（--offline）：车机不联网也能装依赖 ──
# 目录在打包前准备好，打包时整体拷进 deploy/installer/wheels/，安装侧用
# `pip install --no-index --find-links deploy/installer/wheels` 离线装。
WHEELS_DIR = None
if args.offline:
    WHEELS_DIR = args.wheels_dir or os.path.join(INSTALLER_OUT_DIR, "wheels")
    os.makedirs(WHEELS_DIR, exist_ok=True)
    # subei-sbkit must travel with the offline bundle and must be the exact
    # artifact pinned by common.lock.json. A newer wheel in Common/python is
    # never selected implicitly.
    try:
        _sbkit_wheel, _sbkit_version = resolve_locked_sbkit_wheel(
            PROJECT_ROOT,
            os.environ.get("SBKIT_WHEEL", "").strip(),
        )
    except SbkitLockError as exc:
        log_error(f"Common wheel 锁校验失败: {exc}")
        exit(1)
    _wheel_target = os.path.join(WHEELS_DIR, os.path.basename(_sbkit_wheel))
    if os.path.abspath(_sbkit_wheel) != os.path.abspath(_wheel_target):
        shutil.copy2(_sbkit_wheel, _wheel_target)
    log_success(
        f"通用库 wheel: {os.path.basename(_sbkit_wheel)} "
        f"(lock={_sbkit_version})"
    )
    _whls = [f for f in os.listdir(WHEELS_DIR) if f.endswith(".whl")]
    if not _whls:
        if args.no_download_wheels:
            log_error(f"--no-download-wheels: wheel 目录为空且禁止下载: {WHEELS_DIR}")
            exit(1)
        log_info("wheel 目录为空，先下载 aarch64/cp310 依赖 wheel...")
        _r = subprocess.run(
            [sys.executable, "-B", os.path.join("deploy", "installer", "offline_wheels.py"),
             "--out", WHEELS_DIR, "--sbkit-wheel", _sbkit_wheel],
            cwd=PROJECT_ROOT,
        )
        if _r.returncode != 0:
            log_error("离线 wheel 下载失败，无法生成离线包")
            exit(1)
        _whls = [f for f in os.listdir(WHEELS_DIR) if f.endswith(".whl")]
    try:
        _whls = validate_wheelhouse(WHEELS_DIR)
    except WheelhouseError as exc:
        log_error(f"离线 wheelhouse 校验失败: {WHEELS_DIR}")
        for line in str(exc).splitlines():
            log_error(f"    {line}")
        log_error("请重新运行 deploy/installer/offline_wheels.py 清理并重建 wheelhouse")
        exit(1)
    _whl_mb = sum(os.path.getsize(os.path.join(WHEELS_DIR, f)) for f in _whls) / 1048576
    log_success(f"离线依赖 wheel: {len(_whls)} 个（{_whl_mb:.1f} MB）← {WHEELS_DIR}")

REQUIRED_FILES = [
    "main.py", "app/__init__.py", "business/__init__.py",
    "VERSION", "requirements.txt",
    "start.sh", "stop.sh"
]

print("\n" + "="*60)
print(f"  robot-controller 打包工具 v{VERSION}")
print("="*60 + "\n")

log_info("检查项目文件...")
missing = []
for f in REQUIRED_FILES:
    if not os.path.exists(os.path.join(PROJECT_ROOT, f)):
        missing.append(f)
        log_error(f"缺少必需文件: {f}")
if missing:
    log_error(f"存在 {len(missing)} 个缺失文件，打包终止")
    exit(1)
log_success("项目文件检查通过")

BUILD_DIR = tempfile.mkdtemp(prefix="robot-controller-build-")
SRC_DIR = os.path.join(BUILD_DIR, "robot-controller")
os.makedirs(SRC_DIR)
log_info(f"打包工作目录: {BUILD_DIR}")

log_info("复制项目文件...")

files_to_copy = [
    ("main.py", ""),
    ("requirements.txt", ""),
    ("start.sh", ""),
    ("stop.sh", ""),
    ("VERSION", ""),
    ("setup.py", ""),
    ("app", ""),
    ("business", ""),
    ("sbRosMqtt", ""),
    # sbRosPackage：ROS2 工作区源码（Action Server / 执行端 / 雷达倾斜矫正）。
    # 它不在 /opt/robot-controller 里运行，入包只是为了随 OTA 一起送到车机，
    # 由 update.sh 的 ROS 段同步进 ~/ros_ws/src 后 colcon build，
    # 再就地 Cython 保护并删除这里的暂存源码（源码不留车）。
    ("sbRosPackage", ""),
]

if os.path.exists(os.path.join(PROJECT_ROOT, "config")):
    files_to_copy.append(("config", ""))

for src, dst in files_to_copy:
    src_path = os.path.join(PROJECT_ROOT, src)
    dst_path = os.path.join(SRC_DIR, dst, os.path.basename(src))
    if os.path.isdir(src_path):
        shutil.copytree(src_path, dst_path)
    else:
        shutil.copy2(src_path, dst_path)

_packaged_config = os.path.join(SRC_DIR, "config", "config.yaml")
if args.include_build_config:
    log_warning("保留构建机 config/config.yaml（--include-build-config，仅限受控内部包）")
elif os.path.isfile(_packaged_config):
    _changed_config = sanitize_config_file(_packaged_config)
    log_success(
        f"包内配置已脱敏（重置 {len(_changed_config)} 个身份/凭据字段: "
        f"{', '.join(_changed_config) or '无变化'}）"
    )
else:
    log_warning("构建机没有 config/config.yaml；首次安装将使用脚本内置默认配置")

deploy_dir = os.path.join(SRC_DIR, "deploy")
os.makedirs(deploy_dir, exist_ok=True)
deploy_files = [
    "deploy/update.sh",
    "deploy/cython_build.py",
    # 配置键补齐器：install.sh / update.sh 用它把包内新增的配置键补进现场持久化配置
    # （config.yaml / lightning.yaml / /etc/robot-controller/env / systemd unit）。
    # 缺它 = 所有补键调用静默跳过，新版本新增的参数永远进不了升级现场。
    "deploy/ensure_config_keys.py",
    "deploy/robot-controller.service",
    "deploy/env.template",
    "deploy/install.sh",
    # 车机端全量卸载脚本（sudo bash /opt/robot-controller/deploy/uninstall.sh [-y|--dry-run]）：
    # 只删「程序面」（service、/opt/robot-controller、/etc/robot-controller、ros_ws、.so-build、
    # 内核缓冲/日志轮转），保留数据面 sb/v2.0/{data,maps,logs} 与镜像预置的 hl_ws / ws_livox。
    # 用途是把车机还原成「未安装」以验证一键安装链路。此前漏在白名单外，现场只能另取。
    "deploy/uninstall.sh",
    # 内核 UDP 缓冲固化（DDS 点云链路必需）：deploy/system/ 镜像目标机 /etc/sysctl.d/ 路径，
    # 由 install.sh §6.6 / update.sh 的 _ensure_runtime_essentials 落位到
    # /etc/sysctl.d/99-ros-dds.conf 并 sysctl --system。缺它 = socket 缓冲退回出厂 208KB，
    # 60MB/s loopback UDP 点云持续内核丢包（实测丢包率 9.49%、run_loc_online 空转 72.6% CPU）。
    "deploy/system/etc/sysctl.d/99-ros-dds.conf",
    # 日志轮转：deploy/system/ 镜像目标机 /etc/ 路径，由 install.sh §6.7 /
    # update.sh 的 _ensure_runtime_essentials 落位到 /etc/logrotate.d/robot-controller。
    # 缺它 = logs/ 下 run_loc_online.log（~780MB/天）、ros/human_tracker.log（~30MB/天）
    # 无上限增长（2026-09-10 实测曾涨到 678MB 撑爆根分区）。
    # 只有这一条规则：曾经另发过 human_tracker 单文件规则，与现场遗留的
    # /etc/logrotate.d/robot-controller 对同一路径重复登记 → logrotate 每天失败。
    "deploy/system/etc/logrotate.d/robot-controller",
    # 车机 WiFi 热点(AP)+互联网共享配置脚本（install.sh §9 / update.sh §7 装完即调用；
    # 含 wlan1 现场 WiFi 上行，内置三套站点凭据（禾伦_5G / Ahl6666 / subei888），并把出网
    # 优先级定为「现场 WiFi 主上行 /
    # 4G usb0 兜底」——NM 按设备类型给的默认 metric 会让 4G(USB 以太网=100) 反压
    # 现场 WiFi(600)，不显式定序就会「连着 WiFi 却上不了网」）
    "deploy/net_ap.sh",
    # 车机「雷达网口」静态地址配置脚本（install.sh §9b / update.sh §7b 装完即调用）：
    # 把雷达所在的物理有线网口配成 192.168.3.50/24（无网关、never-default），与雷达
    # （192.168.3.135）同网段通信。缺它 = 自检「雷达网络：已连通但没有雷达网段地址」、
    # 雷达驱动绑定 host_ip 失败、无点云、定位起不来（2026-10-14 在 192.168.90.1 实测）。
    # 自动识别网口（本车队 eth1 / 仅 eth0 两种都有）、幂等、不硬失败。
    "deploy/net_lidar.sh",
    # 雷达 IP 校准工具（纯 Python，讲 Livox SDK2 的 UDP 命令协议）：雷达被现场用
    # Livox Viewer 改过 IP 后，驱动只认固定值 config.yaml 的 lidar_ip，会一直
    # 「found lidar not defined in the user-defined config」→ 无点云、建图起不来。
    # 由 net_lidar.sh 在「目标 IP ping 不通」时调用，搜到雷达后把地址写回固定值。
    "deploy/tools/livox_set_ip.py",
    # 车机 headless 化脚本（卸图形桌面 + 切 multi-user.target）：**首次安装末尾自动执行**
    # —— update.sh 首次安装分支 §8 / install.sh §10 都以 -y 调用，且只告警不硬失败；
    # 已在用的车机走 OTA 不动其桌面。也可手动跑:
    #   sudo bash /opt/robot-controller/deploy/headless.sh [-y]
    "deploy/headless.sh",
    # 平台 MQTT 主动升级的刷写钩子（协议 09 § cmd = apply），缺失会让平台通道 apply 直接失败
    "deploy/ota/apply.sh",
    # ROS2 工作区（sbRosPackage）的源码保护脚本 —— update.sh 的 ROS 段就地用它把
    # install/site-packages 下的 .py 编译成 .so，缺它则 ROS 侧升级直接判失败并回滚
    "deploy/ros2/cython_build_ros.py",
    # ── 以下四个与 deploy/installer/wheels/ 同属「离线一键安装」链路 ──
    # 依赖安装（离线优先）：install.sh / update.sh 都调它，配合 wheels/ 离线装。
    # 注意：只入包车机侧要用的这几个；offline_wheels.py 与 installer_header.sh 是打包机工具，
    # 不入包（明文脚本不白随包发出去）。
    "deploy/installer/install_deps.sh",
    # 系统库补全（apt，联网）：工作区成品链的 PCL / OpenCV / glog / gflags / TBB / yaml-cpp
    # 等系统库不在包内，由 install.sh / update.sh 调它联网补；末尾用 ldd 复核成品依赖。
    # 缺它 = 裸板装到 colcon build / 节点启动才报 shared libraries 错误。
    "deploy/installer/install_sysdeps.sh",
    # 离线一键包的车机前置体检：由 .run 引导头在安装前调用（缺失则引导头跳过体检）
    "deploy/installer/preflight.sh",
    # 车机侧编译加速（ccache + swap）：安装/升级时车机要 colcon build + 编 ROS 侧 .so，
    # 由 install.sh / update.sh 在编译前调用（幂等，缺失只告警不阻断）。缺它 = 每次升级
    # 都要全量编译，且升级时生产程序还在跑、内存紧张容易被 OOM 杀掉编译进程。
    "deploy/ensure_build_cache.sh",
    # 车机侧额外依赖清单（numpy / Cython / setuptools）：离线安装时与 wheels/ 配合，
    # 声明 requirements.txt 之外、运行/编译必需的模块
    "deploy/installer/requirements-device.txt",
    # MQTT action=debug 的受控诊断脚本与白名单清单。
    "deploy/debug_scripts/manifest.json",
    "deploy/debug_scripts/loc_diagnostics.sh",
]
for df in deploy_files:
    src_path = os.path.join(PROJECT_ROOT, df)
    if not os.path.exists(src_path):
        log_warning(f"缺少部署文件: {df}（不入包）")
        continue
    # 按相对路径落位（保留 deploy/ota/ 这类子目录），不能平铺进 deploy/
    dst_path = os.path.join(SRC_DIR, df)
    os.makedirs(os.path.dirname(dst_path), exist_ok=True)
    shutil.copy2(src_path, dst_path)

# ── 雷达型号文件入包（OTA 侧补 ~/ws_livox 缺件用，见 collect_livox_model_files）──
# 必须在 tar 打包前完成；与 ros-ws-payload（工作区成品，独立根级成员）互不影响。
collect_livox_model_files(SRC_DIR)

# ── lightning 配置入包（车机 config/lightning.yaml 的**出厂兜底**用）──
# 与上面同理：纯数据文件，落包内 deploy/lightning/（不是包内 config/ —— 那儿是现场配置区，
# 升级时按现场值保留），由 install.sh §6.0g / update.sh 的 _ensure_lightning_yaml 只补缺。
collect_lightning_config(SRC_DIR)

# ── 离线依赖 wheel 入包（--offline）：deploy/installer/wheels/ ──
if WHEELS_DIR:
    _dst_wheels = os.path.join(deploy_dir, "installer", "wheels")
    os.makedirs(_dst_wheels, exist_ok=True)
    _n = 0
    for f in _whls:
        shutil.copy2(os.path.join(WHEELS_DIR, f), os.path.join(_dst_wheels, f))
        _n += 1
    log_success(f"离线依赖 wheel 入包: deploy/installer/wheels/（{_n} 个）")

signing_dir = os.path.join(deploy_dir, "signing")
os.makedirs(signing_dir, exist_ok=True)
public_key = os.path.join(_SIGNING_DIR, "public.pem")
if os.path.exists(public_key):
    shutil.copy2(public_key, signing_dir)
    log_info(f"  [OK] 签名公钥: signing/public.pem")

# .sh 文件权限已在 shutil.copy2 时保留，无需重复设置

# 将 .sh / .yaml 文件转为 LF 换行符（防止 Windows CRLF 污染）
log_info("转换 .sh / .yaml 文件为 LF 换行符...")
for root, dirs, files in os.walk(SRC_DIR):
    for f in files:
        if f.endswith((".sh", ".yaml", ".yml", ".template")):
            fp = os.path.join(root, f)
            with open(fp, "rb") as fh:
                data = fh.read()
            if b"\r\n" in data:
                data = data.replace(b"\r\n", b"\n")
                with open(fp, "wb") as fh:
                    fh.write(data)
                log_info(f"  转换: {os.path.relpath(fp, SRC_DIR)}")

log_info("清理不需要的文件...")
for root, dirs, files in os.walk(SRC_DIR):
    for d in dirs:
        if d == "__pycache__":
            shutil.rmtree(os.path.join(root, d))
    for f in files:
        if f.endswith(".pyc") or f.endswith(".pyo"):
            os.remove(os.path.join(root, f))
        if f.endswith(".md"):
            os.remove(os.path.join(root, f))
        # .c 文件由服务器端缓存管理，不需要打包在 tar.gz 中
        if f.endswith(".c"):
            os.remove(os.path.join(root, f))

# sbRosPackage/tools/ 只有部署期诊断脚本（action_probe.py），且只被 deploy/ros2/
# remote_update_ros.py 从仓库里取用；车机 OTA 流程完全不碰它，不入包 ——
# 免得明文脚本白随包发出去。
_ros_tools = os.path.join(SRC_DIR, "sbRosPackage", "tools")
if os.path.isdir(_ros_tools):
    shutil.rmtree(_ros_tools)
    log_info("  排除: sbRosPackage/tools/（部署期诊断脚本，不入包）")

log_success("文件复制完成")

log_info(f"应用预编 .so: {os.path.relpath(PREBUILT_DIR, PROJECT_ROOT)}")
_n_so, _so_bytes = apply_prebuilt_so(SRC_DIR, PREBUILT_DIR)
log_success(f"二进制包: {_n_so} 个 .so ({_so_bytes/1048576:.1f} MB)，受保护模块不含明文源码")

log_info("生成构建清单...")
generate_manifest(SRC_DIR)

log_info("生成包内声明...")
FIRMWARE_MANIFEST = write_firmware_manifest(BUILD_DIR, args.legacy_model)

log_info("开始打包...")
os.makedirs(OUTPUT_DIR, exist_ok=True)

with tarfile.open(PACKAGE_PATH, "w:gz") as tar:
    tar.add(SRC_DIR, arcname="robot-controller")
    # 根级（与 robot-controller/ 同级）—— 见 write_firmware_manifest 说明
    tar.add(FIRMWARE_MANIFEST, arcname="firmware_manifest.json")
    # 根级工作区载荷：车机侧 update.sh 按固定成员名识别，整份覆盖 ~/hl_ws/install
    if WS_PAYLOAD:
        tar.add(WS_PAYLOAD, arcname=_WS_PAYLOAD_MEMBER)

# 出包自检：关键件齐全 + 包内 VERSION 一致。缺件时上面只 warning，残包必须在这里拦住
verify_package(PACKAGE_PATH)

package_size = os.path.getsize(PACKAGE_PATH)
file_count = sum(1 for _ in tarfile.open(PACKAGE_PATH, "r:gz"))

log_info("计算 SHA256 校验值...")
with open(PACKAGE_PATH, "rb") as f:
    sha256_hash = hashlib.sha256(f.read()).hexdigest()

SHA256_PATH = PACKAGE_PATH + ".sha256"
with open(SHA256_PATH, "wb") as f:
    f.write(f"{sha256_hash}  {os.path.basename(PACKAGE_PATH)}\n".encode("utf-8"))
log_success(f"SHA256 校验文件: {SHA256_PATH}")

log_info("签名包文件...")
sign_file(PACKAGE_PATH)

# ── 离线一键安装包（--offline）：自解压单文件 .run ──
RUN_PATH = build_offline_installer(PACKAGE_PATH, VERSION) if args.offline else None
if RUN_PATH:
    try:
        verify_offline_installer(RUN_PATH, VERSION)
    except (OSError, tarfile.TarError, ValueError, KeyError) as exc:
        log_error(f"一键包生成后自检失败: {exc}")
        for path in (RUN_PATH, RUN_PATH + ".sha256"):
            if os.path.isfile(path):
                os.remove(path)
        exit(1)

shutil.rmtree(BUILD_DIR)

# ── 清理本地预生成的 .c 文件（.c 只会进车机缓存, 不进 tar.gz, 见上面的 exclude）──
for _mod in _protected:
    _c_path = os.path.join(PROJECT_ROOT, os.path.splitext(_mod)[0] + ".c")
    if os.path.isfile(_c_path):
        os.remove(_c_path)

log_success("打包完成")
print("\n" + "="*60)
print(f"  输出文件:  {PACKAGE_NAME}")
print(f"  路径:      {PACKAGE_PATH}")
print(f"  大小:      {package_size/1024:.0f} KB")
print(f"  文件数:    {file_count}")
print(f"  版本:      v{VERSION}")
print(f"  包类型:    二进制包（主包 + ROS 业务模块预编 .so；车机只编 interface_package / lidar_tilt_correction）")
if RUN_PATH:
    print(f"  离线一键包: {os.path.relpath(RUN_PATH, PROJECT_ROOT)}")
    print(f"    车机上执行: sudo bash {os.path.basename(RUN_PATH)}")
print("="*60 + "\n")
