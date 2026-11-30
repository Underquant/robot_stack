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

# 本文件落位后即 <工程>/build.py（工程根下），不参与 sbkit 包的相对导入。
# 工程根由环境变量 ROBOT_PROJECT_ROOT 注入，缺省回退到本文件所在目录（build.py 位于工程根，不再上溯）。
_ENV_ROOT = os.environ.get("ROBOT_PROJECT_ROOT", "")


def project_root(cli_root: str = None) -> str:
    """工程根：命令行参数 > 环境变量 ROBOT_PROJECT_ROOT > 本文件所在目录（build.py 在工程根）"""
    return os.path.abspath(cli_root or _ENV_ROOT or os.path.dirname(os.path.abspath(__file__)))


PROJECT_ROOT = project_root()
sys.path.insert(0, PROJECT_ROOT)
from deploy.cython_build import critical_modules, BUNDLE_SUBDIRS, all_protected_modules
# 纯逻辑（版本自增 / 机型解析 / profile 列表）抽到 version_util —— 本文件是顶层脚本，
# import 即执行打包流程，逻辑放在这里无法被单测。
from deploy.version_util import (bump_version as _bump_version,
                                 list_model_profiles as _list_model_profiles,
                                 read_robot_type as _read_robot_type)

_VERSION_FILE = os.path.join(PROJECT_ROOT, "VERSION")
_CONFIG_FILE = os.path.join(PROJECT_ROOT, "sbkit", "ros", "config.py")

_SIGNING_DIR = os.path.join(PROJECT_ROOT, "deploy", "signing")
_PRIVATE_KEY = os.path.join(_SIGNING_DIR, "private.pem")
_PUBLIC_KEY = os.path.join(_SIGNING_DIR, "public.pem")

# ── 版本自增（实现见 deploy/version_util.py，本文件只做告警出口的适配）──
def bump_version(version, part="patch"):
    """
    自增版本号：只接受纯 semver 主体（`2.0.0`→`2.0.1`），不接受 `-grinder-s1` 这类后缀
    —— 平台 OTA 与协议 09 都拿版本号做比较，带后缀会被判成另一个版本。
    """
    return _bump_version(version, part, on_warn=log_warning)

def update_version_files(new_version):
    """更新 VERSION 和 config.py 中的版本号"""
    # 更新 VERSION（newline="\n" 强制 LF：Windows 文本模式会把 \n 写成 \r\n，
    # 导致车机 cat VERSION 读出带 \r，健康检查版本比较失败而误回滚）
    with open(_VERSION_FILE, "w", newline="\n") as f:
        f.write(new_version + "\n")
    log_success(f"VERSION: {new_version}")

    # 更新 config.py 中的 APP_VERSION
    with open(_CONFIG_FILE, "r", encoding="utf-8") as f:
        content = f.read()
    content = re.sub(
        r'APP_VERSION\s*=\s*"[^"]*"',
        f'APP_VERSION = "{new_version}"',
        content
    )
    with open(_CONFIG_FILE, "w", encoding="utf-8", newline="\n") as f:
        f.write(content)
    log_success(f"sbkit/ros/config.py APP_VERSION: {new_version}")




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
    """取本机型 —— 与设备侧 sbkit.ros.config.ROBOT_TYPE 同源（config/config.yaml 的 robot_type）"""
    # 解析（剥行内注释 / 引号）见 deploy/version_util.py；默认值是本工程的出厂机型
    return _read_robot_type(PROJECT_ROOT, default="robot_grinder_3h", on_warn=log_warning)

def read_supported_models():
    """本包适用的机型白名单 —— 就是包内实际携带的机型 profile

    机型差异的唯一收口处是 config/models/<robot_type>.yaml（文件名 = 机型名，见
    sbkit/models/profile.py），而打包时这个目录是整目录带上的，所以「包支持哪些机型」
    = 这个目录里有哪些 profile。lidars.yaml 是雷达型号表、与机型无关（按台装配决定），
    不算机型，必须排除 —— 混进去会让白名单里多一个永远匹配不上的名字。
    """
    return _list_model_profiles(PROJECT_ROOT, on_warn=log_warning)


def write_firmware_manifest(build_dir, legacy_model=None):
    """生成**包内声明** firmware_manifest.json（协议 09 § 包内声明：版本与适用机型）

    必须落在 tar **根级**（与 `robot-controller/` 同级）—— 设备侧
    sbkit/cloud/firmware.py:_read_manifest 只按根级成员名匹配，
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
    = 主包 critical_modules + ROS2 侧 ros_protected_modules），四个 bundle 子目录按
    cython_build.BUNDLE_SUBDIRS 整目录排除 —— 不在这里手抄第二份清单。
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
    for sub in BUNDLE_SUBDIRS:
        full = os.path.join(src_dir, sub)
        if os.path.isdir(full):
            shutil.rmtree(full)
            log_info(f"  排除源码目录: {sub}/")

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

def build_offline_installer(package_path, version):
    """生成自解压离线一键安装包 .run（引导头 + 载荷）

    文件布局（车机上 `tail -n +<marker行号>` 自解压）:
        deploy/installer/installer_header.sh 的全文
        __PAYLOAD_BELOW__
        payload.tar.gz   ← 内含 robot-controller-v<版本>.tar.gz / .sha256 / .sig

    引导头在车机上做: sha256 自校验 → preflight --strict → update.sh --local。
    不在车机侧重写安装逻辑 —— update.sh 已含首次安装分支（铺文件 / 离线装依赖 /
    colcon build ROS2 侧 / 注册并启动服务 / 健康检查 / 失败回滚）。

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

    payload = io.BytesIO()
    with tarfile.open(fileobj=payload, mode="w:gz") as tar:
        for suffix in ("", ".sha256", ".sig"):
            src = package_path + suffix
            if not os.path.isfile(src):
                log_warning(f"缺少 {os.path.basename(src)}，载荷不含它")
                continue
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

# ── 命令行参数 ──
parser = argparse.ArgumentParser(description="robot-controller 打包工具")
parser.add_argument("--bump", choices=["major", "minor", "patch"], default="patch",
                    help="版本自增幅度 (默认: patch)")
parser.add_argument("--version", "-v", help="手动指定版本号（跳过自增）")
parser.add_argument("--init-keys", action="store_true", help="初始化 RSA 签名密钥对")
parser.add_argument("--from-prebuilt", action="store_true",
                    help="复用当前版本号，用 dist/prebuilt-so/<版本>/ 的预编 .so 打二进制包（版本号已在预编前自增过）")
parser.add_argument("--so-dir", help="指定预编 .so 目录（默认 dist/prebuilt-so/<版本>/）")
parser.add_argument("--no-so", action="store_true", help="强制打源码包（即使有预编 .so）")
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
args = parser.parse_args()

if args.init_keys:
    init_keys()
    exit(0)

if args.from_prebuilt and args.version:
    log_error("--from-prebuilt 与 --version 不能同时使用")
    exit(1)

# ── 读取 & 自增版本 ──
with open(_VERSION_FILE) as f:
    old_version = f.read().strip()

if args.from_prebuilt:
    VERSION = old_version
    log_info(f"复用当前版本: {VERSION}（--from-prebuilt）")
elif args.version:
    VERSION = args.version
    log_info(f"手动指定版本: {old_version} → {VERSION}")
else:
    VERSION = bump_version(old_version, args.bump)
    log_info(f"版本自增: {old_version} → {VERSION} ({args.bump})")

# ── 更新版本号（VERSION / sbkit/ros/config.py）──
update_version_files(VERSION)

# ── 预生成 .c 文件（PC 上 Cythonize，机器人只编译 gcc，省一半时间）──
log_info("预生成 Cython .c 文件...")
_r = subprocess.run(
    [sys.executable, "-B", "setup.py", "cythonize"],
    capture_output=True, text=True, cwd=PROJECT_ROOT,
)
# 受保护模块清单 = cython_build.critical_modules()（按目录规则现算 + sbkit 子包整包展开），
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

OUTPUT_DIR = os.path.join(PROJECT_ROOT, "dist")
PACKAGE_NAME = f"robot-controller-v{VERSION}.tar.gz"
PACKAGE_PATH = os.path.join(OUTPUT_DIR, PACKAGE_NAME)

# 预编 .so（由 deploy/prebuild_so.py 在车机上生成）：命中则打二进制包，否则打源码包
PREBUILT_DIR = args.so_dir or os.path.join(OUTPUT_DIR, "prebuilt-so", VERSION)
if args.from_prebuilt and not os.path.isdir(PREBUILT_DIR):
    log_error(f"--from-prebuilt 需要预编产物，但目录不存在: {PREBUILT_DIR}")
    log_error("先运行: python deploy/prebuild_so.py")
    exit(1)
USE_PREBUILT = (not args.no_so) and os.path.isdir(PREBUILT_DIR)

# 离线一键安装相关产物统一放 dist/installer/，与 dist/ 下的 OTA 包（tar.gz / .sig / .sha256）分开
INSTALLER_OUT_DIR = os.path.join(OUTPUT_DIR, "installer")

# ── 离线依赖 wheel（--offline）：车机不联网也能装依赖 ──
# 目录在打包前准备好，打包时整体拷进 deploy/installer/wheels/，安装侧用
# `pip install --no-index --find-links deploy/installer/wheels` 离线装。
WHEELS_DIR = None
if args.offline:
    WHEELS_DIR = args.wheels_dir or os.path.join(INSTALLER_OUT_DIR, "wheels")
    os.makedirs(WHEELS_DIR, exist_ok=True)
    _whls = [f for f in os.listdir(WHEELS_DIR) if f.endswith(".whl")]
    if not _whls:
        if args.no_download_wheels:
            log_error(f"--no-download-wheels: wheel 目录为空且禁止下载: {WHEELS_DIR}")
            exit(1)
        log_info("wheel 目录为空，先下载 aarch64/cp310 依赖 wheel...")
        _r = subprocess.run(
            [sys.executable, "-B", os.path.join("deploy", "installer", "offline_wheels.py"),
             "--out", WHEELS_DIR],
            cwd=PROJECT_ROOT,
        )
        if _r.returncode != 0:
            log_error("离线 wheel 下载失败，无法生成离线包")
            exit(1)
        _whls = [f for f in os.listdir(WHEELS_DIR) if f.endswith(".whl")]
    if not _whls:
        log_error(f"wheel 目录仍为空: {WHEELS_DIR}")
        exit(1)
    _whl_mb = sum(os.path.getsize(os.path.join(WHEELS_DIR, f)) for f in _whls) / 1048576
    log_success(f"离线依赖 wheel: {len(_whls)} 个（{_whl_mb:.1f} MB）← {WHEELS_DIR}")

REQUIRED_FILES = [
    "main.py", "sbkit/__init__.py", "VERSION", "requirements.txt",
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
    # 新主控的 Python 库是单个 sbkit 包（8 个子包在其内），不再有 app / sbCommon / sbRos / sbRosMqtt。
    ("sbkit", ""),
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

deploy_dir = os.path.join(SRC_DIR, "deploy")
os.makedirs(deploy_dir, exist_ok=True)
deploy_files = [
    "deploy/update.sh",
    "deploy/cython_build.py",
    "deploy/robot-controller.service",
    "deploy/env.template",
    "deploy/install.sh",
    # 车机 WiFi 热点(AP)+互联网共享配置脚本（install.sh §9 / update.sh §7 装完即调用；
    # 含 wlan1 现场 WiFi 上行，默认连 禾伦_5G）
    "deploy/net_ap.sh",
    # 平台 MQTT 主动升级的刷写钩子（协议 09 § cmd = apply），缺失会让平台通道 apply 直接失败
    "deploy/ota/apply.sh",
    # ROS2 工作区（sbRosPackage）的源码保护脚本 —— update.sh 的 ROS 段就地用它把
    # install/site-packages 下的 .py 编译成 .so，缺它则 ROS 侧升级直接判失败并回滚
    "deploy/ros2/cython_build_ros.py",
    # ── 以下三个与 deploy/installer/wheels/ 同属「离线一键安装」链路 ──
    # 依赖安装（离线优先）：install.sh / update.sh 都调它，配合 wheels/ 离线装。
    # 注意：只入包车机侧要用的三个；offline_wheels.py 与 installer_header.sh 是打包机工具，
    # 不入包（明文脚本不白随包发出去）。
    "deploy/installer/install_deps.sh",
    # 离线一键包的车机前置体检：由 .run 引导头在安装前调用（缺失则引导头跳过体检）
    "deploy/installer/preflight.sh",
    # 车机侧额外依赖清单（numpy / Cython / setuptools）：离线安装时与 wheels/ 配合，
    # 声明 requirements.txt 之外、运行/编译必需的模块
    "deploy/installer/requirements-device.txt",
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

# ── 离线依赖 wheel 入包（--offline）：deploy/installer/wheels/ ──
if WHEELS_DIR:
    _dst_wheels = os.path.join(deploy_dir, "installer", "wheels")
    os.makedirs(_dst_wheels, exist_ok=True)
    _n = 0
    for f in sorted(os.listdir(WHEELS_DIR)):
        if f.endswith(".whl"):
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

if USE_PREBUILT:
    log_info(f"应用预编 .so: {os.path.relpath(PREBUILT_DIR, PROJECT_ROOT)}")
    _n_so, _so_bytes = apply_prebuilt_so(SRC_DIR, PREBUILT_DIR)
    log_success(f"二进制包模式: {_n_so} 个 .so ({_so_bytes/1048576:.1f} MB)，受保护模块不含明文源码")
else:
    if args.from_prebuilt:
        log_error("--from-prebuilt 要求使用预编 .so（不能与 --no-so 同用）")
        exit(1)
    log_info("源码包模式: 受保护模块以明文 .py 入包，由车机侧 Cython 编译")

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
print(f"  包类型:    {'二进制包（主包 + ROS 业务模块预编 .so；车机只编 interface_package / lidar_tilt_correction）' if USE_PREBUILT else '源码包（车机侧 Cython 编译）'}")
if RUN_PATH:
    print(f"  离线一键包: {os.path.relpath(RUN_PATH, PROJECT_ROOT)}")
    print(f"    车机上执行: sudo bash {os.path.basename(RUN_PATH)}")
print("="*60 + "\n")