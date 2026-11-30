#!/usr/bin/env python3
"""下载车机侧离线依赖 wheel（aarch64 / cp310）到 dist/installer/wheels/。

为什么需要：车机现场常常没有外网。install.sh / update.sh 的依赖安装走公网 PyPI，
断网即失败（update.sh 里还被 `|| true` 吞掉，表现成「装完了但一 import 就
ModuleNotFoundError」）。本脚本把依赖一次性下到 dist/installer/wheels/，由 build.py --offline
随包打进 deploy/installer/wheels/，安装时用 `pip install --no-index --find-links` 离线装。

依赖清单（不手抄第二份，改依赖只改这两个文件）：
  * requirements.txt                    后端运行时依赖
  * deploy/installer/requirements-device.txt  车机侧额外依赖（numpy 运行时；Cython / setuptools 编译 ROS 侧源码保护）

用法:
  python deploy/installer/offline_wheels.py                # 下到 dist/installer/wheels/（默认 cp310 / aarch64）
  python deploy/installer/offline_wheels.py --python 310   # 指定目标 Python 版本（major+minor 拼串）
  python deploy/installer/offline_wheels.py --out <dir>    # 指定输出目录
  python deploy/installer/offline_wheels.py --list         # 只打印将要下载的清单，不下载

注意：本脚本在**打包机**（通常是 Windows）上跑，靠 pip 的跨平台下载能力取 aarch64 wheel，
不依赖车机在线。
"""
import argparse
import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile

try:
    from .sbkit_lock import SbkitLockError, resolve_locked_sbkit_wheel
    from .wheelhouse import WheelhouseError, validate_wheelhouse
except ImportError:  # direct script execution: python deploy/installer/offline_wheels.py
    from sbkit_lock import SbkitLockError, resolve_locked_sbkit_wheel
    from wheelhouse import WheelhouseError, validate_wheelhouse

_INSTALLER_DIR = os.path.dirname(os.path.abspath(__file__))              # deploy/installer/
PROJECT_ROOT = os.path.dirname(os.path.dirname(_INSTALLER_DIR))          # robot-controller/

# 目标平台：Ubuntu 22.04 / glibc 2.35 / aarch64。给足三个 manylinux 标签 ——
# 新一点的包只发 manylinux_2_28，老一点只发 manylinux2014；车机 glibc 2.35 两者都兼容。
# 少了标签的后果不是"少下几个包"，而是 pip 直接判「找不到匹配的 wheel」整轮失败。
_PLATFORMS = ("manylinux2014_aarch64", "manylinux_2_17_aarch64", "manylinux_2_28_aarch64")


def log(msg):
    print(f"[wheels] {msg}", flush=True)


def _die(msg):
    print(f"[ERROR]  {msg}", flush=True)
    sys.exit(1)


def _read_requirements(path):
    """读 requirements 文件里的分发名（去注释/空行，按行取，不做版本解析）

    只做「把清单交给 pip 去解析」这一件事：版本约束、传递依赖、平台标记全由 pip 处理，
    本脚本不重复实现一遍 resolver。
    """
    items = []
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            for raw in f:
                line = raw.split("#", 1)[0].strip()
                if line:
                    items.append(line)
    except OSError as e:
        _die(f"读取依赖清单失败: {path} ({e})")
    return items


def collect_requirements():
    """合并 requirements.txt（项目根）+ requirements-device.txt（deploy/installer/，可缺，缺了只提示）"""
    sources = (
        os.path.join(PROJECT_ROOT, "requirements.txt"),
        os.path.join(_INSTALLER_DIR, "requirements-device.txt"),
    )
    reqs = []
    for path in sources:
        if not os.path.isfile(path):
            log(f"跳过不存在的依赖清单: {os.path.relpath(path, PROJECT_ROOT)}")
            continue
        items = _read_requirements(path)
        log(f"{os.path.relpath(path, PROJECT_ROOT)}: {len(items)} 项")
        reqs.extend(items)
    if not reqs:
        _die("没有可下载的依赖项（requirements.txt 为空或不存在）")
    return reqs


def _find_sbkit_wheel(explicit: str = ""):
    """Find the Common wheel pinned by common.lock.json."""
    candidate = explicit.strip() or os.environ.get("SBKIT_WHEEL", "").strip()
    try:
        wheel, version = resolve_locked_sbkit_wheel(PROJECT_ROOT, candidate)
    except SbkitLockError as exc:
        _die(str(exc))
    log(f"Common 锁文件: subei-sbkit {version} / {os.path.basename(wheel)}")
    return wheel


def _split_local_wheels(reqs, local_wheels):
    """Remove local distributions from the remote pip-download set."""
    local_names = []
    for path in local_wheels:
        name = os.path.basename(path)
        local_names.append(name.split("-", 1)[0].replace("_", "-").lower())
    remote = [
        item for item in reqs
        if item.split("=", 1)[0].split("<", 1)[0].split(">", 1)[0]
        .strip().replace("_", "-").lower() not in local_names
    ]
    return remote


def _replace_wheelhouse(staged_dir, out_dir):
    """Replace only generated .whl files after the staged set is validated."""

    staged = validate_wheelhouse(staged_dir)
    os.makedirs(out_dir, exist_ok=True)
    parent = os.path.dirname(os.path.abspath(out_dir))
    backup_dir = tempfile.mkdtemp(prefix=".wheelhouse-backup-", dir=parent)
    old_wheels = sorted(glob.glob(os.path.join(out_dir, "*.whl")))
    moved_old = []
    moved_new = []
    try:
        for old in old_wheels:
            shutil.move(old, os.path.join(backup_dir, os.path.basename(old)))
            moved_old.append(old)
        for name in staged:
            shutil.move(
                os.path.join(staged_dir, name),
                os.path.join(out_dir, name),
            )
            moved_new.append(os.path.join(out_dir, name))
        validate_wheelhouse(out_dir)
    except Exception:
        for new in moved_new:
            if os.path.exists(new):
                os.remove(new)
        for old in moved_old:
            backup = os.path.join(backup_dir, os.path.basename(old))
            if os.path.exists(backup):
                shutil.move(backup, old)
        raise
    finally:
        shutil.rmtree(backup_dir, ignore_errors=True)
    return len(old_wheels)


def download(reqs, out_dir, py_ver, local_wheels=()):
    out_dir = os.path.abspath(out_dir)
    os.makedirs(os.path.dirname(out_dir), exist_ok=True)
    staged_dir = tempfile.mkdtemp(
        prefix=".wheelhouse-download-", dir=os.path.dirname(out_dir)
    )
    cmd = [
        sys.executable, "-m", "pip", "download",
        "-d", staged_dir,
        "--only-binary=:all:",
        "--python-version", py_ver,
        "--implementation", "cp",
        "--abi", f"cp{py_ver}",
    ]
    for plat in _PLATFORMS:
        cmd += ["--platform", plat]
    cmd += reqs

    log(f"目标: python{py_ver[0]}.{py_ver[1:]} / aarch64 / 输出 {out_dir}")
    log("执行: " + " ".join(cmd[:6]) + " ...")
    r = subprocess.run(cmd, cwd=PROJECT_ROOT)
    if r.returncode != 0:
        shutil.rmtree(staged_dir, ignore_errors=True)
        _die("pip download 失败（检查网络 / 包名拼写 / 是否有该平台的 wheel）；"
             "本次不出离线包，请修好后重跑")
    for wheel in local_wheels:
        shutil.copy2(wheel, os.path.join(staged_dir, os.path.basename(wheel)))
    try:
        validate_wheelhouse(staged_dir)
        replaced = _replace_wheelhouse(staged_dir, out_dir)
        if replaced:
            log(f"已替换并清理旧 wheel: {replaced} 个")
    except (WheelhouseError, OSError) as exc:
        _die(f"下载结果处理失败，旧 wheelhouse 已回滚:\n{exc}")
    finally:
        shutil.rmtree(staged_dir, ignore_errors=True)


def summarize(out_dir):
    try:
        files = validate_wheelhouse(out_dir)
    except WheelhouseError as exc:
        _die(f"wheelhouse 校验失败:\n{exc}")
    total = sum(os.path.getsize(os.path.join(out_dir, f)) for f in files)
    log(f"完成: {len(files)} 个 wheel，{total / 1048576:.1f} MB")
    # 纯 Python 包（none-any）与平台包混在一起时，缺 aarch64 包往往不报错而是静默少装，
    # 这里把非 none-any 的包点名打出来，便于人工核对关键的 C 扩展是否真下载到了。
    native = [f for f in files if "none-any" not in f]
    if native:
        log("含本地扩展的 wheel:")
        for f in native:
            log(f"  | {f}")
    return len(files)


def main():
    parser = argparse.ArgumentParser(description="下载车机侧离线依赖 wheel 到 dist/installer/wheels/")
    parser.add_argument("--out", default=os.path.join(PROJECT_ROOT, "dist", "installer", "wheels"),
                        help="输出目录（默认 dist/installer/wheels/）")
    parser.add_argument("--python", default="310",
                        help="目标 Python 版本，major+minor 拼串（默认 310 = 3.10，车机 humble 的版本）")
    parser.add_argument("--list", action="store_true", help="只打印依赖清单，不下载")
    parser.add_argument("--check", action="store_true", help="只校验现有 wheelhouse，不下载")
    parser.add_argument("--sbkit-wheel", default="",
                        help="本地 subei-sbkit wheel；默认找同级 Common/python")
    args = parser.parse_args()

    if not re.fullmatch(r"\d{2,3}", args.python):
        _die(f"--python 需形如 310 / 38，收到: {args.python}")

    reqs = collect_requirements()
    if args.list:
        for item in reqs:
            print(item)
        return 0
    if args.check:
        summarize(args.out)
        return 0

    local_wheel = _find_sbkit_wheel(args.sbkit_wheel)
    download(_split_local_wheels(reqs, [local_wheel]), args.out, args.python, [local_wheel])
    summarize(args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
