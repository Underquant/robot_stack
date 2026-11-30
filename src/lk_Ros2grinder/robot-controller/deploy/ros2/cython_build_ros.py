#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS2 ament_python 包源码保护 — 将包内 .py 编译为 .so 并删除源码

与 remote_update.py / cython_build.py 同模式（不发布源码），专用于 ROS2 工作区
（如 remote_update_ros.py 部署的 robot_actions 包）。

用法（在机器人端执行）:
  python3 cython_build_ros.py <pkg_dir> [...]            # 编译多个包(保护源码)
  python3 cython_build_ros.py --check <pkg_dir> [...]    # 仅检查编译状态
  python3 cython_build_ros.py --script <file.py> [...]   # 编译单个独立脚本(如 action_probe)

设计:
  - 保留包目录下的 __init__.py（包结构必需）, 其余 .py 全部编译为 .so
  - 临时 setup.py 生成在包目录的父级, build_ext --inplace 把 .so 生成到包目录内
  - 编译成功后删除源 .py, 清理 build/、.c、__pycache__ 中间产物
"""
import glob
import os
import shutil
import subprocess
import sys

# Ubuntu 22.04 的 apt 版 numpy 是 1.21.5，它会给 distutils 打补丁（替换
# distutils.ccompiler.new_compiler）；而 setuptools>=60 默认用自己的 _distutils，
# 于是 build_ext 调用到 numpy 那个补丁版 new_compiler 时签名对不上，直接:
#   TypeError: Compiler.__init__() takes from 1 to 3 positional arguments
#              but 4 were given
# 车机上实测（setuptools 84.0.0 + numpy 1.21.5）就是这个报错，编译 0 个、失败全部。
# 让 setuptools 回到 stdlib distutils 两边就对齐了（Python 3.10 仍带 stdlib distutils）。
# 放在模块顶部: build_pkg / build_script 两处 spawn 子进程都会继承到。
# setdefault 不覆盖调用方已有的设置。
os.environ.setdefault("SETUPTOOLS_USE_DISTUTILS", "stdlib")

KEEP = {"__init__.py"}


def eprint(*a, **k):
    print(*a, file=sys.stderr, **k)


def _check_deps():
    """检查 Cython 和 C 编译器"""
    try:
        import Cython  # noqa: F401
    except ImportError:
        eprint("[ERROR] Cython 未安装，请先: pip3 install cython")
        return False
    if not (shutil.which("gcc") or shutil.which("cc")):
        eprint("[ERROR] 未找到 C 编译器 (gcc/cc)，请安装 build-essential")
        return False
    return True


def discover(pkg_dir):
    """扫描包目录, 返回 [(module_name, py_abs_path)]，排除 __init__.py"""
    base = os.path.basename(os.path.normpath(pkg_dir))
    out = []
    for root, dirs, files in os.walk(pkg_dir):
        dirs[:] = [d for d in dirs if d not in ("__pycache__", "build")]
        for f in sorted(files):
            if not f.endswith(".py") or f in KEEP:
                continue
            rel = os.path.relpath(root, pkg_dir)
            mod = base if rel == "." else f"{base}.{rel.replace(os.sep, '.')}"
            out.append((f"{mod}.{f[:-3]}", os.path.join(root, f)))
    return out


def _write_setup(parent, extensions):
    """在 parent 目录生成临时 setup.py（Extension 源路径相对 parent）"""
    setup_py = os.path.join(parent, "_cython_build_setup.py")
    lines = [
        "import sys",
        "from setuptools import setup, Extension",
        "from Cython.Build import cythonize",
        # docstrings 是全局开关，不是编译指令（写进 compiler_directives 会报 unknown
        # compiler directive）。它在代码生成期被读，这里置 False 即不把明文文档字符串
        # 编进 .so（口径与主包 setup.py 一致，2026-10-13 加）。
        "from Cython.Compiler import Options as _cy_options",
        "_cy_options.docstrings = False",
        "exts = [",
    ]
    for mod, src_abs in extensions:
        rel = os.path.relpath(src_abs, parent)
        lines.append(f"    Extension({mod!r}, [{rel!r}]),")
    lines += [
        "]",
        # binding=True 保留（函数自省要用）；embedsignature 关掉：它会把函数签名写成明文
        # 文档字符串嵌进 .so（embedsignature 默认就是 False，这里显式写死防被人改回）。
        "setup(ext_modules=cythonize(exts, language_level='3str',",
        "      compiler_directives={'binding': True, 'embedsignature': False}))",
    ]
    with open(setup_py, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    return setup_py


def _find_so(py_abs):
    """查找 py 对应 .so（xxx.cpython-*.so / xxx.so）"""
    base = os.path.splitext(py_abs)[0]
    return glob.glob(base + ".*.so") + glob.glob(base + ".so")


def _clean_artifacts(target_dir):
    """清理 .c、build/、__pycache__（保留 .so）"""
    for c in glob.glob(os.path.join(target_dir, "**", "*.c"), recursive=True):
        if os.path.isfile(c):
            os.remove(c)
    build = os.path.join(target_dir, "build")
    if os.path.isdir(build):
        shutil.rmtree(build, ignore_errors=True)
    for root, dirs, _ in os.walk(target_dir):
        for d in dirs:
            if d == "__pycache__":
                shutil.rmtree(os.path.join(root, d), ignore_errors=True)


def _strip_files(sos):
    """对指定 .so 去局部符号（strip --strip-unneeded）+ 去编译器指纹（.comment）

    strip -g 不够：symtab 里的 __pyx_doc_<模块>_<行号>_<函数名> 等局部符号会原样留下
    （实测主包 lifespan.so 留 713 个）。--strip-unneeded 只保留动态加载必需的符号，
    PyInit_* 在 .dynsym 里、不受影响。口径与主包 cython_build.strip_so_files 一致。
    """
    strip = shutil.which("strip")
    if not strip:
        eprint("[WARNING] 未找到 strip，跳过（.so 将保留符号表）")
        return 0
    objcopy = shutil.which("objcopy")
    n = 0
    for so in sos:
        if not os.path.isfile(so):
            continue
        try:
            subprocess.run([strip, "--strip-unneeded", so], check=True, capture_output=True)
            if objcopy:
                # .comment 不是符号/调试段，strip 不动它；失败不致命
                subprocess.run([objcopy, "--remove-section=.comment", so], capture_output=True)
            n += 1
        except Exception as e:  # noqa: BLE001
            eprint(f"  [WARN] strip 失败 {so}: {e}")
    if n:
        eprint(f"  [OK] 已 strip {n} 个 .so")
    return n


def _strip_sos(root):
    """递归 strip root 下所有 .so"""
    return _strip_files(glob.glob(os.path.join(root, "**", "*.cpython-*.so"), recursive=True))


def build_pkg(pkg_dir, remove_src=True):
    """编译一个包目录 → .so；返回 (compiled, failed)"""
    if not os.path.isdir(pkg_dir):
        eprint(f"[ERROR] 包目录不存在: {pkg_dir}")
        return 0, 0
    modules = discover(pkg_dir)
    if not modules:
        eprint(f"[OK] {pkg_dir}: 无待编译 .py（已全部保护）")
        return 0, 0
    parent = os.path.dirname(os.path.abspath(pkg_dir))
    setup_py = _write_setup(parent, modules)
    try:
        result = subprocess.run(
            [sys.executable, setup_py, "build_ext", "--inplace",
             "-j", str(os.cpu_count() or 4)],
            cwd=parent, capture_output=True, text=True,
        )
    finally:
        if os.path.exists(setup_py):
            os.remove(setup_py)

    if result.returncode != 0:
        eprint(f"[ERROR] 编译失败: {pkg_dir}")
        eprint(result.stderr[-2000:] if result.stderr else "(无 stderr)")
        return 0, len(modules)

    compiled, failed = 0, 0
    for mod, py_abs in modules:
        if _find_so(py_abs):
            if remove_src and os.path.isfile(py_abs):
                os.remove(py_abs)
            compiled += 1
        else:
            eprint(f"  [WARN] 未生成 .so: {py_abs}")
            failed += 1
    _strip_sos(pkg_dir)
    _clean_artifacts(pkg_dir)
    return compiled, failed


def _clean_script_artifacts(parent, script_path):
    """独立脚本编译后清理中间产物。

    注意: 不能像 _clean_artifacts 那样递归删除 parent 下所有 .c 和 build/ —
    独立脚本的 parent 可能是整个 colcon 工作区 (含 build/ 与 rosidl 生成的 .c),
    误删会导致 install (symlink 模式) 失效。
    """
    base = os.path.splitext(os.path.basename(script_path))[0]
    for c in glob.glob(os.path.join(parent, base + ".c")):
        if os.path.isfile(c):
            os.remove(c)
    for root, dirs, _ in os.walk(parent):
        for d in dirs:
            if d == "__pycache__":
                shutil.rmtree(os.path.join(root, d), ignore_errors=True)


def build_script(script_path, remove_src=True):
    """编译单个独立脚本（如 action_probe.py）为 .so"""
    if not os.path.isfile(script_path):
        eprint(f"[ERROR] 脚本不存在: {script_path}")
        return 0, 1
    base = os.path.splitext(os.path.basename(script_path))[0]
    parent = os.path.dirname(os.path.abspath(script_path))
    setup_py = _write_setup(parent, [(base, script_path)])
    try:
        result = subprocess.run(
            [sys.executable, setup_py, "build_ext", "--inplace",
             "-j", str(os.cpu_count() or 4)],
            cwd=parent, capture_output=True, text=True,
        )
    finally:
        if os.path.exists(setup_py):
            os.remove(setup_py)
    if result.returncode != 0:
        eprint(f"[ERROR] 编译失败: {script_path}")
        eprint(result.stderr[-2000:] if result.stderr else "(无 stderr)")
        return 0, 1
    if _find_so(script_path):
        if remove_src and os.path.isfile(script_path):
            os.remove(script_path)
        # 只 strip 本脚本产出的 .so：parent 可能是整个 colcon 工作区，递归会误伤第三方扩展
        _strip_files(_find_so(script_path))
        _clean_script_artifacts(parent, script_path)
        return 1, 0
    eprint(f"[WARN] 未生成 .so: {script_path}")
    return 0, 1


def check_pkg(pkg_dir):
    """检查包编译状态"""
    modules = discover(pkg_dir)
    if not modules:
        eprint(f"[OK] {pkg_dir}: 无待编译 .py")
        return
    for mod, py_abs in modules:
        tag = "[OK] 已编译 .so" if _find_so(py_abs) else "[SRC] 仍是源码"
        eprint(f"  {tag}  {py_abs}")


def main():
    args = sys.argv[1:]
    if "--check" in args:
        args = [a for a in args if a != "--check"]
        for pkg in args:
            check_pkg(pkg)
        return 0
    if "--script" in args:
        i = args.index("--script")
        script = args[i + 1] if i + 1 < len(args) else ""
        if not script:
            eprint("[usage] python3 cython_build_ros.py --script <file.py>")
            return 1
        if not _check_deps():
            return 1
        compiled, failed = build_script(script)
        eprint(f"[RESULT] script {script}: 编译 {compiled}, 失败 {failed}")
        return 0 if failed == 0 else 1

    pkgs = args
    if not pkgs:
        eprint("[usage] python3 cython_build_ros.py <pkg_dir> [...]")
        return 1
    if not _check_deps():
        return 1
    total_c, total_f = 0, 0
    for pkg in pkgs:
        compiled, failed = build_pkg(pkg)
        eprint(f"[RESULT] {pkg}: 编译 {compiled}, 失败 {failed}")
        total_c += compiled
        total_f += failed
    return 0 if total_f == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
