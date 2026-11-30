"""
Cython 编译脚本 — 将核心 Python 模块编译为 .so 原生二进制

用法:
  python3 deploy/cython_build.py                     # 编译 /opt/robot-controller
  python3 deploy/cython_build.py /path/to/install     # 编译指定目录

依赖:
  pip install cython setuptools
  gcc / g++ (系统 C 编译器)

设计要点:
  - 模块级增量编译：update.sh 在编译前恢复旧 .so，源码 MD5 未变的模块直接跳过
  - 增量比对的基准是「源码 MD5 清单」(.cython-cache/src-md5.json)，不保留 .py 原文
  - .c 一律不留：Cython 会把源码原文以注释形式嵌进 .c，放在车上等于源码落盘
  - 受保护清单按目录现算（见 critical_modules），不手抄模块列表 —— 漏登记 = 明文源码留车
  - 依赖不满足或编译失败一律 exit(1) 硬失败：调用方据此回滚，绝不以源码形式上线
    （退出码 0 会被 update.sh 当成编译成功，于是明文 .py 随"升级成功"留在车上）
"""
import hashlib
import os
import sys
import shutil
import subprocess
import glob
import json

# Ubuntu 22.04 的 apt 版 numpy 是 1.21.5，它会给 distutils 打补丁（替换
# distutils.ccompiler.new_compiler）；而 setuptools>=60 默认用自己的 _distutils，
# 于是 build_ext 调用到 numpy 那个补丁版 new_compiler 时签名对不上，直接:
#   TypeError: Compiler.__init__() takes from 1 to 3 positional arguments
#              but 4 were given
# 让 setuptools 回到 stdlib distutils 两边就对齐了（Python 3.10 仍带 stdlib distutils）。
# 放在模块顶部: 本脚本所有 build_ext 子进程都会继承到；setdefault 不覆盖调用方的设置。
os.environ.setdefault("SETUPTOOLS_USE_DISTUTILS", "stdlib")

# ── 受保护源码根 — 这些目录下的 .py 一律编译为 .so 并从车机删除 ──
# 2026-09-24: 原为手写的 CRITICAL_MODULES 清单，现改为按目录规则现算（见 critical_modules）。
# 手写清单的失败模式是"漏登记" —— 新增模块忘了加一行，该模块的 .py 就不会被删，
# 明文业务源码留在车上；改名则留下孤儿旧名 .so。现算与 setup.py 的 _discover_py_files
# 走同一条规则（递归收 .py、只跳过各根目录自己的顶层 __init__.py），不可能漂移。
_PROTECTED_ROOTS = ("sbkit/common", "sbkit/commonDb", "sbkit/commonIot", "sbkit/commonAi",
                    "sbkit/models", "sbkit/ros", "sbkit/cloud", "sbkit/web")

# 资产树例外：sbkit/ros_pkg 与 sbkit/deploy **不**在受保护清单内（它们不是要被 Cython 化的
# 模块；ros_pkg 的 ROS2 包另见 ROS_PROTECTED_PKGS，deploy 是部署脚本树）。
# 新主控已无「子目录合并成 _bundle」机制（8 个子包各自是独立包），故 BUNDLE_SUBDIRS 留空，
# 保留常量以维持对外接口（cython_build.BUNDLE_SUBDIRS 仍被 build.py 引用）。
_BUNDLE_ROOT = "sbkit"
_BUNDLE_PREFIX = "_bundle"

# 不删除 .c 文件的例外模式（某些 .c 可能来自 pip 包而非本模块编译）
_KEEP_C_DIRS = {"site-packages", "dist-packages"}

# 「源码子目录 → 合并编译后的 _bundle」映射：这些子目录的 .py 编译进对应 _bundle.so 后，
# 整目录删除。build.py 打二进制包时按同一份映射排除，避免手抄第二份清单导致漂移。
# 新主控 sbkit 不再做子目录合并，故为空表。
BUNDLE_SUBDIRS = {}


def critical_modules(install_dir: str) -> list:
    """受保护模块清单 — 按目录规则现算，不再手抄列表。

    sbkit 下 8 个子包（common/db/iot/ai/models/ros/cloud/web）根下的 .py 全部受保护：
    递归收，只跳过各根目录自己的顶层 __init__.py（包入口保持源码），与 setup.py 的
    _discover_py_files 同一条规则。三个消费方（车机删源码 / build.py 排除包内明文 /
    prebuild_so 校验预编产物）共用这一份，不存在"新增模块忘了登记"这种漂移。

    资产树 sbkit/ros_pkg 与 sbkit/deploy 不在清单内（不参与 Cython 化）。

    注意：二进制包（包内只剩 .so、无 .py）下这里算出来几乎是空的 —— 那批 .so 的完整性由
    包内 MANIFEST.json 兜（见 _missing_sos_from_manifest）。
    """
    out = []
    bundle_base = os.path.join(install_dir, _BUNDLE_ROOT)
    if os.path.isdir(bundle_base):
        for f in sorted(os.listdir(bundle_base)):
            if f.startswith(_BUNDLE_PREFIX) and f.endswith(".py"):
                out.append(f"{_BUNDLE_ROOT}/{f}")
    for top in _PROTECTED_ROOTS:
        base = os.path.join(install_dir, top)
        if not os.path.isdir(base):
            continue
        for root, _dirs, files in os.walk(base):
            for f in sorted(files):
                if not f.endswith(".py") or f.startswith(_BUNDLE_PREFIX):
                    continue
                if root == base and f == "__init__.py":
                    continue
                out.append(os.path.relpath(os.path.join(root, f), install_dir)
                           .replace(os.sep, "/"))
    return out


# ── ROS2 侧受保护模块（sbRosPackage 下的 3 个 ament_python 包）──
# 这 3 个包不装在 /opt/robot-controller 下，而是随 OTA 包送到车机、由 colcon 装进
# ~/ros_ws/install/<pkg>/lib/python3.x/site-packages。规则必须与车机侧执行保护的
# deploy/ros2/cython_build_ros.py 的 discover() 完全一致（递归收 .py、只留 __init__.py），
# 否则会出现「包内删了 .py，车机却认为还有源码要编」这类静默错配。
# 另两个包（interface_package / lidar_tilt_correction）是 ament_cmake：.action 与 .cpp 是
# ROS 构建系统的输入，无法预编，只能以源码随包，由车机 colcon 生成/编译。
ROS_PROTECTED_PKGS = (
    "sbRosPackage/sb_ros_log/sb_ros_log",
    "sbRosPackage/robot_actions/robot_actions",
    "sbRosPackage/robot_path_follower/robot_path_follower",
)


def ros_protected_modules(project_root: str) -> list:
    """ROS2 侧受保护模块（相对 project_root 的 .py 路径）"""
    out = []
    for rel in ROS_PROTECTED_PKGS:
        base = os.path.join(project_root, *rel.split("/"))
        if not os.path.isdir(base):
            continue
        for root, dirs, files in os.walk(base):
            dirs[:] = [d for d in dirs if d not in ("__pycache__", "build")]
            for f in sorted(files):
                if f.endswith(".py") and f != "__init__.py":
                    out.append(os.path.relpath(os.path.join(root, f), project_root)
                               .replace(os.sep, "/"))
    return out


def all_protected_modules(project_root: str) -> list:
    """主包 + ROS2 侧的全部受保护模块，排序去重。

    build.py 打二进制包（用它把 .py 换成 .so）与 prebuild_so.py 校验预编产物共用这一份：
    任何一方少算一部分，都会漏掉「包内少了某个 .so」这种错版。
    """
    return sorted(set(critical_modules(project_root)) | set(ros_protected_modules(project_root)))


def eprint(*args, **kwargs):
    print(*args, file=sys.stderr, **kwargs)


def check_dependencies(install_dir=None):
    """检查 Cython 和 C 编译器是否可用

    离线包自带 deploy/installer/wheels/ 时优先离线安装（车机不联网）；没有或装失败再回退公网。
    """
    try:
        import Cython
        eprint(f"[INFO] Cython {Cython.__version__} 已安装")
    except ImportError:
        eprint("[WARNING] Cython 未安装，尝试自动安装...")
        wheels_dir = os.path.join(install_dir, "deploy", "installer", "wheels") if install_dir else None
        cmds = []
        if wheels_dir and os.path.isdir(wheels_dir) and any(
                f.endswith(".whl") for f in os.listdir(wheels_dir)):
            cmds.append([sys.executable, "-m", "pip", "install",
                         "--no-index", "--find-links", wheels_dir,
                         "cython", "setuptools", "-q"])
        cmds.append([sys.executable, "-m", "pip", "install", "cython", "setuptools", "-q"])
        installed = False
        for cmd in cmds:
            try:
                subprocess.run(cmd, check=True, capture_output=True)
                installed = True
                break
            except Exception:
                continue
        if installed:
            eprint("[INFO] Cython 安装成功")
        else:
            eprint("[ERROR] Cython 安装失败，请手动执行: pip install cython setuptools")
            return False

    # 检查 C 编译器
    cc = shutil.which("gcc") or shutil.which("cc")
    if not cc:
        eprint("[ERROR] 未找到 C 编译器 (gcc/cc)，请安装 build-essential")
        return False
    return True


def get_setup_py_path(install_dir: str) -> str:
    """获取标准 setup.py 路径"""
    setup_path = os.path.join(install_dir, "setup.py")
    if not os.path.isfile(setup_path):
        eprint(f"[ERROR] 未找到 setup.py: {setup_path}")
        sys.exit(1)
    return setup_path


def _find_so_for_module(mod_path: str, install_dir: str) -> str | None:
    """查找模块对应的 .so 文件路径，不存在则返回 None"""
    base = os.path.splitext(os.path.join(install_dir, mod_path))[0]
    so_pattern = base + ".cpython-*.so"
    matched = glob.glob(so_pattern)
    return matched[0] if matched and os.path.isfile(matched[0]) else None


def _get_compiled_bundles(install_dir: str) -> set:
    """返回实际编译成功的 bundle 模块相对路径集合（直接检查 .so 文件）

    bundle 清单取自 BUNDLE_SUBDIRS 的值（常量），**不能**走 critical_modules() 现算：
    后者靠列举磁盘上的 _bundle*.py 得出清单，而本函数在 remove_source_files 之后才被
    调用（main 第 5 步），那时这些 .py 已被删除，现算必然返回空集 —— 四个子目录于是
    永远打成"未编译"、永远不删，commonAi 等目录的明文源码就留在了车上。
    """
    return {mod for mod in BUNDLE_SUBDIRS.values()
            if _find_so_for_module(mod, install_dir)}


# 本安装目录真正拥有的业务根 = 受保护根 + bundle 根（install.sh 只拷这几棵进 /opt）。
# 用来给下面的 MANIFEST 核对划边界，理由见 _missing_sos_from_manifest。
_INSTALL_OWNED_ROOTS = _PROTECTED_ROOTS + (_BUNDLE_ROOT,)


def _missing_sos_from_manifest(install_dir: str) -> list:
    """按包内 MANIFEST.json 核对 .so 是否真的落地（二进制包的完整性兜底）

    受保护清单改成按目录现算后，二进制包（无 .py 可遍历）已经推不出"该有哪些 .so"，
    而漏投某个 .so 的后果是运行期才 ImportError（健康检查还未必发现）。包内 MANIFEST.json
    是打包时逐文件生成的，正好是那份期望清单；源包的 MANIFEST 里只有明文 .py、没有 .so
    条目，所以这里对源包天然为空、不误报。

    但 MANIFEST 是打包机按**它自己的 staged 源码树**逐文件生成的，不等于"本目录该有的
    文件清单"，直接逐条比对会误报，实测两种：

    1) 目录外的条目 —— build.py 打 OTA 包时 SRC_DIR 里同时含 sbRosPackage/（ROS2 工作区
       源码，update.sh 装到 ~/ros_ws/src），而 install.sh 从不把它拷进
       /opt/robot-controller。这类条目在 /opt 下"必然缺失"，按第一级目录过滤掉。
    2) 本轮正要重编的模块 —— 上面的循环对"需编译"的模块会先删掉旧 .so 以强制重生成，
       于是它此刻必然"缺失"。但源码 .py 在，本次编译就会产出（编译失败则是硬失败，
       走不到这里），不算漏投。判据就是 .py 是否还在。
    """
    manifest = os.path.join(install_dir, "MANIFEST.json")
    if not os.path.isfile(manifest):
        return []
    try:
        with open(manifest, encoding="utf-8") as f:
            files = json.load(f).get("files", [])
    except (OSError, ValueError, AttributeError):
        eprint(f"[WARNING] MANIFEST.json 无法解析，跳过 .so 完整性核对: {manifest}")
        return []
    missing = []
    for entry in files:
        if not isinstance(entry, dict):
            continue
        rel = str(entry.get("path", ""))
        if not (rel.endswith(".so") and ".cpython-" in rel):
            continue
        if rel.split("/", 1)[0] not in _INSTALL_OWNED_ROOTS:
            continue
        # 模块路径要砍在 ".cpython-" 上：splitext 只剥最后一段扩展名，对
        # foo.cpython-310-aarch64-linux-gnu.so 会剥出 foo.cpython-310-aarch64-linux-gnu，
        # 拼不出 .py 的真实路径（_find_so_for_module 那边是拿 .py 求 .so，方向相反，无此坑）。
        mod_rel = rel.split(".cpython-", 1)[0]
        if os.path.isfile(os.path.join(install_dir, mod_rel + ".py")):
            continue
        if not os.path.isfile(os.path.join(install_dir, rel)):
            missing.append(rel)
    return sorted(missing)


def find_orphan_sos(install_dir: str, modules: list) -> list:
    """找出与源码共存的"多余 .so"：不在受保护清单里（改名/删模块后的残留）

    改名会留下旧名 .so —— cython_build 只按当前源码清单找 .so，碰不到它，也不会删它：
    留着不会崩（无人 import），但会掩盖"改名到底有没有生效"。只在源码型安装下判定
    （同级目录还有业务 .py 才算证据），二进制包（无 .py）不会误报。
    只报告、不删除 —— 误删会 ImportError，清理交给人。
    """
    expected = {os.path.splitext(m)[0] for m in modules}
    orphans = []
    for so_path in glob.glob(os.path.join(install_dir, "**", "*.cpython-*.so"), recursive=True):
        rel = os.path.relpath(so_path, install_dir).replace(os.sep, "/")
        if rel.split(".cpython-", 1)[0] in expected:
            continue
        sibling = os.path.dirname(os.path.join(install_dir, rel))
        if not any(f.endswith(".py") and f != "__init__.py" for f in os.listdir(sibling)):
            continue
        orphans.append(rel)
    return sorted(orphans)


def _src_md5_path(install_dir: str) -> str:
    """增量比对基准文件：{模块相对路径: 上次编译时源码 MD5}"""
    return os.path.join(install_dir, ".cython-cache", "src-md5.json")


def _md5_of(path: str) -> str:
    with open(path, 'rb') as f:
        return hashlib.md5(f.read()).hexdigest()


def load_src_md5(install_dir: str) -> dict:
    """读取源码 MD5 清单；缺失/损坏时返回空表（效果是全部重编一次）"""
    try:
        with open(_src_md5_path(install_dir), encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    return {k: v for k, v in data.items() if isinstance(v, str)}


def save_src_md5(install_dir: str, src_md5: dict):
    path = _src_md5_path(install_dir)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(src_md5, f, indent=2, sort_keys=True)


def record_py_hash(install_dir: str, src_md5: dict, mod_path: str):
    """记录当前 .py 的 MD5（必须在删除 .py 之前调用）。

    只留哈希、不拷源码：早先把 .py 整份拷进 .cython-cache/py-src/ 当比对基准，
    等于又把受保护模块的明文源码落了一份盘（车上直接可读）。
    """
    src = os.path.join(install_dir, mod_path)
    if os.path.isfile(src):
        src_md5[mod_path] = _md5_of(src)


def migrate_legacy_src_cache(install_dir: str, src_md5: dict) -> int:
    """清掉历史遗留的 py-src 明文源码缓存，转成 MD5 记账。

    老版本把 .py 拷进 .cython-cache/py-src/ 当增量比对基准。车上还见过目录名里带
    字面反斜杠的第二套布局（.cython-cache/py-src\\sbRos/...），所以这里按前缀扫
    .cython-cache 下的条目，两套都收。比对只用得上 MD5，读完就把整棵删掉；
    清单里已有的记录不覆盖。
    """
    cache_root = os.path.join(install_dir, ".cython-cache")
    if not os.path.isdir(cache_root):
        return 0
    migrated = 0
    for name in sorted(os.listdir(cache_root)):
        if not name.startswith("py-src"):
            continue
        entry = os.path.join(cache_root, name)
        # 布局 A: py-src/sbRos/core/x.py      → 后缀 "" + 相对路径
        # 布局 B: py-src\sbRos/core/x.py      → 后缀 "\sbRos"（在目录名里） + 相对路径
        prefix = name[len("py-src"):].replace("\\", "/").strip("/")
        if os.path.isdir(entry):
            for root, _dirs, files in os.walk(entry):
                for f in files:
                    if not f.endswith(".py"):
                        continue
                    full = os.path.join(root, f)
                    rel = os.path.relpath(full, entry).replace("\\", "/")
                    mod_path = f"{prefix}/{rel}" if prefix else rel
                    if mod_path not in src_md5:
                        src_md5[mod_path] = _md5_of(full)
                    migrated += 1
            shutil.rmtree(entry, ignore_errors=True)
        else:
            os.remove(entry)
    return migrated


def should_skip_module(mod_path: str, install_dir: str, src_md5: dict) -> bool:
    """
    检查模块是否可以跳过编译（使用已恢复的旧 .so）

    判定条件：
      1. .so 文件已存在（从备份恢复）
      2. .py 的 MD5 与上次编译时记录的一致（见 record_py_hash）
    满足两者则跳过编译，直接使用旧 .so。
    """
    py_path = os.path.join(install_dir, mod_path)
    if not os.path.isfile(py_path):
        # .py 源文件不存在，跳过（该模块本次没有新源码）
        return True

    # 条件1：.so 已存在（从备份恢复）
    if not _find_so_for_module(mod_path, install_dir):
        return False

    # 条件2：.py 与上次编译时记录的 MD5 一致
    old_hash = src_md5.get(mod_path)
    if not old_hash:
        # 没有比对基准（首次部署/清单丢失）→ 重编一次，之后就有基准了
        return False
    return _md5_of(py_path) == old_hash


def purge_c_files(install_dir: str) -> int:
    """删除安装目录下所有 .c（含 .cython-cache/ 里的快照），只放过 site-packages。

    Cython 默认 emit_code_comments=True，生成的 .c 会把 .py 原文以注释形式嵌进去，
    留在车上等于源码泄漏（setup.py 已改 emit_code_comments=False，这里再兜一层）。
    增量编译只依赖 .so + src-md5.json，不需要 .c 缓存，所以编译完直接清干净。

    注：必须用 os.walk，不能用 glob('**/*.c')——glob 的 ** 不进入以 . 开头的目录，
    会漏掉 .cython-cache/ 里那一整份 .c 快照。
    """
    removed = 0
    for root, _dirs, files in os.walk(install_dir):
        if any(k in root for k in _KEEP_C_DIRS):
            continue
        for f in files:
            if not f.endswith(".c"):
                continue
            os.remove(os.path.join(root, f))
            removed += 1
    if removed:
        eprint(f"  [✓] 已删除 {removed} 个 .c（不留源码注释）")
    return removed


def remove_source_files(install_dir: str, src_md5: dict):
    """删除已编译成功的 .py 源文件（.so 存在时删除对应的 .py）"""
    deleted = 0
    kept = 0
    for mod_path in critical_modules(install_dir):
        full_path = os.path.join(install_dir, mod_path)
        if not os.path.isfile(full_path):
            continue
        if _find_so_for_module(mod_path, install_dir):
            record_py_hash(install_dir, src_md5, mod_path)
            os.remove(full_path)
            deleted += 1
        else:
            eprint(f"  [!] 保留（未找到 .so）: {mod_path}")
            kept += 1
    if deleted:
        eprint(f"  [✓] 已删除 {deleted} 个 .py 源文件")
    if kept:
        eprint(f"  [.] 保留 {kept} 个 .py（无对应 .so）")


def clean_build_artifacts(install_dir: str):
    """
    清理编译中间产物（build/ 目录、__pycache__）

    .c 由 purge_c_files() 统一清理，这里不重复处理。
    """
    # 清理 build/ 目录（setup.py build_ext 副产物）
    build_dir = os.path.join(install_dir, "build")
    if os.path.isdir(build_dir):
        shutil.rmtree(build_dir)
        eprint(f"  [✓] 已清理 build/ 目录")
    # 清理 __pycache__ 目录
    for root, dirs, _ in os.walk(install_dir):
        for d in dirs:
            if d == "__pycache__":
                full = os.path.join(root, d)
                shutil.rmtree(full, ignore_errors=True)


def _clean_submodule_dirs(install_dir: str):
    """删除子模块源码目录（仅当对应 _bundle.so 存在时才删除）"""
    compiled = _get_compiled_bundles(install_dir)

    for rel, bundle_mod in BUNDLE_SUBDIRS.items():
        if bundle_mod not in compiled:
            eprint(f"  [-] 跳过（{bundle_mod} 未编译）: {rel}")
            continue
        full = os.path.join(install_dir, rel)
        if os.path.isdir(full):
            shutil.rmtree(full, ignore_errors=True)
            eprint(f"  [✓] 已删除: {rel}")


def _run_clean(clean_dir: str):
    """删除所有 .c、.so、.pyc、build/、.cython-cache/ 编译产物"""
    eprint(f"[INFO] 清理编译产物: {clean_dir}")
    removed = 0
    for c_file in glob.glob(os.path.join(clean_dir, "**/*.c"), recursive=True):
        if any(k in c_file for k in _KEEP_C_DIRS):
            continue
        os.remove(c_file)
        removed += 1
    for so_file in glob.glob(os.path.join(clean_dir, "**/*.cpython-*.so"), recursive=True):
        os.remove(so_file)
        removed += 1
    for pyc_file in glob.glob(os.path.join(clean_dir, "**/*.pyc"), recursive=True):
        os.remove(pyc_file)
        removed += 1
    build_dir = os.path.join(clean_dir, "build")
    if os.path.isdir(build_dir):
        shutil.rmtree(build_dir)
        removed += 1
    cache_dir = os.path.join(clean_dir, ".cython-cache")
    if os.path.isdir(cache_dir):
        shutil.rmtree(cache_dir)
        removed += 1
    eprint(f"  [✓] 已删除 {removed} 个编译产物")


def _parse_failed_modules(stderr: str) -> list:
    """从编译错误输出中提取失败的模块文件名"""
    failed = []
    for line in stderr.splitlines():
        if "error" in line.lower():
            for part in line.split():
                if part.endswith((".py", ".pyx")):
                    name = part.rstrip(":").replace("\\", "/").rsplit("/", 1)[-1]
                    if name not in failed:
                        failed.append(name)
    return failed


def main():
    args = sys.argv[1:]

    # --clean: 删除所有编译产物
    if "--clean" in args:
        clean_path = args[1] if len(args) > 1 and not args[1].startswith("--") else "/opt/robot-controller"
        _run_clean(os.path.abspath(clean_path))
        sys.exit(0)
    args = [a for a in args if a != "--clean"]

    force = "--force" in args
    args = [a for a in args if a != "--force"]
    install_dir = args[0] if args else "/opt/robot-controller"
    install_dir = os.path.abspath(install_dir)

    if not os.path.isdir(os.path.join(install_dir, "sbkit")):
        eprint(f"[ERROR] 无效的安装目录（找不到 sbkit/）: {install_dir}")
        sys.exit(1)

    eprint("\n" + "=" * 52)
    eprint("  Cython 编译 — 模块级增量编译")
    eprint("=" * 52)
    eprint(f"  安装目录: {install_dir}")
    eprint("")

    # 1. 检查依赖
    #    依赖不满足 = 只能以明文 .py 运行。这里必须硬失败：调用方（update.sh）据此回滚，
    #    不允许"升级成功"与"明文源码留在车上"同时成立。
    if not check_dependencies(install_dir):
        eprint("[ERROR] 依赖不满足（Cython / C 编译器），无法编译为 .so")
        eprint("[ERROR] 已中止：禁止以源码形式部署（明文 .py 不得落在车机上）")
        sys.exit(1)

    # 2. 获取 setup.py 路径
    eprint("[INFO] 查找编译配置...")
    setup_path = get_setup_py_path(install_dir)
    eprint(f"  [OK] setup.py: {setup_path}")
    eprint("")

    # 3. 模块级增量检查
    #    增量基准是 .so（update.sh 已从备份恢复）+ 源码 MD5 清单，不再依赖 .c

    # 3a. 载入增量比对基准（源码 MD5 清单），并顺手清掉历史遗留的 py-src/ 明文源码
    src_md5 = load_src_md5(install_dir)
    migrated = migrate_legacy_src_cache(install_dir, src_md5)
    if migrated:
        eprint(f"[INFO] 已把 {migrated} 个 py-src 明文源码缓存转为 MD5 清单并删除")

    # 3b: 检查并删除旧 .so 对于有变化的模块
    # 对于没有变化的模块，保留已恢复的旧 .so，今后不会重新编译
    modules_skipped = 0
    modules_to_compile = 0
    modules = critical_modules(install_dir)

    # 改名/删模块留下的旧名 .so 不在清单里，也就不会被删 —— 留着不会崩，但会掩盖
    # "改名到底有没有生效"。先报出来（只报告，清理交给人：误删会 ImportError）。
    _orphans = find_orphan_sos(install_dir, modules)
    if _orphans:
        eprint(f"[WARNING] {len(_orphans)} 个 .so 不在当前受保护清单里"
               "（改名/删模块的残留，请手工清理）:")
        for rel in _orphans[:10]:
            eprint(f"  [!] {rel}")
        if len(_orphans) > 10:
            eprint(f"  [!] ... 共 {len(_orphans)} 个")

    if force:
        eprint("[INFO] --force 模式：强制重新编译所有模块")

    eprint("[INFO] 检查模块是否需要编译（MD5 比对）...")
    _missing = []
    for mod_path in modules:
        py_path = os.path.join(install_dir, mod_path)
        # 无 .py 的模块 = 源码已在上一轮编译后删除（或二进制包自带 .so）。
        # 这种模块没有可编译的源码，**任何情况下都不能删它的 .so**（--force 也不行，
        # 删了就再没有源码可重编，装完直接 ImportError）。只校验 .so 在不在。
        if not os.path.isfile(py_path):
            if _find_so_for_module(mod_path, install_dir):
                eprint(f"  [=] {mod_path} (无源码，用现有 .so)")
                modules_skipped += 1
            else:
                _missing.append(mod_path)
            continue
        if not force and should_skip_module(mod_path, install_dir, src_md5):
            eprint(f"  [.] {mod_path} (.so 已最新，跳过)")
            # 跳过编译也要删 .py：否则 setup.py 仍会发现它并被 build_ext 重新编译
            record_py_hash(install_dir, src_md5, mod_path)
            os.remove(py_path)
            modules_skipped += 1
        else:
            eprint(f"  [+] {mod_path} (需要编译)")
            # 删除旧的 .so（如果有），确保重新生成
            old_so = _find_so_for_module(mod_path, install_dir)
            if old_so:
                os.remove(old_so)
            # 删除旧的 .c 缓存（如果有）
            old_c = os.path.join(install_dir, os.path.splitext(mod_path)[0] + ".c")
            if os.path.isfile(old_c):
                os.remove(old_c)
            modules_to_compile += 1

    # 既无源码也无 .so = 这个模块缺失。旧流程下这里会静默跳过，直到运行期才
    # ImportError 崩溃（健康检查还未必发现），必须当场拦下。
    if _missing:
        eprint(f"[ERROR] {len(_missing)} 个模块既无 .py 也无 .so: {', '.join(_missing[:10])}"
               + (" ..." if len(_missing) > 10 else ""))
        eprint("[WARNING] 安装不完整，请检查更新包是否缺 .so")
        sys.exit(1)

    # 二进制包（包内只有 .so、无 .py）在上面的循环里推不出"该有哪些 .so"，改由包内
    # MANIFEST.json 逐条核对（源包的 MANIFEST 只有明文 .py，天然为空、不误报）。
    _missing_so = _missing_sos_from_manifest(install_dir)
    if _missing_so:
        eprint(f"[ERROR] 包内 MANIFEST.json 声明但磁盘缺失的 .so: {len(_missing_so)} 个")
        for rel in _missing_so[:10]:
            eprint(f"  [!] {rel}")
        eprint("[WARNING] 安装不完整，请检查更新包是否缺 .so")
        sys.exit(1)

    # 磁盘上的 .so 总数可能大于上面两个数字之和：受保护清单是按 .py 现算的，二进制包装完后
    # 只剩 .so、清单塌成空，这两半都记 0（那批 .so 的完整性由上面的 MANIFEST.json 核对兜住）。
    # 把磁盘实数一并打出来，免得「跳过 0 个」被误读成少装了。
    _n_so = len(glob.glob(os.path.join(install_dir, "**", "*.cpython-*.so"), recursive=True))
    eprint("")
    eprint(f"[INFO] 跳过 {modules_skipped} 个，需编译 {modules_to_compile} 个（磁盘 .so 共 {_n_so} 个）")

    if modules_to_compile == 0:
        eprint("[INFO] 所有模块已最新，跳过编译")
    else:
        eprint("[INFO] 开始编译...")
        eprint("")

        # 启用 ccache 加速后续重复编译
        ccache_path = "/usr/lib/ccache"
        if os.path.isdir(ccache_path):
            os.environ["PATH"] = ccache_path + os.pathsep + os.environ["PATH"]
            cc = os.environ.get("CC", "aarch64-linux-gnu-gcc")
            if not cc.startswith("ccache "):
                os.environ["CC"] = f"ccache {cc}"
            cxx = os.environ.get("CXX", "aarch64-linux-gnu-g++")
            if not cxx.startswith("ccache "):
                os.environ["CXX"] = f"ccache {cxx}"
            eprint(f"[INFO] ccache 已启用 (CC={os.environ['CC']})")

        # 并行度限制：内存有限的 ARM 板（无 swap）上满核并行 gcc 易 OOM，最多 4 路并行
        jobs = min(os.cpu_count() or 4, 4)
        result = subprocess.run(
            [sys.executable, setup_path, "build_ext", "--inplace", "-j", str(jobs)],
            cwd=install_dir,
            capture_output=True, text=True,
        )

        if result.returncode != 0:
            eprint(f"[ERROR] 编译失败 (code={result.returncode})")
            if result.stderr:
                for line in result.stderr.splitlines():
                    if "error" in line.lower():
                        eprint(f"  [!] {line.strip()}")
            failed = _parse_failed_modules(result.stderr or "")
            if failed:
                eprint(f"  [!] 失败模块: {', '.join(failed)}")
            # 编译失败 = 只能以明文 .py 运行。硬失败：update.sh 据此回滚到上一版本
            # （回滚会把备份里的 .so 连同 .py 一起恢复），绝不让明文源码上线。
            eprint("[ERROR] 已中止：禁止以源码形式部署（明文 .py 不得落在车机上）")
            eprint("[ERROR] 请修复编译错误后重跑；调用方将回滚到上一版本")
            sys.exit(1)

    # 4. 删除编译成功的 .py 源文件（同时把源码 MD5 记入增量比对清单）
    eprint("")
    eprint("[INFO] 清理源码文件...")
    remove_source_files(install_dir, src_md5)
    save_src_md5(install_dir, src_md5)

    # 4b. 删除 .c（Cython 会把源码原文嵌进 .c 注释，不能留在车上）
    eprint("")
    eprint("[INFO] 清理 .c 文件...")
    purge_c_files(install_dir)

    # 5. 删除子模块源码目录
    eprint("")
    eprint("[INFO] 清理子模块目录...")
    _clean_submodule_dirs(install_dir)

    # 6. 清理编译中间产物（build/ + __pycache__）
    #    注意：这里清完 __pycache__ 之后服务还会重启，解释器会再写一遍 .pyc，
    #    所以持久不落盘靠 start.sh 的 PYTHONDONTWRITEBYTECODE=1。
    clean_build_artifacts(install_dir)

    # 7. 清理 __pycache__
    for root, dirs, _ in os.walk(install_dir):
        for d in dirs:
            if d == "__pycache__":
                shutil.rmtree(os.path.join(root, d), ignore_errors=True)

    eprint("")
    eprint("[SUCCESS] Cython 编译完成 ✓")
    eprint("")


if __name__ == "__main__":
    main()
