"""
robot-controller Cython 编译配置

使用方式：
  python setup.py build_ext --inplace        # 编译到当前目录
  python setup.py build_ext --inplace -j4    # 4 线程编译
  python setup.py cythonize                  # 仅生成 .c 文件（预编译）

自动发现 app/、business/ 与 sbRosMqtt/ 下所有 .py 文件，每个编译为独立 .so。
通用实现来自已安装的 subei-sbkit（sbkit.*），不在业务工程重复编译。
各根目录的顶层 __init__.py 作为入口保持源码。
"""

import os
import subprocess
import sys
from setuptools import setup, Extension
from setuptools.command.build_ext import build_ext

# Windows 不支持 Cython 编译，直接跳过
if sys.platform == "win32":
    print("Windows 不支持 Cython 编译，跳过")
    sys.exit(0)

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))

# Cython 的 emit_code_comments 默认为 True，会把 .py 原文以注释形式嵌进生成的 .c。
# .c 跟 .so 一起留在车上（还会进 .cython-cache 快照），等于源码落盘，必须关掉。
_NO_SOURCE_IN_C = {'emit_code_comments': False}

# docstrings 关掉（2026-10-13 加）。注意它**不是** per-extension 指令：写进
# compiler_directives 会直接报 "got unknown compiler directive: docstrings"。
# Cython 3.x 里它是全局开关 Cython.Compiler.Options.docstrings（CLI 上是 cython -D），
# 在代码生成期被读（Compiler/Nodes.py、Compiler/ModuleNode.py），所以只要本进程导入时置
# False，本次 build_ext 的编译就都不嵌 docstring。
# 不关的后果：文档字符串会以明文常量 + __pyx_doc_<模块>_<行号>_<函数名> 符号留在 .so 里，
# nm 一跑就得到「函数清单 + 源码行号 + 逐函数说明」。副作用：__doc__ 变 None，FastAPI 据
# docstring 生成的 OpenAPI description 会随之变空（功能不受影响，只是接口文档少一段描述）。
try:
    from Cython.Compiler import Options as _cython_options
    _cython_options.docstrings = False
except ImportError:  # 本机没装 Cython 时不影响导入（Windows 在本文件更早处已直接退出）
    pass


def _discover_py_files(pkg_dir: str) -> list[Extension]:
    """递归扫描 pkg_dir 下所有 .py 文件，自动生成 Extension 列表。

    Rules:
      - 跳过 pkg_dir/__init__.py（包入口保持源码）
      - 每个 .py 文件编译为一个独立 .so，模块名按 pkg_dir 相对项目根的路径推出
        （sbCommon/common/config_utils.py → sbCommon.common.config_utils）
    """
    # 包前缀必须取「相对项目根的路径」，不能用 basename：basename 对
    # sbCommon/common 只给出 "common"，会编出 common.config_utils 这种包外的模块名
    pkg_parts = os.path.relpath(pkg_dir, PROJECT_ROOT).replace('\\', '/').split('/')
    ext_list = []
    for root, _dirs, files in os.walk(pkg_dir):
        for f in files:
            if not f.endswith('.py'):
                continue
            # 跳过顶层 __init__.py
            if root == pkg_dir and f == '__init__.py':
                continue
            # 计算模块名: 包路径 + 相对子路径（无 .py）
            mod_parts = list(pkg_parts)
            sub = os.path.relpath(root, pkg_dir)
            if sub != '.':
                mod_parts.extend(sub.replace('\\', '/').split('/'))
            mod_name = '.'.join(mod_parts) + '.' + f[:-3]
            py_path = os.path.join(root, f)
            ext = Extension(mod_name, [py_path])
            # Cython 的 build_ext 会读这个属性并合入 compiler_directives
            # （见 Cython/Distutils/build_ext.py: hasattr(ext, "cython_directives")）
            ext.cython_directives = _NO_SOURCE_IN_C
            ext_list.append(ext)
    return ext_list


EXT_MODULES = []

# ═══════════════════════════════════════════════════════════
# sbCommon — 四个子包同样逐文件编译（一级 __init__.py 保持源码）
# ═══════════════════════════════════════════════════════════
EXT_MODULES += _discover_py_files(os.path.join(PROJECT_ROOT, 'business'))

# sbRos — 自动发现子目录所有 .py 文件

# sbRosMqtt — 自动发现子目录所有 .py 文件
EXT_MODULES += _discover_py_files(os.path.join(PROJECT_ROOT, 'sbRosMqtt'))

# app — FastAPI 应用包，同样自动发现
#
# annotation_typing 必须关掉（2026-09-19 车机实测）：Cython 3 默认把形参注解当类型声明，
# 于是 `async def logout(request: Request, current_user: dict = Depends(get_current_user))`
# 会在定义时对默认值插运行时类型检查 ⟹ `TypeError: Expected dict, got Depends`，路由注册
# 直接失败。关掉后注解只作为字符串保留在 __annotations__ 里，FastAPI 自己 eval（车机 A/B：
# 路由 121/121、openapi() 98 路径且 sha1 完全一致、Pydantic 模型字段一致、Depends 依赖树一致）。
_APP_EXT = _discover_py_files(os.path.join(PROJECT_ROOT, 'app'))
for _ext in _APP_EXT:
    _ext.cython_directives = dict(_NO_SOURCE_IN_C, annotation_typing=False)
EXT_MODULES += _APP_EXT


_BASE_DIRECTIVES = {
    'binding': True,
    'embedsignature': True,
    'emit_code_comments': False,
}


class CythonizeCommand(build_ext):
    """仅生成 .c 文件，不编译

    cythonize() 本身**不读** ext.cython_directives（只有 Cython 自己的 build_ext 会合并，
    见 Cython/Distutils/build_ext.py 的 `directives.update(ext.cython_directives)`），
    所以按 directive 分组、每组一次 cythonize()，避免 app/ 丢掉 annotation_typing=False
    （丢了就是"形参注解读成类型声明"，车机启动即 `TypeError: Expected dict, got Depends`，
    2026-10-22 在 app/routes/system.py:362 踩到）。

    每组必须跑在**独立进程**里：同一进程连调两次 cythonize() 会踩到它的全局编译状态，
    随机抛 `TypeError: 'NoneType' object is not iterable` → `CompileError`，报错文件随调度
    漂移（实测先后命中 app/routes/auth.py 与 app/services/file_upload.py）。cythonize 的
    并发参数同理：nthreads>0 会开进程池（单 worker 也一样），所以这里显式 nthreads=0
    （= 纯串行循环，见 Cython/Build/Dependencies.py 的 `if nthreads:` 分支）。
    C 编译的并行交给后面的 `setup.py build_ext -j`。
    """
    def run(self):
        from Cython.Build import cythonize
        groups = {}
        for ext in EXT_MODULES:
            key = tuple(sorted(getattr(ext, 'cython_directives', {}).items()))
            groups.setdefault(key, []).append(ext)
        keys = list(groups)

        _idx = os.environ.get("RC_CYTHONIZE_GROUP")
        if _idx is not None:
            key = keys[int(_idx)]
            cythonize(
                groups[key],
                language_level='3str',
                compiler_directives=dict(_BASE_DIRECTIVES, **dict(key)),
                nthreads=0,
            )
            return

        # 父进程只负责分发：一组一个子进程（子进程里只有一次 cythonize() 调用）
        for i in range(len(keys)):
            env = dict(os.environ, RC_CYTHONIZE_GROUP=str(i))
            subprocess.check_call(
                [sys.executable, "-B", os.path.abspath(__file__), "cythonize"],
                env=env,
            )

setup(
    name='robot-controller',
    version='2.0',
    ext_modules=EXT_MODULES,
    cmdclass={
        'cythonize': CythonizeCommand,
    },
)
