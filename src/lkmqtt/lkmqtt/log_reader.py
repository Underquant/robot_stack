"""本地日志文件读取。

对齐 sb 项目日志文件布局：LOG_DIR/YYYYMMDD/{filename}.log（按天分目录，
单文件超限自动滚动）。本模块只负责「读」，提供：
  - list_log_files()     列出日志文件（含按天子目录）
  - resolve_log_file()   相对路径/文件名 -> 绝对路径
  - read_log_file()      读取某个日志文件内容（可截尾/截行数）

「发」由 log_upload.py 负责（读文件 -> HTTP 批量上报，不走 MQTT）。

纯标准库实现，不依赖 sbkit。
"""
import os

# 日志根目录：环境变量 ROBOT_LOG_DIR 优先，缺省为工程根下 logs/
LOG_DIR = os.environ.get(
    "ROBOT_LOG_DIR",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs"),
)


def _iter_log_files(root: str = None):
    """遍历日志文件，产出 (相对路径, 绝对路径)。

    支持两种布局：
      1. root/YYYYMMDD/xxx.log（sb 项目按天分目录）
      2. root/xxx.log（平铺）
    """
    root = root or LOG_DIR
    if not os.path.isdir(root):
        return
    for entry in sorted(os.listdir(root)):
        full = os.path.join(root, entry)
        if os.path.isdir(full):
            # 按天子目录
            for f in sorted(os.listdir(full)):
                if f.endswith(".log"):
                    yield os.path.join(entry, f), os.path.join(full, f)
        elif entry.endswith(".log"):
            yield entry, full


def list_log_files(root: str = None) -> list:
    """列出日志文件，返回 [{path, name, size, mtime}]，按路径排序。"""
    result = []
    for rel, full in _iter_log_files(root):
        try:
            st = os.stat(full)
            result.append({
                "path": rel,
                "name": os.path.basename(full),
                "size": st.st_size,
                "mtime": st.st_mtime,
            })
        except OSError:
            continue
    return result


def resolve_log_file(path: str, root: str = None) -> str:
    """把相对路径/文件名解析成绝对路径。

    依次尝试：直接路径 -> root 下 -> root/YYYYMMDD/ 下。
    返回绝对路径，找不到返回 None。
    """
    root = root or LOG_DIR
    candidates = [
        path,
        os.path.join(root, path),
        os.path.join(root, os.path.basename(path)),
    ]
    # 若 path 不含目录，再补按天目录查找（取最近一天）
    if os.sep not in path:
        for rel, full in _iter_log_files(root):
            if rel.endswith(path):
                candidates.append(full)
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    return None


def read_log_file(path: str, root: str = None, max_lines: int = None,
                  tail: bool = True) -> str:
    """读取日志文件内容。

    path:   相对路径/文件名/绝对路径
    max_lines: 最多读多少行（None = 全读）
    tail:   超 max_lines 时取末尾还是开头（True=末尾，最新的日志）
    返回文件内容字符串；文件不存在返回 ""。
    """
    full = resolve_log_file(path, root)
    if not full:
        return ""
    try:
        with open(full, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except OSError:
        return ""
    if max_lines and len(lines) > max_lines:
        lines = lines[-max_lines:] if tail else lines[:max_lines]
    return "".join(lines)


def read_log_tail(path: str, root: str = None, max_lines: int = None) -> list:
    """读取日志文件末尾若干行，返回行列表（不含换行符）。

    path:     相对路径/文件名/绝对路径
    max_lines: 最多读多少行（None = 全读）
    文件不存在返回 []。
    """
    full = resolve_log_file(path, root)
    if not full:
        return []
    try:
        with open(full, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except OSError:
        return []
    if max_lines and len(lines) > max_lines:
        lines = lines[-max_lines:]
    return [ln.rstrip("\n") for ln in lines]


__all__ = [
    "LOG_DIR",
    "list_log_files",
    "resolve_log_file",
    "read_log_file",
    "read_log_tail",
]
