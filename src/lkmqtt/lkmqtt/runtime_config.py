"""协议 05 运行时配置 —— configRead / configWrite / dataRead 的单一读出口。

对齐 sb 项目 sbRosMqtt/src/p05_runtime_config.py：
  平台经 MQTT `configWrite` 下发 → 本模块缓存 → 业务侧读取（get / snapshot）。

设计要点：
  - 只依赖 lkmqtt.atomic_json + 标准库，不 import app / ROS，避免循环依赖；
  - 落盘文件与 `.device_no` 同目录（工程 data/），由 lkCommon 的
    `resolve_data_dir()` 统一解析，杜绝「设备号写 A、配置写 B」漂移；
  - 进程重启后自动从磁盘预载，平台可随时 configRead 校对现值；
  - 线程安全（MQTT 回调线程 + ROS 业务线程并发读写）。

落盘路径优先级：
  ROBOT_RUNTIME_CONFIG_FILE > ROBOT_DATA_DIR > <工程根>/data/runtime_config.json
"""
import os
import threading

from .atomic_json import atomic_read_json, atomic_write_json

_lock = threading.Lock()
_cache: dict = {}
_state_file = None


def _project_root() -> str:
    """源码布局下回退用的工程根（src/lkmqtt/lkmqtt/ → 上溯 4 层）。"""
    return os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))


def state_file() -> str:
    """返回运行时配置落盘绝对路径（可环境变量覆盖，便于测试隔离）。"""
    global _state_file
    if _state_file is not None:
        return _state_file
    env = os.environ.get("ROBOT_RUNTIME_CONFIG_FILE", "").strip()
    if env:
        _state_file = os.path.abspath(env)
        return _state_file
    data_dir = os.environ.get("ROBOT_DATA_DIR", "").strip()
    if not data_dir:
        try:
            from lkCommon.commonIot.device_no import resolve_data_dir
            data_dir = resolve_data_dir()
        except Exception:
            data_dir = os.path.join(_project_root(), "data")
    _state_file = os.path.join(data_dir, "runtime_config.json")
    return _state_file


def _load_from_disk() -> dict:
    data = atomic_read_json(state_file(), {})
    return data if isinstance(data, dict) else {}


def _persist() -> None:
    try:
        atomic_write_json(state_file(), _cache, indent=2)
    except Exception as e:  # noqa: BLE001
        # 落盘失败不影响内存态（车机 data 分区只读时仍能跑）
        print(f"[runtime_config] 落盘失败（内存态仍有效）: {e}")


def get(key: str, default=None):
    """读单个配置项；内存未命中时回磁盘兜底一次。"""
    with _lock:
        if key in _cache:
            return _cache[key]
    return _load_from_disk().get(key, default)


def set_value(key: str, value) -> None:
    """写单个配置项（configWrite 链路）。"""
    with _lock:
        _cache[key] = value
        _persist()


def update(values: dict) -> int:
    """批量写入（configWrite 的 data 一次性应用），返回实际写入键数。"""
    if not isinstance(values, dict):
        return 0
    with _lock:
        _cache.update(values)
        _persist()
    return len(values)


def delete(keys) -> int:
    """删除若干键，返回实际删除数（configWrite 的 delete 语义）。"""
    n = 0
    with _lock:
        for k in keys or ():
            if k in _cache:
                _cache.pop(k, None)
                n += 1
        if n:
            _persist()
    return n


def snapshot() -> dict:
    """全量快照（configRead / dataRead 的 data.robot_config 读出口）。

    磁盘 + 内存合并，返回副本，外部改动不影响内部状态。
    """
    with _lock:
        merged = _load_from_disk()
        merged.update(_cache)
        return dict(merged)


def clear() -> None:
    """清空内存 + 磁盘（仅供测试 / 显式重置用）。"""
    with _lock:
        _cache.clear()
        try:
            if os.path.isfile(state_file()):
                os.remove(state_file())
        except OSError:
            pass


# 启动预载：磁盘快照灌入内存（幂等）
with _lock:
    try:
        _cache.update(_load_from_disk())
    except Exception as e:  # noqa: BLE001
        print(f"[runtime_config] 预载失败（以空配置启动）: {e}")


__all__ = [
    "get", "set_value", "update", "delete", "snapshot", "clear", "state_file",
]
