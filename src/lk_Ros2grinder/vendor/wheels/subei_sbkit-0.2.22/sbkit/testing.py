"""测试隔离工具 —— 把「一进程一机器人」的全局状态一次性复位。

库内多处是**模块级单例**（RRPC 注册表、机型注册表、当前 profile、工程根覆盖、
配置路径覆盖、栅格地图基线……）。单机车机没问题，但单测会互相污染：
上一个用例注册的 action / 机型，会漏进下一个用例。

`reset_all()` 把隔离成本从「每个测试各自记得清一遍」降到一行：

    from sbkit.testing import reset_all

    def setup_method(self):
        reset_all()

**不碰的东西**（复位它们有副作用，需要时自行调用）：
- MQTT 客户端连接状态（`sbkit.commonIot` 的 socket / 线程）—— 用 `stop_mqtt()`；
- 已打开的 SQLite 连接与实例池（`sbkit.commonDb`）—— 用 `DatabaseManager` 自己的生命周期；
- ROS2 executor（`sbkit.ros`）—— 用 `stop_executor()`。
"""

from typing import Any, Dict, List


def reset_all(*, modules: bool = True, rrpc: bool = True,
              profile: bool = True, config: bool = True,
              gridmap: bool = True, motion: bool = True) -> Dict[str, Any]:
    """清空库内的模块级状态，返回「清了哪些」的摘要（便于测试断言）。

    Args:
        modules: 清 `sbkit.models` 的业务模块注册表。
        rrpc:    清 `sbkit.cloud` 的 RRPC handler 注册表。
        profile: 清当前机型 profile 与 `models_dir` 覆盖。
        config:  清工程根覆盖与 ROS 配置文件路径覆盖。
        gridmap: 复位 `sbkit.ros` 的栅格地图增量基线。
        motion:   清空进程内运动控制权租约。

    Returns:
        `{"cleared": [...], "skipped": {原因: [...]}}` —— 未安装对应依赖的子包
        会被记进 `skipped` 而不是抛异常（库的所有子包都可缺）。
    """
    cleared: List[str] = []
    skipped: Dict[str, List[str]] = {}

    def _run(key: str, fn) -> None:
        try:
            fn()
            cleared.append(key)
        except ImportError as e:
            skipped.setdefault(f"ImportError: {e}", []).append(key)
        except Exception as e:  # noqa: BLE001 —— 复位工具本身绝不能让测试挂掉
            skipped.setdefault(f"{type(e).__name__}: {e}", []).append(key)

    if modules:
        def _modules():
            from .models.registry import clear_modules

            clear_modules()

        _run("models.registry", _modules)

    if rrpc:
        def _rrpc():
            from .cloud.registry import clear

            clear()

        _run("cloud.registry", _rrpc)

    if profile:
        def _profile():
            from .models import profile as _p

            _p.rollback_profile(None, None)
            _p.set_models_dir(None)

        _run("models.profile", _profile)

    if config:
        def _config():
            from .common.config.config_utils import set_project_root

            set_project_root(None)

        _run("config_utils.project_root", _config)

        def _ros_config():
            from .common.config.config_utils import get_project_root
            from .ros import set_config_file
            import os

            set_config_file(os.path.join(get_project_root(), "config", "config.yaml"))

        _run("ros.config_file", _ros_config)

    if gridmap:
        def _gridmap():
            from .ros.core.gridmap import reset_baseline

            reset_baseline()

        _run("ros.gridmap", _gridmap)

    if motion:
        def _motion():
            from .ros.motion_authority import MOTION_AUTHORITY

            MOTION_AUTHORITY.reset()

        _run("ros.motion_authority", _motion)

    return {"cleared": cleared, "skipped": skipped}


__all__ = ["reset_all"]
