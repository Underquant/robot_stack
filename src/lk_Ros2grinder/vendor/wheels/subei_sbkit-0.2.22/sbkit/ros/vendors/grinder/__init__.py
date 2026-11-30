"""某一类机型的专属实现 —— 变频器与作业工具。

只放**该机型才有**的东西：通用骨架（lifecycle / bridge / action / gridmap /
通用 state）不在这里。删掉本目录后 `sbkit.ros` 仍应可导入（见上层
`robot_state` / `robot_utils` 里的 graceful 降级分支），这是「新主控可以不要它」的
验收口径。

内容来源（2026-10-23 从 `ros/utils/` 迁入，字面量与协议未改）：

- `vfd_hw.py`  ← 原 `ros/utils/vfd_hw.py`（变频器：`VFD_LIMITS` / `VFD_SPEED_DEFAULT` / 指令下发）
- `job_utils.py` ← 原 `ros/utils/job_utils.py`（作业工具：`can_start_navigation` / `ndt_score_to_percent`）

话题常量与端点表已迁入 `topics.py`；通用 `robot_msg` 通过兼容别名继续支持旧导入路径。
机型订阅与回调位于 `bridge.py`，由通用 `TwistPublisher` 按需组合，不在包初始化时导入。

尚未迁入（属字段级耦合，需实车回归后按 `../../README.md` 的步骤 5 执行）：

- `ros/state/robot_state.py` 的上装状态字段与 `get_grinder_snapshot()`
"""

from . import job_utils, topics, vfd_hw
from .vfd_hw import VFD_LIMITS, VFD_SPEED_DEFAULT

__all__ = ["job_utils", "topics", "vfd_hw", "VFD_LIMITS", "VFD_SPEED_DEFAULT"]
