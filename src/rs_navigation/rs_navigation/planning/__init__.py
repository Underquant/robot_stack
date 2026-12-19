"""覆盖规划：24 方案完整算法（默认）与轻量几何算法（可回退）。

  plan_full       车机完整算法（full_core，弓字/螺旋/错位光栅 + A* 避障 + 进段），
                  24 个 variant 全部真正实现，输出与本栈 Plan/Step 兼容。
  plan_variant    轻量几何算法（variant_planner，仅 0~7 弓字，8~23 降级），保留作回退对照。
  plan_by_engine  统一分发入口，coverage_node 按 plan.planner_engine 配置选择。

variant 元数据与 App 同源；检测/避障辅助函数供回退路径与单测使用。
"""
from .variant_planner import (  # noqa: F401
    all_variants, detect_blocked_rows, adjust_blocked_rows, order_region_points,
    plan_variant, seg_range_to_steps, segment_start_labels, set_active_engine,
    variant_family, variant_metadata, variant_name,
)
from .full_coverage import plan_full  # noqa: F401

ENGINE_FULL = 'full'
ENGINE_LITE = 'lite'
SUPPORTED_ENGINES = (ENGINE_FULL, ENGINE_LITE)


def normalize_engine(value) -> str:
    """未知/空值安全回退到 full（默认完整算法）。"""
    s = str(value or '').strip().lower()
    return s if s in SUPPORTED_ENGINES else ENGINE_FULL


def plan_by_engine(engine, *args, **kwargs):
    """按引擎名分发到 plan_full / plan_variant，两者入参签名一致。"""
    if normalize_engine(engine) == ENGINE_LITE:
        return plan_variant(*args, **kwargs)
    return plan_full(*args, **kwargs)
