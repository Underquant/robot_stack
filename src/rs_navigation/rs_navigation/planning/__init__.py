"""轻量 variant 覆盖规划（纯几何）。

plan_variant 按 variant 指定的起点角/方向生成覆盖路径；variant 元数据与 App 同源。
避障为两步法的第二步，接口已预留（detect_blocked_rows / adjust_blocked_rows）。
"""
from .variant_planner import (  # noqa: F401
    all_variants, detect_blocked_rows, adjust_blocked_rows, order_region_points,
    plan_variant, seg_range_to_steps, variant_family, variant_metadata, variant_name,
)
