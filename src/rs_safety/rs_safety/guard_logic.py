"""纯逻辑（无 ROS 依赖，便于单元测试）"""
from dataclasses import dataclass


@dataclass
class Limits:
    max_v: float = 1.0
    max_w: float = 1.5
    max_acc_v: float = 1.0
    max_acc_w: float = 2.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def limit(v, w, last_v, last_w, dt, lim: Limits, scale=1.0):
    v = clamp(v, -lim.max_v * scale, lim.max_v * scale)
    w = clamp(w, -lim.max_w * scale, lim.max_w * scale)
    dv, dw = lim.max_acc_v * dt, lim.max_acc_w * dt
    v = clamp(v, last_v - dv, last_v + dv)
    w = clamp(w, last_w - dw, last_w + dw)
    return v, w


def autonomy_allowed(source_is_manual, loc_ok, lidar_ok, estop, fault):
    if estop or fault:
        return False
    if source_is_manual:
        return True          # 人工遥控不受定位门控
    return loc_ok and lidar_ok
