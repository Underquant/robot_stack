"""纯逻辑（无 ROS 依赖，便于单元测试）

2026-12-14：删除限幅/斜坡逻辑（clamp / Limits / limit）。速度只由控制模块决定，
安全链唯一的例外是急停/故障立即置零，不做任何限速、换算或斜坡。
"""
def autonomy_allowed(source_is_manual, loc_ok, lidar_ok, estop, fault):
    if estop or fault:
        return False
    if source_is_manual:
        return True          # 人工遥控不受定位门控
    return loc_ok and lidar_ok
