"""
模拟模式数据生成 — 单独文件管理 SIMULATION_MODE 下的所有数据仿真逻辑。

职责：
  1. 里程计运动仿真（有线速度/角速度指令时更新 odom）
  2. build_status_data 的模拟分支：odom / map_pose / nav / lift / ros2 / msg / chassis 初始化
  3. VFD 稳态模拟值计算（电压/电流随转速负载变化）

所有模拟数据的物理假设集中在此文件，方便调参与核查。
"""

import math
import time

from ...common import ok_result, err_result
from .robot_msg import TOPIC_ODOM_BASE
from .robot_state import robot_state

try:
    from ..vendors.grinder.topics import TOPIC_VFD_STATUS
except ImportError:
    TOPIC_VFD_STATUS = ""


# ════════════════════════════════════════════════════════════
#  一、里程计运动仿真
# ════════════════════════════════════════════════════════════

def simulate_odometry_step(dt: float = 0.5) -> None:
    """根据 robot_state 中的 command_linear / command_angular 更新模拟里程计。

    空闲时（指令都为 0）不修改任何值。仅在 SIMULATION_MODE 下由 build_status_data 调用。
    dt: 两次调用之间的时间步长（秒），默认匹配 ws_broadcast 轮询间隔 0.5s。
    """
    linear = robot_state.command_linear
    angular = robot_state.command_angular

    if abs(linear) < 1e-6 and abs(angular) < 1e-6:
        return  # 空闲无指令，里程计保持不动

    yaw = robot_state.odom_yaw + angular * dt
    dist = linear * dt
    nx = robot_state.odom_x + dist * math.cos(yaw)
    ny = robot_state.odom_y + dist * math.sin(yaw)

    try:
        robot_state.odom_x = nx
        robot_state.odom_y = ny
        robot_state.odom_yaw = yaw
        robot_state.odom_linear = linear
        robot_state.odom_angular = angular
        if abs(dist) > 1e-6:
            robot_state.add_distance(abs(dist))
    except Exception:
        pass


# ════════════════════════════════════════════════════════════
#  二、底盘（BMS + 控制 + 故障）首次初始化默认值
# ════════════════════════════════════════════════════════════

# 13S 磷酸铁锂典型放电曲线参考（SOC → 开路电压，仅模拟模式默认值用）
_SOC_VOLTAGE_REFERENCE = {
    100: 54.6,   # 满电
    90:  54.0,
    82:  53.4,   # 默认 SOC=82
    70:  52.8,
    50:  52.0,
    30:  50.8,
    10:  48.5,
    0:   45.0,
}


def get_default_bms(soc_pct: int = 82) -> dict:
    """生成一组合理的 BMS 模拟默认值。

    soc_pct: 0~100，电量百分比
    返回: 符合 get_chassis_fb_snapshot 结构的 bms_fb 字典
    """
    soc_pct = max(0, min(100, int(soc_pct)))

    # 查表找相邻 SOC 做线性插值得到电压
    socs = sorted(_SOC_VOLTAGE_REFERENCE.keys())
    voltage = _SOC_VOLTAGE_REFERENCE[socs[-1]]
    for s_lo, s_hi in zip(socs[:-1], socs[1:]):
        if s_lo <= soc_pct <= s_hi:
            ratio = (soc_pct - s_lo) / max(s_hi - s_lo, 1)
            v_lo = _SOC_VOLTAGE_REFERENCE[s_lo]
            v_hi = _SOC_VOLTAGE_REFERENCE[s_hi]
            voltage = round(v_lo + (v_hi - v_lo) * ratio, 1)
            break

    return {
        "soc": soc_pct,
        "voltage": voltage,
        "current": -1.8,          # 待机轻微放电（负值=放电）
        "temp_high": 27.3,
        "temp_low": 24.8,
        "charging": False,
        "capacity": 80.0,         # 80Ah 电池包
    }


def init_simulated_chassis_once() -> bool:
    """首次启动（SOC 为 0 时）将默认底盘状态写入 robot_state 并持久化。

    返回 True 表示执行了初始化，False 表示无需初始化（已有数据）。
    """
    snap = robot_state.snapshot()
    if snap.get("chassis_soc", 0) != 0:
        return False

    bms = get_default_bms(82)
    ctrl = {"gear": 0, "velocity": 0.0, "steering": 0.0, "brake": 0}
    err = {"error_fb_level": 0}
    robot_state.update_chassis_fb(ctrl_fb=ctrl, bms_fb=bms, error_fb=err)

    # 首次初始化顺带标记机器人在线
    robot_state.set_online()

    # 给出一个默认的 NDT 置信度
    if snap.get("ndt_confidence_raw", 0.0) <= 0:
        robot_state.ndt_confidence_raw = 2.3  # ~91%

    return True


# ════════════════════════════════════════════════════════════
#  三、VFD 磨片电机模拟
# ════════════════════════════════════════════════════════════

# 工业级 380V 三相母线电压（模拟稳态值固定）
_VFD_BUS_VOLTAGE_NOMINAL = 380.0
# 满负载（额定转速）下的额定电流（A）（空载 3A + 满载附加 4A）
_VFD_IDLE_CURRENT = 3.0
_VFD_RATED_EXTRA_CURRENT = 4.0
# 额定转速（电机铭牌）：只用于负载率 run_speed/额定 的归一化。与「默认设定转速」
# vfd_hw.VFD_SPEED_DEFAULT 是两套语义（额定 ≠ 默认设定），本机型额定 1800、默认设定
# 800，两者并不同；换机型/电机时须分别确认，不要合并成同一个常量。
_VFD_RATED_SPEED_RPM = 1800.0


def calc_vfd_run_values(target_speed_rpm: float, cmd: str) -> tuple[str, float, float, float]:
    """根据 VFD 指令与目标转速，计算模拟运行状态。

    返回: (run_status, run_speed_rpm, bus_voltage_v, current_a)
    """
    if cmd == "fwd":
        run_status = "RUN"
        run_speed = float(target_speed_rpm)
        load_factor = min(run_speed / _VFD_RATED_SPEED_RPM, 1.2)
        current = round(_VFD_IDLE_CURRENT + _VFD_RATED_EXTRA_CURRENT * load_factor, 1)
        voltage = _VFD_BUS_VOLTAGE_NOMINAL
    else:
        # STOP / 其他指令：停机，电流归零；母线电压保持不掉（真实设备电容放电缓慢）
        run_status = "STOP"
        run_speed = 0.0
        current = 0.0
        voltage = _VFD_BUS_VOLTAGE_NOMINAL

    return run_status, run_speed, voltage, current


# ════════════════════════════════════════════════════════════
#  四、build_status_data 模拟分支 — 组装 odom / map_pose / nav / lift / ros2 / msg
# ════════════════════════════════════════════════════════════

def build_simulated_status_snapshot() -> dict:
    """构建模拟模式下 build_status_data 需要的所有子结构快照。

    返回 dict 包含以下键（与 build_status_data 后续处理解耦）：
      odom, map_pose, nav, lift, chassis_fb, ros2, msg_status, snap
    """
    t_now = time.time()

    # 1) 更新里程计（如果有线/角速度指令）
    simulate_odometry_step(0.5)

    # 2) 首次启动：初始化底盘状态并持久化
    init_simulated_chassis_once()

    snap = robot_state.snapshot()

    # 3) 组装各子结构
    odom = {
        "x": snap["odom_x"],
        "y": snap["odom_y"],
        "yaw": snap["odom_yaw"],
        "yaw_deg": math.degrees(snap["odom_yaw"]),
        "linear_actual": snap["odom_linear"],
        "angular_actual": snap["odom_angular"],
        "total_distance": snap["total_distance"],
    }

    map_pose = {
        "available": snap["map_pose_available"],
        "x": snap["map_x"],
        "y": snap["map_y"],
        "yaw": snap["map_yaw"],
        "yaw_deg": math.degrees(snap["map_yaw"]),
    }

    nav_info = {
        "active": snap["nav_active"],
        "stage": snap["nav_stage"],
        "goal_x": snap["nav_goal_x"],
        "goal_y": snap["nav_goal_y"],
        "progress": snap["nav_progress"],
        "obstacle_detected": snap["nav_obstacle_detected"],
        "obstacle_distance": snap["nav_obstacle_distance"],
        "obstacle_direction": snap["nav_obstacle_direction"],
        "distance": 0.0,
        "angle_error": 0.0,
        "elapsed": snap.get("nav_elapsed", 0.0),
    }

    lift_status = {"state": snap["lift_state"]}

    chassis_fb = robot_state.get_chassis_fb_snapshot()

    # ctrl_fb 实际速度：模拟模式下直接等于里程计的实际线速度
    chassis_fb["ctrl_fb"]["velocity"] = snap["odom_linear"]

    ros2_info = {
        "node_count": 12,
        "executor": "simulation",
        "healthy": True,
        "simulation": True,
    }

    simulated_topics = [
        {
            "name": TOPIC_ODOM_BASE,
            "type": "nav_msgs/Odometry",
            "subscribed": True,
            "last_rx_ms": 50,
            "rx": int(t_now * 20) % 100000,
            "tx": 0,
        },
    ]
    if TOPIC_VFD_STATUS:
        simulated_topics.append(
            {
                "name": TOPIC_VFD_STATUS,
                "type": "std_msgs/String",
                "subscribed": True,
                "last_rx_ms": 100,
                "rx": int(t_now * 10) % 10000,
                "tx": 0,
            }
        )
    msg_status = {
        "topics": simulated_topics,
        "healthy": True,
    }

    return {
        "odom": odom,
        "map_pose": map_pose,
        "nav": nav_info,
        "lift": lift_status,
        "chassis_fb": chassis_fb,
        "ros2": ros2_info,
        "msg_status": msg_status,
        "snap": snap,
    }


# ════════════════════════════════════════════════════════════
#  五、Action 指令模拟应答 — 收敛各 action 模块的 SIMULATION_MODE 分支
# ════════════════════════════════════════════════════════════

def simulated_action_result(action: str, cmd: str, **kwargs) -> dict:
    """模拟模式下 Action 指令的统一应答（ok_result / err_result 结构）。

    各 action 模块在 SIMULATION_MODE 时调用本函数，模拟应答文案集中于此，
    避免分散维护（此前 action_slam / action_loc / action_region 各自写死）。
    返回的 message 保持与历史实现一致，避免前端依赖文案。

    Args:
        action: "slam" / "loc" / "nav" / "region"
        cmd: 具体指令名（如 nav_goto / start_mapping）
        kwargs: 指令相关参数（如 map_name / x / y）
    """
    if action == "slam":
        if cmd == "start_mapping":
            return ok_result("建图已启动 (模拟)")
        if cmd == "save_map":
            return ok_result(f"地图已保存: {kwargs.get('map_name', 'map')} (模拟)")
        if cmd == "stop_mapping":
            return ok_result("建图已停止 (模拟)")
    elif action == "loc":
        return ok_result("定位指令已下发 (模拟)")
    elif action == "nav":
        if cmd == "nav_goto":
            return ok_result(f"导航指令已下发 (模拟): ({kwargs.get('x', 0.0):.2f}, {kwargs.get('y', 0.0):.2f})")
        return ok_result("导航已停止 (模拟)")
    elif action == "region":
        return ok_result("区域作业指令已下发 (模拟)")
    return err_result(f"模拟模式未知指令: {action}/{cmd}")
