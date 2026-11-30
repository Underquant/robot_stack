#!/usr/bin/env python3
"""路径跟踪执行节点。

消费 /global_path 和 /odom_base, 输出 /cmd_vel_auto。包含转向状态机、
停障/绕障、定位保护与作业记录; 控制循环为 30Hz。
"""
import json
import math
import os
import re
import sys
import time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from std_msgs.msg import Bool, Float32, String

# Cython 构建下统一从固定调用点输出 WARN, 避免同一回调切换日志级别导致异常。
from sb_ros_log.log import log_warn, shutdown_rclpy

# 参数文件路径与后端写入侧共用同一解析口径。
from robot_actions.paths import node_params_path

from .control_law import LateralController
from .job_recorder import JobRecorderMixin
from .path_utils import PathUtils


def _median5(vals):
    """取中位数, 用于抑制转向起点采样中的单帧定位尖峰。"""
    v = sorted(vals)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def chassis_feedback_fault(moving, motion_since, feedback_ts, now):
    """非零运动指令超过宽限期仍无轮速反馈时返回 True。"""
    if not moving or motion_since is None:
        return False
    if now - motion_since < CHASSIS_CMD_GRACE_S:
        return False
    return feedback_ts is None or now - feedback_ts > CHASSIS_FB_TIMEOUT_S


# 原地转向的水平位移应接近 0, 异常位移不能写入 odom_offset。
TURN_DRIFT_MAX = 0.10   # 单帧跳变判据(m): 单帧位移超过即判为定位跳变, 不补偿
TURN_DRIFT_SLOW_MAX = 0.35  # 慢速原地转向的渐变漂移上限(m): 单帧无突跳时使用
TURN_JUMP_STEP = 0.10   # 单帧位移超过此值记为突跳(真跳变), 否则算渐变漂移
DRIFT_TOTAL_MAX = 1.00  # 累计补偿上限(m): 越界说明 odom 与真实定位已脱钩, 停止补偿(不停车)
                        # 累计量由 odom_offset 持有, 本节点只统计本次进程内的增量用于告警
DRIFT_WAIT_MAX = 90     # 判为跳变后最多再等多少帧(30Hz → 3s)让定位恢复
# 无单帧突跳时按慢漂处理; 出现突跳立即使用严格上限。

# 控制位姿单帧可达性门控:
#   大跳变先冻结, 稳定后按重定位接受; 持续不可达则自动重定位。
#   原始位姿仍用于安全链和轨迹记录。
CTRL_JUMP_HARD_MAX = 0.20  # 单帧跳变拒绝采纳上限(m)
# 用相邻帧速度判断跳变; 丢帧时 dt 同步增大。
CTRL_JUMP_SPEED_MAX = 0.50  # 单帧位移折算速度上限(m/s): 实车最高约 0.26m/s
CTRL_JUMP_RECOVER_S = 3.0  # 冻结后等待定位恢复/稳定的时长(s)
CTRL_JUMP_RECOVER_TOL = 0.06  # 残差回到该范围内判为瞬态恢复(m, 参考已随车体前移)
CTRL_JUMP_ACCEPT_MAX = 0.35   # 残差稳定可接受的上限(m): 超过它 FOLLOW 追不回来, 仍停车
CTRL_JUMP_STABLE_S = 1.0      # 残差稳定保持多久判为一次性重定位并接受(s)
CTRL_JUMP_STABLE_TOL = 0.05   # 残差相对跳变初始值允许的波动(m)
CTRL_JUMP_SLOW_SCALE = 0.5    # 冻结期间的前进限速比例(相对 vx)
CTRL_DEV_MAX = 0.60     # 直线段允许的"控制位姿 vs 原始位姿"偏差(m)
# 偏差持续超限后暂停, 等待窗口覆盖瞬态恢复时间。
CTRL_DEV_HOLD = 3.5     # 上述偏差持续多久判定位异常并暂停(s)

# 自停原因码, 随 /path_follower/state 上报。
SELF_FAULT_REASONS = (
    'loc_fault', 'loc_degraded', 'row_end_dev', 'lateral_drift',
    'chassis_no_feedback', 'chassis_not_moving',
)

# 底盘通信和执行状态看门狗。
CHASSIS_CMD_GRACE_S = 2.0
CHASSIS_FB_TIMEOUT_S = 1.5
CHASSIS_NO_MOTION_SEC = 1.5
CHASSIS_MOTION_EPS_LINEAR = 0.005
CHASSIS_MOTION_EPS_ANGULAR = 0.003

# 横偏发散阈值: 持续增大时降速, 大幅持续偏离时停车。
# TURN_ADJUST 的横偏本来就大, 不参与该统计。
_LAT_WARN_M = 0.15
_LAT_WARN_HOLD_SEC = 10.0
_LAT_WARN_RISE_M = 0.02
_LAT_HYST_M = 0.02
_LAT_PAUSE_M = 0.30
_LAT_PAUSE_SEC = 5.0
_LAT_SLOW_SCALE = 0.5

# 行末纯旋转期间用 turn_start 锁定水平位置; 慢漂可自愈, 突跳或大幅位移则停车。
ROW_END_HEAL_MAX_M = 0.80      # 行末自愈允许的最大水平偏差(m), 超过直接停车
ROW_END_STEP_SPLIT_M = 0.05    # 转向期单帧最大位移超过它 → 判真台阶/真滑移, 不自愈
ROW_END_TOL_M = 0.30           # 自愈成功的验收线(m): 定位回到锚点这么近即继续作业
ROW_END_HEAL_TIMEOUT_S = 70.0  # 行末自愈整体等待上限(s), 超时按原口径停车转人工
ROW_END_ARM_JITTER_M = 0.010   # 转向起点锁定时的停稳抖动上限(m), 超了重采一轮

# 转向发散保护: 位姿水平速度异常或 yaw 长时间不变化时重定位后重转。
TURN_DIVERGE_SPEED = 0.10       # m/s 纯旋转期间允许的位姿水平速度上限
TURN_DIVERGE_WIN_S = 0.8        # 速度判据滑窗(s)
TURN_YAW_STUCK_S = 4.0          # 发旋转指令多久 yaw 仍不动判反馈卡死(s)
TURN_YAW_STUCK_RAD = math.radians(2.0)
TURN_HEAL_TOL_M = 0.20          # 转向发散自愈的验收线(m)

# FOLLOW 期间对控制 yaw 做低通; 转向和大幅跳变时旁路。
CTRL_YAW_FILTER_TAU = 0.6      # 控制用 yaw 低通时间常数(s), 仅直线段生效
CTRL_YAW_BYPASS_STEP = 0.175   # 单帧原始 yaw 变化超过此值(约 10°)视为真跳变, 旁路

# 绕障采用跟踪线横向平移, 安全距离按车宽和工作宽现算。
_AVOID_HUMAN_RADIUS = 0.25  # 行人半径(m): /tracked_humans 报的是人体中心
_AVOID_MARGIN = 0.04        # 余量(m): 覆盖检测延迟与人的晃动
# 车宽和工作宽由 0x1507 经话题下发。
_AVOID_SPEED_SCALE = 0.8    # 绕障时前进速度系数 (过障减速; 太低会拖长暴露时间)
# 绕障距离和紧急停车距离见 ROS 参数。
_AVOID_LOOKAHEAD = 3.0      # 只考虑前方该距离内的障碍 (m)
_AVOID_MAX_CROSS = 1.2      # 横向偏离本段超过此值的障碍视为不属本段 (m)
_AVOID_RATE = 0.6           # 横向偏移建立速率 (m/s)
_AVOID_RETURN_RATE = 0.20   # 障碍解除后回正速率 (m/s), 低于建立速率防来回摆
_AVOID_TIMEOUT = 40.0       # 单次绕障最长尝试时间 (s), 超时回退停障
_AVOID_MIN_REMAIN = 0.8     # 距段尾小于此值不绕障 (m), 否则会横向冲出作业条带

# 续作时短暂等待新路径, 避免优先使用已走完的旧段。
_START_PATH_WAIT_SEC = 1.0

# 启动时等待首帧位姿的宽限期。
_ODOM_START_GRACE_S = 20.0


class PathFollower(JobRecorderMixin, Node):
    def __init__(self):
        super().__init__('path_follower')

        # ---- 参数 ----
        # 默认值就是现场整定值; 修改后需重新构建部署。
        self.declare_parameter('kp_heading', 0.35)      # 航向P
        self.declare_parameter('kd_heading', 0.15)      # 航向D (非阻尼旋钮, 见 _d_term)
        # 慢积分补偿固定偏差, 跨段继承。
        self.declare_parameter('ki_heading', 0.015)     # 横向积分增益 (0.20→0.05→0.015)
        # 积分限幅约为 1.72°。
        self.declare_parameter('ki_limit', 0.030)       # 积分上限 rad (~1.72°)
        # 小偏差横向 P; 大偏差使用动态弧线支路。
        self.declare_parameter('kp_lateral', 0.03)      # 横向P (0.10→0.03; cross 1cm 时 bias 0.21°)
        # 车体斜走角前馈; 换车、换轮或里程计标定后需重标。
        self.declare_parameter('crab_deg', -2.5)        # 常量前馈(度)
        # 直线偏航漂移率前馈, 补偿左右轮有效速度不一致。
        self.declare_parameter('curv_deg_per_m', 0.0)
        self.declare_parameter('deadband_deg', 0.1)     # 微死区 0.1°, 只挡传感器噪声
        # 横向软死区宽度; 带内不纠偏、不积分。
        self.declare_parameter('cross_deadband', 0.010)
        # D 项低通; 0 表示直通。
        self.declare_parameter('d_filter_tau', 0.25)
        # 横向偏差低通; 绕障时旁路。
        self.declare_parameter('cross_filter_tau', 1.0)
        # 按速度缩短横向低通时间: tau = min(tau, dist/vx)。
        self.declare_parameter('cross_filter_dist_m', 0.04)
        # 控制位姿单帧位移上限; 持续不可达超过 pose_hold_max_s 后接受新位姿。
        self.declare_parameter('pose_step_max_m', 0.05)
        self.declare_parameter('pose_hold_max_s', 2.0)
        # 行末定位偏差超过该值时不带着错误基准继续。
        self.declare_parameter('row_end_dev_max_m', 0.30)
        self.declare_parameter('rotate_angular', 0.08)  # 原地旋转角速度 rad/s
        # 纠偏角速度上限。
        self.declare_parameter('correct_max_angular', 0.05) # 纠偏最大角速度
        self.declare_parameter('angular_slew', 0.10)       # 角速度变化率上限 rad/s² (防中途突然甩)
        # 兼容旧参数文件; 进段阈值由 segment_planner 管理。
        self.declare_parameter('go_to_start_dist_m', 0.30)
        self.declare_parameter('realign_deg', 2.0)         # TURN后航向仍差超过此值则重新对齐
        # TURN 退出阈值, 与 realign_deg 留出迟滞。
        self.declare_parameter('turn_exit_deg', 0.8)       # TURN 对准退出阈值
        self.declare_parameter('vx', 0.05)                 # 巡航前进速度 m/s
        # 段尾线性减速; 距离为 0 时关闭。
        self.declare_parameter('turn_decel_dist_m', 0.30)
        self.declare_parameter('turn_decel_min_scale', 0.22)
        # TURN_ADJUST: 先转小偏角, 再斜插回目标线。
        self.declare_parameter('turn_adjust_angular', 0.10)
        self.declare_parameter('turn_adjust_speed_scale', 1.5)
        # 斜插最远距离; 短段还会受段长 30% 限制。
        self.declare_parameter('turn_adjust_max_dist_m', 1.2)
        # TURN_ADJUST 转到位阈值。
        self.declare_parameter('turn_adjust_exit_deg', 2.0)
        # 长线入口质量控制: 转弯后横向偏差超过 1cm 就先斜插回线，回线后
        # 再把车头转回路径方向；否则会把斜插航向带进 FOLLOW，前 1~3m
        # 一边走一边收 4~5cm 横偏。
        self.declare_parameter('row_entry_cross_m', 0.010)
        self.declare_parameter('row_entry_accept_m', 0.005)
        self.declare_parameter('row_entry_heading_deg', 1.0)
        # 段尾最后一段按"实际点"收口，避免只按沿程 s 判定成功：
        # 斜线末端沿程已到、横向仍差几厘米时，旧逻辑也会切下一段并把
        # 偏移带进转弯和下一行入口。
        self.declare_parameter('end_point_tol_m', 0.008)
        self.declare_parameter('terminal_approach_m', 0.30)
        # 停障阈值; 参数名与 App 参数页及 YAML 字段一致。
        self.declare_parameter('obstacle_threshold', 3.4)
        # 障碍进入该距离时放弃绕障。
        self.declare_parameter('emergency_distance', 0.5)
        # 循迹调试日志, 默认关闭。
        self.declare_parameter('debug_log', False)
        # 作业中定位自愈开关; 默认关闭。
        self.declare_parameter('job_loc_heal', False)

        self.kp_h = self.get_parameter('kp_heading').value
        self.kd_h = self.get_parameter('kd_heading').value
        self.ki_h = self.get_parameter('ki_heading').value
        self.ki_limit = self.get_parameter('ki_limit').value
        self.kp_l = self.get_parameter('kp_lateral').value
        self.crab_ff = math.radians(self.get_parameter('crab_deg').value)   # 车体斜走常量前馈
        self.curv_ff = math.radians(float(self.get_parameter('curv_deg_per_m').value))
        self.deadband = math.radians(self.get_parameter('deadband_deg').value)
        self.cross_deadband = float(self.get_parameter('cross_deadband').value)
        self.d_filter_tau = float(self.get_parameter('d_filter_tau').value)
        self.cross_filter_tau = float(self.get_parameter('cross_filter_tau').value)
        self.cross_filter_dist = float(self.get_parameter('cross_filter_dist_m').value)
        self.pose_step_max = float(self.get_parameter('pose_step_max_m').value)
        self.pose_hold_max = float(self.get_parameter('pose_hold_max_s').value)
        self.row_end_dev_max = float(self.get_parameter('row_end_dev_max_m').value)
        self.job_loc_heal = bool(self.get_parameter('job_loc_heal').value)
        self.rotate_angular = self.get_parameter('rotate_angular').value
        self.correct_max_angular = self.get_parameter('correct_max_angular').value
        self.angular_slew = self.get_parameter('angular_slew').value
        self.realign_rad = math.radians(self.get_parameter('realign_deg').value)
        self.turn_exit_rad = math.radians(self.get_parameter('turn_exit_deg').value)
        self.turn_decel_dist = float(self.get_parameter('turn_decel_dist_m').value)
        self.turn_decel_min_scale = float(
            self.get_parameter('turn_decel_min_scale').value)
        self.turn_adjust_angular = float(self.get_parameter('turn_adjust_angular').value)
        self.turn_adjust_speed = float(self.get_parameter('turn_adjust_speed_scale').value)
        self.turn_adjust_max_dist = float(self.get_parameter('turn_adjust_max_dist_m').value)
        self.turn_adjust_exit = math.radians(float(self.get_parameter('turn_adjust_exit_deg').value))
        self.row_entry_cross = max(
            0.001, abs(float(self.get_parameter('row_entry_cross_m').value)))
        self.row_entry_accept = min(
            self.row_entry_cross,
            max(0.001, abs(float(self.get_parameter('row_entry_accept_m').value))))
        self.row_entry_heading = math.radians(
            max(0.1, abs(float(self.get_parameter('row_entry_heading_deg').value))))
        self.end_point_tol = max(
            0.003, abs(float(self.get_parameter('end_point_tol_m').value)))
        self.terminal_approach = max(
            self.end_point_tol * 2.0,
            abs(float(self.get_parameter('terminal_approach_m').value)))
        self.obstacle_stop_dist = float(self.get_parameter('obstacle_threshold').value)
        self.obstacle_abort_dist = float(self.get_parameter('emergency_distance').value)
        # 快到转弯时前方判定距离的缩减量(m), 见 _check_obstacle。3.4 - 1.0 = 2.4m,
        # 即"直行段看远一点、临近转角退回原口径"。
        self.OBSTACLE_TURN_SHRINK = 1.0
        # 巡航速度: 默认 0.05 m/s (磨地工艺速度), 提出为参数便于调试; nav_server 的
        # 导航超时按 0.05 折算, 若在此改大/改小需同步其 _NAV_ASSUMED_VX。
        self.vx = float(self.get_parameter('vx').value)
        # 控制律(FOLLOW 的角速度生成)全部在 LateralController 里,
        # 与离线复现脚本 _pf_sim.py 共用同一份实现 —— 见 control_law.py 模块头。
        self._dt = 1.0 / 30.0
        self._ctl = LateralController(
            vx=self.vx, kp_h=self.kp_h, kd_h=self.kd_h, ki_h=self.ki_h,
            ki_limit=self.ki_limit, kp_l=self.kp_l, crab_ff=self.crab_ff,
            deadband=self.deadband, correct_max_angular=self.correct_max_angular,
            angular_slew=self.angular_slew, dt=self._dt,
            cross_deadband=self.cross_deadband, d_filter_tau=self.d_filter_tau,
            curv_ff=self.curv_ff, cross_filter_tau=self.cross_filter_tau,
            cross_filter_dist=self.cross_filter_dist)
        self._last_state = 'IDLE'    # 检测状态切换, 切换时重置斜率限制

        # ---- 状态 ----
        self.state = 'IDLE'          # IDLE | TURN | TURN_WAIT | TURN_SETTLE | TURN_ADJUST | FOLLOW
        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None
        # 控制用位姿(过单帧可达性门控, 见 pose_step_max_m): 与上面三个原始位姿分开,
        # 控制回路只读这一份; 原始位姿供漂移补偿/轨迹记录/安全链使用。
        self._ctrl_x = None
        self._ctrl_y = None
        self._ctrl_yaw = None
        # 控制用 yaw 低通状态(仅 FOLLOW 推进, 见 CTRL_YAW_FILTER_TAU)
        self._ctrl_yaw_filt = None      # 滤波后的 yaw(滤波器内部状态)
        self._ctrl_yaw_t_prev = None    # 上一帧原始 yaw 的时刻(算实际 dt)
        self._ctrl_yaw_raw_prev = None  # 上一帧原始 yaw(判单帧跳变, 决定是否旁路)
        self._ctrl_reject_since = None   # 连续判不可信的起始时刻(单调时钟秒), None=当前可信
        self._ctrl_reject_cnt = 0        # 累计被门控挡下的帧数(仅诊断)
        self._ctrl_jump_hold_since = None  # >20cm 远跳变冻结起点(None=未冻结), 见 _update_ctrl_pose
        self._ctrl_jump_ref = None       # 冻结参考(x,y): 随车体真实运动前移, 用它算跳变残差
        self._ctrl_jump_offset0 = 0.0    # 触发冻结那一刻的跳变幅值(m)
        self._ctrl_jump_stable_since = None  # 残差稳定的起点(单调时钟), None=还没连续稳定
        self.path_pts = None         # N×2 numpy array
        # 本段剩余里程, 用于临近段尾时收紧停障距离。
        self._seg_remain = None
        self.path_received = False
        self.master_running = False
        self.target_yaw = 0.0
        self.end_cnt = 0
        self.end_needed = 3
        self.loop_cnt = 0
        self._boot_mono = time.monotonic()   # 进程启动时刻(等首帧时换算启动时长)
        self._turn_wait = 0           # 旋转结束等待校正生效的帧计数
        self._turn_start_x = None     # TURN 起点(测旋转漂移), None=未起算
        self._turn_start_y = None
        # 转向起点需等车停稳后再锁定, 避免把刹车滑行误判为漂移。
        self._turn_armed = True       # True=起点已锁定(可直接转); False=等车停稳
        self._turn_arm_hist = deque(maxlen=10)
        self._turn_arm_cnt = 0        # 连续满足"停稳"的判定次数
        self._turn_arm_frames = 0
        self._turn_arm_retried = False  # 停稳抖动大时已重采过一轮转向起点(只重采一次)
        self._turn_prev_pose = None   # 上一帧原始位姿(转向期单帧步长)
        self._turn_max_step = 0.0     # 本轮转向内最大单帧位移(m)
        self._row_end_cross = None     # 本行最后一帧的横向偏差(行末判据用)
        self._turn_row_end_cross = None  # 转入下一行前锁存的上行末偏差
        self._ctrl_last_raw = None    # 上一帧原始位姿(判定位输出自身平滑度)
        self._ctrl_last_stamp = None  # 上一帧原始位姿时间戳(折算物理速度, 见 _update_ctrl_pose)
        self._pose_dev_since = None   # 直线段控制位姿与原始位姿持续偏差的起始时刻
        self._realign_cnt = 0         # 本段重新对齐次数
        self._last_realign_err = None # 上一次 realign 的航向差(判"是否有改善")
        self._realigning = False      # 重新对齐中(满速 50%)
        self._geom_warn_sig = None    # 已告警的段内拐点签名(同段不重复刷)
        self._odom_waiting = False    # 正在等里程计首帧
        # 首帧位姿等待日志状态。
        self._odom_wait_since = None  # 本次缺失起点(monotonic), None=尚未进入该分支
        self._odom_wait_beat = 0.0    # 下一次"仍在等待"INFO 心跳时刻
        self._odom_wait_warned = False  # 超过宽限期的那条 WARN 是否已打
        self._turn_adjust_phase = 'rotating'   # TURN_ADJUST 阶段: rotating/hold/driving
        self._row_entry_retries = 0
        self._turn_adjust_target = 0.0         # TURN_ADJUST 目标航向(进该状态前由 TURN 设定)
        self._turn_adjust_hold = 0             # hold 阶段剩余帧数
        self._turn_adjust_start_x = 0.0        # 直行上线起点(判行驶距离)
        self._turn_adjust_start_y = 0.0
        self._turn_settle = 0         # settle 剩余帧数 (上限 SETTLE_MAX_FRAMES)
        self._turn_settle_n = 0       # settle 已用帧数
        self._yaw_stable_cnt = 0      # settle 期 yaw 连续稳定帧数 (提前结束判据)
        self._settle_prev_yaw = None  # settle 期上一帧 yaw
        self.SETTLE_MIN_FRAMES = 15   # settle 最短帧数 (0.5s)
        self.SETTLE_MAX_FRAMES = 60   # settle 上限帧数 (2s, 定位迟迟不收敛的兜底)
        self.SETTLE_STABLE_FRAMES = 10  # yaw 变化 <0.2°/帧 连续这么多帧即认为稳定
        self.TURN_ADJUST_HOLD_FRAMES = 3  # TURN_ADJUST 转到位后零速保持帧数 (0.1s)
        self._total_drift_x = 0.0     # 累计旋转漂移 (lightning base_link 残差累积)
        self._total_drift_y = 0.0
        self._jump_wait = DRIFT_WAIT_MAX  # 判为定位跳变后的剩余等待帧数(每次进 TURN_WAIT 重置)
        self._loc_degraded_cnt = 0    # 定位降级(已停车等重定位)次数
        self._div_off_noted = False   # 作业中自愈关闭时, 转向发散告警只打一次
        self._drift_samples = []       # settle 期间采样的漂移 (dx, dy)
        self.obstacles = []            # 障碍物列表 [(x, y), ...]
        self._last_obs_time = None     # 最后收到障碍物数据的时间
        # 障碍源启动时间用于首帧超时检测。
        self._obs_source_since = self.get_clock().now()
        # 障碍源超时; 超时后按有障处理。
        self.OBS_TIMEOUT_SEC = 2.0
        # 断流日志迟滞, 避免短时抖动刷日志。
        self.OBS_STALE_LOG_SEC = 10.0
        self._obs_stale = False        # 感知已断流(同一条真值进上报与判障门控)
        self._obs_stale_warned = False # 断流/恢复的日志各只打一次
        self._obs_stale_max_gap = 0.0  # 本次断流最长的无数据间隔(恢复时打出来)
        self.obstacle_stop = False     # 停障标志
        self._stop_frame_cnt = 0       # 连续检测到障碍物的帧数
        self._clear_frame_cnt = 0      # 连续无障碍的帧数
        self.STOP_CONFIRM = 8          # 连续 N 帧检测到才停车 (防误触)
        self.RESUME_CONFIRM = 15       # 连续 N 帧无障碍才恢复 (防闪烁, 0.5s@30Hz)
        # 停障后先保持锁定, 再做连续无障确认。
        self.RESUME_HOLD_SEC = 15.0
        self._stop_since = None        # 停障建立时刻 (None = 未停障), 锁定期起点
        # 停障恢复后等待磨盘到速再放行。
        self.VFD_RESUME_LEAD_SEC = 4.0
        self._vfd_lead_until = None    # 让位截止时刻(ROS 秒); None = 不在让位窗口
        # stop=停障, detour=绕障, off=不判障。
        self.obstacle_mode = 'stop'
        self._last_obstacle_stop = None  # 上次上报的停障状态 (边沿检测, None=还没报过)
        self._last_obs_stale = None      # 上次上报的感知断流状态 (同上, 断流翻转要立即报)
        # 车宽和工作宽, 用于计算绕障安全距离。
        self.ROBOT_WIDTH = 2.5
        self.WORKING_WIDTH = 2.0
        # ---- 绕障(detour)状态 ----
        self._avoid_offset = 0.0       # 当前跟踪线横向偏移 (m, 左正), FOLLOW 里从 cross_track 扣除
        self._avoid_target = 0.0       # 目标偏移 (由 _update_detour 计算)
        self._avoid_since = None       # 本次绕障开始时刻, 超时回退停障

        # ---- 订阅 ----
        self.create_subscription(Path, '/global_path', self._path_cb, 10)
        self.create_subscription(Marker, '/full_path', self._full_path_cb, 10)
        self.create_subscription(Odometry, '/odom_base', self._odom_cb, 10)
        self.create_subscription(Twist, '/wheel_vel', self._wheel_vel_cb, 10)
        self.create_subscription(String, '/master_panel/cmd', self._cmd_cb, 10)
        self.create_subscription(String, '/segment_progress', self._segment_progress_cb, 10)
        self.create_subscription(String, '/obstacle_mode', self._obstacle_mode_cb, 10)
        # 定位自愈期间不重复判故障停车。
        self._loc_healing = False
        self.create_subscription(Bool, '/loc_healing', self._loc_healing_cb, 10)
        # 车宽和工作宽只影响绕障安全距离。
        self.create_subscription(Float32, '/robot_width', self._rw_cb, 10)
        self.create_subscription(Float32, '/working_width', self._ww_cb, 10)
        # 作业速度通过话题实时更新。
        self.create_subscription(Float32, '/work_speed', self._work_speed_cb, 10)
        self.create_subscription(Float32, '/work_turn_speed', self._work_turn_speed_cb, 10)
        # 障碍源是可选依赖, 导入失败时降级运行。
        try:
            from human_tracker_ros2.msg import TrackedHumans
            self.create_subscription(TrackedHumans, '/tracked_humans',
                                     self._obs_human_cb, 10)
            self._has_obstacle_src = True
        except ImportError as e:
            self._has_obstacle_src = False
            log_warn(
                self,
                f"未找到 human_tracker_ros2({e}): 停障/绕障不可用, 已降级为"
                f"无障碍模式(路径跟踪不受影响)。需要停障请确认已 source 车机 ~/hl_ws")
        # ---- 发布 ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_auto', 10)
        self.done_pub = self.create_publisher(String, '/segment_done', 10)
        self.corr_pub = self.create_publisher(Point, '/odom_offset/correction', 10)
        # 停障和断流状态上报。
        self.obstacle_status_pub = self.create_publisher(String, '/obstacle_status', 10)
        # 作业态上报, 用于停止确认。
        self.exec_state_pub = self.create_publisher(String, '/path_follower/state', 10)
        # 横偏状态上报: warn/pause/ok。
        self.lateral_pub = self.create_publisher(String, '/path_follower/lateral', 10)
        # 行末自愈请求。
        self.loc_reinit_pub = self.create_publisher(String, '/path_follower/loc_reinit', 10)
        # 非 None 时锁定控制位姿的水平分量。
        self._anchor_x = None
        self._anchor_y = None
        self._row_end_heal_since = None   # 行末/转向发散自愈起点(monotonic), None=未在自愈
        # 自愈后的恢复方式: row_end / turn / jump。
        self._heal_resume = 'row_end'
        self._heal_resume_state = None           # 'jump' 自愈成功后要恢复的作业状态
        self._heal_fail_reason = 'row_end_dev'   # 自愈超时后上报的原因码
        self._heal_saw_healing = False           # 是否已观察到 /loc_healing=True
        self._turn_pose_hist = deque()    # (t, x, y): 转向发散速度判据滑窗
        self._turn_cmd_since = None       # 开始发旋转指令的时刻(monotonic)
        self._turn_start_yaw = None       # 锁定转向起点时的 yaw(重定位初值/卡死判据)
        self._lat_hist = deque()          # (t, |cross|), 只保留 _LAT_WARN_HOLD_SEC 窗口
        self._lat_warn = False            # 当前是否处于"降速"告警态
        self._lat_over_since = None       # |cross| 超停车线的起始时刻
        self._lat_pub_ts = 0.0            # 告警态 1Hz 心跳
        self._exec_state_key = None            # 上次上报的完整状态 (边沿比较用)
        self._exec_state_ts = 0.0              # 上次上报时刻 (心跳限频用)
        # 自停原因, 随执行态上报。
        self._fault_reason = None
        # 暂停后路径可能过期; 续作时短暂等待新路径。
        self._path_stale_after_stop = False
        self._start_await_path_ts = None

        # ---- 作业记录 (规划路径 + 实走轨迹, 见 job_recorder.py 说明) ----
        self._rec_fp = None        # 当前记录文件句柄 (None=没在记)
        self._rec_path = None      # 当前作业记录文件路径; 暂停只关句柄不清它, 继续接着写
        self._rec_seq = 0          # 本次作业内已记录的段序号 (每收一条 /global_path +1)
        self._rec_pts = 0          # 本次作业已写入的实走采样点数
        self._rec_last = 0.0       # 上次采样时刻 (time.monotonic)
        self._rec_warned = False   # 目录/写盘不可用时只提示一次, 不刷屏
        self._wheel_fb_ts = None   # 最近一次 /wheel_vel 到达时刻
        self._wheel_linear = 0.0   # 最近一次 /wheel_vel 线速度
        self._wheel_angular = 0.0  # 最近一次 /wheel_vel 角速度
        self._motion_cmd_since = None  # 连续发非零速度指令的起点
        self._chassis_no_motion_since = None  # 反馈正常但持续零速的起点

        # ---- 控制循环 30Hz ----
        self.create_timer(1.0 / 30.0, self._control)

        # self.get_logger().info("PathFollower 就绪 | 话题: /global_path /odom → /cmd_vel_auto")

    # ============================================================
    #  回调
    # ============================================================

    def _reset_ctrl_runtime(self, reset_heal=False):
        """复位定位门控与运动故障计时。

        start/stop 共用同一份字段清单, 避免两边漏改。复位自愈还要清理水平锚点和
        转向发散历史; 在运行中收到重复 start 时保留这些状态, 不打断正在进行的
        自愈或转向。
        """
        self._ctrl_x = self._ctrl_y = self._ctrl_yaw = None
        self._ctrl_yaw_filt = None
        self._ctrl_yaw_t_prev = None
        self._ctrl_yaw_raw_prev = None
        self._ctrl_reject_since = None
        self._ctrl_reject_cnt = 0
        self._ctrl_last_raw = None
        self._ctrl_last_stamp = None
        self._clear_ctrl_jump_hold()
        self._pose_dev_since = None
        self._row_end_cross = None
        self._turn_row_end_cross = None
        self._motion_cmd_since = None
        self._chassis_no_motion_since = None
        self._lat_reset()
        if not reset_heal:
            return
        self._clear_anchor()
        self._row_end_heal_since = None
        self._heal_saw_healing = False
        self._heal_resume = 'row_end'
        self._heal_resume_state = None
        self._turn_pose_hist.clear()
        self._turn_cmd_since = None
        self._turn_start_yaw = None

    def _cmd_cb(self, msg: String):
        if msg.data == 'start':
            self.master_running = True
            # 续作/重新开始: 清掉上一次自停原因, 避免旧原因随执行态心跳一直上报
            self._fault_reason = None
            # 上一次 start 可能还挂着"等新段"窗口(比如连续两次 start), 以本次为准
            self._start_await_path_ts = None
            # 从 IDLE 开工时连自愈/锚点状态一起清; 运行中重复 start 只复位门控。
            self._reset_ctrl_runtime(reset_heal=self.state == 'IDLE')
            # 开始/继续作业: 有作业记录(即 /full_path 建过记录文件)才写记录。
            # 不能凭 cmd=start 就建文件 —— 点选导航也走同一个话题, 那样每次导航都会留一个空作业文件。
            # 暂停后继续走的也是这里: 文件已存在, _rec_open 只做重开(append), 记录接着写。
            if self._rec_path is not None:
                self._rec_open('cmd=start')
                self._rec_write({'t': 'start', 'ts': round(time.time(), 3),
                                 'state': self.state, 'resume': self._rec_pts > 0})
            # 如果在 IDLE 且有路径，自动开始
            if self.state == 'IDLE' and self.path_pts is not None and len(self.path_pts) >= 2:
                if self._path_stale_after_stop:
                    # 暂停前的旧段可能已经走完/属于上一段, 而 segment_planner 重发的
                    # 当前段还没到: 等一手(_START_PATH_WAIT_SEC), 别拿旧段先转错方向
                    self._start_await_path_ts = time.monotonic()
                else:
                    self._start_turn()
        elif msg.data == 'stop':
            self._cmd_stop()

    def _segment_progress_cb(self, msg: String):
        """完成度 100% 时立即封存本次作业文件。

        region_server 完成最后一段后才会补发 100%, 此时作业边界已经确定;
        不能等操作员清空 /full_path, 因为可能直接重新开始且不会发空路径。
        记录至少有一个实走点才封存，避免启动/切方案时残留的 100% 把刚建好的
        预览文件提前关掉。
        """
        raw = str(getattr(msg, 'data', '') or '')
        match = re.search(r'(\d+)\s*/\s*(\d+).*?(\d+)\s*%', raw)
        if not match:
            return
        done, total, pct = (int(x) for x in match.groups())
        if done < total or pct < 100 or self._rec_path is None or self._rec_pts <= 0:
            return
        self._rec_close('job_completed', reset=True)

    def _cmd_stop(self, reason: str = 'cmd=stop'):
        """暂停/停止: 关运行标志、复位控制位姿门控、发零速。

        也供 _update_ctrl_pose 在远跳变 3s 仍未恢复时调用(提示重新定位)。
        """
        self.master_running = False
        self.state = 'IDLE'
        # 自停原因随执行态上报(start 时清零): 上层据此在 App 弹「原因+操作」对话框;
        # 手动 stop 不带原因, 保持为空
        self._fault_reason = reason if reason in SELF_FAULT_REASONS else None
        self._reset_ctrl_runtime(reset_heal=True)
        # 手上这条路径随暂停成为"旧段": 续作 start 先到时要等新段再起步(见 _cmd_cb)
        self._path_stale_after_stop = self.path_pts is not None and len(self.path_pts) >= 2
        self._start_await_path_ts = None
        self._publish_stop()
        # 暂停(可续): 只关句柄, 文件名保留 —— 再点开始时接着写同一个文件
        self._rec_close(reason)

    def _odom_cb(self, msg: Odometry):
        rx = msg.pose.pose.position.x
        ry = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        ryaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

        # 直接用 odom 值 (odom_offset 已扣漂移)
        self.robot_x = rx
        self.robot_y = ry
        self.robot_yaw = ryaw
        # 控制用位姿: 再走一道"单帧可达性"门控 (见 pose_step_max_m 说明)。
        # 原始位姿保持不动 —— 漂移补偿与轨迹记录要用带台阶的完整信号。
        # 帧间隔用于把单帧位移折算成物理速度, 见 _update_ctrl_pose(卡顿/丢帧时 dt 同步变大)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = None if self._ctrl_last_stamp is None else stamp - self._ctrl_last_stamp
        if dt is not None and dt <= 0.0:
            dt = None
        self._ctrl_last_stamp = stamp
        self._update_ctrl_pose(rx, ry, ryaw, dt)

        # 实走轨迹记录: 位姿刚更新, 在这里取样最及时(件内自带限频, 30Hz→_REC_TRACK_HZ)
        self._rec_track()

    def _wheel_vel_cb(self, msg: Twist):
        """底盘 Modbus 往返成功后的轮速反馈心跳。"""
        self._wheel_fb_ts = time.monotonic()
        self._wheel_linear = float(msg.linear.x)
        self._wheel_angular = float(msg.angular.z)

    def _publish_auto_cmd(self, twist: Twist):
        """发布速度指令；非零指令伴随轮速反馈断流时优先按底盘故障停车。"""
        moving = (abs(float(twist.linear.x)) > 1e-4
                  or abs(float(twist.angular.z)) > 1e-4)
        now = time.monotonic()
        if not moving:
            self._motion_cmd_since = None
            self._chassis_no_motion_since = None
        elif self._motion_cmd_since is None:
            self._motion_cmd_since = now

        feedback_fault = chassis_feedback_fault(
            moving, self._motion_cmd_since, self._wheel_fb_ts, now
        )
        if feedback_fault:
            feedback_age = ("从未收到" if self._wheel_fb_ts is None
                            else f"{now - self._wheel_fb_ts:.1f}s")
            print(f"[CHASSIS_FAULT] 非零速度指令持续 "
                  f"{now - self._motion_cmd_since:.1f}s，轮速反馈中断 "
                  f"{feedback_age} → 停车并暂停作业", flush=True)
            log_warn(
                self,
                "path_follower 收不到 /wheel_vel 底盘反馈，已按底盘通信故障停车；"
                "请检查底盘电源、急停和 RS485 后继续作业",
            )
            self._cmd_stop('chassis_no_feedback')
            return

        if (moving and now - self._motion_cmd_since >= CHASSIS_CMD_GRACE_S
                and not feedback_fault):
            measured_motion = (
                abs(self._wheel_linear) > CHASSIS_MOTION_EPS_LINEAR
                or abs(self._wheel_angular) > CHASSIS_MOTION_EPS_ANGULAR
            )
            if measured_motion:
                self._chassis_no_motion_since = None
            elif self._chassis_no_motion_since is None:
                self._chassis_no_motion_since = now
            elif now - self._chassis_no_motion_since >= CHASSIS_NO_MOTION_SEC:
                print("[CHASSIS_FAULT] 轮速反馈正常，但非零指令下实测持续零速 "
                      f"{now - self._chassis_no_motion_since:.1f}s → "
                      "停车并暂停作业", flush=True)
                log_warn(
                    self,
                    "path_follower 收到底盘反馈但车轮未运动，已暂停作业；"
                    "请检查急停、驱动使能及底盘故障码",
                )
                self._cmd_stop('chassis_not_moving')
                return
        self.cmd_pub.publish(twist)

    def _publish_stop(self):
        """发布零速, 同时复位连续运动与底盘无反馈计时。"""
        self._publish_auto_cmd(Twist())

    def _update_ctrl_pose(self, rx, ry, ryaw, dt=None):
        """更新控制位姿, 拦截不可达的定位台阶。

        原始位姿照常更新; 控制位姿只在物理可达时跟进。大跳变先冻结, 短暂抖动
        恢复后继续, 稳定偏移按重定位接受, 长时间不稳定则请求重新定位。
        """
        if self._ctrl_x is None:
            self._set_ctrl_pose(rx, ry, ryaw)
            self._ctrl_last_raw = (rx, ry)
            self._pose_dev_since = None
            return
        jump = math.hypot(rx - self._ctrl_x, ry - self._ctrl_y)
        # 原始位姿本帧步长: 用来判"定位输出本身平不平滑", 与门控是否冻结无关
        prev_raw = self._ctrl_last_raw
        raw_step = (None if prev_raw is None else
                    math.hypot(rx - prev_raw[0], ry - prev_raw[1]))
        self._ctrl_last_raw = (rx, ry)
        # 原地转向时锁定水平位置, 只让 yaw 更新。
        if self._anchor_x is not None:
            self._ctrl_x, self._ctrl_y = self._anchor_x, self._anchor_y
            self._ctrl_yaw = self._filter_ctrl_yaw(ryaw)
            self._ctrl_reject_since = None
            self._ctrl_reject_cnt = 0
            self._clear_ctrl_jump_hold()
            return
        # 原始位姿折算速度: dt 来自相邻两帧时间戳(卡顿/丢帧时同步变大)
        raw_speed = (None if (raw_step is None or dt is None or dt <= 0.0)
                     else raw_step / max(dt, 0.004))
        # 本帧步长是否物理可达: 有 dt 按速度判, 无 dt 退回按步长判
        raw_ok = (raw_step is not None
                  and (raw_step <= self.pose_step_max if raw_speed is None
                       else raw_speed <= CTRL_JUMP_SPEED_MAX))
        now = time.monotonic()

        # 冻结参考只随物理可达的位移前移, 残差代表跳变本身。
        if self._ctrl_jump_hold_since is not None:
            if raw_ok and prev_raw is not None and self._ctrl_jump_ref is not None:
                self._ctrl_jump_ref = (self._ctrl_jump_ref[0] + rx - prev_raw[0],
                                       self._ctrl_jump_ref[1] + ry - prev_raw[1])
            offset = (jump if self._ctrl_jump_ref is None else
                      math.hypot(rx - self._ctrl_jump_ref[0],
                                 ry - self._ctrl_jump_ref[1]))
            # 台阶自己退回去了: 回到跳变前轨迹附近, 判为瞬态
            if offset <= CTRL_JUMP_RECOVER_TOL and raw_ok:
                print(f"[LOC_RECOVER] 定位回到跳变前轨迹 {offset*100:.1f}cm 内, "
                      f"判为瞬态并恢复作业", flush=True)
                self._clear_ctrl_jump_hold()
                self._ctrl_reject_since = None
                self._set_ctrl_pose(rx, ry, ryaw)
                return
            # 残差稳定 = 台阶之后跟着一条平滑轨迹, 即一次性重定位:
            # 幅值在可接受范围内就按新位姿继续作业, 不再停车。
            if (self._ctrl_jump_offset0 <= CTRL_JUMP_ACCEPT_MAX
                    and abs(offset - self._ctrl_jump_offset0) <= CTRL_JUMP_STABLE_TOL):
                if self._ctrl_jump_stable_since is None:
                    self._ctrl_jump_stable_since = now
                elif now - self._ctrl_jump_stable_since >= CTRL_JUMP_STABLE_S:
                    print(f"[LOC_ACCEPT] 跳变 {self._ctrl_jump_offset0*100:.0f}cm 后残差稳定 "
                          f"{offset*100:.0f}cm 持续 {CTRL_JUMP_STABLE_S:.1f}s, "
                          f"判为一次性重定位, 接受新位姿继续作业", flush=True)
                    log_warn(self, f"path_follower 跳变 {self._ctrl_jump_offset0*100:.0f}cm "
                                   f"后偏移稳定, 按重定位接受并继续作业")
                    self._clear_ctrl_jump_hold()
                    self._ctrl_reject_since = None
                    self._set_ctrl_pose(rx, ry, ryaw)
                    return
            else:
                self._ctrl_jump_stable_since = None
            if now - self._ctrl_jump_hold_since >= CTRL_JUMP_RECOVER_S:
                if self._loc_healing:
                    # 自愈窗口内位姿本就不会稳定, 不判故障; 车已由上层缓停
                    self._ctrl_reject_cnt += 1
                    return
                if not self.job_loc_heal:
                    # 作业中自愈已关闭: 不重定位、不停车, 接受新位姿继续作业
                    print(f"[LOC_HOLD] 跳变 {offset*100:.0f}cm 持续未稳定, "
                          f"作业中自愈已关闭 → 接受当前位姿继续作业", flush=True)
                    log_warn(self, f"path_follower 跳变 {offset*100:.0f}cm 未稳定, "
                                   f"作业中自愈已关闭, 按当前位姿继续")
                    self._clear_ctrl_jump_hold()
                    self._ctrl_reject_since = None
                    self._set_ctrl_pose(rx, ry, ryaw)
                    return
                # 按跳变前位姿自动重新定位。
                self._begin_jump_fault_heal(offset)
                return
            self._ctrl_reject_cnt += 1
            return              # 冻结: 本帧控制位姿不变

        # 速度正常时直接跟进, 避免正常行驶被误判为跳变。
        if (raw_speed is not None and raw_speed <= CTRL_JUMP_SPEED_MAX
                and jump > self.pose_step_max):
            self._ctrl_reject_since = None
            self._set_ctrl_pose(rx, ry, ryaw)
            return

        if jump > self.pose_step_max:
            if jump > CTRL_JUMP_HARD_MAX:
                # 物理上不可达的大跳变不采纳, 先冻结并降速。
                self._ctrl_jump_hold_since = now
                # 冻结参考 = 当前控制位姿(跳变前的位置); 后面只随物理可达的帧间步长前移,
                # 这样残差一直是"这次台阶本身", 不随车体继续行驶而增大。
                self._ctrl_jump_ref = (self._ctrl_x, self._ctrl_y)
                self._ctrl_jump_offset0 = jump
                self._ctrl_jump_stable_since = None
                print(f"[LOC_HOLD] 跳变 {jump*100:.0f}cm 超 "
                      f"{CTRL_JUMP_HARD_MAX*100:.0f}cm 上限, 不采纳新位姿: "
                      f"冻结控制位姿并按 DR 降速直行, "
                      f"残差稳定 {CTRL_JUMP_STABLE_S:.1f}s 按重定位接受, "
                      f"{CTRL_JUMP_RECOVER_S:.0f}s 未稳定再停车", flush=True)
                log_warn(self, f"path_follower 跳变 {jump*100:.0f}cm, 冻结控制位姿等定位稳定")
                self._ctrl_reject_cnt += 1
                return
            # 小跳变: 冻结 pose_hold_max_s 后按真重定位接受
            if self._ctrl_reject_since is None:
                self._ctrl_reject_since = now
            if now - self._ctrl_reject_since < self.pose_hold_max:
                self._ctrl_reject_cnt += 1
                return              # 冻结: 本帧控制位姿不变
            # 超时 → 判为真重定位, 接受新值(下面统一赋值)
            self._ctrl_reject_cnt += 1
            print(f"[POSE_GATE] 位姿持续不可信 {self.pose_hold_max:.1f}s, "
                  f"按真重定位接受 (累计挡下 {self._ctrl_reject_cnt} 帧)", flush=True)
        # 接受路径(含"台阶自己退回去"这条): 计时必须在这里清, 不能只在超时分支里清 ——
        # 否则一次早退的台阶会把 _ctrl_reject_since 留在过去, 下一次台阶因"已超时"
        # 被立刻接受, 门控等于失效。
        self._ctrl_reject_since = None
        self._set_ctrl_pose(rx, ry, ryaw)

    def _set_ctrl_pose(self, rx, ry, ryaw):
        """统一写控制位姿: 位置直通, yaw 在直线段做一阶低通(见 CTRL_YAW_FILTER_TAU)"""
        self._ctrl_x, self._ctrl_y = rx, ry
        self._ctrl_yaw = self._filter_ctrl_yaw(ryaw)

    def _clear_ctrl_jump_hold(self):
        """退出远跳变冻结并清掉参考/稳定计时(接受新位姿、瞬态恢复、stop/start 时调用)"""
        self._ctrl_jump_hold_since = None
        self._ctrl_jump_ref = None
        self._ctrl_jump_offset0 = 0.0
        self._ctrl_jump_stable_since = None

    def _set_anchor(self, x, y):
        """把控制位姿水平分量钉在 (x, y) (见 _update_ctrl_pose 锚定分支)"""
        self._anchor_x, self._anchor_y = float(x), float(y)

    def _clear_anchor(self):
        """解除水平锚定。调用方负责保证此刻原始位姿已回到锚点附近 —— 否则控制位姿
        会一步跳到带了漂移的原始位姿上。"""
        self._anchor_x = self._anchor_y = None

    def _filter_ctrl_yaw(self, ryaw):
        """FOLLOW 期间对控制 yaw 做低通; 转向和大幅跳变时直通。"""
        now = time.monotonic()
        raw_prev = self._ctrl_yaw_raw_prev
        self._ctrl_yaw_raw_prev = ryaw
        t_prev = self._ctrl_yaw_t_prev
        self._ctrl_yaw_t_prev = now

        bypass = (CTRL_YAW_FILTER_TAU <= 0.0
                  or self.state != 'FOLLOW'
                  or self._ctrl_yaw_filt is None
                  or t_prev is None
                  or (raw_prev is not None
                      and abs(PathUtils.norm_angle(ryaw - raw_prev)) > CTRL_YAW_BYPASS_STEP))
        if bypass:
            self._ctrl_yaw_filt = ryaw
            return ryaw

        dt = min(0.2, max(0.005, now - t_prev))
        alpha = dt / (CTRL_YAW_FILTER_TAU + dt)
        self._ctrl_yaw_filt = PathUtils.norm_angle(
            self._ctrl_yaw_filt + alpha * PathUtils.norm_angle(ryaw - self._ctrl_yaw_filt))
        return self._ctrl_yaw_filt

    def _full_path_cb(self, msg: Marker):
        """/full_path 只用于记录规划路径; 执行路径由 /global_path 下发。"""
        if not msg.points:
            # 空路径表示作业结束, 封存记录文件。
            self._rec_close('full_path_cleared', reset=True)
            return
        # 记录规划路径: /full_path 带的是整条弓字形(重算一次追加一条, 可回看改过几版)
        self._rec_open('full_path')
        self._rec_plan([[p.x, p.y] for p in msg.points], '/full_path')

    def _path_cb(self, msg: Path):
        if not msg.poses or len(msg.poses) < 2: return
        pts = np.array([[p.pose.position.x, p.pose.position.y]
                        for p in msg.poses], dtype=float)
        p0, p1 = pts[0], pts[-1]
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-3:
            text = "收到退化路径(首末点重合), 已忽略"
            print(f"[PATH] {text}", flush=True)
            log_warn(self, text)
            return
        self.path_pts = pts
        # 逐段执行路径记录: 区域作业的 /global_path 是一段一发, 记下来才能对上实走轨迹
        self._rec_seg(self.path_pts)
        self._check_seg_geometry(self.path_pts)   # 段内几何自检 (只告警, 不进控制)
        # self.get_logger().info(
        #     f"[PATH] {len(self.path_pts)}点 首=({p0[0]:.2f},{p0[1]:.2f}) 末=({p1[0]:.2f},{p1[1]:.2f})")

        self.path_received = True
        # 新段到达: 旧段不再是"暂停遗留", 续作的等待窗口也随之结束
        self._path_stale_after_stop = False
        # 横偏统计按段清零: 上一段的偏差不能带进新段的计时(见 _lat_reset)
        self._lat_reset()
        # 未收到 start 时只记录路径, 不执行转向。
        if not self.master_running:
            return
        if self._start_await_path_ts is not None:
            # 续作等的新段到了: 立即起步, 不再等超时
            self._start_await_path_ts = None
            if self.state == 'IDLE':
                self._start_turn()
            return
        self._start_turn()

    def _check_seg_geometry(self, pts):
        """段内点偏离首末点连线超过 5cm 时告警, 同一段只报一次。"""
        p0, p1 = pts[0], pts[-1]
        v = p1 - p0
        seg = float(np.hypot(v[0], v[1]))
        if seg < 1e-3:
            return
        normal = np.array([-v[1], v[0]]) / seg
        dev = float(np.max(np.abs((pts - p0) @ normal)))
        if dev <= 0.05:
            return
        sig = (round(float(p0[0]), 3), round(float(p0[1]), 3),
               round(float(p1[0]), 3), round(float(p1[1]), 3))
        if sig == self._geom_warn_sig:
            return            # segment_planner 会反复重发同一段, 同样的段不重复刷
        self._geom_warn_sig = sig
        text = (f"段内最大偏离 {dev*100:.1f}cm(>5cm): 该段含拐点, "
                f"执行端只跟首末点会抄近路")
        print(f"[SEG_GEOM] {text}", flush=True)
        log_warn(self, text)

    def _start_turn(self):
        """计算路径初始方向，切到 TURN 状态"""
        p0 = self.path_pts[0]
        p1 = self.path_pts[min(10, len(self.path_pts) - 1)]
        # 目标航向包含斜走角前馈, 与 FOLLOW 的稳态口径一致。
        self.target_yaw = (math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                           - self.crab_ff)
        self.state = 'TURN'
        self.end_cnt = 0
        # 锁存上一行末的横向偏差: 行末收在容差带内说明横向积分是有效补偿, 可跨行继承;
        # 行末仍偏出容差带(cross_deadband)说明积分是在追一个错的基准, 进下一行前清掉。
        self._turn_row_end_cross = self._row_end_cross
        self._row_end_cross = None
        self._realign_cnt = 0    # 本段重新对齐次数
        self._row_entry_retries = 0
        self._realigning = False  # 正常转弯(非重新对齐), 满速
        self._last_realign_err = None   # 上一次 realign 时的航向差 (判"是否有改善")
        # 新段重新起算绕障偏移 (上段的横移对新段无意义, 由 FOLLOW 自行纠回本段线)
        self._avoid_offset = 0.0
        self._avoid_target = 0.0
        self._avoid_since = None
        # 等车停稳后再锁转向起点; 没有首帧位姿时继续等待。
        self._turn_armed = False
        self._turn_arm_hist.clear()
        self._turn_arm_cnt = 0
        self._turn_arm_frames = 0
        self._turn_arm_retried = False
        self._turn_pose_hist.clear()
        self._turn_cmd_since = None
        self._turn_start_yaw = None
        self._clear_anchor()   # 上一行末的锚点作废, 本轮锁定转向起点后重设
        if self.robot_x is not None:
            print(f"[TURN_ARM] 等车停稳再锁定转向起点 (当前 ({self.robot_x:.3f},{self.robot_y:.3f}) "
                  f"yaw={math.degrees(self.robot_yaw):.1f}° target_yaw={math.degrees(self.target_yaw):.1f}°)", flush=True)

    def _turn_drift_limit(self):
        """本轮转向允许补偿的漂移上限(m)。

        渐变漂移(单帧步长始终 ≤TURN_JUMP_STEP)按慢转上限放宽; 出现单帧突跳
        则回到 TURN_DRIFT_MAX —— 单帧突跳是定位跳变, 不能补偿。
        """
        return TURN_DRIFT_MAX if self._turn_max_step > TURN_JUMP_STEP else TURN_DRIFT_SLOW_MAX

    def _loc_degraded(self, dist: float, reason: str):
        """定位不可信时告警、暂停或按配置继续, 由自愈期间的状态决定。"""
        if self._loc_healing:
            # 定位自愈中: 位姿停更/发散是预期内的, 别把它记成故障停车
            # (region_server 已缓停, 自愈完成后会重新发 cmd=start 续跑)
            print(f"[LOC_DEGRADED] {reason} (偏差 {dist*100:.1f}cm) → 定位自愈中, 暂不判故障",
                  flush=True)
            return
        if not self.job_loc_heal:
            # 作业中自愈已关闭: 不请求重定位、不自停, 只告警并按当前位姿继续
            self._loc_degraded_cnt += 1
            print(f"[LOC_DEGRADED] {reason} (偏差 {dist*100:.1f}cm) → 作业中自愈已关闭, "
                  f"不停车, 继续作业", flush=True)
            log_warn(self, f"path_follower 定位降级({dist*100:.0f}cm): {reason}, "
                           f"作业中自愈已关闭, 继续作业")
            return
        self._loc_degraded_cnt += 1
        print(f"[LOC_DEGRADED] {reason} (偏差 {dist*100:.1f}cm) → 暂停作业, 请人工确认/重新定位 "
              f"(累计 {self._loc_degraded_cnt} 次)", flush=True)
        log_warn(self, f"path_follower 定位降级({dist*100:.0f}cm): {reason}, 已暂停作业")
        self._cmd_stop('loc_degraded')

    def _begin_row_end_heal(self, dist):
        """行末水平慢漂时, 以转向起点为锚点请求原地重新定位。"""
        self._row_end_heal_since = time.monotonic()
        self._heal_resume = 'row_end'
        self._heal_fail_reason = 'row_end_dev'
        self._heal_saw_healing = False
        self.state = 'ROW_END_HEAL'
        self._publish_stop()
        print(f"[ROW_END_HEAL] 转向后位移 {dist*100:.1f}cm 超一致性上限 "
              f"{self.row_end_dev_max*100:.0f}cm(单帧最大 {self._turn_max_step*100:.1f}cm), "
              f"判为定位水平慢漂; 以转向起点 ({self._turn_start_x:.3f},"
              f"{self._turn_start_y:.3f}) 为锚点自动纠正定位, "
              f"最长等 {ROW_END_HEAL_TIMEOUT_S:.0f}s", flush=True)
        log_warn(self, f"path_follower 行末偏差 {dist*100:.0f}cm, 已自动请求重新定位(不打断作业)")
        self.loc_reinit_pub.publish(String(data=json.dumps(
            {"x": float(self._turn_start_x), "y": float(self._turn_start_y),
             "theta": float(self._ctrl_yaw if self._ctrl_yaw is not None else 0.0),
             "reason": "row_end_dev"}, ensure_ascii=False)))
        print(f"[ROW_END_HEAL] 已请求按行末基准重新定位", flush=True)

    def _begin_jump_fault_heal(self, offset):
        """远跳变未恢复时, 按跳变前位姿请求重新定位。"""
        ref = self._ctrl_jump_ref
        if ref is None:
            self._cmd_stop('loc_fault')
            return
        self._heal_resume = 'jump'
        self._heal_resume_state = self.state
        self._heal_fail_reason = 'loc_fault'
        self._heal_saw_healing = False
        self._row_end_heal_since = time.monotonic()
        # 锚定控制位姿水平分量: 自愈期间车停着, 任何定位漂移都不进控制律
        self._set_anchor(ref[0], ref[1])
        self.state = 'ROW_END_HEAL'
        self._publish_stop()
        print(f"[LOC_HOLD] 远跳变后 {CTRL_JUMP_RECOVER_S:.0f}s 定位未稳定"
              f"(跳变 {self._ctrl_jump_offset0*100:.0f}cm, 当前残差 {offset*100:.0f}cm) → "
              f"停车并按跳变前位姿 ({ref[0]:.3f},{ref[1]:.3f}) 自动重新定位, "
              f"最长等 {ROW_END_HEAL_TIMEOUT_S:.0f}s", flush=True)
        log_warn(self, f"path_follower 远跳变持续未稳定({offset*100:.0f}cm), "
                       f"已自动重新定位(不打断作业)")
        self.loc_reinit_pub.publish(String(data=json.dumps(
            {"x": float(ref[0]), "y": float(ref[1]),
             "theta": float(self._ctrl_yaw if self._ctrl_yaw is not None else 0.0),
             "reason": "loc_fault"}, ensure_ascii=False)))

    def _finish_jump_heal(self, dev, yaw):
        """跳变自愈成功后, 恢复原作业状态。"""
        self._row_end_heal_since = None
        self._clear_ctrl_jump_hold()
        self._ctrl_reject_since = None
        self._ctrl_reject_cnt = 0
        self._set_ctrl_pose(self.robot_x, self.robot_y, yaw)
        self.state = self._heal_resume_state or 'FOLLOW'
        self._heal_resume_state = None
        print(f"[LOC_HEAL] 跳变已纠正({dev*100:.1f}cm), 恢复 {self.state} 继续作业",
              flush=True)
        log_warn(self, f"path_follower 跳变已自动纠正({dev*100:.0f}cm), 继续作业")

    def _guard_turn_divergence(self, yaw):
        """检测转向期间的异常平移或 yaw 卡死; True 表示已切到自愈。"""
        if self.robot_x is None:
            return False
        now = time.monotonic()
        if self._turn_start_yaw is None:
            # _start_turn 时还没有位姿(turn_armed 直接为 True)的兜底: 首拍补锁基准
            self._turn_start_yaw = yaw
            self._turn_cmd_since = now
        if self._turn_cmd_since is None:
            self._turn_cmd_since = now
        # ---- 判据 1: 纯旋转期间的位姿水平速度 ----
        self._turn_pose_hist.append((now, self.robot_x, self.robot_y))
        while (len(self._turn_pose_hist) > 1
               and now - self._turn_pose_hist[0][0] > TURN_DIVERGE_WIN_S):
            self._turn_pose_hist.popleft()
        o = self._turn_pose_hist[0]
        win = now - o[0]
        speed = 0.0
        if win >= TURN_DIVERGE_WIN_S * 0.75:
            speed = math.hypot(self.robot_x - o[1], self.robot_y - o[2]) / win
        # ---- 判据 2: 发了旋转指令但 yaw 不变化(反馈卡死) ----
        yaw_moved = abs(PathUtils.norm_angle(yaw - self._turn_start_yaw))
        stuck_s = now - self._turn_cmd_since
        speed_hit = speed > TURN_DIVERGE_SPEED
        yaw_hit = stuck_s > TURN_YAW_STUCK_S and yaw_moved < TURN_YAW_STUCK_RAD
        if not (speed_hit or yaw_hit):
            self._div_off_noted = False
            return False
        if self._loc_healing:
            # 定位自愈中位姿本来就会跳, 不重复判故障
            print(f"[TURN_DIVERGE] 定位自愈中(speed={speed*100:.1f}cm/s, "
                  f"yaw变化={math.degrees(yaw_moved):.1f}°), 暂不判发散", flush=True)
            return False
        if not self.job_loc_heal:
            # 作业中自愈已关闭: 不强制重启定位、不停转, 继续按当前 yaw 转到位
            if not self._div_off_noted:
                self._div_off_noted = True
                print(f"[TURN_DIVERGE] 作业中自愈已关闭: 水平速度 {speed*100:.1f}cm/s, "
                      f"yaw变化 {math.degrees(yaw_moved):.1f}°/{stuck_s:.1f}s → "
                      f"不自愈, 继续转向", flush=True)
                log_warn(self, "path_follower 转向期定位发散, 作业中自愈已关闭, 继续转向")
            return False
        self._begin_turn_heal(speed, yaw_moved, stuck_s, yaw_hit)
        return True

    def _begin_turn_heal(self, speed, yaw_moved, stuck_s, yaw_stuck):
        """转向定位发散时停车、强制重定位, 收敛后重新执行本次转向。"""
        self._heal_resume = 'turn'
        # 自愈失败上报 loc_degraded(App 已有该码的弹框文案); 具体是"位姿乱跑"还是
        # "yaw 卡死"只进日志和 loc_server 的 reason, 不新增 App 未识别的码。
        self._heal_fail_reason = 'loc_degraded'
        self._heal_saw_healing = False
        self._row_end_heal_since = time.monotonic()
        self.state = 'ROW_END_HEAL'
        self._publish_stop()     # 先停转(底盘保持上一条旋转指令)
        theta = self._turn_start_yaw if self._turn_start_yaw is not None else \
            (self._ctrl_yaw if self._ctrl_yaw is not None else 0.0)
        why = 'loc_yaw_stuck' if yaw_stuck else 'loc_turn_drift'
        print(f"[TURN_DIVERGE] 转向期定位发散: 水平速度 {speed*100:.1f}cm/s"
              f"(阈值 {TURN_DIVERGE_SPEED*100:.0f}), yaw 变化 {math.degrees(yaw_moved):.2f}°"
              f"/{stuck_s:.1f}s(阈值 {math.degrees(TURN_YAW_STUCK_RAD):.0f}°"
              f"/{TURN_YAW_STUCK_S:.0f}s) → 停转, 以转向起点 "
              f"({self._turn_start_x:.3f},{self._turn_start_y:.3f}) 强制重启重定位, "
              f"收敛后重来转向", flush=True)
        log_warn(self, f"path_follower 转向期定位发散({why}), 已停车自动重定位")
        self.loc_reinit_pub.publish(String(data=json.dumps(
            {"x": float(self._turn_start_x), "y": float(self._turn_start_y),
             "theta": float(theta), "reason": why,
             "force_restart": True}, ensure_ascii=False)))
        print(f"[TURN_DIVERGE] 已请求定位强制重启并按转向起点重定位", flush=True)

    def _publish_turn_drift(self, dx, dy):
        """发布本轮转向漂移增量; 超限时不补偿并返回 False。"""
        d = math.hypot(dx, dy)
        limit = self._turn_drift_limit()
        if d > limit:
            msg = (f"拦下异常漂移 {d*100:.1f}cm > 上限 {limit*100:.0f}cm "
                   f"(本轮 dx={dx:+.4f} dy={dy:+.4f}, 单帧最大 {self._turn_max_step*100:.1f}cm), "
                   f"判为定位跳变不补偿")
            print(f"[DRIFT_GUARD] {msg}", flush=True)
            log_warn(self, f"path_follower {msg}")
            return False
        nx, ny = self._total_drift_x + dx, self._total_drift_y + dy
        if math.hypot(nx, ny) > DRIFT_TOTAL_MAX:
            msg = (f"累计漂移将达 ({nx:+.4f},{ny:+.4f})={math.hypot(nx,ny)*100:.1f}cm "
                   f"> 上限 {DRIFT_TOTAL_MAX*100:.0f}cm, odom 与真实定位已脱钩, 停止补偿")
            print(f"[DRIFT_GUARD] {msg}", flush=True)
            log_warn(self, f"path_follower {msg}")
            # 停止补偿(避免把坐标基准永久拉偏), 并暂停等人工重新定位
            self._loc_degraded(math.hypot(nx, ny), "累计漂移超上限")
            return False
        self._total_drift_x = nx
        self._total_drift_y = ny
        m = Point()
        # 发布增量; 累计量由 odom_offset 持有。
        m.x = float(dx)
        m.y = float(dy)
        self.corr_pub.publish(m)
        print(f"[DRIFT] 本轮 dx={dx:+.4f} dy={dy:+.4f} 累计=({self._total_drift_x:+.4f},{self._total_drift_y:+.4f})", flush=True)
        return True

    def _seed_follow_new_row(self, heading_err):
        """进入新行时初始化控制状态; 行末偏出容差带则清空横向积分。"""
        end_cross = self._turn_row_end_cross
        keep = (end_cross is not None and abs(end_cross) <= self.cross_deadband)
        if end_cross is not None and not keep:
            print(f"[ROW_END] 上行末横偏 {end_cross*100:+.1f}cm 超容差带 "
                  f"{self.cross_deadband*100:.0f}cm, 清空横向积分再进下一行", flush=True)
        self._ctl.seed_follow(heading_err, reset_integral=not keep)

    def _accept_pose_and_advance(self, rx, ry, yaw, why):
        """自愈关闭时接受当前位姿并继续状态机。"""
        print(f"[LOC_HEAL_OFF] {why} → 接受当前位姿继续作业", flush=True)
        log_warn(self, f"path_follower {why}, 作业中自愈已关闭, 继续作业")
        self._clear_anchor()
        self._set_ctrl_pose(rx, ry, yaw)
        self._finish_turn(rx, ry, yaw)

    def _row_entry_cross(self):
        """Return lateral error from the raw pose, not the filtered pose."""
        if (self.path_pts is None or len(self.path_pts) < 2
                or self.robot_x is None or self.robot_y is None):
            return None
        p0 = self.path_pts[0]
        p1 = self.path_pts[-1]
        _, _, cross = PathUtils.line_projection(
            p0, p1, self.robot_x, self.robot_y)
        return cross

    def _finish_turn(self, x, y, yaw):
        """TURN 对准且校正已生效后, 决定进 FOLLOW 还是 TURN_ADJUST"""
        if self.path_pts is None or len(self.path_pts) < 2:
            self.state = 'FOLLOW'; return
        p0 = self.path_pts[0]; p1 = self.path_pts[-1]
        seg_len, _s, cross = PathUtils.line_projection(p0, p1, x, y)
        err = PathUtils.norm_angle(self.target_yaw - yaw)

        # settle/校正后航向若仍漂出阈值, 回 TURN 重新对齐 (防起步就带 5° 弯)
        realign_cnt = self._realign_cnt
        # 上限 2 → 3, 并要求"比上一次有改善"才继续: 每次 realign 都要重走一遍 TURN,
        # 若误差原地不动, 再转只是重复同样的过冲; 此时直接放行, 让 FOLLOW 用
        # correct_max_angular 把残差收掉 (放行前的 FOLLOW 纠偏能力已从 0.03 提到 0.05)。
        prev_err = self._last_realign_err
        improved = prev_err is None or abs(err) < prev_err - math.radians(0.5)
        if abs(err) > self.realign_rad and realign_cnt < 3 and improved:
            self._realign_cnt = realign_cnt + 1
            self._last_realign_err = abs(err)
            self._turn_start_x = x   # 重置漂移锚点, 只测本次重新对齐的新漂移
            self._turn_start_y = y
            self._turn_start_yaw = yaw
            self._set_anchor(x, y)
            self._turn_armed = True  # 重新对齐时车已静止, 无需再等停稳
            self._turn_cmd_since = time.monotonic()
            self._turn_pose_hist.clear()
            self._realigning = True  # 重新对齐降速 50%
            self.state = 'TURN'
            print(f"[REALIGN] 航向仍差 {math.degrees(err):.1f}° → 重新对齐 ({self._realign_cnt}/3)", flush=True)
            return
        if abs(err) > self.realign_rad:
            print(f"[REALIGN] 放弃(第{realign_cnt}次, 改善={improved}) 航向差 "
                  f"{math.degrees(err):.1f}° → 交 FOLLOW 纠偏", flush=True)
        self._realign_cnt = 0
        self._last_realign_err = None

        if abs(cross) > self.row_entry_cross:
            # 短路径(<0.3m)不斜插, 直接 FOLLOW 防止走过
            if seg_len < 0.3:
                self.state = 'FOLLOW'; self._seed_follow_new_row(err)
                print(f"[TURN_END→FOLLOW] 短段 seg={seg_len:.2f}m cross={cross:+.4f}m", flush=True)
                return
            # 偏角控制在 ±0.1rad(≈±5.7°) 以内, 小角度防回正过冲
            adjust = np.clip(math.atan2(cross, 0.5), -0.1, 0.1)
            self._turn_adjust_target = PathUtils.norm_angle(self.target_yaw - adjust)
            self._turn_adjust_phase = 'rotating'
            self.state = 'TURN_ADJUST'
            print(f"[TURN_END→ADJUST] seg={seg_len:.2f}m cross={cross:+.4f}m adjust={math.degrees(adjust):.1f}°", flush=True)
            return
        self.state = 'FOLLOW'; self._seed_follow_new_row(err)
        print(f"[TURN_END→FOLLOW] seg={seg_len:.2f}m cross={cross:+.4f}m", flush=True)

    # ============================================================
    #  障碍物回调 + 安全检测
    # ============================================================
    def _obs_human_cb(self, msg):
        """接收行人位置; 坐标是车体系相对量。"""
        obs = [(h.pose.position.x, h.pose.position.y) for h in msg.humans]
        self.obstacles = obs
        self._last_obs_time = self.get_clock().now()

    # ──────────────────────────────────────────────────────────────
    #  停障决策链(每拍调用一次):
    #    _obs_human_cb(感知) → _update_obs_stale → _obstacle_hit_now
    #                      → _stop_hysteresis → _vfd_resume_hold(运动指令段)
    #  这些方法只读写节点状态, 便于单元测试。
    # ──────────────────────────────────────────────────────────────

    def _update_obs_stale(self):
        """更新障碍源断流状态, 超时按有障处理。"""
        obs_gap = 0.0
        if self._last_obs_time is not None:
            obs_gap = (self.get_clock().now() - self._last_obs_time).nanoseconds * 1e-9
        elif self._has_obstacle_src and self._obs_source_since is not None:
            obs_gap = (self.get_clock().now() - self._obs_source_since).nanoseconds * 1e-9
        self._obs_stale = (self._has_obstacle_src
                           and obs_gap > self.OBS_TIMEOUT_SEC)

        if not self._obs_stale:
            if self._obs_stale_warned:
                self._obs_stale_warned = False
                print(f"[OBS_STALE] /tracked_humans 已恢复(断流最长 {self._obs_stale_max_gap:.1f}s), "
                      "转正常恢复确认", flush=True)
            self._obs_stale_max_gap = 0.0
            return

        self._obs_stale_max_gap = max(self._obs_stale_max_gap, obs_gap)
        if self._obs_stale_warned:
            return
        if self._obs_stale_max_gap < self.OBS_TIMEOUT_SEC + self.OBS_STALE_LOG_SEC:
            return
        self._obs_stale_warned = True
        # 日志需与实际判障门控一致。
        if self.obstacle_mode == 'off':
            tail = "停障关(obstacle_mode=off), 不判障, 断流不影响行驶"
        elif self.state in ('FOLLOW', 'TURN_ADJUST'):
            tail = f"fail-safe 停车(感知恢复前不放行, obstacle_mode={self.obstacle_mode})"
        else:
            tail = f"状态({self.state})不判障, 断流不停车"
        print(f"[OBS_STALE] /tracked_humans 断流 {obs_gap:.1f}s > {self.OBS_TIMEOUT_SEC}s, "
              + tail, flush=True)

    def _obstacle_hit_now(self):
        """返回本拍是否判为有障。仅 FOLLOW/TURN_ADJUST 参与前方判障。"""
        if self.obstacle_mode == 'off':
            # 停障关(App 自动页「避障 → 停障关」, 见 _obstacle_mode_cb): 完全不判障。
            # 障碍源照收 —— obstacles 仍在更新, /obstacle_status 的 obstacle_distance
            # 继续供 App 显示, 只是不产生 obstacle_stop, 车照常走。
            return False
        if self.state in ('FOLLOW', 'TURN_ADJUST'):
            return True if self._obs_stale else self._check_obstacle()
        # 其余状态(TURN / TURN_SETTLE / TURN_WAIT / IDLE)不判障 —— 含断流
        # fail-safe 在内: 没在直线行进, 感知掉线也只是不判, 不该把 obstacle_detected 顶起来
        return False

    def _stop_hysteresis(self, obstacle_hit):
        """停障/恢复滞后状态机。"""
        if obstacle_hit:
            self._clear_frame_cnt = 0
            self._stop_frame_cnt += 1
            if self._stop_frame_cnt >= self.STOP_CONFIRM and not self.obstacle_stop:
                self.obstacle_stop = True
                self._stop_since = self.get_clock().now()   # 锁定期从停障建立这一拍起算
            return
        self._stop_frame_cnt = max(0, self._stop_frame_cnt - 1)
        if not self.obstacle_stop:
            return
        # 锁定时间从停障建立时开始计算。
        hold_sec = (self.get_clock().now() - self._stop_since).nanoseconds * 1e-9
        if hold_sec < self.RESUME_HOLD_SEC:
            self._clear_frame_cnt = 0
            return
        self._clear_frame_cnt += 1
        if self._clear_frame_cnt >= self.RESUME_CONFIRM:
            self.obstacle_stop = False
            self._clear_frame_cnt = 0
            self._stop_since = None
            # 停障恢复 → 启动"磨盘先转、车后走"的让位窗口(见 _vfd_resume_hold):
            # 这一拍起 /obstacle_status 的 detected 翻 false, region_server 正是按
            # 这条边沿重开磨盘 —— 车必须等磨盘起转到速再走。
            self._vfd_lead_until = (self.get_clock().now().nanoseconds * 1e-9
                                    + self.VFD_RESUME_LEAD_SEC)

    def _vfd_resume_hold(self):
        """停障恢复后等待磨盘到速; 返回 True 时车辆保持零速。"""
        if self._vfd_lead_until is None:
            return False
        if self.get_clock().now().nanoseconds * 1e-9 < self._vfd_lead_until:
            return True
        self._vfd_lead_until = None
        return False

    def _check_obstacle(self):
        """使用车体系梯形区域检测前方障碍; 临近段尾时缩短检测距离。"""
        if not self.obstacles: return False
        stop_front = self.obstacle_stop_dist   # 前方检测距离(m), 参数页「障碍物距离阈值」
        if (self._seg_remain is not None
                and stop_front > self.OBSTACLE_TURN_SHRINK   # 阈值本就不足 1m 时不缩, 免得缩成 0
                and self._seg_remain < stop_front):
            # 快到转弯: 判定区已越过转角, 收回 1m(见 docstring)
            stop_front -= self.OBSTACLE_TURN_SHRINK
        STOP_BACK = -0.3     # 后方忽略 (机器人车身+磨盘在后)
        for lx, ly in self.obstacles:
            if lx < STOP_BACK or lx > stop_front:
                continue
            # 梯形检测区: 侧向阈值随距离线性增加
            side_limit = 0.4 + 0.3 * lx  # lx=0→0.4m, stop_front=3.4→1.42m
            if abs(ly) < side_limit:
                return True
        return False

    def _obstacles_world(self):
        """把车体系障碍点换算到世界系 —— **只有绕障用得上**。

        停障判定(梯形区)用相对量即可, 不需要本函数; 绕障要把障碍投到世界系的
        路径直线上(line_projection(p0, p1, ox, oy)), 并和世界系控制位姿比距离, 才必须
        换系。缺位姿时返回空(绕障本就有"无位姿不绕"的前置判断)。
        """
        if self.robot_x is None:
            return []
        cos_a, sin_a = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
        return [(self.robot_x + ox * cos_a - oy * sin_a,
                 self.robot_y + ox * sin_a + oy * cos_a) for ox, oy in self.obstacles]

    # ============================================================
    #  绕障 (detour) — 跟踪线横向平移
    # ============================================================
    def _update_detour(self):
        """计算横向绕障目标; True 表示可以继续前进。"""
        if self.robot_x is None or not self.obstacles:
            return False
        if self.path_pts is None or len(self.path_pts) < 2:
            return False
        p0 = self.path_pts[0]; p1 = self.path_pts[-1]
        # 用控制位姿(而非原始位姿): 与 FOLLOW 的 cross_track 同源, 位置台阶
        # 若只在一处生效会让"绕行偏移"和"横向误差"对不上, 反而制造横移。
        seg_len, s, _ = PathUtils.line_projection(
            p0, p1, self._ctrl_x, self._ctrl_y)
        if seg_len < 1e-6:
            return False

        # 距段尾太近不绕: 横向偏移会让机器人在段尾横着冲出作业条带
        if seg_len - s < _AVOID_MIN_REMAIN:
            return False

        # 找最近的"前方、且属于本段"的障碍, 换算到路径坐标系 (沿程 obs_s / 横向 obs_cross)
        best = None      # (obs_s, obs_cross, ox, oy)
        for ox, oy in self._obstacles_world():
            _, obs_s, obs_cross = PathUtils.line_projection(p0, p1, ox, oy)
            if obs_s < s - 0.2 or obs_s > s + _AVOID_LOOKAHEAD:
                continue
            if abs(obs_cross) > _AVOID_MAX_CROSS:
                continue                # 离本段太远, 不属于本段的障碍
            if best is None or obs_s < best[0]:
                best = (obs_s, obs_cross, ox, oy)
        if best is None:
            return False

        # 安全兜底: 障碍已到车身跟前, 斜插来不及 → 退回停障
        # (距离由参数页「紧急停车距离」下发, 见 emergency_distance)
        if math.hypot(best[2] - self._ctrl_x, best[3] - self._ctrl_y) < self.obstacle_abort_dist:
            return False

        now = time.time()
        started = self._avoid_since is None
        if started:
            self._avoid_since = now
        elif now - self._avoid_since > _AVOID_TIMEOUT:
            print(f"[DETOUR] 绕障超时({_AVOID_TIMEOUT:.0f}s), 回退停障", flush=True)
            return False

        # 障碍在左(obs_cross>0) → 向右绕; 在右 → 向左绕。绕行线要离障碍中心
        # _avoid_clearance()(行人半径 + 本机半宽 + 余量), 故目标偏移 = 障碍横向位置
        # 再往外推一个安全距离(取反侧)
        obs_cross = best[1]
        side = -1.0 if obs_cross >= 0 else 1.0
        clearance = self._avoid_clearance()
        self._avoid_target = side * (abs(obs_cross) + clearance)
        if started:
            # 每次绕障只打一行: 现场核对"离人留了多远"靠这行
            # (车宽/工作宽由 0x1507 下发, 是可变的, 光看代码常量核不出来)
            print(f"[DETOUR] 开始绕障: 障碍横向{obs_cross:+.2f}m, 安全距离{clearance:.2f}m"
                  f"(车宽{self.ROBOT_WIDTH:.2f}/工作宽{self.WORKING_WIDTH:.2f}), "
                  f"目标偏移{self._avoid_target:+.2f}m", flush=True)
        self._approach_avoid(_AVOID_RATE)
        return True

    def _release_avoid(self):
        """障碍解除: 横移量缓慢回正 (速率低于建立速率, 避免左右来回摆)"""
        self._avoid_since = None
        if self._avoid_offset == 0.0:
            return
        self._avoid_target = 0.0
        self._approach_avoid(_AVOID_RETURN_RATE)

    def _approach_avoid(self, rate):
        """_avoid_offset 以 rate(m/s) 限速逼近 _avoid_target, 防横移量突变"""
        step = rate * self._dt
        diff = self._avoid_target - self._avoid_offset
        if abs(diff) <= step:
            self._avoid_offset = self._avoid_target
        else:
            self._avoid_offset += math.copysign(step, diff)

    # ============================================================
    #  避障模式 + 状态上报
    # ============================================================

    def _rw_cb(self, msg: Float32):
        """车宽 (0x1507) → 影响绕障安全距离, 见 _avoid_clearance"""
        self.ROBOT_WIDTH = max(0.02, msg.data)

    def _ww_cb(self, msg: Float32):
        """作业宽度 (0x1507) → 磨盘宽度也要算进绕障安全距离, 见 _avoid_clearance"""
        self.WORKING_WIDTH = max(0.02, msg.data)

    def _work_speed_cb(self, msg: Float32):
        """作业巡航速度 m/s (0x1507 / App 直行速度滑杆)。

        FOLLOW 的线速度由 LateralController 内部持有一份 vx(见 control_law),
        TURN_ADJUST 斜插与绕障则在状态机里直接读 self.vx ⟹ 两处都要改,
        否则只有一部分阶段按新速度跑。上限 0.5m/s 与 App 滑杆量程一致。
        """
        v = float(msg.data)
        if not (0.0 < v <= 0.5):
            print(f"[WORK_SPEED] 忽略非法速度: {msg.data!r}", flush=True)
            return
        self.vx = v
        self._ctl.vx = v
        print(f"[WORK_SPEED] 巡航速度 → {v:.3f} m/s", flush=True)

    def _work_turn_speed_cb(self, msg: Float32):
        """作业转向角速度 rad/s (0x1507 / App 旋转速度滑杆) → TURN 原地旋转"""
        w = float(msg.data)
        if not (0.0 < w <= 1.0):
            print(f"[WORK_TURN_SPEED] 忽略非法角速度: {msg.data!r}", flush=True)
            return
        self.rotate_angular = w
        print(f"[WORK_TURN_SPEED] 旋转角速度 → {w:.3f} rad/s", flush=True)

    def _avoid_clearance(self):
        """绕障线相对障碍中心的安全距离。"""
        return (_AVOID_HUMAN_RADIUS + _AVOID_MARGIN
                + max(self.ROBOT_WIDTH, self.WORKING_WIDTH) / 2.0)

    def _loc_healing_cb(self, msg: Bool):
        """定位自愈状态 (loc_server /loc_healing): True = 正在 kill+重启滤波器

        自愈窗口 20~40s, 期间定位停更/发散。这段时间**不判定位故障**:
        车已由 region_server 缓停, 自愈完成后它会重新发 cmd=start 续跑。
        """
        if bool(msg.data) != self._loc_healing:
            self._loc_healing = bool(msg.data)
            print(f"[LOC_HEAL] 定位自愈 {'开始' if self._loc_healing else '结束'}",
                  flush=True)

    def _obstacle_mode_cb(self, msg: String):
        """处理避障模式: stop=停障, detour=FOLLOW 段绕障, off=不判障。"""
        mode = str(msg.data).strip().lower()
        if mode not in ('stop', 'detour', 'off'):
            print(f"[OBS_MODE] 只支持 stop(停障)/detour(绕障)/off(停障关), 忽略: {msg.data!r}",
                  flush=True)
            return
        if mode != self.obstacle_mode:
            self.obstacle_mode = mode
            label = {'stop': '只停障', 'detour': '绕障', 'off': '停障关'}[mode]
            print(f"[OBS_MODE] 避障模式 → {label}", flush=True)
            if mode == 'off':
                # 关停障: 正在生效的停障立刻作废 —— 否则要等满 15s 锁定期 + 15 帧确认
                # 才复走, 用户点「停障关」后车还杵在原地十几秒, 像是没生效。
                # 让位窗口一并清掉: 停障已关, 不该再按"停障恢复"扣 4s。
                self.obstacle_stop = False
                self._stop_frame_cnt = 0
                self._clear_frame_cnt = 0
                self._stop_since = None
                self._vfd_lead_until = None
        # 回执当前状态, 让订阅方在 1s 心跳之外即时拿到确定值
        self._publish_obstacle_status()

    def _obstacle_min_dist(self):
        """最近障碍物到机器人的直线距离(m); 无障碍返回 0.0

        注意是直线距离, 不是沿行进方向的距离 —— 沿用既有 feedback 字段语义。
        障碍点是车体系坐标(见 _obs_human_cb), 直接取模长即可, 不需要位姿。
        """
        if not self.obstacles:
            return 0.0
        return round(min(math.hypot(ox, oy) for ox, oy in self.obstacles), 2)

    def _publish_obstacle_status(self):
        """上报避障状态 → /obstacle_status (nav/region_server 订阅后填进 feedback)"""
        payload = {
            "obstacle_detected": bool(self.obstacle_stop),
            "obstacle_distance": self._obstacle_min_dist(),
            "obstacle_mode": self.obstacle_mode,
            # 障碍源已安装时才具备绕障能力。
            "detour_supported": bool(self._has_obstacle_src),
            # 未安装、未收到首帧或已断流时均为 false。
            "obstacle_source_ok": bool(
                self._has_obstacle_src
                and self._last_obs_time is not None
                and not self._obs_stale),
        }
        self.obstacle_status_pub.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))

    # ---- 横偏发散告警 (见 _LAT_* 常量说明) ----

    def _lat_reset(self):
        """换段 / 停车 / 续跑时清空横偏统计

        不清的话上一段留下的 10s 窗口会带进新一行的计时, 刚进段就误报。
        """
        self._lat_hist.clear()
        self._lat_over_since = None
        if self._lat_warn:
            self._lat_warn = False
            self._publish_lateral(0.0, "ok")

    def _publish_lateral(self, cross, level):
        """上报横偏状态 → /path_follower/lateral (level: warn/pause/ok)

        主控镜像进 robot_state, App 只在 warn 边沿提示一次(作业还在继续, 不弹框)。
        """
        self._lat_pub_ts = self.get_clock().now().nanoseconds * 1e-9
        self.lateral_pub.publish(String(data=json.dumps(
            {"level": level, "cross": round(float(cross), 3),
             "warn": level == "warn"}, ensure_ascii=False)))

    def _update_lateral(self, cross):
        """横偏发散判定 → (前进限速比例, 是否已停车)

        只在 FOLLOW 的作业段调用(见 _control)。判据与阈值见文件头 _LAT_* 说明。
        """
        now = self.get_clock().now().nanoseconds * 1e-9
        v = abs(cross)
        self._lat_hist.append((now, v))
        while self._lat_hist and now - self._lat_hist[0][0] > _LAT_WARN_HOLD_SEC:
            self._lat_hist.popleft()

        # 停车线: 连续 5s 超 30cm。此处不判"是否在增大" —— 已经这么偏了, 再犹豫只会更远。
        if v > _LAT_PAUSE_M:
            if self._lat_over_since is None:
                self._lat_over_since = now
            elif now - self._lat_over_since >= _LAT_PAUSE_SEC:
                print(f"[LAT_DRIFT] 横偏 {v * 100:.1f}cm 持续 {_LAT_PAUSE_SEC:.0f}s 超 "
                      f"{_LAT_PAUSE_M * 100:.0f}cm, 判定位带着错位姿追线, 暂停", flush=True)
                self._lat_hist.clear()
                self._lat_over_since = None
                self._lat_warn = False
                self._publish_lateral(v, "pause")
                self._cmd_stop('lateral_drift')
                return 1.0, True
        else:
            self._lat_over_since = None

        # 已告警: 横偏回落到 13cm 以下才解除, 否则保持降速(1Hz 心跳给后连上的 App)
        if self._lat_warn:
            if v < _LAT_WARN_M - _LAT_HYST_M:
                self._lat_warn = False
                print(f"[LAT_DRIFT] 横偏回落 {v * 100:.1f}cm, 解除降速", flush=True)
                self._publish_lateral(v, "ok")
                return 1.0, False
            if now - self._lat_pub_ts >= 1.0:
                self._publish_lateral(v, "warn")
            return _LAT_SLOW_SCALE, False

        # 告警线: 10s 窗口内始终 >13cm(入口 15cm), 且首/尾 1/5 子窗均值至少涨 2cm
        if (len(self._lat_hist) >= 2
                and now - self._lat_hist[0][0] >= _LAT_WARN_HOLD_SEC):
            win = [c for _, c in self._lat_hist]
            n = max(1, len(win) // 5)
            rise = sum(win[-n:]) / n - sum(win[:n]) / n
            if (min(win) > _LAT_WARN_M - _LAT_HYST_M and v > _LAT_WARN_M
                    and rise >= _LAT_WARN_RISE_M):
                self._lat_warn = True
                print(f"[LAT_DRIFT] 横偏 {v * 100:.1f}cm 连续 {_LAT_WARN_HOLD_SEC:.0f}s 超 "
                      f"{_LAT_WARN_M * 100:.0f}cm 且仍在增大(窗口内 +{rise * 100:.1f}cm), "
                      f"降速 {int((1 - _LAT_SLOW_SCALE) * 100)}%", flush=True)
                self._publish_lateral(v, "warn")
                return _LAT_SLOW_SCALE, False
        return 1.0, False

    def _publish_exec_state(self):
        """上报作业态 → /path_follower/state (server 用它确认停止指令是否送达)

        running=master_running(是否处于作业态), state=状态机当前状态。
        边沿变化立即发, 状态不变时 1s 心跳(与 /obstacle_status 同款), 让迟到的
        订阅者能在 1s 内拿到确定值 —— server 的停止确认就靠这个心跳兜底。
        """
        running = bool(self.master_running)
        healing = self._row_end_heal_since is not None
        fault = self._fault_reason or ""
        key = (running, self.state, fault, healing)
        now = time.monotonic()
        if key == self._exec_state_key and now - self._exec_state_ts < 1.0:
            return
        self._exec_state_key = key
        self._exec_state_ts = now
        self.exec_state_pub.publish(String(data=json.dumps(
            {"running": running, "state": self.state,
             "fault": fault,
             # 行末自愈中(见 _begin_row_end_heal): region_server 据此关磨盘,
             # 车虽停但作业不收尾 —— 与 fault 语义不同, 不能混用
             "healing": healing,
             "ts": round(time.time(), 3)},
            ensure_ascii=False)))

    # ============================================================
    #  主控制循环 30Hz
    # ============================================================

    def _control(self):
        self.loop_cnt += 1
        # 剩余里程每拍重算, 其他状态保持 None。
        self._seg_remain = None
        # 先发布作业态, 避免后续提前返回时漏报状态变化。
        self._publish_exec_state()
        if self.robot_x is None:
            # 启动等待首帧位姿: 首次 INFO、超时 WARN、之后低频 INFO、恢复记录。
            now = time.monotonic()
            if self._odom_wait_since is None:
                self._odom_wait_since = now
                self._odom_wait_beat = now
                self.get_logger().info(
                    f"等待首帧 /odom_base (启动 {now - self._boot_mono:.1f}s; "
                    f"定位未出 map→base_link TF 属正常握手)")
            elif (not self._odom_wait_warned
                  and now - self._odom_wait_since >= _ODOM_START_GRACE_S):
                self._odom_wait_warned = True
                log_warn(
                    self,
                    f"启动 {now - self._boot_mono:.0f}s 仍未收到 /odom_base: "
                    f"map→base_link 无可用 TF (定位或 odom_offset 未就绪)")
            elif now - self._odom_wait_beat >= 60.0:
                self._odom_wait_beat = now
                self.get_logger().info(
                    f"仍在等待 /odom_base (已 {now - self._odom_wait_since:.0f}s)")
            self._odom_waiting = True
            # 无定位时持续发零速。
            self._publish_stop()
            return
        if self._odom_waiting:
            waited = time.monotonic() - self._odom_wait_since
            self._odom_waiting = False
            self._odom_wait_since = None
            if self._odom_wait_warned:
                # 已告警时也记录恢复。
                log_warn(self, f"/odom_base 已恢复, 位姿链路正常 (缺失 {waited:.1f}s)")
            else:
                self.get_logger().info(
                    f"/odom_base 已恢复, 位姿链路正常 (启动握手 {waited:.1f}s)")
            self._odom_wait_warned = False

        # 续作时短暂等待新路径, 超时后使用旧路径。
        if self._start_await_path_ts is not None:
            if time.monotonic() - self._start_await_path_ts < _START_PATH_WAIT_SEC:
                self._publish_stop()
                return
            self._start_await_path_ts = None
            if (self.master_running and self.state == 'IDLE'
                    and self.path_pts is not None and len(self.path_pts) >= 2):
                self._start_turn()

        # 控制使用可信位姿, 安全链和记录使用原始位姿。
        x, y, yaw = self._ctrl_x, self._ctrl_y, self._ctrl_yaw
        twist = Twist()

        # 转向期监测原始位姿的单帧最大位移。
        if self.state in ('TURN', 'TURN_SETTLE', 'TURN_WAIT'):
            if self._turn_prev_pose is not None:
                step = math.hypot(self.robot_x - self._turn_prev_pose[0],
                                  self.robot_y - self._turn_prev_pose[1])
                if step > self._turn_max_step:
                    self._turn_max_step = step
            self._turn_prev_pose = (self.robot_x, self.robot_y)
        else:
            self._turn_prev_pose = None
            self._turn_max_step = 0.0

        # FOLLOW 期间监控控制位姿与原始位姿的持续偏差。
        if self.state == 'FOLLOW' and self.master_running:
            dev = math.hypot(self.robot_x - self._ctrl_x, self.robot_y - self._ctrl_y)
            if dev > CTRL_DEV_MAX:
                if self._pose_dev_since is None:
                    self._pose_dev_since = time.monotonic()
                elif time.monotonic() - self._pose_dev_since > CTRL_DEV_HOLD:
                    # 持续偏差交给定位降级处理, 然后重新计时。
                    self._pose_dev_since = time.monotonic()
                    self._loc_degraded(dev, "直线段定位偏离")
            else:
                self._pose_dev_since = None
        else:
            self._pose_dev_since = None

        # 状态切换时重置角速度斜率限制。
        if self.state != self._last_state:
            self._ctl.reset_slew()
            self._last_state = self.state

        # ============================================================
        #  TURN: 原地转向对准路径方向 (只转, 不直行)
        if self.state == 'TURN':
            if not self.path_received: return
            # 等车停稳后锁定转向起点。
            if not self._turn_armed:
                self._publish_stop()     # 保持零速, 等滑行结束
                if self.robot_x is None:
                    return
                self._turn_arm_frames += 1
                self._turn_arm_hist.append((self.robot_x, self.robot_y))
                if len(self._turn_arm_hist) == self._turn_arm_hist.maxlen:
                    h = list(self._turn_arm_hist)
                    # 用中位数降低单帧定位尖峰的影响。
                    ax = _median5([p[0] for p in h[:5]])
                    ay = _median5([p[1] for p in h[:5]])
                    bx = _median5([p[0] for p in h[5:]])
                    by = _median5([p[1] for p in h[5:]])
                    d = math.hypot(bx - ax, by - ay)
                    self._turn_arm_cnt = self._turn_arm_cnt + 1 if d < 0.008 else 0
                    # 抖动较大时只允许重采一次, 避免永久等待。
                    if (self._turn_arm_cnt < 3 and self._turn_arm_frames >= 60
                            and not self._turn_arm_retried
                            and d >= ROW_END_ARM_JITTER_M):
                        self._turn_arm_retried = True
                        self._turn_arm_frames = 0
                        self._turn_arm_hist.clear()
                        print(f"[TURN_ARM] 停稳抖动 {d*1000:.1f}mm ≥ "
                              f"{ROW_END_ARM_JITTER_M*1000:.0f}mm, 定位仍在飘, "
                              f"重采一轮转向起点", flush=True)
                    elif self._turn_arm_cnt >= 3 or self._turn_arm_frames >= 60:
                        self._turn_start_x = bx
                        self._turn_start_y = by
                        self._turn_start_yaw = yaw
                        self._set_anchor(bx, by)   # 转向期水平分量钉在此处
                        self._turn_armed = True
                        self._turn_cmd_since = time.monotonic()
                        self._turn_pose_hist.clear()
                        print(f"[TURN_START] pos=({bx:.3f},{by:.3f}) yaw={math.degrees(yaw):.1f}° "
                              f"target_yaw={math.degrees(self.target_yaw):.1f}° "
                              f"(停稳 {d*1000:.1f}mm/0.17s, 等 {self._turn_arm_frames} 帧)", flush=True)
                if not self._turn_armed:
                    return
            err = PathUtils.norm_angle(self.target_yaw - yaw)
            if abs(err) < self.turn_exit_rad:
                # 转到位后立即发零速, 再等待定位稳定。
                self._publish_stop()
                self._drift_samples = []
                self._turn_settle = self.SETTLE_MAX_FRAMES   # 等 NDT 收敛稳定
                self._turn_settle_n = 0
                self._yaw_stable_cnt = 0
                self._settle_prev_yaw = yaw
                self.state = 'TURN_SETTLE'
                return
            else:
                # 转向发散保护。
                if self._guard_turn_divergence(yaw):
                    return
                # 重新对齐时降速。
                sp = self.rotate_angular * 0.5 if self._realigning else self.rotate_angular
                twist.angular.z = (sp if err > 0 else -sp)

        # ============================================================
        #  TURN_SETTLE: 转到位后等 lightning 稳定
        # ============================================================
        elif self.state == 'TURN_SETTLE':
            # 保持零速。
            self._publish_stop()
            # 每帧采样漂移 (odom 相对 TURN 起点的虚位移)
            if self._turn_start_x is not None and self.robot_x is not None:
                self._drift_samples.append((self.robot_x - self._turn_start_x,
                                            self.robot_y - self._turn_start_y))
            # yaw 连续稳定时提前结束等待。
            if (self._settle_prev_yaw is not None
                    and abs(PathUtils.norm_angle(yaw - self._settle_prev_yaw))
                    < math.radians(0.2)):
                self._yaw_stable_cnt += 1
            else:
                self._yaw_stable_cnt = 0
            self._settle_prev_yaw = yaw
            self._turn_settle_n += 1
            self._turn_settle -= 1
            if self._turn_settle <= 0 or (self._turn_settle_n >= self.SETTLE_MIN_FRAMES
                                          and self._yaw_stable_cnt >= self.SETTLE_STABLE_FRAMES):
                if self._turn_settle <= 0:
                    print(f"[TURN_SETTLE] 等满 {self._turn_settle_n} 帧 yaw 仍未稳定, 兜底采漂移", flush=True)
                # 取最后 15 帧平均, 滤波减少单帧抖动
                n = min(15, len(self._drift_samples))
                recent = self._drift_samples[-n:]
                dx = sum(s[0] for s in recent) / n
                dy = sum(s[1] for s in recent) / n
                self._drift_samples = []
                # 发布漂移补偿, 超限情况交给 TURN_WAIT 处理。
                self._publish_turn_drift(dx, dy)
                self._turn_wait = 30   # 校正生效等待加长, 解决"超时未生效"
                self._jump_wait = DRIFT_WAIT_MAX
                self.state = 'TURN_WAIT'
            return

        # ============================================================
        #  TURN_WAIT: 检测 odom 已回到起点 (校正生效) 后进下一状态
        # ============================================================
        elif self.state == 'TURN_WAIT':
            # 保持零速。
            self._publish_stop()
            # 使用原始位姿判断校正是否生效。
            rx, ry = self.robot_x, self.robot_y
            dist = math.hypot(rx - self._turn_start_x, ry - self._turn_start_y)
            # 大位移不补偿, 等待定位恢复。
            if dist > TURN_DRIFT_MAX and self._jump_wait > 0:
                limit = self._turn_drift_limit()
                if dist > limit:
                    self._jump_wait -= 1
                    if self._jump_wait % 30 == 0:
                        print(f"[LOC_JUMP] 转向后位移 {dist*100:.1f}cm 超上限 "
                              f"{limit*100:.0f}cm(单帧最大 {self._turn_max_step*100:.1f}cm), "
                              f"判为定位跳变, 等定位恢复"
                              f"(剩 {self._jump_wait} 帧)", flush=True)
                    return
            self._turn_wait -= 1
            if dist < 0.005 or self._turn_wait <= 0:   # <5mm 生效 或 超时兜底
                if self._turn_wait <= 0 and dist >= 0.005:
                    # 区分真实滑移和定位慢漂: 突跳或大幅偏差停车, 慢漂请求重定位。
                    if (dist > ROW_END_HEAL_MAX_M
                            or self._turn_max_step > ROW_END_STEP_SPLIT_M):
                        print(f"[ROW_END] 转向后位移 {dist*100:.1f}cm 超一致性上限 "
                              f"{self.row_end_dev_max*100:.0f}cm(单帧最大 "
                              f"{self._turn_max_step*100:.1f}cm), 位姿与行末基准不一致, "
                              f"暂停等重新定位", flush=True)
                        log_warn(self, f"path_follower 行末一致性校验失败({dist*100:.0f}cm), 已暂停")
                        self._cmd_stop('row_end_dev')
                        return
                    if dist > self.row_end_dev_max:
                        if not self.job_loc_heal:
                            self._accept_pose_and_advance(
                                rx, ry, yaw, f"行末偏差 {dist*100:.0f}cm")
                            return
                        self._begin_row_end_heal(dist)
                        return
                    if dist > self._turn_drift_limit():
                        if not self.job_loc_heal:
                            self._accept_pose_and_advance(
                                rx, ry, yaw, f"转向后定位未恢复({dist*100:.0f}cm)")
                            return
                        self._loc_degraded(dist, "转向后定位未恢复")
                        return
                    # 兜底: 把剩余漂移补进累计校正, 消除转弯后 3-5cm 残差。
                    # 超过上限会被 _publish_turn_drift 拦下(累计超限时它已自行停车)。
                    if not self._publish_turn_drift(rx - self._turn_start_x,
                                                    ry - self._turn_start_y):
                        if not self.job_loc_heal:
                            self._accept_pose_and_advance(
                                rx, ry, yaw, f"转向漂移未补偿({dist*100:.0f}cm)")
                            return
                        if self.master_running:
                            self._loc_degraded(dist, "转向漂移未补偿")
                        return
                    print(f"[CORR] 超时补校正 残余={dist*100:.2f}cm", flush=True)
                else:
                    print(f"[CORR] 矫正后=({rx:.4f},{ry:.4f}) 起点=({self._turn_start_x:.4f},{self._turn_start_y:.4f}) 残余={dist*100:.2f}cm", flush=True)
                # 走到这里说明原始位姿已回到 turn_start 附近(或补偿已下发),
                # 可以解除水平锚定、把控制位姿交还给定位。
                self._clear_anchor()
                # 用校正后的真实位置(turn_start)算 cross/进度, 避免漂移残差带入 FOLLOW。
                # 降级分支已在上面的 _loc_degraded 里停车返回, 走不到这里。
                self._finish_turn(self._turn_start_x, self._turn_start_y, yaw)
            return

        # ============================================================
        #  ROW_END_HEAL: 行末水平慢漂 → 按 turn_start 原地重定位, 收敛后继续作业
        # ============================================================
        elif self.state == 'ROW_END_HEAL':
            # 保持零速(w 也清掉): 等定位纠正期间车不能动, 否则锚点就不是真值了
            self._publish_stop()
            if self._anchor_x is None:
                self.state = 'IDLE'
                return
            # 必须先观察到重定位开始, 才能判定已经收敛。
            if self._loc_healing:
                self._heal_saw_healing = True
                return
            dev = math.hypot(self.robot_x - self._anchor_x,
                             self.robot_y - self._anchor_y)
            tol = (TURN_HEAL_TOL_M if self._heal_resume == 'turn'
                   else ROW_END_TOL_M)
            if dev <= tol and self._heal_saw_healing:
                print(f"[ROW_END_HEAL] 定位已回到锚点 {dev*100:.1f}cm 内, 自动继续作业",
                      flush=True)
                log_warn(self, f"path_follower 定位已自动纠正到锚点({dev*100:.0f}cm), 继续作业")
                self._row_end_heal_since = None
                # 行末慢漂自愈允许补少量残余校正; 转向重启和跳变自愈不重复补。
                if (dev > 0.02 and self._heal_resume == 'row_end'
                        and not self._publish_turn_drift(
                            self.robot_x - self._turn_start_x,
                            self.robot_y - self._turn_start_y)):
                    if self.master_running:
                        # _loc_degraded 在 /loc_healing 窗口内是 no-op, 这里补上
                        self._cmd_stop('loc_degraded')
                    return
                self._clear_anchor()
                if self._heal_resume == 'jump':
                    self._finish_jump_heal(dev, yaw)
                    return
                if self._heal_resume == 'turn':
                # 转向发散后重新锁定航向和起点。
                    self._ctrl_yaw_filt = None
                    self._ctrl_yaw_t_prev = None
                    self._ctrl_yaw_raw_prev = None
                    self._ctrl_last_raw = None
                    self._ctrl_reject_since = None
                    self._ctrl_reject_cnt = 0
                    self._realign_cnt = 0
                    self._last_realign_err = None
                    self._turn_armed = False
                    self._turn_arm_hist.clear()
                    self._turn_arm_cnt = 0
                    self._turn_arm_frames = 0
                    self._turn_arm_retried = False
                    self._turn_pose_hist.clear()
                    self._turn_cmd_since = None
                    self._turn_start_yaw = None
                    self.state = 'TURN'
                    print(f"[TURN_DIVERGE] 定位已纠正, 重新锁定转向起点并重来本次转向",
                          flush=True)
                    return
                self._finish_turn(self._turn_start_x, self._turn_start_y, yaw)
                return
            if (self._row_end_heal_since is not None
                    and time.monotonic() - self._row_end_heal_since
                    > ROW_END_HEAL_TIMEOUT_S):
                print(f"[ROW_END_HEAL] 等了 {ROW_END_HEAL_TIMEOUT_S:.0f}s 定位仍未回到锚点"
                      f"(当前 {dev*100:.0f}cm, 已见 healing={self._heal_saw_healing}), "
                      f"暂停等人工重新定位", flush=True)
                log_warn(self, f"path_follower 自愈失败({self._heal_fail_reason}, "
                               f"{dev*100:.0f}cm), 已暂停")
                self._row_end_heal_since = None
                self._cmd_stop(self._heal_fail_reason)
                return
            return

        #  TURN_ADJUST: 先转偏角 → 直行上线 (只转一次, 然后纯直行, 有安全距离+停障保护)
        elif self.state == 'TURN_ADJUST':
            phase = self._turn_adjust_phase

            if phase == 'rotating':
                # 原地转到斜插偏角。
                err = PathUtils.norm_angle(self._turn_adjust_target - yaw)
                if abs(err) < self.turn_adjust_exit:
                    # 先零速保持, 清掉残余角速度。
                    self._turn_adjust_phase = 'hold'
                    self._turn_adjust_hold = self.TURN_ADJUST_HOLD_FRAMES
                else:
                    twist.angular.z = (self.turn_adjust_angular if err > 0
                                       else -self.turn_adjust_angular)

            elif phase == 'hold':
                # 零速保持并复检航向, 超出阈值时重新转动。
                err = PathUtils.norm_angle(self._turn_adjust_target - yaw)
                if abs(err) >= self.turn_adjust_exit + math.radians(0.5):
                    self._turn_adjust_phase = 'rotating'
                else:
                    self._turn_adjust_hold -= 1
                    if self._turn_adjust_hold <= 0:
                        self._turn_adjust_phase = 'driving'
                        self._turn_adjust_start_x = x
                        self._turn_adjust_start_y = y

            elif phase == 'driving':
                # 保持已转偏角, 直行斜插回目标线。
                twist.linear.x = self.vx * self.turn_adjust_speed
                twist.angular.z = 0.0  # 坚决不转向, 杜绝来回搓

                # 已走距离
                traveled = math.hypot(x - self._turn_adjust_start_x,
                                     y - self._turn_adjust_start_y)

                transition_reason = None
                if self.path_pts is not None:
                    p0 = self.path_pts[0]; p1 = self.path_pts[-1]
                    seg_len, s, cross = PathUtils.line_projection(p0, p1, x, y)
                    # 剩余里程用于收紧段尾停障距离。
                    self._seg_remain = max(0.0, seg_len - s)

                    # 斜插距离不超过段长的 30% 和参数上限。
                    max_dist = min(self.turn_adjust_max_dist, max(0.15, seg_len * 0.3))

                    # 已上线或接近段尾时交给 FOLLOW。
                    if abs(cross) <= self.row_entry_accept:
                        self._turn_adjust_phase = 'line_rotating'
                        self._turn_adjust_target = self.target_yaw
                        print(f"[ROW_ENTRY] reached row: cross={cross:+.4f}m "
                              f"traveled={traveled:.3f}m", flush=True)

                    # 接近段尾 → 进 FOLLOW, 防止短路径走过
                    elif s >= seg_len - 0.05:
                        transition_reason = f"近段尾(s={s:.3f}/{seg_len:.3f}m)"
                else:
                    max_dist = self.turn_adjust_max_dist

                # 超过斜插距离上限时强制切换状态。
                if (self._turn_adjust_phase == 'driving'
                        and transition_reason is None and traveled > max_dist):
                    transition_reason = f"安全限制! 已走{traveled:.3f}m > {max_dist:.3f}m"

                if transition_reason is not None and self._turn_adjust_phase == 'driving':
                    # 斜插位移是真实运动, 不能当作漂移补偿。
                    self.state = 'FOLLOW'
                    self._seed_follow_new_row(
                        PathUtils.norm_angle(self.target_yaw - yaw))
                    print(f"[TURN_ADJUST] {transition_reason} → FOLLOW", flush=True)

            elif phase == 'line_rotating':
                # The diagonal approach fixes lateral error only.  Rotate back
                # to the row heading before FOLLOW starts, otherwise the entry
                # transient consumes the first 1~3 m of every row.
                err = PathUtils.norm_angle(self.target_yaw - yaw)
                if abs(err) < self.row_entry_heading:
                    cross = self._row_entry_cross()
                    if (cross is not None and abs(cross) > self.row_entry_accept
                            and self._row_entry_retries < 3):
                        self._row_entry_retries += 1
                        adjust = np.clip(math.atan2(cross, 0.5), -0.1, 0.1)
                        self._turn_adjust_target = PathUtils.norm_angle(
                            self.target_yaw - adjust)
                        self._turn_adjust_phase = 'rotating'
                        print(f"[ROW_ENTRY] rotation shifted cross={cross:+.4f}m, "
                              f"retry={self._row_entry_retries}/3", flush=True)
                    else:
                        self._turn_adjust_phase = 'line_hold'
                        self._turn_adjust_hold = self.TURN_ADJUST_HOLD_FRAMES
                        print(f"[ROW_ENTRY] heading aligned: "
                              f"err={math.degrees(err):+.2f}deg", flush=True)
                else:
                    twist.angular.z = (self.turn_adjust_angular if err > 0
                                       else -self.turn_adjust_angular)

            elif phase == 'line_hold':
                err = PathUtils.norm_angle(self.target_yaw - yaw)
                if abs(err) >= self.row_entry_heading + math.radians(0.5):
                    self._turn_adjust_phase = 'line_rotating'
                else:
                    self._turn_adjust_hold -= 1
                    if self._turn_adjust_hold <= 0:
                        cross = self._row_entry_cross()
                        if (cross is not None and abs(cross) > self.row_entry_cross
                                and self._row_entry_retries < 3):
                            self._row_entry_retries += 1
                            adjust = np.clip(math.atan2(cross, 0.5), -0.1, 0.1)
                            self._turn_adjust_target = PathUtils.norm_angle(
                                self.target_yaw - adjust)
                            self._turn_adjust_phase = 'rotating'
                            print(f"[ROW_ENTRY] final cross={cross:+.4f}m, "
                                  f"retry={self._row_entry_retries}/3", flush=True)
                        else:
                            cross_txt = (f"{cross:+.4f}" if cross is not None
                                         else "n/a")
                            self.state = 'FOLLOW'
                            self._seed_follow_new_row(err)
                            print(f"[ROW_ENTRY] entry closed: "
                                  f"heading={math.degrees(err):+.2f}deg "
                                  f"cross={cross_txt}", flush=True)


        # ============================================================
        #  FOLLOW: 路径跟踪 (需要 master_running)
        # ============================================================
        elif self.state == 'FOLLOW':
            if not self.master_running:
                if self.loop_cnt % 60 == 0: log_warn(self, "等待 CMD start...")
                return
            if self.path_pts is None or len(self.path_pts) < 2: return

            pts = self.path_pts
            # 投影路径, 得到段长、沿程位置和横向偏差。
            p0 = pts[0]; p1 = pts[-1]
            seg_len, s, cross_track = PathUtils.line_projection(p0, p1, x, y)
            line_dir = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            # 剩余里程用于段尾停障距离。
            self._seg_remain = max(0.0, seg_len - s)
            # 记录行末横向偏差, 用于下一行积分交接。
            self._row_end_cross = cross_track
            # 横偏发散检查。
            lat_scale, lat_stop = self._update_lateral(cross_track)
            if lat_stop:
                return

            # 按沿程投影判断到达; 段尾按"实际点"收口, 避免斜线末端横向偏差被带进下一段。
            dist_to_end = math.hypot(x - p1[0], y - p1[1])
            raw_dist_to_end = math.hypot(
                self.robot_x - p1[0], self.robot_y - p1[1])
            arrive = (dist_to_end <= self.end_point_tol
                      and raw_dist_to_end <= self.end_point_tol * 1.5)
            if arrive:
                self.end_cnt += 1
                if self.end_cnt >= self.end_needed:
                    print(
                        f"[SEG_DONE] trigger=point over={s-seg_len:+.4f} "
                        f"d2end={dist_to_end:.4f}/{raw_dist_to_end:.4f} "
                        f"cross={cross_track:+.4f}",
                        flush=True)
                    self._publish_stop()
                    self.done_pub.publish(String(data='done'))
                    self.path_received = False; self.state = 'IDLE'
                    self._lat_reset()
                    return
            else:
                self.end_cnt = max(0, self.end_cnt - 1)

            # 段尾线性降速, 降低制动滞后的纵向过冲。
            turn_decel_scale = PathUtils.segment_end_speed_scale(
                self._seg_remain, self.turn_decel_dist, self.turn_decel_min_scale)

            # 接近段尾时用点到点控制收口: 朝实际终点走, 避免沿程投影在斜线末端
            # 过早判定到达、把几厘米横偏留给转弯和下一行入口。
            if (raw_dist_to_end <= self.terminal_approach
                    and dist_to_end <= self.terminal_approach + 0.10
                    and abs(self._avoid_offset) < 1e-3):
                point_dir = math.atan2(
                    p1[1] - self.robot_y, p1[0] - self.robot_x)
                heading_err = PathUtils.norm_angle(
                    point_dir - self.crab_ff - yaw)
                v_scale = max(
                    0.12, min(1.0, raw_dist_to_end / self.terminal_approach))
                twist.linear.x = float(self.vx) * lat_scale * v_scale
                twist.angular.z = float(max(
                    -self.correct_max_angular,
                    min(self.correct_max_angular,
                        1.5 * self.kp_h * heading_err)))
            else:
                # 控制律输出线速度和角速度; 绕障偏移作为等效横向偏差输入。
                v, w_cmd, cross_bias, heading_err, integ = self._ctl.follow(
                    cross_track, line_dir, yaw, seg_len, s,
                    avoid_offset=self._avoid_offset)
                twist.linear.x = float(v) * lat_scale * turn_decel_scale
                twist.angular.z = float(w_cmd)

            # 调试日志默认关闭。
            if self.loop_cnt % 60 == 0 and self.get_parameter('debug_log').value:
                print(f"[DBG] cross={cross_track:+.4f}m cbias={math.degrees(cross_bias):+.2f}° "
                      f"herr={math.degrees(heading_err):+.2f}° integ={math.degrees(integ):+.2f}° "
                      f"w={w_cmd:+.4f}", flush=True)

            # 接近终点时限制日志频率。
            if dist_to_end < 0.3 and self.loop_cnt % 15 == 0:
                over = s - seg_len
                print(f"[ARRIVE] over={over:+.4f} raw_d2end={raw_dist_to_end:.4f} cross={cross_track:+.4f} "
                      f"arrive={arrive} ecnt={self.end_cnt}/{self.end_needed} "
                      f"vscale={turn_decel_scale:.2f}", flush=True)

        # ============================================================
        #  统一打印 + 发布
        # ============================================================
        # 先检测障碍源断流, 再执行停障/绕障状态机。
        self._update_obs_stale()

        self._stop_hysteresis(self._obstacle_hit_now())

        # stop 模式停车; detour 仅在 FOLLOW 且可绕行时继续。
        if self.obstacle_stop:
            if (self.obstacle_mode == 'detour' and self.state == 'FOLLOW'
                    and self._update_detour()):
                # 绕行时降低前进速度。
                twist.linear.x = float(self.vx * _AVOID_SPEED_SCALE)
            else:
                twist = Twist()      # 零速
        else:
            self._release_avoid()
            if self._vfd_resume_hold():
                twist = Twist()
        # 跳变冻结期间降速直行。
        if self._ctrl_jump_hold_since is not None and twist.linear.x > 0.0:
            twist.linear.x = min(twist.linear.x,
                                 float(self.vx) * CTRL_JUMP_SLOW_SCALE)
        self._publish_auto_cmd(twist)

        # 状态变化立即上报, 否则每秒心跳。
        if (self.obstacle_stop != self._last_obstacle_stop
                or self._obs_stale != self._last_obs_stale
                or self.loop_cnt % 30 == 0):
            self._last_obstacle_stop = self.obstacle_stop
            self._last_obs_stale = self._obs_stale
            self._publish_obstacle_status()


# 由节点统一定位并注入参数文件, 避免启动方式不同导致参数来源不一致。
_PARAMS_FILE = node_params_path('PATH_FOLLOWER_PARAMS_FILE', 'path_follower.yaml')


def _ros_args():
    """参数文件存在才注入; 缺失返回 None(退回下面 declare_parameter 的默认值)"""
    if not os.path.isfile(_PARAMS_FILE):
        return None
    return sys.argv[1:] + ['--ros-args', '--params-file', _PARAMS_FILE]


def main():
    rclpy.init(args=_ros_args())
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 收尾作业记录: 每条都已落盘, 这里补一个 end 标记, 免得节点重启/部署后
        # 留下一个看不出怎么结束的文件
        node._rec_close('shutdown')
    node.destroy_node()
    shutdown_rclpy()


if __name__ == '__main__':
    main()
