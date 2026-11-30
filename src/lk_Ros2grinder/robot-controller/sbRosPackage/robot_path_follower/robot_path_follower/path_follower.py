#!/usr/bin/env python3
"""路径跟随执行端 — 订阅 /global_path + /odom_base，发布 /cmd_vel_auto。

导航与区域作业**共用**的执行端（多点前瞻 + 拐弯检测 + GO_TURN/GO_DRIVE/TURN/FOLLOW 状态机）。

本文件 fork 自第三方包 boustrophedon_navigation 的 path_follower_pid
（车机 ~/hl_ws/src/boustrophedon_navigation/），现由本仓库接管维护。fork 原因：
  * 原包不在本仓库、也不在 deploy 部署链里，补丁只能"体外循环"，车机重装/重刷即丢
  * 无法 merge 上游升级，线上跑的代码与仓库脱节，排查时取证困难

相对上游原版的差异（3 组，共 17 处）：
  [P0-2] 上游收到 /full_path 就立刻 _start_go_to() → "框选完机器人自己开走"。
         改为框选只记 _pending_go_to，由 /master_panel/cmd="start"(开始作业) 才前往起点，
         到点后自动接力进 FOLLOW。
  [P2]   停障时只零速、不发布任何消息 → 上层(nav/region_server)无感，App 只看到机器人
         不动、feedback 的 obstacle_detected 恒 false。现发布 /obstacle_status。
         另：**2026-09-27 起原地转向(GO_TURN/TURN)也判障**——原先只在直行状态判，人站在
         侧面/斜后方原地转过去不会停；曾改判全向圆形区，半径复用绕障"离人安全距离"口径
         (≈1.54m)，命中即零速停转。但 **2026-10-16 起又摘掉**——现场绕行入口那记 45°
         原地转被路过的人按停 19.7s，该段据此走不完；现转向恢复为不判障，见
         _obstacle_hit_now，实现保留在 _check_obstacle_turn 备查。
         另：**2026-09-27 起停障后先锁 15s 不判无障，期满才允许复走**——8 帧确认停之后，
         锁定期从**停障建立那一刻**起算(RESUME_HOLD_SEC=15s)，期间一律不判无障；
         期满后再走原有的 15 帧恢复确认(≈0.5s)。防"判断太快"：人还站车前/点云断续时
         就复走，车在停-走-停之间反复。计时与障碍何时消失无关 ⟹ 人站车前 30s 才走，
         锁定期早过完，人一走 0.5s 即复走，不会"再等 15s"。
         另：**2026-09-27 修坐标系口径**——/tracked_humans 发的是车体系(livox_frame)
         相对坐标(上游 tracker 硬编码 frame_id 且全链无 TF)，原先按世界系拿它减
         robot_x/robot_y 比较，判定恒不命中 ⟹ 现场「人在 2m 内不停车」；现直接用相对量，
         见 _obs_human_cb / _check_obstacle / _obstacles_world。
         另：**2026-09-28 起"快到转弯"时前方判定距离收 1m**——默认 ≈3.4m(按机型
         3.38/3.36m)的梯形判定区在本段剩余里程不足该值时, 会越过转角、把"弯那边"
         (不在车行路线上)的东西也圈进来，车就停在离弯点一两米处走不完段(现场表现为
         "路径到转弯处走不了")；现剩余里程小于判定距离时把前方距离减 1m
         (OBSTACLE_TURN_SHRINK)，见 _check_obstacle 与 _seg_remain。
  [F]    订阅 /obstacle_mode（此前全仓无人订阅，是空开关）。detour 的实现保留在
         _update_detour（执行端无栅格地图、障碍源是行人点 → "跟踪线横向平移"绕障）。
         **2026-09-27 起曾锁定为"只停障"（拒收 detour），2026-10-16 起按现场要求重新
         放行 detour**：取值 stop=只停障(默认) / detour=绕障 / off=停障关，见
         _obstacle_mode_cb；detour 只在 FOLLOW 段生效，绕不动(距段尾太近/障碍过宽/
         绕行超时/障碍已贴车)退回零速。
         off 时主循环完全不判障 —— 障碍源照收(仍上报 obstacle_distance 供显示)，但不产生
         obstacle_stop，车照常走。App 自动页的「避障」行当前仍是「停障开 / 停障关」两值
         （App 侧未加回绕障选项，先在车机上用 ros2 topic pub 验证绕行效果）。
         另：**2026-09-28 起停障恢复要先让磨盘转 4s 车才走**（VFD_RESUME_LEAD_SEC）：磨盘由
         region_server 按同一条 detected=false 边沿重新开启，变频器起转到盘面到速要时间，
         这几秒里车若已经走，磨盘就是"压在地面上还没转"——原地零速让位，见主循环。
         另：**2026-09-28 起障碍源断流改 fail-safe**——/tracked_humans 超 2s 没消息
         (OBS_TIMEOUT_SEC)原先是清空 obstacles 自动放行, 等于把"追踪程序崩了"当成"前方
         没人": 崩的那一拍车前正有人, 车就直接碾过去。现改为按"有障"处理 —— 停障并
         不放行(停障关不受影响, 那是用户明确要求不判障), 同时 /obstacle_status 报
         obstacle_source_ok=false 让上层区分"真没障碍"与"感知失效"; 见主循环的断流
         检测与判障门控。感知若在启动时就不可用(human_tracker 导入失败)仍走原降级:
         报日志后不判障, 不受本改动影响。

上游升级做法：拉上游新版 → 按上面 3 组差异重新对齐（或反向合并到本文件）。

启动: ros2 run robot_path_follower path_follower   (start.sh 4e-7, 开机常驻)
"""
import json
import math
import os
import sys
import time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from std_msgs.msg import Bool, Empty, Float32, Int8, String

# warn 走 sb_ros_log 固定调用点: 本包部署时经 Cython 编译为 .so, 同一函数内先 info()
# 再 warn() 会被 rclpy 判为"调用点严重度变化"抛 ValueError 打断回调 (2026-09-11 实测)
from sb_ros_log.log import log_warn
from sbkit.ros.hardware import VelocityCommand
from sbkit.ros.motion_safety import (
    MotionLimits,
    MotionSafetySupervisor,
    apply_safety_command,
)

# 机器人端路径单一来源(机器人端各 ROS 包共用同一工作区, 见 deploy/ros2/remote_update_ros.py):
# 参数文件落点必须与写入侧 app/services/robot_param_apply.py 同口径, 见 node_params_path()。
from robot_actions.paths import node_params_path
from robot_actions.protocol import TOPIC_ODOM_CORR_RESET

from .control_law import LateralController, line_projection, norm_angle
from .job_recorder import JobRecorderMixin
from .path_utils import PathUtils


class _GuardedTwistPublisher:
    """Route every /cmd_vel_auto publish through PathFollower safety checks."""

    def __init__(self, node, publisher):
        self._node = node
        self._publisher = publisher

    def publish(self, twist):
        self._node._publish_auto_cmd(twist)


def _median5(vals):
    """5 个采样取中位数(转向起点锁定用)

    原来用 5 帧均值: 定位单帧 1~2cm 的尖峰会把均值整体拉偏(现场转向起点因此
    带进 2.3cm 误差), 而中位数对 <3 帧的尖峰不敏感。长度不足时退化为一般中位数。
    """
    v = sorted(vals)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def chassis_feedback_fault(moving, motion_since, feedback_ts, now):
    """非零运动指令持续一段时间仍没有轮速反馈时返回 True。

    底盘断链时位姿自然也不会变化。若不先判底盘反馈，转向保护会把它误报成
    ``loc_yaw_stuck`` 并重启定位，真实故障却仍留在 RS485/底盘中。反馈话题
    以 ``/wheel_vel`` 的到达时刻为准：话题完全断流时 feedback_ts 为 None。
    """
    if not moving or motion_since is None:
        return False
    if now - motion_since < CHASSIS_CMD_GRACE_S:
        return False
    return feedback_ts is None or now - feedback_ts > CHASSIS_FB_TIMEOUT_S


# ---- 漂移补偿安全上限 ----
# 2026-09-12 现场事故: 原地转向时定位偶发跳变(日志里一次 1.78m), 被 _publish_turn_drift
# 当成"里程计漂移"永久补偿给 odom_offset, 累计到 (+0.80,+2.10)=2.25m 后 /odom_base 与
# 真实定位(map_pose)差了约 2m —— 机器人照着偏移的坐标跑, 表现为"没去出发点 / 没按路径 /
# 开出作业区"。原地转向是纯旋转, 物理上不可能产生厘米级以上的位移, 因此:
TURN_DRIFT_MAX = 0.10   # 单帧跳变判据(m): 单帧位移超过即判为定位跳变, 一律不补偿
TURN_DRIFT_SLOW_MAX = 0.35  # 慢速原地转向的渐变漂移上限(m): 见下方 2026-10-18 说明
TURN_JUMP_STEP = 0.10   # 单帧位移超过此值记为"突跳"(真跳变), 否则算渐变漂移
DRIFT_TOTAL_MAX = 1.00  # 累计补偿上限(m): 越界说明 odom 与真实定位已脱钩, 停止补偿(不停车)
                        # 注意(2026-09-12): 累计量由 odom_offset 持有, 本节点只统计
                        # "本次进程内"的累计(发出去的也是增量), 用于该告警。
DRIFT_WAIT_MAX = 90     # 判为跳变后最多再等多少帧(30Hz → 3s)让定位恢复
# 2026-10-18 东端/西端转向实测: 原地转 170° 用了约 30s(5°/s), 轮式里程在慢转中
# 会**逐渐**漂 15~25cm(每帧 ≤2.3cm, 无单帧突跳)。原实现把 >10cm 一律当定位跳变,
# 于是转完必判 LOC_FAULT 退作业。真正的 2026-09-12 事故是**单帧** 1.78m 突跳。
# 因此改为: 单帧步长始终 ≤ TURN_JUMP_STEP 时按渐变漂移处理, 上限放宽到
# TURN_DRIFT_SLOW_MAX; 一旦出现单帧突跳, 上限立即回到 TURN_DRIFT_MAX。

# ---- 控制位姿可信门控(直线段) ----
# 2026-10-18 西段实测: 行距 1.44m, 结构稀疏处 NDT 整体吸到隔壁行(横偏最大
# 156.5cm ≈ 行距 + 12cm), 持续 2.5 分钟。原 POSE_GATE 冻结 2s 就"按真重定位
# 接受", 等于把错行位姿喂给控制。
# 2026-10-19 15:14 现场: 0.54m 台阶被采纳后, 控制器按错基准追线 56s, 车被真实
# 带偏 0.6m(第二行收不回来)。
# 2026-10-19 15:49 复盘: 原 50cm 硬上限 + "30~50cm 平滑 1s 后接受"仍漏掉了 48cm
# 那一档 —— 车每帧物理极限只有 1.5cm(5cm/s @ 30Hz), 48cm 已是 30 倍, 而"平滑"
# 区分不了"稳定地错"。故收敛成单档:
#   * 单帧 >CTRL_JUMP_HARD_MAX(20cm) 一律不采纳 → 冻结控制位姿、按 DR 降速直行。
#     2026-10-19 22:03 现场: 原判据拿"一直在前移的原始位姿"比"冻结不动的控制位姿",
#     偏差必然从 20cm 涨到 47cm, 恢复窗口永远等不到 —— 每次都在 3s 后误停。
#     现改为冻结参考随车体真实运动前移(只累积物理可达的帧间步长), 残差就是"跳变本身"。
#     残差稳定持续 CTRL_JUMP_STABLE_S → 判为一次性重定位, 接受新位姿继续作业;
#     残差乱变(反复跳)或幅值超 CTRL_JUMP_ACCEPT_MAX → CTRL_JUMP_RECOVER_S 后停车。
#     真实纠偏已由 lidar_loc 的限速吸收变成逐帧 ≤1cm 的斜坡, 不会以台阶形式到来。
#   * 1.5~20cm 的小跳变仍按 pose_hold_max_s 超时接受: 连续被拒 2s 说明它稳定存在,
#     判为真重定位; 20cm 的残差 FOLLOW 收得回来。
#   * FOLLOW/GO_DRIVE 期间控制位姿与原始位姿持续偏差 >CTRL_DEV_MAX 判定位异常并暂停。
CTRL_JUMP_HARD_MAX = 0.20  # 单帧跳变拒绝采纳上限(m)
# 2026-10-19 现场: "跳变"必须按物理可达速度判。原始位姿与冻结参考之间的"距离"会随
# 正常行驶增长(0.2m/s 下 1s 就 20cm), 连续三次把正常起步误判成 loc_fault 停车。
# 相邻两帧原始位姿折算速度 > 本值才可能是真台阶; 卡顿/丢帧时 dt 同步变大, 正常行驶
# 不会被误伤(冻结后随行驶增大的只是距离, 不是速度)。
CTRL_JUMP_SPEED_MAX = 0.50  # 单帧位移折算速度上限(m/s): 实车最高约 0.26m/s
CTRL_JUMP_RECOVER_S = 3.0  # 冻结后等待定位恢复/稳定的时长(s)
CTRL_JUMP_RECOVER_TOL = 0.06  # 残差回到该范围内判为瞬态恢复(m, 参考已随车体前移)
CTRL_JUMP_ACCEPT_MAX = 0.35   # 残差稳定可接受的上限(m): 超过它 FOLLOW 追不回来, 仍停车
CTRL_JUMP_STABLE_S = 1.0      # 残差稳定保持多久判为一次性重定位并接受(s)
CTRL_JUMP_STABLE_TOL = 0.05   # 残差相对跳变初始值允许的波动(m)
CTRL_JUMP_SLOW_SCALE = 0.5    # 冻结期间的前进限速比例(相对 vx)
CTRL_DEV_MAX = 0.60     # 直线段允许的"控制位姿 vs 原始位姿"偏差(m)
# 门控自身冻结时控制位姿最多滞后 vx*pose_hold_max_s ≈ 0.15*2 = 30cm, 原 30cm 判据
# 与门控互相打架; 提到 60cm, 仍能抓住跨行(144cm)和跑到别的区域(米级)。
# 2026-10-19: 超限后由"只告警继续走"改为"暂停等重新定位"(94cm 那次就是带错跑完的);
# 等待窗口放到 3.5s, 让 CTRL_JUMP_RECOVER_S(3s) 的瞬态恢复先有机会生效。
CTRL_DEV_HOLD = 3.5     # 上述偏差持续多久判定位异常并暂停(s)


def long_straight_observability_safe(
    state,
    running,
    seg_len,
    s,
    wheel_fresh,
    loc_healing,
    lateral_warn,
    ndt_low_confidence,
    min_length_m,
    checkpoint_margin_m,
    segment_dev_m,
    max_segment_dev_m,
    loc_status_following_dr=False,
):
    """Whether low observability may be admitted inside a long straight row.

    Low observability means either a low NDT score or Lightning explicitly
    following DR. This is not a global waiver: it is valid only in the middle
    of a long FOLLOW segment, with fresh chassis feedback and no lateral-drift
    condition. Occasional pose jumps are removed from the control pose and
    settled at the endpoint. The final checkpoint margin is excluded so
    localization must recover before turning.
    """
    try:
        seg_len = float(seg_len)
        s = float(s)
        min_length_m = max(0.0, float(min_length_m))
        checkpoint_margin_m = max(0.0, float(checkpoint_margin_m))
        segment_dev_m = max(0.0, float(segment_dev_m))
        max_segment_dev_m = max(0.0, float(max_segment_dev_m))
    except (TypeError, ValueError):
        return False
    if state != 'FOLLOW' or not running:
        return False
    if not all(math.isfinite(v) for v in (seg_len, s)):
        return False
    if seg_len < min_length_m:
        return False
    if seg_len - s <= checkpoint_margin_m:
        return False
    observability_degraded = (
        bool(ndt_low_confidence) or bool(loc_status_following_dr)
    )
    return bool(
        wheel_fresh and not loc_healing
        and not lateral_warn and observability_degraded
        and segment_dev_m <= max_segment_dev_m
    )


# 执行端"自停"原因代码: 随 /path_follower/state 上报, 由 region_server 转成
# /job_pause_reason 并在 App 弹框(原因 + 操作指引)。手动 stop 不在其中。
SELF_FAULT_REASONS = (
    'loc_fault', 'loc_degraded', 'row_end_dev', 'lateral_drift',
    'chassis_no_feedback', 'chassis_not_moving',
)

# ---- 底盘轮速反馈看门狗 ----
# grinder_remote 只有在 Modbus 往返成功后才发布 /wheel_vel。现场出现过
# “写请求正常、响应 0 字节、车轮真实不动”，执行端原来等 4s 后误报 loc_yaw_stuck。
# 先给底盘 2s 起步/反馈宽限，再以 1.5s 无新反馈判通信或驱动故障；正常反馈为 5Hz。
CHASSIS_CMD_GRACE_S = 2.0
CHASSIS_FB_TIMEOUT_S = 1.5
CHASSIS_NO_MOTION_SEC = 1.5
CHASSIS_MOTION_EPS_LINEAR = 0.005
CHASSIS_MOTION_EPS_ANGULAR = 0.003

# ---- 横偏发散告警 / 停车 (2026-10-20) ----
# 定位把车往邻行带时, 单帧门控抓不到(每帧只错 1~2cm), 但横偏会"持续且单调变大"。
# 2026-10-20 作业实测正常段横偏 max 10.2cm, 故取 1.5 倍作告警线、2 倍作停车线:
#   * 连续 10s |cross| >15cm 且窗口内仍在增大(≥2cm) → 降速 50% 并上报 App;
#   * 连续 5s |cross| >30cm → 暂停并转人工(照错位姿追线只会越走越偏)。
# 入口 15/30cm、维持 13cm(2cm 迟滞): 阈值附近的抖动不会反复清掉计时。
# 只判 FOLLOW 的作业段 —— GO_DRIVE/TURN_ADJUST 是"斜插上线"的过渡段, 横偏本来就大。
_LAT_WARN_M = 0.15
_LAT_WARN_HOLD_SEC = 10.0
_LAT_WARN_RISE_M = 0.02
_LAT_HYST_M = 0.02
_LAT_PAUSE_M = 0.30
_LAT_PAUSE_SEC = 5.0
_LAT_SLOW_SCALE = 0.5

# ---- 行末水平锚定 / 行末自愈 (2026-10-20) ----
# 现场: 行末原地转期间 NDT 水平解被 15cm 门限连拒(inliers 5~8)、PGO 连续
# "pose increment is too large, skip extrapolate"、ESKF 连续拒更新 —— 三层都在
# "不用这份解", 结果位姿卡在 LO 预测漂移上, 以每秒 1~2cm 的速度爬了 61.7cm
# (单帧最大仅 2.6cm, 所以 pose_step_max_m 的单帧门控天然拦不住)。
# 原地转是纯旋转, 水平位移物理上必须为 0 —— turn_start 就是真值, 比任何定位都可靠:
#   * 转向段把控制位姿的水平分量钉在 turn_start(见 _update_ctrl_pose 的锚定),
#     漂移再大也进不了控制律, 更不会成为下一行的基准;
#   * 转完若偏差仍在 30~80cm 且没有单帧突跳, 判为定位水平漂移 → 用 turn_start
#     请求重新定位(见 _begin_row_end_heal), 收敛后自动继续作业, 不弹框;
#   * >80cm 或出现单帧突跳(>5cm)说明车真的滑了/被撞了, turn_start 已不是真值,
#     直接停车转人工 —— 绝不拿旧锚点硬压。
ROW_END_HEAL_MAX_M = 0.80      # 行末自愈允许的最大水平偏差(m), 超过直接停车
ROW_END_STEP_SPLIT_M = 0.05    # 转向期单帧最大位移超过它 → 判真台阶/真滑移, 不自愈
ROW_END_TOL_M = 0.30           # 自愈成功的验收线(m): 定位回到锚点这么近即继续作业
ROW_END_HEAL_TIMEOUT_S = 70.0  # 行末自愈整体等待上限(s), 超时按原口径停车转人工
ROW_END_ARM_JITTER_M = 0.010   # 转向起点锁定时的停稳抖动上限(m), 超了重采一轮

# ---- 转向发散保护 (2026-10-20 现场) ----
# 现场: 原地转期间定位 yaw 卡在 92.8° 不动(20s 只变 0.25°), 而位姿 9s 内往北跑了
# 1.1m; NDT 每 14s 才出一个水平解且全被 15cm 门限拒(inliers 4~8), ESKF 又以
# dtrans 0.5~0.7 拒更新, 位姿只剩 LO 递推 → 控制器永远以为"没转到位"继续转,
# 实际早转过头; 同时滤波器 z 从 +11.7 掉到 -30.1、pitch -9.3°(6 自由度整体发散)。
# 原地转是纯旋转, 水平位移物理上必须为 0, 所以转向期用两条判据抓这种发散:
#   * 位姿水平速度 >0.10m/s 且持续 ≥0.8s(正常慢漂只有 1~2cm/s);
#   * 已持续发旋转指令 ≥4s 而 yaw 相对起点变化 <2°(反馈卡死, 转了多少不知道)。
# 命中即停转, 按 turn_start 锚点请求定位**强制重启+重定位**, 收敛后重来这次转向;
# 超时才停车转人工(见 _begin_turn_heal / ROW_END_HEAL)。
TURN_DIVERGE_SPEED = 0.10       # m/s 纯旋转期间允许的位姿水平速度上限
TURN_DIVERGE_WIN_S = 0.8        # 速度判据滑窗(s)
TURN_YAW_STUCK_S = 4.0          # 发旋转指令多久 yaw 仍不动判反馈卡死(s)
TURN_YAW_STUCK_RAD = math.radians(2.0)
TURN_HEAL_TOL_M = 0.20          # 转向发散自愈的验收线(m)

# ---- 控制用 yaw 低通(直线段) ----
# 2026-10-19 长条图/对称环境: 两侧特征相似时 NDT 的 yaw 解有 1~2° 不确定度。
# job_path 5Hz 原始数据实测: 位置是平滑的(单帧中位 2.99cm = 车速×dt, MAD 0.45cm),
# 但横向偏差与 yaw 的相关系数 -0.71~-0.89、每 20~30s 形成一次 ±5cm 蛇形 ——
# 是车身在摆, 不是位姿跳变。因此所有跳变门控都抓不到(每帧仅错 2~5cm),
# 唯一有效的是降低控制回路对 yaw 的带宽:
#   * FOLLOW/GO_DRIVE 期间对控制用 yaw 做一阶低通, 只影响控制回路,
#     robot_yaw 不动(漂移补偿/轨迹记录/安全链仍用完整信号);
#   * 转向段(TURN_*)直通 —— 0.6s 相位滞后会让转向转不到位;
#   * 单帧原始 yaw 变化 >10° 也直通 —— 真重定位/真转向时低通会把方向拖错。
# 置 0 可完全关闭(逐位回到历史行为)。
CTRL_YAW_FILTER_TAU = 0.6      # 控制用 yaw 低通时间常数(s), 仅直线段生效
CTRL_YAW_BYPASS_STEP = 0.175   # 单帧原始 yaw 变化超过此值(约 10°)视为真跳变, 旁路

# ---- 绕障 (detour) 参数 ----
# 执行端没有栅格地图, 做不了 A*; 障碍源是行人的 (x,y) 点, 因此采用"跟踪线横向平移":
# 把当前段直线向障碍反侧平移"安全距离", 机器人低速斜插沿平移后的线通过,
# 障碍脱离检测区后再缓慢回正。偏移通过 FOLLOW 的 cross_track 扣除 _avoid_offset 实现。
#
# 2026-09-13: 安全距离原来硬编码 0.35m, 现改为按车宽/工作宽现算(见 _avoid_clearance):
#   安全距离 = 行人半径 + max(车宽, 工作宽)/2 + 余量
# 本机半宽取"车宽与工作宽的大半":
# 车宽保证车体不蹭到人, 工作宽保证磨盘边缘也不压到人(磨盘比车体宽时按磨盘算)。
# 注: 规划侧 map_store.plan_mask 自 2026-09-19 起改为 max(车宽, 工作宽)*0.8(更保守),
# 与本处的半宽口径不再相同 —— 执行端绕行人时仍按半宽算, 未同步。
_AVOID_HUMAN_RADIUS = 0.25  # 行人半径(m): /tracked_humans 报的是人体中心
_AVOID_MARGIN = 0.04        # 余量(m): 覆盖检测延迟与人的晃动
# 两个宽度由 0x1507 下发到 /robot_width、/working_width。运行期实际值来自后端
# robot_state.robot_width / working_width（默认 2.5 / 2.0，App 车体宽度步进器也是
# max 3 / 默认 2.5）⟹ 半宽 1.25, **安全距离 ≈ 1.54m**。改动前的硬编码常量 0.35m 是
# 上一代 0.12/0.12 口径的产物, 已不适用（0.12/0.12 只会出现在从未下发过参数的裸节点上）。
# 绕障时放开的偏角/角速度上限在 control_law.AVOID_MAX_BIAS / AVOID_MAX_ANGULAR
# (它们只被控制律用, 与限幅一起放在那边)
_AVOID_SPEED_SCALE = 0.8    # 绕障时前进速度系数 (过障减速; 太低会拖长暴露时间)
# 绕障放弃距离与前方检测距离已提取为 ROS 参数, 由参数页「导航参数/停障设置」下发
# (obstacle_threshold / emergency_distance, 声明见 __init__, 默认 3.4 / 0.5)
_AVOID_LOOKAHEAD = 3.0      # 只考虑前方该距离内的障碍 (m)
_AVOID_MAX_CROSS = 1.2      # 横向偏离本段超过此值的障碍视为不属本段 (m)
_AVOID_RATE = 0.6           # 横向偏移建立速率 (m/s)
_AVOID_RETURN_RATE = 0.20   # 障碍解除后回正速率 (m/s), 低于建立速率防来回摆
_AVOID_TIMEOUT = 40.0       # 单次绕障最长尝试时间 (s), 超时回退停障
_AVOID_MIN_REMAIN = 0.8     # 距段尾小于此值不绕障 (m), 否则会横向冲出作业条带

# 续作起步等新段: 暂停前的最后一条 /global_path 可能已经被走完, 而 cmd=start 与
# segment_planner 重发的当前段是两个话题, 谁先到不保证。直接拿旧段 _start_turn() 会
# 先朝旧方向转(暂停在行末/段号已变时尤其明显)。这里等新段(正常 <100ms), 超时再退回
# 旧段, 保持"没新段也能动"的旧行为兜底。
_START_PATH_WAIT_SEC = 1.0

# 首帧 /odom_base 的启动宽限期(s): lightning 载图+收敛前不会有 map→base_link TF,
# odom_offset 也就发不出 /odom_base, 这段时间属正常握手, 不能按故障告警。
_ODOM_START_GRACE_S = 20.0


class PathFollower(JobRecorderMixin, Node):
    def __init__(self):
        super().__init__('path_follower')

        # ---- 参数 ----
        # 2026-09-13: 现场整定值直接落为默认值, 两条启动路(start.sh 4e-7 开机常驻 /
        #   deploy/ros2/remote_update_ros.py 部署后重启)都不再传 -p。此前这两个值只写在
        #   部署脚本的命令行里, 而 start.sh 不带参数 → 冷启动会静默退回 0.15/0.05,
        #   同一台车"部署启动"与"重启启动"跑在不同增益上。
        #   横向回路带宽 ω_n = sqrt(kp_h · kp_lateral/0.08 · vx); 当前 0.35/0.03 ⟹
        #     ω_n = 0.081 rad/s, 回路自身模态 T ≈ 78s。(早先注释里的 0.148 rad/s / 42s
        #     与"实测 40~50s 一致"对应历史整定 kp_l .15/.05, 已作废, 勿再引用。)
        #   2026-09-14 离线定论(_archive/_site_diag/_pf_sim.py 段 9/10): 现场摆动的谱峰
        #     在 7.3~15s, 比该模态快 5~11 倍 ⟹ 不是回路模态被激起, 而是位姿慢漂移原样
        #     穿透, 回路只决定穿透比例(~45%)。带宽调低能压摆幅但抬整行偏置, 是权衡不是治本;
        #     阻尼这条路已堵死: kd_heading 不构成阻尼通道(见 control_law._d_term 的更正)。
        #   改这两个值等于改整定, 需重新 colcon build + 部署(本包走 Cython 上线)。
        #   现场临时试参: ros2 param set /path_follower kp_heading 0.5 (重启即失效)。
        self.declare_parameter('kp_heading', 0.35)      # 航向P (现场整定)
        self.declare_parameter('kd_heading', 0.15)      # 航向D (非阻尼旋钮, 见 _d_term)
        # 2026-09-13 横向回路降增益: 0.05 → 0.015。
        #   目标见 kp_lateral 的注释(把回路带宽移出位姿漂移的频段)。积分只负责
        #   "crab 失配"这类恒定速率扰动, 它跨段继承(control_law 从不复位), 一个作业内
        #   crab 是同一常量 ⟹ 第 2 行起已被上一行学到的量补掉, 不需要快的 ki。
        self.declare_parameter('ki_heading', 0.015)     # 横向积分增益 (0.20→0.05→0.015)
        # 2026-09-12 实测: 直线行走时"实际运动方向 - 报出偏航"系统性偏 -1.98°(11 条跑段
        # 全部同号), 即机器人需要约 2° 的转向偏置才能贴线平行走。原上限 0.57° 补不掉它,
        # 横向偏差被冻结在 3.4~4cm 既消不掉也不变差。放到 1.72°(与 bias_max 小支路同量级)。
        self.declare_parameter('ki_limit', 0.030)       # 积分上限 rad (~1.72°)
        # 2026-09-13 降增益 0.10 → 0.03 (针对"直线行走左右摆"):
        #   机理: 回路把"量测 cross"伺服到 0, 而 cross_meas = cross_true + ε_pose ⟹
        #   cross_true → −ε_pose —— 定位自身 5~60s 那一档的慢漂移(现场 5s 低通后
        #   σ≈0.55~1.5cm)被 1:1 复制成**真实**横移, 这就是用户看到的左右摆。
        #   带宽 sqrt(kp_h·kp_l/0.08·vx): 0.10 → 0.148rad/s(周期 42s), 与漂移同频 ⟹
        #   降 kp_l 把回路推到漂移频段之外。
        #   离线 A/B(_archive/_site_diag/_pf_sim.py 段 9 "接力版": 多行共用一个控制器,
        #   与生产的"积分跨段继承"一致; 位姿慢漂移 σ=1.2cm/τ=25s 只进量测通道):
        #     kp_l .10/ki .05 → σ_摆 0.44cm, |w|均 0.0026, 行偏置 -0.14cm, 收敛 16s
        #     kp_l .03/ki .015→ σ_摆 0.32cm, |w|均 0.0010, 行偏置 -0.47cm, 收敛 41s
        #   即: 可见的摆动 -27%、角速度输出 -62%, 代价是整行偏置多 0.33cm、3cm 残差
        #   收敛 16→41s(现场一行 157s, 仍够用)。
        #   ⚠ 注意 _lateral_bias 只在小偏差支路用 kp_l; |cross|>5cm 的支路是
        #     atan2(cross, lookahead), **不含 kp_l** ⟹ 大偏差(绕障后回线)的纠偏力
        #     不受本次改动影响, 改的只是"贴线后的微调力度"。
        #   ⚠ 再往下压收益就很小了(0.015 → σ_摆 0.29, 但收敛 61s), 且**总真实误差**
        #     几乎不变(σ_true 0.90 → 0.80): 降增益主要是把误差从"快的摆"挪到"慢的偏"。
        #     要彻底消摆只能压位姿本身的慢漂移, 见 _update_ctrl_pose 的门控。
        self.declare_parameter('kp_lateral', 0.03)      # 横向P (0.10→0.03; cross 1cm 时 bias 0.21°)
        # 车体 crab 角(实际运动方向 - 报出偏航) 常量前馈。2026-09-12 用当天 8 次作业、
        # 64 条直线段(10:01~23:44)标定: 均值 -1.78°, 中位 -1.75°, σ 0.57°, 范围[-3.21,-0.38];
        # 沿 +x/-x/y 三种走向分别 -1.67°/-1.94°/-1.75° → 与行进方向无关, 是车体系常量。
        # 2026-09-30 复测已漂到 -2.54°(作业 job_20260930_221650 四条行走廊中位 -2.38~-2.79°), 缺口
        #   0.76° 只能靠慢积分兜: 实测 integ 16% 时间顶死上限、cross 中位 -1.31cm、行距误差 ±3cm。
        #   重标 -2.5° 后同区域复测(作业 job_20260930_231105): cross 中位 -1.31→+0.28cm,
        #   integ 顶死占比 16%→0%, 行距误差 ±3cm→±0.8cm。
        # 它让车"朝正前方也在斜着走"。不补时横向P有静差 cross_ss≈tan(crab)·0.08/kp_l≈2.8cm,
        # 且弓字形去/回两行偏同一侧 → 行距一宽一窄交替 ±5.6cm; 靠慢积分去补则会
        # "积到上限顶死 → 过线砍半清零 → 再积", 表现为直线段 20~40s 周期的左右摆。
        # 常量偏置就该用常量前馈补。换车/换轮/动过里程计标定后需重新标定本值。
        self.declare_parameter('crab_deg', -2.5)        # 常量前馈(度), 2026-09-30 重标
        # 直行偏航漂移前馈(°/m): 左右轮有效速度不匹配的补偿。
        #   crab_deg 补的是"车体斜走"这个**常量偏置**(车头指向与运动方向差一个固定角);
        #   本值补的是**恒定角速率**: 开环 ω≡0 直行时车身仍在以 c·vx 的速率自己转,
        #   于是"命令直行"走出来的是一条弧线。控制律里以 w_ff = -c·vx 注入
        #   (见 control_law._w_ff), 与 crab_ff 各管一半, 互不替代。
        #   来源: App「雷达纠偏标定」第二步(开环直行)自动辨识并下发, 见
        #   app/services/lidar_offset_calib.py 的 _solve_straight / _apply_straight。
        #   为什么必须单开这一项: 该项是**速率**扰动, 航向环只能靠慢积分去追, 而积分上限
        #   ki_limit 只有 1.72° —— 实测里"integ 顶死占比 16%"正是它被顶着跑的表现;
        #   常量扰动就该用常量前馈补, 不该让积分长期泡在饱和区。
        #   默认 0 = 不补偿, 与改动前逐位一致(现场没标定过就是旧行为)。
        #   换车/换轮/换底盘驱动参数后需重新标定本值(与 crab_deg 同批)。
        self.declare_parameter('curv_deg_per_m', 0.0)
        self.declare_parameter('deadband_deg', 0.1)     # 微死区0.1°，只挡传感器噪声
        # ── 2026-09-13: 横向软死区 + D 项低通 (FOLLOW 与 GO_DRIVE 共用同一带宽) ──
        # cross_deadband: 横向软死区带宽(m)。地坪研磨允许 1cm 横向残差, 而回路把
        #   量测位置抖动(σ≈6mm)当真实误差去伺服 ⟹ 直行时持续小幅转向/车头抖动。
        #   实现是 control_law 里的"减死区"(带内输出 0, 带外先减掉带宽), **不是**带内归零:
        #   1cm 硬死区时噪声在边界两侧来回过界形成继电器式翻转(逐帧 cbias 跳变、行尾
        #   静差 -0.35cm), 离线 A/B 已判负(设为 0 后稳态 σ/p-p 不变, |w|均 -22%)。
        #   软死区既给出容差又无边界跳变, 是两者的折中。
        #   1.5cm → 1.0cm (2026-09-14 现场实测): 1.5cm 时偏差被"养"到带边才刹住 ——
        #   同一作业内 |cross| σ 由 0.93cm(带宽 0)抬到 1.13~1.38cm、带内占比 90%→64%,
        #   稳态残差整体上移半个带宽, 表现为用户报的"直行还在左右小摆"。收到 1.0cm
        #   仍给容差, 又不再放养。现场可临时用 ros2 param set(改完须重启节点才生效,
        #   本节点没有 add_on_set_parameters_callback)。
        #   大偏差支路(|cross|>5cm, 绕障回线)不减死区; 绕障时(avoiding)整体不减死区 ——
        #   那道纠偏力是回线主力, 且绕障等不了容差, 见 control_law._lateral_bias。
        #   带内同时冻结横向积分累积、且不注入已积补偿 —— 否则那 ≤ki_limit(1.72°) 的
        #   常驻偏置会在"航向已对齐 + 偏差在容差内"时照旧输出角速度, 容差段不静默。
        #   GO_DRIVE(去起点短直行)本就没有横向纠偏通道, 该带宽在那里用于"带内完全
        #   不给转向"(w≡0, 绝对直行), 取代历史上的 2mm 常数, 见 control_law.go_drive。
        self.declare_parameter('cross_deadband', 0.010)
        # d_filter_tau: 航向误差微分(D 项)的一阶低通时间常数(s)。D 项用差商
        #   (herr - prev)/dt, dt=1/30 ⟹ 量测抖动被 ×30 放大后才乘 kd_h。
        #   离线实测同一场景 |w|均: 无噪声 0.0010 / 现状 0.0032, 而横向 σ 反而略降
        #   ⟹ 那 2.2 倍是纯噪声驱动的角速度输出, 白耗电机且不改善精度。
        #   0.25s 在回路带宽 sqrt(kp_h·kp_lat/0.08·vx)≈0.148rad/s 处只引入 ~2° 相位滞后,
        #   真实阻尼几乎不损失; 设为 0 = 退回历史行为(逐位一致)。
        self.declare_parameter('d_filter_tau', 0.25)
        # cross_filter_tau: 横向偏差进控制律前的一阶低通时间常数(s)。0 = 直通(旧行为)。
        #   2026-10-17 现场实测(实车 90s FOLLOW 录音 + 200Hz TF 原始流):
        #   /odom_base 单帧位移 median 2.2mm / p99 13.4mm, 而按 vx 折算真实位移仅 1.3mm
        #   ⟹ 定位噪声 σ 数 mm; 横向回路增益 ~1.25rad/m 把它放大成 0.311Hz、
        #   ±0.026rad/s 的转向指令, 就是现场看到的"2~3s 摆一次"。
        #   离线回放 A/B(同一段实车数据): τ=1.0s 使 w σ 13.0→9.3mrad/s、
        #   0.25~0.7Hz 幅值 -38%、|w|均值 -33%; 慢速真实回线(0.02~0.08Hz)衰减 <5%。
        #   代价: 横向滞后约 6~10cm(vx=0.066 时)。绕障时该滤波被旁路。
        self.declare_parameter('cross_filter_tau', 1.0)
        # ── 控制用位姿的单帧可达性门控 (2026-09-13) ──
        # pose_step_max_m: 控制用位姿单帧允许的最大位移(m)。
        #   2026-10-19 现场: 实车巡航已到 0.20~0.26m/s(原注释假设 0.075m/s),
        #   50Hz 下真实单帧 4~5mm, 15mm 只容忍约 58ms 回调抖动 —— 起步加速或一次
        #   短卡顿就会被误判成台阶。改 50mm(约 200ms 余量); 真台阶另由"原始位姿
        #   是否逐帧连续"甄别(见 _update_ctrl_pose), 不再单纯依赖本阈值。
        #   为什么必须挡: 台阶进控制回路会被当真实横向误差去纠, 而 5cm/s 下 4.6° 偏角
        #   只产生 0.4cm/s 横移, 消 10cm 要 25s; 台阶若"出去又回来", 车就把这段来回
        #   物理地走一遍 = 几十秒周期的左右摆(现场 cross 峰-峰 3.9~5.3cm 的主因)。
        # pose_hold_max_s: 连续不可信超过此秒数即接受新位姿(判为真重定位而非瞬态),
        #   避免永久冻结; 与 odom_offset 的 jump_hold_max 同语义。
        #   2026-10-17 现场调大 0.3 → 2.0: 17:48 作业定位退化时, loc pose 单帧跳到
        #   0.78m(ESKF 连续拒收匹配解), 0.3s 一到就放行一次台阶 —— 放行后控制回路
        #   照着台阶纠偏, 0.3s 后又来一次, 表现为 App 上那条来回锯齿。2.0s 把整段
        #   瞬态桥接住; 真退化持续更久时由 region_server 的置信度看门狗(5s)停车。
        #   注意: cmd=stop 会复位本门控(见 _cmd_cb), 暂停期间的重定位不会被困住。
        # 注意: **只作用于控制回路**。原始位姿 self.robot_x/y 保持不动, 漂移补偿
        #   (_publish_turn_drift)与轨迹记录仍吃原始值 —— 那是安全链, 需要台阶的完整
        #   可见性(2026-09-12 的 LOC_FAULT 正是靠它判出来的)。
        self.declare_parameter('pose_step_max_m', 0.05)
        self.declare_parameter('pose_hold_max_s', 2.0)
        # 行末一致性校验(2026-10-19): 原地转是纯旋转, 物理位移应≈0。转完后定位报的
        # 位移超此值, 说明位姿与行末基准已不一致, 直接暂停而不是带着错基准开下一行。
        # ⚠ 慢速原地转的轮式里程渐变漂移现场实测 15~25cm, 取 0.30 留 5cm 余量
        #   (原定 0.25 正好压在上沿, 正常转向就会被误判成基准不一致而停车)。
        self.declare_parameter('row_end_dev_max_m', 0.30)
        self.declare_parameter('rotate_angular', 0.08)  # 原地旋转角速度 rad/s (GO_TURN/TURN)
        # 纠偏能力必须能覆盖"转弯放行残差": 0.03rad/s(=1.7°/s) 修 2° 要 1.2s, 期间按
        # vx=0.05 前进已经跑偏 1cm; 2026-09-11 现场实测转弯后带 3.8~14° 残差正是这个量级。
        self.declare_parameter('correct_max_angular', 0.05) # 纠偏最大角速度
        self.declare_parameter('angular_slew', 0.10)       # 角速度变化率上限 rad/s² (防中途突然甩)
        self.declare_parameter('go_to_start_dist_m', 0.30)
        self.declare_parameter('realign_deg', 2.0)         # TURN后航向仍差超过此值则重新对齐
        # TURN 对准退出阈值。原硬编码 1.5°, 与 realign_deg=2.0° 只差 0.5°, 比停机后定位
        # 重收敛造成的偏航漂移(2026-09-12 实测 0.6~1.2°)还小 → 每次转向都被判 REALIGN
        # 多转一轮(20 个拐点白花约 1 分钟)。收到 0.8° 后余量 1.2°, 既不多转也不放残差。
        self.declare_parameter('turn_exit_deg', 0.8)       # TURN 对准退出阈值
        self.declare_parameter('vx', 0.05)                 # 巡航前进速度 m/s (FOLLOW/GO_DRIVE)
        # 自动速度出口的最终软件安全门。控制律自身已有 slew/纠偏限幅，这里再提供
        # 与 App / MQTT 无关的硬上限，防止参数误写、状态机异常或未来新增分支直接把
        # 越界速度发到 /cmd_vel_auto。加速度默认关闭以保持既有起步/转向特性；
        # 现场完成实测后可把 *_accel 设为正值逐级启用。
        self.declare_parameter('safety_max_linear', 0.30)
        self.declare_parameter('safety_max_angular', 0.30)
        self.declare_parameter('safety_max_linear_accel', 0.0)
        self.declare_parameter('safety_max_angular_accel', 0.0)
        # ── TURN_ADJUST (转弯后 cross 偏大时: 先原地转偏角 → 再斜插上线) 的整定值 ──
        # 原先三个值都硬编码在状态机里(±0.10 rad/s / vx*1.5 / 2.0°)。提取成参数是为了
        # 与全文件"整定值单一来源"一致: 现场试参走 ros2 param set, 不必改码重新部署。
        # 角速度刻意不用 rotate_angular(0.08): 本阶段只转 ±5.7° 的偏角, 要的是"一次转够",
        # 转慢了斜插起点就漂了。
        self.declare_parameter('turn_adjust_angular', 0.10)
        # 斜插速度 = vx * 该系数 (1.5 → 0.075m/s, 走完 max_dist(≤0.6m) 约 8s)。
        self.declare_parameter('turn_adjust_speed_scale', 1.5)
        # 转到位阈值(度)。比 turn_exit_deg(0.8°) 松: 本阶段紧接 FOLLOW 纠偏
        # (correct_max_angular 0.05rad/s → 2° 残差 0.7s 收掉); 阈值收得太紧会让 ±5.7°
        # 的小偏角在死区边缘来回微调。
        self.declare_parameter('turn_adjust_exit_deg', 2.0)
        self.declare_parameter('turn_adjust_max_dist_m', 1.2)
        # ── 停障设置（参数页「导航参数/停障设置」下发, 见 app/services/robot_param_apply.py
        #   的 NODE_GROUPS/GROUP_FIELDS）──
        # 参数名与参数页字段 key 逐字一致（字段 key 就是写进 params/path_follower.yaml 的键,
        # 改名 = 文件里的参数无人声明, rcl 直接报错）。这两个值原来是本文件的硬编码常量,
        # 提取出来是为了让现场能直接在 App 上调。
        # obstacle_threshold: 障碍物距离阈值(m) — 障碍的"前向距离"超过该值即视为不在
        #   本车行进方向上、不参与停障判定(原 _check_obstacle 内的 STOP_FRONT = 2.0)。
        #   默认由 2.0 抬到 3.4: 其中 0.4 抵消雷达安装偏置(lidar_x ≈ -0.36m, 阈值是
        #   **相对雷达**的前向距离, 加回偏置后大致对应车体前缘), 另 1.0 是 2026-09-28
        #   现场要求的停障提前量(等效车体前缘 3.0m); 与机型 profile defaults 一致。
        self.declare_parameter('obstacle_threshold', 3.4)
        # emergency_distance: 紧急停车距离(m) — 绕障(detour)时障碍已逼近车身到该距离以内,
        #   横向斜插来不及避让, 放弃绕行直接停(原模块常量 _AVOID_ABORT_DIST = 0.5)。
        self.declare_parameter('emergency_distance', 0.5)
        # debug_log: 是否打印 [DBG] 循迹周期行(cross/cbias/herr/integ/w)。默认关 ——
        #   正常作业时每 2s 一行, 一场几小时的作业会把 path_follower.log 刷到几十 MB,
        #   真正要看的 [SEG_DONE]/[TURN_*]/[OBS_STALE] 反而被淹掉。
        #   现场要看时: ros2 param set /path_follower debug_log true (即时生效, 不用重启)
        self.declare_parameter('debug_log', False)
        # job_loc_heal: 作业中定位自愈总开关。默认关 —— 自愈必须先把车停住
        #   (kill+重启滤波器/重新定位, 30~90s), 现场不接受作业为此中断; 关闭后
        #   定位类异常只告警、按当前位姿继续作业, 不请求重定位也不自停。
        #   改参需重启节点生效 (本节点无 add_on_set_parameters_callback)。
        self.declare_parameter('job_loc_heal', False)
        # 长直线低可观测模式：只在行中段允许低置信继续，行末进入转弯前
        # 留出校正窗口，转弯和短线仍使用正常/严格的定位门限。
        self.declare_parameter('long_straight_low_conf_enabled', True)
        self.declare_parameter('long_straight_min_length_m', 20.0)
        self.declare_parameter('long_straight_checkpoint_margin_m', 6.0)
        # raw score < 1.8 ≈ 70%，与作业中置信度看门狗同口径。
        self.declare_parameter('long_straight_low_conf_raw_threshold', 1.8)
        self.declare_parameter('long_straight_low_conf_exit_raw_threshold', 2.0)
        # 低置信中段用轮速角速度保持航向，LIO 航向只做慢校正。
        self.declare_parameter('long_straight_heading_align_tau_s', 4.0)
        self.declare_parameter('long_straight_transition_s', 1.0)
        self.declare_parameter('long_straight_max_segment_dev_m', 0.05)
        self.declare_parameter('long_straight_commit_cross_warn_m', 0.10)
        # 定位源时间可能早于消息到达时间。行走时用新鲜轮速做有界外推，
        # 让段末和横向几何使用估计的当前位姿，而不是几帧以前的定位结果。
        self.declare_parameter('pose_lag_comp_enabled', True)
        self.declare_parameter('pose_lag_comp_max_s', 0.60)
        self.declare_parameter('pose_lag_comp_max_m', 0.12)
        self.declare_parameter('pose_lag_warn_s', 0.20)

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
        self.pose_step_max = float(self.get_parameter('pose_step_max_m').value)
        self.pose_hold_max = float(self.get_parameter('pose_hold_max_s').value)
        self.row_end_dev_max = float(self.get_parameter('row_end_dev_max_m').value)
        self.job_loc_heal = bool(self.get_parameter('job_loc_heal').value)
        self.pose_lag_comp_enabled = bool(
            self.get_parameter('pose_lag_comp_enabled').value)
        self.pose_lag_comp_max_s = max(
            0.0, float(self.get_parameter('pose_lag_comp_max_s').value))
        self.pose_lag_comp_max_m = max(
            0.0, float(self.get_parameter('pose_lag_comp_max_m').value))
        self.pose_lag_warn_s = max(
            0.0, float(self.get_parameter('pose_lag_warn_s').value))
        self.rotate_angular = self.get_parameter('rotate_angular').value
        self.correct_max_angular = self.get_parameter('correct_max_angular').value
        self.angular_slew = self.get_parameter('angular_slew').value
        self.go_to_start_dist = self.get_parameter('go_to_start_dist_m').value
        self.realign_rad = math.radians(self.get_parameter('realign_deg').value)
        self.turn_exit_rad = math.radians(self.get_parameter('turn_exit_deg').value)
        self.turn_adjust_angular = float(self.get_parameter('turn_adjust_angular').value)
        self.turn_adjust_speed = float(self.get_parameter('turn_adjust_speed_scale').value)
        self.turn_adjust_exit = math.radians(float(self.get_parameter('turn_adjust_exit_deg').value))
        self.turn_adjust_max_dist = float(
            self.get_parameter('turn_adjust_max_dist_m').value)
        self.long_straight_low_conf_enabled = bool(
            self.get_parameter('long_straight_low_conf_enabled').value)
        self.long_straight_min_length = max(
            0.0, float(self.get_parameter('long_straight_min_length_m').value))
        self.long_straight_checkpoint_margin = max(
            0.0, float(
                self.get_parameter('long_straight_checkpoint_margin_m').value))
        self.long_straight_low_conf_raw_threshold = float(
            self.get_parameter('long_straight_low_conf_raw_threshold').value)
        self.long_straight_low_conf_exit_raw_threshold = max(
            self.long_straight_low_conf_raw_threshold,
            float(self.get_parameter(
                'long_straight_low_conf_exit_raw_threshold').value))
        self.long_straight_heading_align_tau = max(
            0.0, float(
                self.get_parameter('long_straight_heading_align_tau_s').value))
        self.long_straight_transition_s = max(
            0.0, float(self.get_parameter('long_straight_transition_s').value))
        self.long_straight_max_segment_dev = max(
            0.0, float(
                self.get_parameter('long_straight_max_segment_dev_m').value))
        self.long_straight_commit_cross_warn = max(
            0.0, float(
                self.get_parameter('long_straight_commit_cross_warn_m').value))
        self.obstacle_stop_dist = float(self.get_parameter('obstacle_threshold').value)
        self.obstacle_abort_dist = float(self.get_parameter('emergency_distance').value)
        # 快到转弯时前方判定距离的缩减量(m), 见 _check_obstacle。3.4 - 1.0 = 2.4m 正是把
        # 阈值加长到 3.4 之前现场一直用的值 —— 即"直行段看远一点、临近转角退回原口径"。
        self.OBSTACLE_TURN_SHRINK = 1.0
        # 巡航速度: 默认 0.05 m/s (磨地工艺速度), 提出为参数便于现场调; nav_server 的
        # 导航超时按 0.05 折算, 若在此改大/改小需同步其 _NAV_ASSUMED_VX。
        self.vx = float(self.get_parameter('vx').value)
        linear_accel = float(self.get_parameter('safety_max_linear_accel').value)
        angular_accel = float(self.get_parameter('safety_max_angular_accel').value)
        self._motion_safety = MotionSafetySupervisor(
            MotionLimits(
                max_linear=float(self.get_parameter('safety_max_linear').value),
                max_angular=float(self.get_parameter('safety_max_angular').value),
                max_linear_acceleration=linear_accel if linear_accel > 0.0 else None,
                max_angular_acceleration=angular_accel if angular_accel > 0.0 else None,
            )
        )
        self._safety_last_issues = ()
        # 控制律(FOLLOW / GO_DRIVE 的角速度生成)全部在 LateralController 里,
        # 与离线复现脚本 _pf_sim.py 共用同一份实现 —— 见 control_law.py 模块头。
        self._dt = 1.0 / 30.0
        self._ctl = LateralController(
            vx=self.vx, kp_h=self.kp_h, kd_h=self.kd_h, ki_h=self.ki_h,
            ki_limit=self.ki_limit, kp_l=self.kp_l, crab_ff=self.crab_ff,
            deadband=self.deadband, correct_max_angular=self.correct_max_angular,
            angular_slew=self.angular_slew, dt=self._dt,
            cross_deadband=self.cross_deadband, d_filter_tau=self.d_filter_tau,
            curv_ff=self.curv_ff, cross_filter_tau=self.cross_filter_tau)
        self._last_state = 'IDLE'    # 检测状态切换, 切换时重置斜率限制

        # ---- 状态 ----
        self.state = 'IDLE'          # IDLE | GO_TURN | TURN | TURN_WAIT | TURN_SETTLE | TURN_ADJUST | GO_DRIVE | FOLLOW
        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None
        # 控制用位姿(过单帧可达性门控, 见 pose_step_max_m): 与上面三个原始位姿分开,
        # 控制回路只读这一份; 原始位姿供漂移补偿/轨迹记录/安全链使用。
        self._ctrl_x = None
        self._ctrl_y = None
        self._ctrl_yaw = None
        # 控制用 yaw 低通状态(仅 FOLLOW/GO_DRIVE 推进, 见 CTRL_YAW_FILTER_TAU)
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
        # 本段剩余里程(m, 沿路径投影 seg_len-s): 三个前行态(FOLLOW/GO_DRIVE/TURN_ADJUST)
        # 每拍写入, _control 开头清 None。_check_obstacle 用它判断"是否快到转弯",
        # 到了就把前方判定距离收 1m(见该函数)。None = 当前不是前行态(或还没算出)。
        self._seg_remain = None
        self.path_received = False
        self.master_running = False
        self.target_yaw = 0.0
        self.end_cnt = 0
        self.end_needed = 3
        self.loop_cnt = 0
        self._boot_mono = time.monotonic()   # 进程启动时刻(等首帧时换算启动时长)
        self._turn_wait = 0           # 旋转结束等待校正生效的帧计数
        self._turn_start_x = None     # TURN/GO_DRIVE 起点(测旋转漂移), None=未起算
        self._turn_start_y = None
        # 2026-10-17: 转向起点必须在车真正停稳后再锁定。段末到达后底盘仍有刹车滑行
        # (实测 0.143m/s 时滑 13cm), 若在滑行中记录起点, 这段真实位移会被
        # TURN_SETTLE 当成"转向后漂移", 超 10cm 门限即误判定位跳变并停车。
        self._turn_armed = True       # True=起点已锁定(可直接转); False=等车停稳
        self._turn_arm_hist = deque(maxlen=10)
        self._turn_arm_cnt = 0        # 连续满足"停稳"的判定次数
        self._turn_arm_frames = 0
        self._turn_arm_retried = False  # 停稳抖动大时已重采过一轮转向起点(只重采一次)
        self._turn_arm_jitter = None    # 最近一次停稳判定的抖动(m), 只用于日志
        self._turn_prev_pose = None   # 上一帧原始位姿(转向期单帧步长)
        self._turn_max_step = 0.0     # 本轮转向内最大单帧位移(m)
        self._row_end_cross = None     # 本行最后一帧的横向偏差(行末判据用)
        self._turn_row_end_cross = None  # 转入下一行前锁存的上行末偏差
        self._ctrl_last_raw = None    # 上一帧原始位姿(判定位输出自身平滑度)
        self._ctrl_last_raw_yaw = None
        self._ctrl_last_stamp = None  # 上一帧原始位姿时间戳(折算物理速度, 见 _update_ctrl_pose)
        self._pose_dev_since = None   # 直线段控制位姿与原始位姿持续偏差的起始时刻
        self._long_straight_safe = False
        self._long_straight_seen = False
        self._long_straight_dir = (1.0, 0.0)
        self._long_straight_pending_m = 0.0
        self._low_obs_active = False
        self._low_obs_heading = None
        self._low_obs_cross_hold = None
        self._low_obs_transition_active = False
        self._low_obs_transition_elapsed = 0.0
        self._low_obs_transition_cross_from = 0.0
        self._low_obs_transition_yaw_from = 0.0
        self._seg_linear_dev_m = 0.0
        self._checkpoint_corr_along_m = 0.0
        self._checkpoint_corr_cross_m = 0.0
        self._checkpoint_corr_m = 0.0
        self._realign_cnt = 0         # 本段重新对齐次数
        self._last_realign_err = None # 上一次 realign 的航向差(判"是否有改善")
        self._realigning = False      # 重新对齐中(满速 50%)
        self._geom_warn_sig = None    # 已告警的段内拐点签名(同段不重复刷)
        self._odom_waiting = False    # 正在等里程计首帧
        # 等首帧的日志状态(见主循环): robot_x 一旦有值就不再回 None, 所以这个分支
        # 只覆盖"进程刚起 → 第一帧 /odom_base"的窗口, 按启动握手打点, 不按周期刷 WARN
        self._odom_wait_since = None  # 本次缺失起点(monotonic), None=尚未进入该分支
        self._odom_wait_beat = 0.0    # 下一次"仍在等待"INFO 心跳时刻
        self._odom_wait_warned = False  # 超过宽限期的那条 WARN 是否已打
        self._turn_adjust_phase = 'rotating'   # TURN_ADJUST 阶段: rotating/hold/driving
        self._turn_adjust_target = 0.0         # TURN_ADJUST 目标航向(进该状态前由 TURN 设定)
        self._turn_adjust_angle = 0.0          # 本次斜插相对目标线的实际偏角(rad)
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
        self._after_turn = 'finish'   # TURN_WAIT 结束后动作: 'finish'(TURN主流程) / 'go_drive'
        self._total_drift_x = 0.0     # 累计旋转漂移 (lightning base_link 残差累积)
        self._total_drift_y = 0.0
        self._jump_wait = DRIFT_WAIT_MAX  # 判为定位跳变后的剩余等待帧数(每次进 TURN_WAIT 重置)
        self._loc_degraded_cnt = 0    # 定位降级(已停车等重定位)次数
        self._div_off_noted = False   # 作业中自愈关闭时, 转向发散告警只打一次
        self._drift_samples = []       # settle 期间采样的漂移 (dx, dy)
        self.obstacles = []            # 障碍物列表 [(x, y), ...]
        self._last_obs_time = None     # 最后收到障碍物数据的时间
        # 障碍源断流阈值(s): 超过这么久没收到 /tracked_humans 即判"感知失效"。
        # 2026-09-28 由 fail-open 改 fail-safe —— 原逻辑超时清空 obstacles 自动放行,
        # 等于把"追踪程序崩了"当成"前方没人": 崩的那一拍车前正有人, 车就直接碾过去。
        # 现改为按"有障"处理(停障不放行 + /obstacle_status 报 obstacle_source_ok=false),
        # 由人确认后再处置; 见主循环的断流检测与判障门控。停障关('off')不受影响 ——
        # 那是用户明确要求不判障, 断流不该反而把车停住。
        self.OBS_TIMEOUT_SEC = 2.0
        # 断流"记日志"的持续性门槛(秒, 在 OBS_TIMEOUT_SEC 之上再持续这么久才记):
        #   判障仍按 2s 立即生效(安全口径不变), 只是日志不跟着抖 —— 2026-10-20 现场
        #   感知源常有"约 2s 才来一帧"的间歇, 按边沿打印等于每 2s 两行, 一场作业
        #   5 分钟刷了 1076 行, 把 [SEG_DONE]/[TURN_*] 全淹了。
        self.OBS_STALE_LOG_SEC = 10.0
        self._obs_stale = False        # 感知已断流(同一条真值进上报与判障门控)
        self._obs_stale_warned = False # 断流/恢复的日志各只打一次
        self._obs_stale_max_gap = 0.0  # 本次断流最长的无数据间隔(恢复时打出来)
        self.obstacle_stop = False     # 停障标志
        self._stop_frame_cnt = 0       # 连续检测到障碍物的帧数
        self._clear_frame_cnt = 0      # 连续无障碍的帧数
        self.STOP_CONFIRM = 8          # 连续 N 帧检测到才停车 (防误触)
        self.RESUME_CONFIRM = 15       # 连续 N 帧无障碍才恢复 (防闪烁, 0.5s@30Hz)
        # 2026-09-27: 停障后先锁 RESUME_HOLD_SEC 秒**不判无障**, 期满才进入上面的
        # RESUME_CONFIRM 确认。防"判断太快": 人还站车前/点云断续时车就在停-走-停之间
        # 反复。锁定期从**停障建立那一刻**起算(见主循环), 与障碍何时消失无关 ——
        # 人站车前 30s 才走, 锁定期早已过完, 人一走 0.5s(RESUME_CONFIRM) 就能复走。
        self.RESUME_HOLD_SEC = 15.0
        self._stop_since = None        # 停障建立时刻 (None = 未停障), 锁定期起点
        # 2026-09-28: 停障恢复时"磨盘先转、车后走"的让位秒数。磨盘开关由 region_server
        # 按同一条 /obstacle_status(detected=false) 边沿重新打开(见 region_server._obstacle_cb),
        # 变频器起转到盘面到速要时间 —— 这几秒里车若已经走, 磨盘就是"压在地面上还没转",
        # 划伤地面/卡盘。故恢复后原地零速等满这个时长再放行(见主循环的运动指令段)。
        self.VFD_RESUME_LEAD_SEC = 4.0
        self._vfd_lead_until = None    # 让位截止时刻(ROS 秒); None = 不在让位窗口
        # 停障开关(2026-09-28 起可变): 'stop' = 停障开(默认) / 'off' = 停障关。
        # 关掉后完全不判障(车照走), 由 App 自动页「避障 → 停障开/停障关」经后端
        # /obstacle-mode → region_server 0x1508 下发; 作业收尾会复位回 'stop'
        # (每次作业默认开, 见 region_server._reset_obstacle_mode)。见 _obstacle_mode_cb。
        self.obstacle_mode = 'stop'
        self._last_obstacle_stop = None  # 上次上报的停障状态 (边沿检测, None=还没报过)
        self._last_obs_stale = None      # 上次上报的感知断流状态 (同上, 断流翻转要立即报)
        # 车宽/工作宽 (0x1507 下发, region_server 一并推 /robot_width 与 /working_width):
        # 决定绕障时离人多远, 见 _avoid_clearance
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
        self.create_subscription(
            Float32, '/lightning/confidence', self._loc_confidence_cb, 10)
        self.create_subscription(
            Int8, '/lightning/loc_status', self._loc_status_cb, 10)
        self.create_subscription(String, '/master_panel/cmd', self._cmd_cb, 10)
        self.create_subscription(String, '/obstacle_mode', self._obstacle_mode_cb, 10)
        # 重新定位/切图会清零 odom_offset 的累计校正。执行端也持有同一份
        # 累计漂移，必须同步清零；否则定位已重建，这里仍永久判定超过 1m。
        self.create_subscription(
            Empty, TOPIC_ODOM_CORR_RESET, self._odom_corr_reset_cb, 10)
        # 定位自愈广播 (loc_server 正在 kill+重启滤波器, 见 _loc_degraded):
        # 自愈期车已由 region_server 缓停, 这里只需**不把它判成故障停车**,
        # 否则会给执行态打上 loc_degraded/loc_fault, 上层按暂停收尾。
        self._loc_healing = False
        self.create_subscription(Bool, '/loc_healing', self._loc_healing_cb, 10)
        # 车宽/工作宽 (0x1507): 只影响绕障安全距离, 拿不到就按下面的初值跑
        # (2.5/2.0 → 安全距离 1.54m, 与后端 robot_state 默认值一致), 不影响路径跟踪本身
        self.create_subscription(Float32, '/robot_width', self._rw_cb, 10)
        self.create_subscription(Float32, '/working_width', self._ww_cb, 10)
        # 作业速度 (0x1507): App 滑杆值 → 后端 → region_server 下发; 未下发时保持
        # 节点参数 vx / rotate_angular 的默认值, 行为与改动前一致。
        # 本节点无 add_on_set_parameters_callback, 运行中改参不生效, 故用话题实时应用。
        self.create_subscription(Float32, '/work_speed', self._work_speed_cb, 10)
        self.create_subscription(Float32, '/work_turn_speed', self._work_turn_speed_cb, 10)
        # 障碍源: 车机 ~/hl_ws 的 human_tracker_ros2 (/tracked_humans)。该包不在本
        # 仓库、也不在部署链里, 车机未 source hl_ws 或未编译时 import 会失败。
        # 必须兜住: 拿不到障碍源只是"不能停障", 降级继续跑路径; 裸 import 一旦抛异常
        # 整个节点起不来 → 导航/区域作业全线失效。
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
        self._cmd_pub_raw = self.create_publisher(Twist, '/cmd_vel_auto', 10)
        self.cmd_pub = _GuardedTwistPublisher(self, self._cmd_pub_raw)
        self.motion_safety_pub = self.create_publisher(String, '/motion_safety/state', 10)
        self.create_subscription(
            String, '/motion_safety/command', self._motion_safety_cmd_cb, 10
        )
        self.done_pub = self.create_publisher(String, '/segment_done', 10)
        self.corr_pub = self.create_publisher(Point, '/odom_offset/correction', 10)
        # 避障状态上报: 停障时本节点只是零速, 不发给任何人的话上层(nav/region_server)
        # 完全无感 —— App 只看到一个不动的机器人, feedback 里 obstacle_detected 恒 false
        self.obstacle_status_pub = self.create_publisher(String, '/obstacle_status', 10)
        # 作业态上报: /master_panel/cmd 是单向话题, 停止指令丢包时上层完全无感
        # (2026-09-12: 连点 8 次"结束作业"一条都没到本节点, 机器人仍在按 0.05m/s 跑,
        #  而 App 显示已停止) —— server 靠它确认"停到没有"
        self.exec_state_pub = self.create_publisher(String, '/path_follower/state', 10)
        # 横偏发散上报: 本节点只降速/自停, 不弹框; 主控镜像进 robot_state 再由 WS 给 App
        # (级别 warn=已降速 / pause=已暂停 / ok=解除, 见 _update_lateral)
        self.lateral_pub = self.create_publisher(String, '/path_follower/lateral', 10)
        # 行末自愈请求: 带上"转向起点"这个物理真值, 让 loc_server 在原地重新初始化
        # (见 _begin_row_end_heal / TOPIC_PF_LOC_REINIT)
        self.loc_reinit_pub = self.create_publisher(String, '/path_follower/loc_reinit', 10)
        # 行末水平锚定(2026-10-20): 非 None 时控制位姿水平分量钉在此处, 定位报的水平
        # 漂移一律不进控制律。只在转向段与行末自愈期置位, 见 _update_ctrl_pose。
        self._anchor_x = None
        self._anchor_y = None
        self._row_end_heal_since = None   # 行末/转向发散自愈起点(monotonic), None=未在自愈
        # 自愈成功后回到哪: 'row_end'=按 after_turn 续下一行 / 'turn'=重来这次转向 /
        # 'jump'=恢复跳变前的作业状态 (见 _begin_row_end_heal / _begin_turn_heal /
        # _begin_jump_fault_heal, 三者共用 ROW_END_HEAL 状态)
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
        self._exec_state_running = None        # 上次上报的 running (边沿比较用)
        self._exec_state_key = None
        self._exec_state_ts = 0.0              # 上次上报时刻 (心跳限频用)
        # 自停原因 (SELF_FAULT_REASONS 之一): 随执行态上报, 上层据此弹框说明原因;
        # start(续作)时清零, 手动 stop 也清零
        self._fault_reason = None
        self._go_start_done = False            # GO_START 只跑一次
        self._full_path_start = None           # 整个弓字形的起点
        self._pending_go_to = None             # 待前往的起点: 收到 /full_path 时只记下来,
                                               # 等 /master_panel/cmd="start"(开始作业) 才动
        self.go_start_path = None             # 机器人→起点的直路径
        self.go_start_target_pos = None       # 该直路径的终点(由 _start_go_to 一并设置)
        # 暂停时手上这条 /global_path 可能已经走到终点/属于上一段; 续作的 cmd=start
        # 若先于新段到达, 要等一手再 _start_turn()(见 _START_PATH_WAIT_SEC)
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
        self._wheel_linear = 0.0   # 最近一次实测线速度
        self._wheel_angular = 0.0  # 最近一次实测角速度
        self._pose_age_s = 0.0
        self._pose_comp_m = 0.0
        self._pose_lag_log_t = 0.0
        self._loc_confidence_raw = 0.0
        self._loc_confidence_ts = None
        self._loc_status = None
        self._loc_status_ts = None
        self._motion_cmd_since = None  # 连续发非零速度指令的起点
        self._chassis_no_motion_since = None  # 反馈正常但实测持续零速的起点

        # ---- 控制循环 30Hz ----
        self.create_timer(1.0 / 30.0, self._control)

        # self.get_logger().info("PathFollower 就绪 | 话题: /global_path /odom → /cmd_vel_auto")

    # ============================================================
    #  回调
    # ============================================================

    def _cmd_cb(self, msg: String):
        if msg.data == 'start':
            self.master_running = True
            # 续作/重新开始: 清掉上一次自停原因, 避免旧原因随执行态心跳一直上报
            self._fault_reason = None
            # 上一次 start 可能还挂着"等新段"窗口(比如连续两次 start), 以本次为准
            self._start_await_path_ts = None
            # 控制位姿门控复位(与 cmd=stop 同因): 开工/续跑的这一帧必须无条件接受当前
            # 定位, 否则会拿上一次的参考点继续判"不可信"。补 start 这一侧是因为
            # LOC_FAULT 停车后若只发 start 不发 stop(并非所有流程都先 stop), 门控会
            # 一直冻结在故障前的旧坐标上, 带着错误基准起跑(2026-09-12 开出作业区同型)。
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
            # 开始/继续作业: 有作业现场(即 /full_path 建过记录文件)才写记录。
            # 不能凭 cmd=start 就建文件 —— 点选导航也走同一个话题, 那样每次导航都会留一个空作业文件。
            # 暂停后继续走的也是这里: 文件已存在, _rec_open 只做重开(append), 记录接着写。
            if self._rec_path is not None:
                self._rec_open('cmd=start')
                self._rec_write({'t': 'start', 'ts': round(time.time(), 3),
                                 'state': self.state, 'resume': self._rec_pts > 0})
            # self.get_logger().info("[CMD] 启动")
            # 有待前往的起点(框选后只记不动): 先去起点, 到点后由 GO_DRIVE 到点分支
            # 自动接力 _start_turn() 进 FOLLOW。这样"开始作业"才让机器人动。
            if self._pending_go_to is not None:
                self._start_go_to(self._pending_go_to)
            # 如果在 IDLE 且有路径，自动开始
            elif self.state == 'IDLE' and self.path_pts is not None and len(self.path_pts) >= 2:
                if self._path_stale_after_stop:
                    # 暂停前的旧段可能已经走完/属于上一段, 而 segment_planner 重发的
                    # 当前段还没到: 等一手(_START_PATH_WAIT_SEC), 别拿旧段先转错方向
                    self._start_await_path_ts = time.monotonic()
                else:
                    self._start_turn()
        elif msg.data == 'stop':
            self._cmd_stop()

    def _odom_corr_reset_cb(self, _msg: Empty):
        """定位坐标基准重建后，同步清空本节点的漂移累加器。"""
        old = math.hypot(self._total_drift_x, self._total_drift_y)
        self._total_drift_x = 0.0
        self._total_drift_y = 0.0
        print(f"[DRIFT_RESET] odom 校正已重建, 清零执行端累计漂移 {old*100:.1f}cm",
              flush=True)

    def _cmd_stop(self, reason: str = 'cmd=stop'):
        """暂停/停止: 关运行标志、复位控制位姿门控、发零速。

        也供 _update_ctrl_pose 在远跳变 3s 仍未恢复时调用(提示重新定位)。
        """
        self.master_running = False
        self.state = 'IDLE'
        # 自停原因随执行态上报(start 时清零): 上层据此在 App 弹「原因+操作」对话框;
        # 手动 stop 不带原因, 保持为空
        self._fault_reason = reason if reason in SELF_FAULT_REASONS else None
        # 控制位姿门控复位: 暂停/停止期间可能发生人工重定位(2026-10-17 17:52~17:55
        # 现场就连做了 5 次), 续跑时下一帧必须无条件接受。否则会拿停止前的参考点
        # 继续按 pose_step_max_m 判"不可信", 白冻结 pose_hold_max_s(现 2.0s)。
        self._ctrl_x = self._ctrl_y = self._ctrl_yaw = None
        self._ctrl_yaw_filt = None
        self._ctrl_yaw_t_prev = None
        self._ctrl_yaw_raw_prev = None
        self._ctrl_reject_since = None
        self._ctrl_reject_cnt = 0
        self._ctrl_last_raw = None
        self._ctrl_last_stamp = None
        self._clear_ctrl_jump_hold()
        self._clear_anchor()
        self._row_end_heal_since = None
        self._heal_saw_healing = False
        self._heal_resume = 'row_end'
        self._heal_resume_state = None
        self._turn_pose_hist.clear()
        self._turn_cmd_since = None
        self._turn_start_yaw = None
        self._pose_dev_since = None
        self._row_end_cross = None
        self._turn_row_end_cross = None
        self._motion_cmd_since = None
        self._chassis_no_motion_since = None
        self._lat_reset()
        # 丢弃待前往的起点: 否则后续 start 会拿上一次框选留下的旧起点
        # (导航流程 nav_server 会先发 stop 再发自己的 start, 必须清掉)
        self._pending_go_to = None
        # 手上这条路径随暂停成为"旧段": 续作 start 先到时要等新段再起步(见 _cmd_cb)
        self._path_stale_after_stop = self.path_pts is not None and len(self.path_pts) >= 2
        self._start_await_path_ts = None
        self.cmd_pub.publish(Twist())
        # 暂停(可续): 只关句柄, 文件名保留 —— 再点开始时接着写同一个文件
        self._rec_close(reason)

    def _odom_cb(self, msg: Odometry):
        rx = msg.pose.pose.position.x
        ry = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        ryaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        pose_age = max(0.0, now_s - stamp) if stamp > 0.0 else 0.0
        self._pose_age_s = pose_age
        self._pose_comp_m = 0.0

        # /odom_base 保留上游 TF 的真实时间戳；它可能重复并且比当前时刻旧。
        # 行走中用底盘轮速补足这段时差，避免把旧位姿当作当前段末/转弯起点。
        wheel_fresh = (self._wheel_fb_ts is not None
                       and time.monotonic() - self._wheel_fb_ts <= 1.0)
        compensate = (
            self.pose_lag_comp_enabled
            and self.master_running
            and wheel_fresh
            and self.state not in ('TURN', 'TURN_SETTLE', 'TURN_WAIT',
                                   'ROW_END_HEAL')
            and pose_age > 1e-6
        )
        if compensate:
            rx, ry, ryaw, self._pose_comp_m = PathUtils.compensate_pose_lag(
                rx, ry, ryaw, self._wheel_linear, self._wheel_angular,
                pose_age, self.pose_lag_comp_max_s,
                self.pose_lag_comp_max_m)
            now_mono = time.monotonic()
            if (pose_age >= self.pose_lag_warn_s
                    and self._pose_comp_m > 0.003
                    and now_mono - self._pose_lag_log_t >= 2.0):
                self._pose_lag_log_t = now_mono
                print(
                    f"[POSE_LAG] age={pose_age*1000:.0f}ms "
                    f"wheel={self._wheel_linear:+.3f}m/s "
                    f"comp={self._pose_comp_m*100:.1f}cm",
                    flush=True)

        # 直接用 odom 值 (odom_offset 已扣漂移)
        self.robot_x = rx
        self.robot_y = ry
        self.robot_yaw = ryaw
        # 控制用位姿: 再走一道"单帧可达性"门控 (见 pose_step_max_m 说明)。
        # 原始位姿保持不动 —— 漂移补偿与轨迹记录要用带台阶的完整信号。
        # 帧间隔用于把单帧位移折算成物理速度, 见 _update_ctrl_pose(卡顿/丢帧时 dt 同步变大)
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

    def _loc_confidence_cb(self, msg: Float32):
        self._loc_confidence_raw = float(msg.data)
        self._loc_confidence_ts = time.monotonic()

    def _loc_status_cb(self, msg: Int8):
        self._loc_status = int(msg.data)
        self._loc_status_ts = time.monotonic()

    def _loc_status_following_dr(self):
        return (
            self._loc_status == 3
            and self._loc_status_ts is not None
            and time.monotonic() - self._loc_status_ts <= 3.0
        )

    def _long_straight_checkpoint_confidence_ready(self):
        confidence_ready = (
            self._loc_confidence_ts is not None
            and time.monotonic() - self._loc_confidence_ts <= 3.0
            and self._loc_confidence_raw
            >= self.long_straight_low_conf_raw_threshold
        )
        # 老版 Lightning 不发布状态位时保持兼容；一旦发布过状态位，
        # 端点必须重新回到 GOOD，不能带着 FOLLOWING_DR 直接转弯。
        status_ready = (
            self._loc_status is None
            or (
                self._loc_status == 2
                and self._loc_status_ts is not None
                and time.monotonic() - self._loc_status_ts <= 3.0
            )
        )
        return confidence_ready and status_ready

    def _low_observability_guidance(self, cross_track, wheel_fresh):
        """Return (cross_hold, local_yaw, low_mode) for long-straight control."""
        if not self._long_straight_safe:
            if self._low_obs_active:
                self._low_obs_active = False
                self._low_obs_transition_active = True
                self._low_obs_transition_elapsed = 0.0
                self._low_obs_transition_cross_from = (
                    self._low_obs_cross_hold or 0.0)
                self._low_obs_transition_yaw_from = self._low_obs_heading
            if self._low_obs_transition_active:
                self._low_obs_transition_elapsed += self._dt
                duration = self.long_straight_transition_s
                alpha = (1.0 if duration <= 0.0 else
                         min(1.0, self._low_obs_transition_elapsed / duration))
                blend = alpha * alpha * (3.0 - 2.0 * alpha)
                dyaw = PathUtils.norm_angle(
                    self._ctrl_yaw - self._low_obs_transition_yaw_from)
                yaw = PathUtils.norm_angle(
                    self._low_obs_transition_yaw_from + blend * dyaw)
                cross = (
                    self._low_obs_transition_cross_from
                    + blend * (cross_track - self._low_obs_transition_cross_from))
                if alpha >= 1.0:
                    self._low_obs_transition_active = False
                    self._low_obs_heading = None
                    self._low_obs_cross_hold = None
                    self._ctl.seed_follow(0.0, reset_integral=True)
                    return cross_track, self._ctrl_yaw, False
                return cross, yaw, True
            return cross_track, self._ctrl_yaw, False

        if self._low_obs_transition_active:
            self._low_obs_transition_active = False
            self._low_obs_transition_elapsed = 0.0

        if not self._low_obs_active:
            self._low_obs_active = True
            self._low_obs_heading = self._ctrl_yaw
            # 进入低可观测段后停止追逐已经不可信的横向定位值。
            self._low_obs_cross_hold = 0.0
            self._ctl.seed_follow(0.0, reset_integral=True)
            print(
                f"[LOW_OBS] 长直线入口横偏 {cross_track*100:+.1f}cm，"
                f"停止定位横向闭环，轮速航向保持启用", flush=True)

        if wheel_fresh:
            self._low_obs_heading = PathUtils.norm_angle(
                self._low_obs_heading + self._wheel_angular * self._dt)
        tau = self.long_straight_heading_align_tau
        alpha = 1.0 if tau <= 0.0 else self._dt / (tau + self._dt)
        self._low_obs_heading = PathUtils.norm_angle(
            self._low_obs_heading + alpha * PathUtils.norm_angle(
                self._ctrl_yaw - self._low_obs_heading))
        return self._low_obs_cross_hold, self._low_obs_heading, True

    def _motion_safety_cmd_cb(self, msg: String):
        """Runtime safety commands on /motion_safety/command (JSON).

        Supported actions:
          estop / reset / interlock / clear_interlock
        The topic is local to the robot; it cannot bypass hardware emergency stop.
        """
        try:
            data = json.loads(msg.data or '{}')
        except (TypeError, ValueError) as exc:
            print(f"[MOTION_SAFETY] invalid command JSON: {exc}", flush=True)
            return
        if not isinstance(data, dict):
            print("[MOTION_SAFETY] command must be a JSON object", flush=True)
            return
        result = apply_safety_command(self._motion_safety, data)
        if not result['ok']:
            log_warn(self, f"运动安全门命令被拒绝: {result['message']}")
            print(f"[MOTION_SAFETY] command rejected: {result['message']}", flush=True)
        if result['stops_motion']:
            self.cmd_pub.publish(Twist())
        self._publish_motion_safety_state()

    def _publish_motion_safety_state(self, decision=None):
        payload = {'safety': self._motion_safety.snapshot()}
        if decision is not None:
            payload['decision'] = decision.as_dict()
        self.motion_safety_pub.publish(
            String(data=json.dumps(payload, ensure_ascii=False))
        )

    def _publish_auto_cmd(self, twist: Twist):
        decision = self._motion_safety.submit(
            VelocityCommand(
                float(twist.linear.x),
                float(twist.angular.z),
                float(twist.linear.y),
            )
        )
        issues_changed = decision.issues != self._safety_last_issues
        if decision.issues and issues_changed:
            detail = ",".join(decision.issues)
            print(f"[MOTION_SAFETY] issues={detail}", flush=True)
            log_warn(self, f"path_follower 运动安全门: {detail}")
        elif not decision.issues and self._safety_last_issues:
            print("[MOTION_SAFETY] recovered", flush=True)
        self._safety_last_issues = decision.issues
        twist.linear.x = decision.command.linear
        twist.linear.y = decision.command.lateral
        twist.angular.z = decision.command.angular
        if issues_changed or self.loop_cnt % 30 == 0:
            self._publish_motion_safety_state(decision)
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
        self._cmd_pub_raw.publish(twist)

    def _update_ctrl_pose(self, rx, ry, ryaw, dt=None):
        """控制用位姿的单帧可达性门控 (原始位姿仍存 self.robot_x/y/yaw)

        判据: 与上一帧控制位姿的位移 > pose_step_max_m, 且该位移折算的物理速度
        超过 CTRL_JUMP_SPEED_MAX(实车到不了), 才判不可信, **本帧不更新** —— 台阶
        被挡在控制回路之外, 不会经 P 项 / 横向积分变成真实转向。

        2026-10-19 现场补充: 只按"距冻结参考的距离"判跳变是错的 —— 冻结后车辆正常
        行驶, 该距离约 1s 就涨到 20cm, 会误触发硬跳变并停车(21:26/21:30/21:32 连续
        三次)。因此先按相邻两帧的 dt 折算速度: 速度正常即说明这一步没有台阶, 直接
        跟进; 卡顿/丢帧时 dt 同步变大, 不会被误伤。

        为什么要"冻结"而不是低通: 低通只是把台阶推迟几帧(幅值照样进控制律), 而
        瞬态台阶(1~2 帧的"出去又回来")一旦被喂进去, 车就照它走一段真实 S 形。
        冻结能把整段瞬态完全挡掉; 真实位移(1.5mm/帧)则一次都不受影响。

        为什么不能永久冻结: 定位真的换了位置(重定位/回环)时必须跟上。故连续判不可信
        超过 pose_hold_max_s 就接受新值, 与 odom_offset 的 jump_hold_max 同语义。
        代价: 真重定位最多滞后 0.3s —— 而 5cm/s 下这只值 1.5cm, 且此后立即纠回来。
        例外(2026-10-19 现场): 单帧 >CTRL_JUMP_HARD_MAX(20cm) 本车物理上到不了,
        判错定位而非重定位 —— 冻结控制位姿并按 DR 降速直行。冻结期间参考点随车体
        真实运动(物理可达的帧间步长)前移, 因此残差 = 跳变本身, 不随行驶增大:
          * 残差回到 CTRL_JUMP_RECOVER_TOL 内 → 瞬态台阶, 立即恢复;
          * 残差稳定(波动 ≤ CTRL_JUMP_STABLE_TOL)持续 CTRL_JUMP_STABLE_S, 且幅值
            ≤ CTRL_JUMP_ACCEPT_MAX → 判为一次性重定位, 接受新位姿继续作业;
          * 残差乱变(反复跳)或幅值过大 → CTRL_JUMP_RECOVER_S 后按跳变前位姿自动
            重新定位, 收敛即续跑; 自愈超时才 _cmd_stop 转人工(见 _begin_jump_fault_heal)。

        yaw 不做冻结门控(实测没有台阶): 但在 FOLLOW/GO_DRIVE 期间做一阶低通,
        压对称环境下 NDT yaw 的 1~2° 慢不确定度 —— 见 _filter_ctrl_yaw。
        """
        if self._ctrl_x is None:
            self._set_ctrl_pose(rx, ry, ryaw)
            self._ctrl_last_raw = (rx, ry)
            self._ctrl_last_raw_yaw = ryaw
            self._pose_dev_since = None
            return
        jump = math.hypot(rx - self._ctrl_x, ry - self._ctrl_y)
        # 原始位姿本帧步长: 用来判"定位输出本身平不平滑", 与门控是否冻结无关
        prev_raw = self._ctrl_last_raw
        prev_raw_yaw = self._ctrl_last_raw_yaw
        raw_step = (None if prev_raw is None else
                    math.hypot(rx - prev_raw[0], ry - prev_raw[1]))
        self._ctrl_last_raw = (rx, ry)
        self._ctrl_last_raw_yaw = ryaw
        # 行末水平锚定(2026-10-20): 原地转是纯旋转, 水平位移物理上必须为 0, 所以
        # 转向段完全不需要相信定位报的水平位移 —— 控制位姿水平分量直接钉在
        # turn_start, 只让 yaw 跟进。这样 NDT/PGO/ESKF 任一层拒更新造成的慢漂
        # (现场 40s 爬 61.7cm)都进不了控制律, 也不会成为下一行的基准。
        # 释放点见 TURN_WAIT / ROW_END_HEAL: 只在定位回到锚点附近后才解除。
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

        # 长直线低可观测段：跳变只修正原始位姿，控制位姿继续用后续
        # 物理可达帧的增量前进。中间偶发台阶不会丢行程、不会被
        # 误当停车，也不会把定位修正瞬间喂给转向环；差值留到端点结算。
        if self._long_straight_safe and jump > self.pose_step_max:
            if raw_ok and prev_raw is not None:
                # 跳变后的轨迹已重新连续，按原始位姿的有效帧增量继续走。
                self._ctrl_x += rx - prev_raw[0]
                self._ctrl_y += ry - prev_raw[1]
                if prev_raw_yaw is not None:
                    dyaw = PathUtils.norm_angle(ryaw - prev_raw_yaw)
                    self._ctrl_yaw = self._filter_ctrl_yaw(
                        PathUtils.norm_angle(self._ctrl_yaw + dyaw))
            elif dt is not None and dt > 0.0:
                # 台阶帧本身不可用，用同一时间窗的新鲜轮速补住行程。
                yaw_mid = self._ctrl_yaw + 0.5 * self._wheel_angular * dt
                self._ctrl_x += self._wheel_linear * math.cos(yaw_mid) * dt
                self._ctrl_y += self._wheel_linear * math.sin(yaw_mid) * dt
                self._ctrl_yaw = self._filter_ctrl_yaw(
                    PathUtils.norm_angle(
                        self._ctrl_yaw + self._wheel_angular * dt))
            self._ctrl_reject_since = None
            self._clear_ctrl_jump_hold()
            return

        # 远跳变冻结中(2026-10-19 22:03 现场): 参考点随车体真实运动前移, 只用
        # 物理可达的帧间步长推进(跳变那一步不计入), 残差 offset 才是"跳变本身"。
        # 原实现拿运动中一直在前移的原始位姿去比冻结不动的控制位姿, 偏差必然
        # 由 20cm 涨到 47cm, 3s 恢复窗口永远等不到, 每次都在 3s 后误停。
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
                # 2026-10-24: 先自动重新定位(锚点=跳变前的冻结位姿), 收敛即自动续跑;
                # 只有自愈本身失败才停车转人工, 见 _begin_jump_fault_heal。
                self._begin_jump_fault_heal(offset)
                return
            self._ctrl_reject_cnt += 1
            return              # 冻结: 本帧控制位姿不变

        # 2026-10-19 现场: 原始位姿速度正常 = 这一步没有台阶, 只是"距冻结参考的距离"
        # 随正常行驶变大(卡顿/起步加速后的参考过期)。直接跟进, 不能冻结 —— 冻结后
        # 该距离还会继续增长, 约 1s 冲过 20cm 硬限, 3s 后就会误报 loc_fault。
        if (raw_speed is not None and raw_speed <= CTRL_JUMP_SPEED_MAX
                and jump > self.pose_step_max):
            self._ctrl_reject_since = None
            self._set_ctrl_pose(rx, ry, ryaw)
            return

        if jump > self.pose_step_max:
            if jump > CTRL_JUMP_HARD_MAX:
                # 2026-10-19 15:14 现场: 这类台阶被采纳后, 控制器按错基准追线,
                # 车被真实带偏 0.6m。本车物理上到不了 20cm/帧, 判错定位 ——
                # 不采纳、先冻结控制位姿按 DR 降速直行, 等定位回来。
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
        """控制用 yaw 的一阶低通(仅 FOLLOW/GO_DRIVE 生效, 其余状态直通)

        原始 robot_yaw 保持不动 —— 漂移补偿/轨迹记录/安全链仍用完整信号。
        旁路条件(直接采纳原始 yaw 并重置滤波状态):
          * 非直线态(转向/等定位阶段需要快速跟随真实 yaw);
          * 单帧原始 yaw 变化 > CTRL_YAW_BYPASS_STEP(真重定位或真转向,
            此时低通会把方向拖错, 实测真实转向只有 ~5°/s, 不会触发);
          * CTRL_YAW_FILTER_TAU <= 0(关闭滤波)。
        其余情况: alpha = dt/(tau+dt) 的一阶低通; dt 按 odom 实际间隔算,
        并夹在 [5ms, 200ms] —— 定位门控冻结/话题断档后不会一步跟死。
        """
        now = time.monotonic()
        raw_prev = self._ctrl_yaw_raw_prev
        self._ctrl_yaw_raw_prev = ryaw
        t_prev = self._ctrl_yaw_t_prev
        self._ctrl_yaw_t_prev = now

        bypass = (CTRL_YAW_FILTER_TAU <= 0.0
                  or self.state not in ('FOLLOW', 'GO_DRIVE')
                  or self._ctrl_yaw_filt is None
                  or t_prev is None
                  or (raw_prev is not None
                      and abs(norm_angle(ryaw - raw_prev)) > CTRL_YAW_BYPASS_STEP))
        if bypass:
            self._ctrl_yaw_filt = ryaw
            return ryaw

        dt = min(0.2, max(0.005, now - t_prev))
        alpha = dt / (CTRL_YAW_FILTER_TAU + dt)
        self._ctrl_yaw_filt = norm_angle(
            self._ctrl_yaw_filt + alpha * norm_angle(ryaw - self._ctrl_yaw_filt))
        return self._ctrl_yaw_filt

    def _full_path_cb(self, msg: Marker):
        """/full_path 回调: 只记录规划路径, 不再从这里"前往起点"

        去起点已由 segment_planner 统一负责(进段规划后逐条 /global_path 下发, 会绕障),
        且 /full_path 现在只含覆盖路径、首点就是作业起点:
          * 若仍按首点 _start_go_to, 会从当前位置直接连直线过去, 横穿障碍(老问题);
          * 断点续跑时首点在整条路径的起点, 车内却在断点处, 会被拉回起点而不是续扫。
        """
        if not msg.points:
            # 结束作业: segment_planner 清现场时会发空 /full_path —— 本次记录到此封存,
            # 下次作业另起一个文件(与"暂停"区分: 暂停只关句柄、文件名保留, 继续仍写同一文件)
            self._rec_close('full_path_cleared', reset=True)
            return
        # 记录规划路径: /full_path 带的是整条弓字形(重算一次追加一条, 可回看改过几版)
        self._rec_open('full_path')
        self._rec_plan([[p.x, p.y] for p in msg.points], '/full_path')

    def _start_go_to(self, target):
        """生成直路径，切到 GO_TURN (先转后直走)"""
        rx, ry = self.robot_x, self.robot_y
        d = math.hypot(rx - target[0], ry - target[1])
        step = 0.05
        n_pts = max(2, int(d / step) + 1)
        xs = np.linspace(rx, target[0], n_pts)
        ys = np.linspace(ry, target[1], n_pts)
        self.go_start_path = np.column_stack((xs, ys))
        self.go_start_target_pos = target.copy()
        self.state = 'GO_TURN'
        self._go_start_done = True
        self._pending_go_to = None   # 已开始前往, 待执行项消费掉
        self.path_received = True
        # 记录 GO_TURN 起点, 转弯后扣漂移
        self._turn_start_x = rx; self._turn_start_y = ry
        # 与 TURN 同口径: 原地转是纯旋转, 水平位移物理上必须为 0, 转向期控制位姿
        # 水平分量钉在起点(见 _update_ctrl_pose 的锚定分支), 慢漂不进控制律
        self._set_anchor(rx, ry)

    def _path_cb(self, msg: Path):
        if not msg.poses or len(msg.poses) < 2: return
        self.path_pts = np.array([[p.pose.position.x, p.pose.position.y]
                                   for p in msg.poses], dtype=float)
        # 逐段执行路径记录: 区域作业的 /global_path 是一段一发, 记下来才能对上实走轨迹
        self._rec_seg(self.path_pts)
        self._check_seg_geometry(self.path_pts)   # 段内几何自检 (只告警, 不进控制)
        p0, p1 = self.path_pts[0], self.path_pts[-1]
        # self.get_logger().info(
        #     f"[PATH] {len(self.path_pts)}点 首=({p0[0]:.2f},{p0[1]:.2f}) 末=({p1[0]:.2f},{p1[1]:.2f})")

        self.path_received = True
        # 新段到达: 旧段不再是"暂停遗留", 续作的等待窗口也随之结束
        self._path_stale_after_stop = False
        # 横偏统计按段清零: 上一段的偏差不能带进新段的计时(见 _lat_reset)
        self._lat_reset()
        # 未点"开始作业"(master_running=False) 时只记路径, 不进 TURN。
        # 框选/切方案都会让 segment_planner 重发第 0 段到 /global_path, 这里不拦就会
        # 原地转向 —— "预览"变成了"其它动作"(2026-09-11 用户实测)。真正的起步由
        # /master_panel/cmd="start" 触发(见 _cmd_cb 的 IDLE 分支), 与 _full_path_cb
        # 用 _pending_go_to 延迟到 start 的口径一致。
        if not self.master_running:
            return
        if self._start_await_path_ts is not None:
            # 续作等的新段到了: 立即起步, 不再等超时
            self._start_await_path_ts = None
            if self.state == 'IDLE':
                self._start_turn()
            return
        # 如果还在 GO_TURN/GO_DRIVE 中，不打断
        if self.state in ('GO_TURN', 'GO_DRIVE'):
            return
        self._start_turn()

    def _check_seg_geometry(self, pts):
        """段内点到首末点弦线的最大偏离 >5cm 即告警 (同一段只报一次)

        执行端 FOLLOW 只把首末点当直线跟踪(见 nav_server / segment_planner 的
        "避障折线必须逐段下发"), 段内中间点共线这件事全靠上游保证。上游若误发了
        含拐点的整条折线, 这里会静默"抄近路"—— 本告警把这条隐式契约变成可观测的。
        """
        self._seg_linear_dev_m = 0.0
        p0, p1 = pts[0], pts[-1]
        v = p1 - p0
        seg = float(np.hypot(v[0], v[1]))
        if seg < 1e-3:
            return
        normal = np.array([-v[1], v[0]]) / seg
        dev = float(np.max(np.abs((pts - p0) @ normal)))
        self._seg_linear_dev_m = dev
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
        # 目标航向 = 线的几何方向 - crab_ff: TURN 结束时车体姿态必须已经是 FOLLOW 的
        # 稳态姿态(control_law: herr = line_dir - crab_ff - yaw, 稳态 yaw = line_dir -
        # crab_ff)。不减的话进 FOLLOW 后航向环要补这 2.5°, 补的过程中车斜着走 ——
        # 入行前 1m 先偏出 2~3cm 再收回; TURN_ADJUST 的斜插角同样被吃掉: 车体转了
        # adjust, 但运动方向 = adjust + crab(≈-2.5°), 斜插效率只剩 36%, 走满 max_dist
        # 也上不了线(2026-09-30 实测: 入行落点差 3.4cm, 斜插 58.6cm 仅横移 0.6cm)。
        # go_drive/follow 都已减 crab_ff, 这里对齐同一口径。
        self.target_yaw = (math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                           - self.crab_ff)
        self.state = 'TURN'
        self.end_cnt = 0
        # 锁存上一行末的横向偏差: 行末收在容差带内说明横向积分是有效补偿, 可跨行继承;
        # 行末仍偏出容差带(cross_deadband)说明积分是在追一个错的基准, 进下一行前清掉。
        self._turn_row_end_cross = self._row_end_cross
        self._row_end_cross = None
        self._realign_cnt = 0    # 本段重新对齐次数
        self._realigning = False  # 正常转弯(非重新对齐), 满速
        self._last_realign_err = None   # 上一次 realign 时的航向差 (判"是否有改善")
        # 新段重新起算绕障偏移 (上段的横移对新段无意义, 由 FOLLOW 自行纠回本段线)
        self._avoid_offset = 0.0
        self._avoid_target = 0.0
        self._avoid_since = None
        # 转向起点改为"等车停稳后再锁": 段末到达时车还在滑行, 此刻记录的位置会把
        # 刹车距离算成转向漂移(2026-10-17 现场 13.3cm 被误判定位跳变停车)。
        self._turn_armed = self.robot_x is None
        self._turn_arm_hist.clear()
        self._turn_arm_cnt = 0
        self._turn_arm_frames = 0
        self._turn_arm_retried = False
        self._turn_arm_jitter = None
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
        """定位不可信 → 暂停作业, 等人工确认/重新定位(2026-10-19 起)。

        原策略是"只告警降级, 按当前位姿继续走": 但基准一旦被拉偏, 后面每段的
        cross / 到达判据都是错的。FOLLOW 的纠偏是限幅的(大偏差 4.6°), 0.6m 偏差
        按 v·sin(4.6°)≈0.38m/min 收敛, 行尾根本来不及 —— 现场 94cm 那次就是带着
        错基准跑完的。故改为停车, 由人工核对/重新定位后再续。
        """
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
        """行末基准不一致 → 用 turn_start 这个物理真值原地纠正定位, 不打断作业

        为什么敢信 turn_start: 原地转是纯旋转, 水平位移物理上必须为 0。定位在这段
        报出来的 30~80cm 只可能是水平慢漂(2026-10-20 现场 61.7cm/40s, 单帧最大 2.6cm),
        不是车真动了 —— 真滑移会以单帧突跳的形式出现(调用方已按 5cm 拦掉)。

        动作: 车保持零速(磨盘由 region_server 看 healing 关掉), 把锚点发给 loc_server
        做原地重新定位; 定位回到锚点 30cm 内即自动进下一行, 超时才停车转人工。
        """
        self._row_end_heal_since = time.monotonic()
        self._heal_resume = 'row_end'
        self._heal_fail_reason = 'row_end_dev'
        self._heal_saw_healing = False
        self.state = 'ROW_END_HEAL'
        self.cmd_pub.publish(Twist())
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
        """远跳变 CTRL_JUMP_RECOVER_S 内未恢复 → 不停作业, 先按跳变前位姿自动重定位

        锚点取 _ctrl_jump_ref(冻结参考): 冻结期间它只随物理可达的帧间步长前移,
        所以是"跳变发生前车所在的位置", 没有被跳变污染。定位回到锚点
        ROW_END_TOL_M 内即恢复跳变前的作业状态继续; 超时才停车上报 loc_fault 转人工
        (2026-10-24: 原实现直接 _cmd_stop, 现场每次都要人工重新定位)。
        """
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
        self.cmd_pub.publish(Twist())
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
        """跳变自愈收敛: 清冻结/锚定, 按纠正后的位姿回到跳变前的作业状态续跑

        调用前 _control 已清锚点。残余 ≤ROW_END_TOL_M 不再补漂移 —— 交给 FOLLOW
        的限幅纠偏收敛, 避免把刚纠正好的基准再拉偏。
        """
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
        """转向期发散判据(纯旋转不允许平移 / yaw 反馈不允许卡死)

        返回 True = 已判发散并切到自愈状态, 调用方必须 return(本帧不再发旋转指令)。
        现场 2026-10-20: yaw 卡在 92.8° 20s 只变 0.25°, 位姿却 9s 往北跑 1.1m,
        控制器一直以为没转到位 → 实际转过头。两条判据见 TURN_DIVERGE_* 常量注释。
        """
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
        yaw_moved = abs(norm_angle(yaw - self._turn_start_yaw))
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
        """转向期定位发散 → 零速 + 按 turn_start 锚点强制重启重定位, 收敛后重来转向

        为什么必须 force_restart: 这种发散不是厘米级慢漂, 现场同时伴随 z 从 +11.7
        掉到 -30.1、pitch -9.3°, 只重发 /initialpose 清不掉滤波器内部状态。
        重来转向而不是直接续跑: 发散期间车实际转了多少已经不可知, 必须重新锁起点
        重新对准, 否则会带着错航向进 FOLLOW。
        """
        self._heal_resume = 'turn'
        # 自愈失败上报 loc_degraded(App 已有该码的弹框文案); 具体是"位姿乱跑"还是
        # "yaw 卡死"只进日志和 loc_server 的 reason, 不新增 App 未识别的码。
        self._heal_fail_reason = 'loc_degraded'
        self._heal_saw_healing = False
        self._row_end_heal_since = time.monotonic()
        self.state = 'ROW_END_HEAL'
        self.cmd_pub.publish(Twist())     # 先停转(底盘保持上一条旋转指令)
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
        """把本轮漂移增量发给 odom_offset (累计量由 odom_offset 自己持有)。

        带安全上限: 原地转向是纯旋转, 物理上不可能产生厘米级以上的位移。超过
        TURN_DRIFT_MAX 的一律判为**定位跳变**而非漂移 —— 补偿进去会把整个坐标基准
        永久拉偏(见文件头 2026-09-12 事故说明)。

        两种超限处理不同(2026-09-12 定):
          * 单次超限(>TURN_DRIFT_MAX): 不补偿但**不立即停车** —— 定位跳变多为偶发,
            交给调用方(TURN_WAIT 的跳变保护)等定位自己恢复; 等满 DRIFT_WAIT_MAX 帧
            仍不恢复, 才由调用方判定位故障停车。
          * 累计超限(>DRIFT_TOTAL_MAX): 补偿量已用尽却仍在涨, 说明 odom 与真实定位
            已脱钩 → 停止补偿并暂停作业(2026-10-19 起), 等人工重新定位。

        返回 True=已发出补偿; False=被拦下(未发出任何补偿, 调用方须自行决定等待或停车)
        """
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
        # 发**本轮增量**（不是累计值）: 累计量由 odom_offset 自己持有(见其 _corr_cb)。
        # 这里累加只为"累计超上限"的安全告警。若仍发累计值, 本进程重启后累加器归零,
        # 下一次发布就把 odom_offset 里的旧校正量整个抹掉, 坐标系瞬间平移 —— 2026-09-12
        # 现场 0.86m, 被判"转向后定位未恢复", 作业刚起步就停车退出。
        m.x = float(dx)
        m.y = float(dy)
        self.corr_pub.publish(m)
        print(f"[DRIFT] 本轮 dx={dx:+.4f} dy={dy:+.4f} 累计=({self._total_drift_x:+.4f},{self._total_drift_y:+.4f})", flush=True)
        return True

    def _seed_follow_new_row(self, heading_err):
        """进入新行的横向积分交接(2026-10-19)。

        横向积分的用途是补车体斜走角(crab), 是常量, 本应跨行继承。但行末若仍偏出
        容差带, 说明这份积分是在追一个错的基准(定位偏了 / 大幅回线没走完), 带进
        下一行只会让新行开头就带一个错误前馈 —— 此时清零。行末收在容差带内则保留。
        """
        end_cross = self._turn_row_end_cross
        keep = (end_cross is not None and abs(end_cross) <= self.cross_deadband)
        if end_cross is not None and not keep:
            print(f"[ROW_END] 上行末横偏 {end_cross*100:+.1f}cm 超容差带 "
                  f"{self.cross_deadband*100:.0f}cm, 清空横向积分再进下一行", flush=True)
        self._ctl.seed_follow(heading_err, reset_integral=not keep)

    def _accept_pose_and_advance(self, rx, ry, yaw, why):
        """作业中自愈关闭时的兜底: 接受定位当前位姿, 不停车, 直接进下一行/直行

        调用点原本都是"停车等重新定位"的分支。关闭自愈后不能只把停车改成 return ——
        TURN_WAIT 每拍都发零速, return 会让车永远停在那里; 必须显式把控制位姿交还给
        定位并按当前位姿推进状态机。
        """
        print(f"[LOC_HEAL_OFF] {why} → 接受当前位姿继续作业", flush=True)
        log_warn(self, f"path_follower {why}, 作业中自愈已关闭, 继续作业")
        self._clear_anchor()
        self._set_ctrl_pose(rx, ry, yaw)
        if self._after_turn == 'finish':
            self._finish_turn(rx, ry, yaw)
        elif self._after_turn == 'go_drive':
            self.state = 'GO_DRIVE'

    def _finish_turn(self, x, y, yaw):
        """TURN 对准且校正已生效后, 决定进 FOLLOW 还是 TURN_ADJUST"""
        if self.path_pts is None or len(self.path_pts) < 2:
            self.state = 'FOLLOW'; return
        p0 = self.path_pts[0]; p1 = self.path_pts[-1]
        seg_len, _s, cross = line_projection(p0, p1, x, y)
        err = norm_angle(self.target_yaw - yaw)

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

        if abs(cross) > 0.03:   # >3cm 就斜插上线, 转弯后 cross 起点归零
            # 短路径(<0.3m)不斜插, 直接 FOLLOW 防止走过
            if seg_len < 0.3:
                self.state = 'FOLLOW'; self._seed_follow_new_row(err)
                print(f"[TURN_END→FOLLOW] 短段 seg={seg_len:.2f}m cross={cross:+.4f}m", flush=True)
                return
            # 偏角控制在 ±0.1rad(≈±5.7°) 以内, 小角度防回正过冲
            adjust = np.clip(math.atan2(cross, 0.5), -0.1, 0.1)
            self._turn_adjust_angle = abs(float(adjust))
            self._turn_adjust_target = norm_angle(self.target_yaw - adjust)
            self._turn_adjust_phase = 'rotating'
            self.state = 'TURN_ADJUST'
            print(f"[TURN_END→ADJUST] seg={seg_len:.2f}m cross={cross:+.4f}m adjust={math.degrees(adjust):.1f}°", flush=True)
            return
        self._turn_adjust_angle = 0.0
        self.state = 'FOLLOW'; self._seed_follow_new_row(err)
        print(f"[TURN_END→FOLLOW] seg={seg_len:.2f}m cross={cross:+.4f}m", flush=True)

    # ============================================================
    #  障碍物回调 + 安全检测
    # ============================================================
    def _obs_human_cb(self, msg):
        """接收 /tracked_humans, 提取行人位置。

        **坐标是车体系(相对量), 不是地图系** —— 取模长/算前后侧向直接用, 不要去减
        机器人位姿: 上游 tracker_node.cpp 硬编码 frame_id="livox_frame" 且
        detector/tracker 全链无 TF, detector 吃的又是 /livox/lidar 的原始 CustomMsg,
        所以发出来只能是传感器系坐标。各消费方的口径见 _check_obstacle(前方梯形区)、
        _check_obstacle_turn(原地转向圆形区) 与 _obstacles_world(绕障, 唯一需要世界系的)。
        """
        obs = [(h.pose.position.x, h.pose.position.y) for h in msg.humans]
        self.obstacles = obs
        self._last_obs_time = self.get_clock().now()

    # ──────────────────────────────────────────────────────────────
    #  停障决策链 —— 从 _control 里抽出成可单测的纯逻辑(每拍按序调用一次):
    #    _obs_human_cb(感知) → _update_obs_stale → _obstacle_hit_now
    #                      → _stop_hysteresis → _vfd_resume_hold(运动指令段)
    #  抽出来是为了让 tests/test_obstacle_guard.py 能直接驱动真实状态机 ——
    #  这几条口径(8帧建停 / 15s 锁定 / 15帧恢复 / 转角收1m / 断流 fail-safe /
    #  磨盘让位 4s)都是现场踩出来的, 靠人肉读代码回归不可靠。
    #  这些方法只读写本节点状态, 不碰 ROS 之外的东西(时钟经 self.get_clock())。
    # ──────────────────────────────────────────────────────────────

    def _update_obs_stale(self):
        """障碍源断流检测 → 更新 self._obs_stale(由 _control 每拍调一次)

        断流阈值与 fail-safe 的缘由见 __init__ 的 OBS_TIMEOUT_SEC 注释; 断流/恢复
        各打一条日志(按边沿, 心跳里不重复刷), 且要等断流持续够 OBS_STALE_LOG_SEC
        才记 —— 2s 阈值附近的抖动只驱动判障, 不写日志(见 __init__ 同名注释)。
        """
        obs_gap = 0.0
        if self._last_obs_time is not None:
            obs_gap = (self.get_clock().now() - self._last_obs_time).nanoseconds * 1e-9
        self._obs_stale = self._last_obs_time is not None and obs_gap > self.OBS_TIMEOUT_SEC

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
        # 措辞跟着 _obstacle_hit_now 的门控走: 只有前行态(会发运动指令且判障)才是
        # fail-safe 停车; 转向态 2026-10-16 起也不判障, 那时断流并没有停车 ——
        # 别打出"fail-safe 停车"让人以为车被按住了。
        # 2026-10-20 现场: 原来只看状态, 漏了 obstacle_mode —— 停障关时
        # _obstacle_hit_now 第一行就 return False, 实际从不停车, 日志却说
        # "fail-safe 停车", 日志审计因此误判出 36 次假停车。
        if self.obstacle_mode == 'off':
            tail = "停障关(obstacle_mode=off), 不判障, 断流不影响行驶"
        elif self.state in ('FOLLOW', 'GO_DRIVE', 'TURN_ADJUST'):
            tail = f"fail-safe 停车(感知恢复前不放行, obstacle_mode={self.obstacle_mode})"
        else:
            tail = f"状态({self.state})不判障, 断流不停车"
        print(f"[OBS_STALE] /tracked_humans 断流 {obs_gap:.1f}s > {self.OBS_TIMEOUT_SEC}s, "
              + tail, flush=True)

    def _obstacle_hit_now(self):
        """本拍是否判为"有障" —— 纯读状态、不改状态(判定区随状态变)

        直行 → 前方梯形区(_check_obstacle)。**2026-10-16 起原地转向(GO_TURN/TURN)
        不判障** —— 全向圆形区(_check_obstacle_turn)曾于 2026-09-27 接入, 但现场绕行
        入口那记 45° 原地转被按停 19.7s(人只是从车前 1.38m 路过), 该段据此走不完,
        故摘掉; 实现保留在 _check_obstacle_turn 备查。
        TURN_ADJUST 名字带 TURN 但走的是直行(斜插上线, 以 vx*1.5 最多 0.6m ≈8s),
        仍按前方梯形区判 —— 它必须留在门控内: 此前漏掉过, 该阶段行人既不触发停车、
        也不上报 obstacle_detected(2026-09-13 补)。

        **三条短路分支的次序是安全口径, 别对调**:
          * 'off' 优先 —— 停障关是用户明确要求"不判障", 感知断流不该反过来把车停住
            (否则点了停障关, 一旦感知掉线车就永远不动, 只能靠重启恢复);
          * 状态闸其次 —— 只有真在走(会发运动指令)的状态才判障: 不在任务中/作业暂停时
            节点停在 IDLE(TURN_SETTLE / TURN_WAIT 同理), 车不动, 没有需要保护的移动;
          * 断流再次 —— 只在上面那些"在走"的状态里, 感知失效才按"有障"处理, 见 _update_obs_stale。

        断流必须放在状态闸**里面**(不是之前那样短路在前面): 2026-09-30 现场 —— 车已停在
        原地(作业结束/暂停), /tracked_humans 断流仍让本函数返回 True, obstacle_stop 被建
        起来 → /obstacle_status 一直报 obstacle_detected=true(App 上"没在作业却显示遇到
        障碍"), 而且这个 stop 会带进下一场作业开头(要先等满 RESUME_HOLD_SEC 才肯走)。
        """
        if self.obstacle_mode == 'off':
            # 停障关(App 自动页「避障 → 停障关」, 见 _obstacle_mode_cb): 完全不判障。
            # 障碍源照收 —— obstacles 仍在更新, /obstacle_status 的 obstacle_distance
            # 继续供 App 显示, 只是不产生 obstacle_stop, 车照常走。
            return False
        if self.state in ('FOLLOW', 'GO_DRIVE', 'TURN_ADJUST'):
            return True if self._obs_stale else self._check_obstacle()
        # 其余状态(GO_TURN / TURN / TURN_SETTLE / TURN_WAIT / IDLE)不判障 —— 含断流
        # fail-safe 在内: 没在直线行进, 感知掉线也只是不判, 不该把 obstacle_detected 顶起来
        return False

    def _stop_hysteresis(self, obstacle_hit):
        """停障/恢复的滞后状态机(由 _control 每拍调一次, 入参是 _obstacle_hit_now 的结果)

        停: 连续 STOP_CONFIRM 帧有障 → obstacle_stop=True, 并记下**停障建立**时刻
            (锁定期起点, 与障碍何时消失无关)。
        恢复: 无障要同时满足「距停障建立已过 RESUME_HOLD_SEC」+「连续 RESUME_CONFIRM
            帧无障」才真正放行; 放行这一拍同时打开磨盘让位窗口(VFD_RESUME_LEAD_SEC)。
        各常量取值的现场缘由见 __init__ 里对应注释。
        """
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
        # 锁定期 (2026-09-27): 停障后 RESUME_HOLD_SEC 秒内**一律不判无障**,
        # 期满才走 RESUME_CONFIRM 确认。防"判断太快": 人还站车前/点云断续时就复走,
        # 车在停-走-停之间反复(贴着人起步比停着更危险)。
        # 计时从**停障建立那一刻**起算(与障碍何时消失无关): 人站车前 30s 才走,
        # 锁定期早过完, 人一走 0.5s 即复走, 不会有"再等 15s"。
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
        """停障恢复的让位窗口内返回 True(此时车必须保持零速等磨盘到速)

        窗口起点是 _stop_hysteresis 里 detected 翻 false 的那一拍; 期满清窗口、返回
        False 放行。注意是"车等", 不是"推迟上报": detected 早在窗口起点就翻了 false,
        否则 region_server 要等到窗口结束才开磨盘, 那 4s 就白等了(磨盘根本没在转)。
        """
        if self._vfd_lead_until is None:
            return False
        if self.get_clock().now().nanoseconds * 1e-9 < self._vfd_lead_until:
            return True
        self._vfd_lead_until = None
        return False

    def _check_obstacle(self):
        """检测车前方的障碍物, 返回 True 需停车。

        前方检测区域: 梯形 — 近端窄(0.4m半宽), 远端宽(≈1.41m半宽, 即前方
        obstacle_threshold≈3.38m 处; 该值按机型默认 3.38/3.36m 走, 见 __init__),
        检测距离与侧向放开斜率均随该参数走
        远处侧向放宽: 人在斜前方也能触发停车

        快到转弯时收 1m (2026-09-28): 本段剩余里程(self._seg_remain)小于当前判定距离,
        说明这个前方梯形区已经**越过转角**、把"弯那边"(不在车行路线上)的东西也圈进来
        —— 车就停在离弯点一两米处, 段走不完(现场"路径到转弯处走不了")。故此时把前方
        距离减去 OBSTACLE_TURN_SHRINK(=1.0m, 按机型默认阈值 3.38/3.36m 即缩到
        2.38/2.36m)。剩余里程由三个前行态每拍写入(见 _control 与
        FOLLOW/GO_DRIVE/TURN_ADJUST), 其余状态为 None 不缩。
        原地转向自 2026-10-16 起不再是判障状态(见 _obstacle_hit_now), 故这条"缩 1m"只作用
        于三个前行态, 转向时不判障、也就无所谓缩不缩。

        **坐标系 (2026-09-27 修)**: self.obstacles 是**车体系**坐标(雷达相对量, 见
        _obs_human_cb), 故 lx/ly 直接取分量, 不需要机器人位姿。此前按"世界系"处理
        (dx = ox - robot_x 再按 yaw 旋转), 等于拿"行人到雷达的相对位置"去减"机器人
        在世界系里的坐标", 两个量纲不同的东西一减, lx 变成十几米甚至负十几米 → 判定
        基本恒不命中, 现场表现为「人在 2m 内不停车」。

        未完全折进来的小量(二阶, 待现场标定后再定要不要精算):
          * 雷达安装偏置 —— 阈值是**相对雷达**的前向距离, 不是相对车体前缘; 参数页
            「雷达偏差」给的是 IMU→雷达 偏移 lidar_x(现场标定值: 双头 -0.3769 / 单头
            -0.2588 / 三头 -0.3574)。这段偏置靠**机型默认值**抵掉:
            config/models/robot_grinder_*.yaml 的 obstacle_threshold 已按
            3.0 + |lidar_x| 写成精确值(3.3769 / 3.2588 / 3.3574), 停障点即回到车体前缘 3.0m。
            注意这是**人工同步**的口径 —— 本节点拿不到 lidar_x(它不在下发字段里, 见
            robot_param_apply.GROUP_FIELDS), 改雷达标定值时必须同步重算那两个默认值
            (两份 yaml 里已互相标注)。__init__ 里 declare 的 3.4 只是参数文件缺失时
            的兜底(3.4 - 0.38 ≈ 3.02m, 三款机型都落在前缘 3.0m 附近), 正常由参数页
            下发的值覆盖;
          * 雷达倾斜 —— 本链用的是未做倾斜矫正的原始点云, 前向距离有 cos(倾角)
            量级的压缩(倾角几度时 <1%)。
        """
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

    def _check_obstacle_turn(self):
        """原地转向(GO_TURN / TURN)时的全向圆形判定, 返回 True 需停转。

        与 _check_obstacle 的前方梯形区不同: 原地转向不改变位置, 危险来自**扫过**的
        整圈 —— 人站在侧面/斜后方同样会被车体与磨盘扫到, 故这里不分前后左右。
        半径直接复用绕障的"离人安全距离"口径(_avoid_clearance = 本机半宽 + 行人半径
        + 余量, 现场 ≈1.54m, 随 0x1507 下发车宽/工作宽实时变): 转向时人进到这个距离内
        就停转, 与"绕行时线离人留多远"是同一把尺子。

        2026-09-27 补: 此前转向状态不在判障门控内, 人站在侧面/斜后方原地转过去不会停。
        障碍点是车体系坐标(见 _obs_human_cb), 判定又是各向同性的, 故直接取模长 ——
        与 _check_obstacle 同一口径: 不动位姿。

        **2026-10-16 起停用**: _obstacle_hit_now 不再为 GO_TURN/TURN 调用本函数(缘由见
        那里的 docstring), 实现保留备查 —— 若要恢复"转向也判障", 只需在 _obstacle_hit_now
        里加回
        `if self.state in ('GO_TURN', 'TURN'): return True if self._obs_stale else self._check_obstacle_turn()`。
        """
        if not self.obstacles:
            return False
        radius = self._avoid_clearance()
        for ox, oy in self.obstacles:
            if math.hypot(ox, oy) < radius:
                return True
        return False

    def _obstacles_world(self):
        """把车体系障碍点换算到世界系 —— **只有绕障用得上**。

        停障判定(梯形区/圆形区)用相对量即可, 不需要本函数; 绕障要把障碍投到世界系的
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
        """detour 模式: 计算绕行横向偏移, 返回 True 表示可继续前进(不停车)

        执行端没有栅格地图, 做不了 A*; 障碍源是行人点, 因此用"跟踪线横向平移":
        把当前段直线向障碍反侧平移, 机器人低速斜插沿平移后的线通过, 障碍脱离检测区后
        由 _release_avoid 缓慢回正。偏移量由 FOLLOW 从 cross_track 中扣除。

        障碍点是车体系坐标(见 _obs_human_cb), 这里必须先用 _obstacles_world 换到世界系:
        路径直线 p0/p1 与控制位姿都在世界系, 不换系就等于把"相对雷达的位置"当地图坐标用。

        以下情况不绕、回退零速:
          * 障碍已逼近车身(斜插来不及, 会撞上);
          * 距段尾太近(横移会冲出作业条带);
          * 本段前方找不到对应障碍;
          * 连续尝试超过 _AVOID_TIMEOUT(障碍过宽/行人跟着走)。
        """
        if self.robot_x is None or not self.obstacles:
            return False
        if self.path_pts is None or len(self.path_pts) < 2:
            return False
        p0 = self.path_pts[0]; p1 = self.path_pts[-1]
        # 用控制位姿(而非原始位姿): 与 FOLLOW 的 cross_track 同源, 位置台阶
        # 若只在一处生效会让"绕行偏移"和"横向误差"对不上, 反而制造横移。
        seg_len, s, _ = line_projection(p0, p1, self._ctrl_x, self._ctrl_y)
        if seg_len < 1e-6:
            return False

        # 距段尾太近不绕: 横向偏移会让机器人在段尾横着冲出作业条带
        if seg_len - s < _AVOID_MIN_REMAIN:
            return False

        # 找最近的"前方、且属于本段"的障碍, 换算到路径坐标系 (沿程 obs_s / 横向 obs_cross)
        best = None      # (obs_s, obs_cross, ox, oy)
        for ox, oy in self._obstacles_world():
            _, obs_s, obs_cross = line_projection(p0, p1, ox, oy)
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
        """作业转向角速度 rad/s (0x1507 / App 旋转速度滑杆) → GO_TURN/TURN 原地旋转"""
        w = float(msg.data)
        if not (0.0 < w <= 1.0):
            print(f"[WORK_TURN_SPEED] 忽略非法角速度: {msg.data!r}", flush=True)
            return
        self.rotate_angular = w
        print(f"[WORK_TURN_SPEED] 旋转角速度 → {w:.3f} rad/s", flush=True)

    def _avoid_clearance(self):
        """绕行线离障碍中心的安全距离(m) = 行人半径 + 本机半宽 + 余量

        本机半宽取 max(车宽, 工作宽)/2 —— 车宽保证车体不蹭到人, 工作宽保证磨盘边缘
        也不压到人。(规划侧 map_store.plan_mask 自 2026-09-19 起为 *0.8, 口径已不同。)
        现场实际值由 0x1507 下发(后端默认 2.5/2.0) ⟹ 结果 ≈ 0.25+0.04+1.25 = 1.54m;
        只有从未下发过参数的裸节点才取到 0.12/0.12(=0.35m, 上一代硬编码常量)。
        现场核对"离人留了多远"看 _update_detour 里那行 [DETOUR] 日志, 别按本注释常量推。
        2026-09-27 起这把尺子也用于**原地转向**的全向判定(见 _check_obstacle_turn), 但该
        判定自 2026-10-16 起停用; 锁停障后 detour 也未启用。故本函数当前两个调用方
        (_check_obstacle_turn 与 _update_detour)都不在生效路径上 —— 保留是因为恢复
        "转向判障"或放开 detour 都要靠它。
        """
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
        """避障模式 (region_server 0x1508 下发): 'stop'=只停障 / 'detour'=绕障 / 'off'=停障关

        **2026-10-16 起重新放行 'detour'(绕障)** —— 2026-09-27 曾锁定「只停障、不绕障」,
        现按现场要求放开: detour 下发后执行端在 **FOLLOW 段**用 _update_detour 横向平移绕行,
        绕不动(距段尾太近 / 障碍过宽 / 绕行超时 / 障碍已贴车)才退回零速。其余状态
        (TURN / GO_TURN / TURN_ADJUST / GO_DRIVE)不绕, 仍按停障处理。
        'off' 仍是完全不判障(障碍源照收, 只上报 obstacle_distance 供显示)。
        作业收尾 region_server 会复位回 stop(每次作业默认开)。
        """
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
            # 2026-10-16 起 detour 重新放行(见 _obstacle_mode_cb), 故按"障碍源在不在"
            # 如实上报本节点是否具备绕障能力; 感知包缺失(降级为无障碍模式)时报 false。
            "detour_supported": bool(self._has_obstacle_src),
            # 感知源是否在正常出数(2026-09-28): false = /tracked_humans 断流超过
            # OBS_TIMEOUT_SEC。此时「停障开」下判定已按 fail-safe 恒判有障(车停住),
            # 而上面那个 obstacle_distance 是**断流前的最后已知值**、不再是实时值 ——
            # 上层(后端/App)据此区分"真没障碍"与"感知失效", 别把旧距离当成现场。
            "obstacle_source_ok": not self._obs_stale,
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
        long_straight_safe = bool(getattr(self, '_long_straight_safe', False))
        loc_status = getattr(self, '_loc_status', None)
        key = (running, self.state, fault, healing, long_straight_safe,
               loc_status)
        now = time.monotonic()
        if key == self._exec_state_key and now - self._exec_state_ts < 1.0:
            return
        self._exec_state_key = key
        self._exec_state_running = running
        self._exec_state_ts = now
        self.exec_state_pub.publish(String(data=json.dumps(
            {"running": running, "state": self.state,
             "fault": fault,
             # 行末自愈中(见 _begin_row_end_heal): region_server 据此关磨盘,
             # 车虽停但作业不收尾 —— 与 fault 语义不同, 不能混用
             "healing": healing,
             "long_straight_safe": long_straight_safe,
             "long_straight_seen": bool(
                 getattr(self, '_long_straight_seen', False)),
             "pending_corr_m": round(float(
                 getattr(self, '_long_straight_pending_m', 0.0)), 3),
             "loc_confidence_raw": round(float(
                 getattr(self, '_loc_confidence_raw', 0.0)), 3),
             "loc_status": loc_status,
             "align_cross_over_budget": bool(
                 abs(getattr(self, '_checkpoint_corr_cross_m', 0.0))
                 > getattr(self, 'long_straight_commit_cross_warn', 0.10)),
             "ts": round(time.time(), 3)},
            ensure_ascii=False)))

    # ============================================================
    #  主控制循环 30Hz
    # ============================================================

    def _control(self):
        self.loop_cnt += 1
        # 本段剩余里程: 只有三个前行态(FOLLOW/GO_DRIVE/TURN_ADJUST)会填, 先清 None ——
        # 否则停在 IDLE/转向态时会拿着上一段算出的旧值去缩判障距离(见 _check_obstacle)
        self._seg_remain = None
        # 作业态上报放在最前: 下面几个分支都会 return(等定位/无路径), 状态变化
        # (尤其 stop 把 master_running 打回 False)必须当拍就发出去
        self._publish_exec_state()
        if self.robot_x is None:
            # 首帧缺失只发生在"进程刚起 → lightning 出 map→base_link TF"这段窗口:
            # robot_x 一旦有值不会再回 None, 作业中途定位丢失不落到这里。所以按
            # **启动握手**打点, 而不是按周期刷 WARN(原 30Hz 循环每 15s 一条 warn,
            # 2026-10-28 日志统计一天 378 条、占 97.2%, 且恢复只打 info 不入库,
            # 库里只剩"故障"没有"恢复"):
            #   ① 进窗口 1 条 INFO(不写库) ② 超宽限期 1 条 WARN(入库)
            #   ③ 之后每 60s 1 条 INFO 心跳(不写库) ④ 恢复 1 条带缺失时长(升级过才是 WARN)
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
            # 没定位也要"停得住": 停止指令只在收到那一刻发一帧零速, 若正好处于等 odom
            # 的状态, 30Hz 兜底零速就断了(底盘会保持最后一条非零指令)。
            # 这里补发零速, 让"停止"不依赖定位链路, 也避免残留的历史速度。
            self.cmd_pub.publish(Twist())
            return
        if self._odom_waiting:
            waited = time.monotonic() - self._odom_wait_since
            self._odom_waiting = False
            self._odom_wait_since = None
            if self._odom_wait_warned:
                # 升级过 WARN 才补一条 WARN 收尾, 让库里"故障-恢复"成对可查
                log_warn(self, f"/odom_base 已恢复, 位姿链路正常 (缺失 {waited:.1f}s)")
            else:
                self.get_logger().info(
                    f"/odom_base 已恢复, 位姿链路正常 (启动握手 {waited:.1f}s)")
            self._odom_wait_warned = False

        # 续作起步等新段(_START_PATH_WAIT_SEC): 暂停前那条 /global_path 可能已走完,
        # 保持零速等 segment_planner 重发当前段(由 _path_cb 立即起步);
        # 超时仍没等到则退回旧段, 与加这个窗口之前的行为一致。
        if self._start_await_path_ts is not None:
            if time.monotonic() - self._start_await_path_ts < _START_PATH_WAIT_SEC:
                self.cmd_pub.publish(Twist())
                return
            self._start_await_path_ts = None
            if (self.master_running and self.state == 'IDLE'
                    and self.path_pts is not None and len(self.path_pts) >= 2):
                self._start_turn()

        # 控制回路只吃"过了单帧可达性门控"的控制位姿(见 _update_ctrl_pose):
        # 原始位姿 self.robot_x/y/yaw 仍用于漂移补偿与轨迹记录 —— 那是安全链,
        # 需要台阶的完整可见性(2026-09-12 的 LOC_FAULT 正是靠它判出来的)。
        x, y, yaw = self._ctrl_x, self._ctrl_y, self._ctrl_yaw
        twist = Twist()

        # 转向期单帧步长监测(用原始位姿, 与漂移补偿同源):
        # 慢速原地转时轮式里程会渐变漂 15~25cm, 真正的定位跳变是单帧突变。
        if self.state in ('TURN', 'TURN_SETTLE', 'TURN_WAIT', 'GO_TURN'):
            if self._turn_prev_pose is not None:
                step = math.hypot(self.robot_x - self._turn_prev_pose[0],
                                  self.robot_y - self._turn_prev_pose[1])
                if step > self._turn_max_step:
                    self._turn_max_step = step
            self._turn_prev_pose = (self.robot_x, self.robot_y)
        else:
            self._turn_prev_pose = None
            self._turn_max_step = 0.0

        # 直线段定位可信监控(2026-10-18 西段跨行): 控制位姿是过门控的值, 原始位姿
        # 保留台阶; 两者持续差 >30cm 说明定位一直指向别处(隔壁行/别的区域), 再跑
        # 只会照着错位姿走。转向段已有 LOC_JUMP/LOC_FAULT 判据, 这里补直线段。
        if self.state in ('FOLLOW', 'GO_DRIVE') and self.master_running:
            dev = math.hypot(self.robot_x - self._ctrl_x, self.robot_y - self._ctrl_y)
            if dev > CTRL_DEV_MAX:
                if self._pose_dev_since is None:
                    self._pose_dev_since = time.monotonic()
                elif time.monotonic() - self._pose_dev_since > CTRL_DEV_HOLD:
                    # 偏差持续超限: 只告警降级, 不停车退作业。继续用当前控制位姿跑,
                    # FOLLOW 会按它算 cross 并限幅纠偏; 重新计时让告警保持 1.5s 一次
                    # (内部还有 1Hz 限流)。
                    self._pose_dev_since = time.monotonic()
                    self._loc_degraded(dev, "直线段定位偏离")
            else:
                self._pose_dev_since = None
        else:
            self._pose_dev_since = None

        # 状态切换时重置角速度斜率限制, 让新段从头开始 (只压中途突变, 不压初始纠偏)
        if self.state != self._last_state:
            self._ctl.reset_slew()
            self._last_state = self.state

        # ============================================================
        #  GO_TURN: 先原地转向对准起点方向
        # ============================================================
        if self.state == 'GO_TURN':
            tx, ty = self.go_start_target_pos[0], self.go_start_target_pos[1]
            target_h = math.atan2(ty - y, tx - x)
            err = norm_angle(target_h - yaw)
            # if self.loop_cnt % 15 == 0:
            #     self.get_logger().info(
            #         f"[GO_TURN] 目标=({tx:.2f},{ty:.2f}) target_h={math.degrees(target_h):.0f}° "
            #         f"yaw={math.degrees(yaw):.0f}° err={math.degrees(err):+.1f}°")
            if abs(err) < math.radians(5):
                # 先发零速再切状态: TURN_WAIT 期间要保持停车, 否则底盘会继续用上一条
                # 旋转指令(见 TURN 对准帧的说明)
                self.cmd_pub.publish(Twist())
                # 转向漂移补偿: 超上限会被拦下(不补偿), 但**照常进 TURN_WAIT** ——
                # 由那里的跳变保护等定位恢复; 等满仍不恢复才判定位故障停车
                self._publish_turn_drift(x - self._turn_start_x, y - self._turn_start_y)
                self._after_turn = 'go_drive'
                self._turn_wait = 10
                self._jump_wait = DRIFT_WAIT_MAX
                self.state = 'TURN_WAIT'
                # self.get_logger().info(f"[GO_TURN] 对准(err={math.degrees(err):.2f}°) → GO_DRIVE")
            else:
                twist.angular.z = (self.rotate_angular if err > 0 else -self.rotate_angular)

        # ============================================================
        #  GO_DRIVE: 直走不转向 (已对准)
        # ============================================================
        elif self.state == 'GO_DRIVE':
            if self.go_start_path is None:
                return
            # 直线参数: 起点→目标, 与 FOLLOW 一样用投影计算 s
            p0 = self.go_start_path[0]
            p1 = self.go_start_target_pos
            seg_len, s, cross_track = line_projection(p0, p1, x, y)
            line_dir = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            # 本段剩余里程 → 判障用(快到转弯收 1m, 见 _check_obstacle)
            self._seg_remain = max(0.0, seg_len - s)

            # 终点判定: 投影接近 + 2D距离校验, 精准到点
            dist_to_end = math.hypot(x - p1[0], y - p1[1])
            near_proj = s >= seg_len - 0.02
            near_2d = dist_to_end < 0.05
            force_stop = dist_to_end < 0.015 or s >= seg_len + 0.15
            if force_stop or (near_proj and near_2d):
                self.end_cnt += 1
                if self.end_cnt >= self.end_needed:
                    # self.get_logger().info(f"[GO_DRIVE] 到起点 s={s:.3f}m dist={dist_to_end:.3f}m → 等待 CMD start")
                    self.go_start_path = None
                    twist.linear.x = 0.0; twist.angular.z = 0.0
                    self.cmd_pub.publish(twist)
                    self.state = 'IDLE'
                    # 到起点后: 若"开始作业"已在前往途中下发(master_running=True), 自动
                    # 接力 _start_turn() 进 FOLLOW —— 否则机器人停在起点没人再触发 start,
                    # 作业会卡死; 若尚未开始作业则保持原语义: 停在起点等 CMD start。
                    if self.master_running and self.path_pts is not None and len(self.path_pts) >= 2:
                        self._start_turn()
                    return
            elif s < seg_len:  # 还没到投影终点才扣, 过了不扣
                self.end_cnt = max(0, self.end_cnt - 1)

            # 横向偏差在容差带(1.0cm)内不给转向, 见 cross_deadband 说明 (cross_track 见上方 line_projection)
            twist.linear.x, twist.angular.z = self._ctl.go_drive(
                cross_track, line_dir, yaw)

            # if self.loop_cnt % 15 == 0:
            #     self.get_logger().info(
            #         f"[GO_DRIVE] s={s:.3f}/{seg_len:.3f}m "
            #         f"航向差={math.degrees(heading_err):+.2f}°")

        # ============================================================
        #  TURN: 原地转向对准路径方向 (只转, 不直行)
        elif self.state == 'TURN':
            if not self.path_received: return
            # ── 先等车真正停稳, 再锁定转向起点 ──
            # 段末到达后底盘仍在滑行(0.143m/s 实测滑 13cm), 若沿用到达瞬间的位置,
            # 这段刹车位移会被 TURN_SETTLE 当成转向漂移 → 超 10cm 误判定位跳变停车。
            # 判据用两组 5 帧均值差(0.17s 位移 <8mm 连续 3 次): 单帧比较会被定位噪声
            # 淹没(单帧 median 2.2mm / p99 13mm)。
            if not self._turn_armed:
                self.cmd_pub.publish(Twist())     # 保持零速, 等滑行结束
                if self.robot_x is None:
                    return
                self._turn_arm_frames += 1
                self._turn_arm_hist.append((self.robot_x, self.robot_y))
                if len(self._turn_arm_hist) == self._turn_arm_hist.maxlen:
                    h = list(self._turn_arm_hist)
                    # 2026-10-20: 均值改中位数 —— 均值会被单帧 1~2cm 尖峰拉偏,
                    # 而这里锁下来的 turn_start 随后要当"水平真值"用(见锚定),
                    # 起点误差会直接变成行末一致性偏差。
                    ax = _median5([p[0] for p in h[:5]])
                    ay = _median5([p[1] for p in h[:5]])
                    bx = _median5([p[0] for p in h[5:]])
                    by = _median5([p[1] for p in h[5:]])
                    d = math.hypot(bx - ax, by - ay)
                    self._turn_arm_jitter = d
                    self._turn_arm_cnt = self._turn_arm_cnt + 1 if d < 0.008 else 0
                    # 兜底 60 帧(2s): 定位持续抖动时也要能转, 不能卡死。
                    # 但抖动 ≥1cm 说明此刻定位本身在飘(现场 23.1mm 那次转前就已开始),
                    # 用它锁起点会带误差 → 允许重采一轮再接受, 只重采一次, 不会卡死。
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
                        if (self._long_straight_seen
                                and not self._long_straight_checkpoint_confidence_ready()):
                            if self._turn_arm_frames % 30 == 0:
                                print(
                                    f"[TURN_START] 等待长直线端点高置信 "
                                    f"raw={self._loc_confidence_raw:.2f}/"
                                    f"{self.long_straight_low_conf_raw_threshold:.2f}",
                                    flush=True)
                            return
                        corr_x = bx - self._ctrl_x
                        corr_y = by - self._ctrl_y
                        row_c, row_s = self._long_straight_dir
                        self._checkpoint_corr_along_m = corr_x * row_c + corr_y * row_s
                        self._checkpoint_corr_cross_m = -corr_x * row_s + corr_y * row_c
                        self._checkpoint_corr_m = math.hypot(corr_x, corr_y)
                        cross_over_budget = (
                            abs(self._checkpoint_corr_cross_m)
                            > self.long_straight_commit_cross_warn)
                        self._turn_start_x = bx
                        self._turn_start_y = by
                        self._turn_start_yaw = yaw
                        self._set_anchor(bx, by)   # 转向期水平分量钉在此处
                        self._clear_ctrl_jump_hold()
                        self._ctrl_reject_since = None
                        self._turn_armed = True
                        self._turn_cmd_since = time.monotonic()
                        self._turn_pose_hist.clear()
                        join = math.hypot(
                            bx - self.path_pts[0][0],
                            by - self.path_pts[0][1])
                        print(
                            f"[TURN_START] pos=({bx:.3f},{by:.3f}) "
                            f"yaw={math.degrees(yaw):.1f}° "
                            f"target_yaw={math.degrees(self.target_yaw):.1f}° "
                            f"join={join*100:.1f}cm "
                            f"corr={self._checkpoint_corr_m*100:.1f}cm "
                            f"(along={self._checkpoint_corr_along_m*100:+.1f} "
                            f"cross={self._checkpoint_corr_cross_m*100:+.1f}) "
                            f"(停稳 {d*1000:.1f}mm/0.17s, "
                            f"等 {self._turn_arm_frames} 帧)",
                            flush=True)
                        if self._long_straight_seen:
                            log_warn(
                                self,
                                f"长直线端点修正已接受 "
                                f"{self._checkpoint_corr_m*100:.1f}cm "
                                f"(沿程 {self._checkpoint_corr_along_m*100:+.1f}cm, "
                                f"横向 {self._checkpoint_corr_cross_m*100:+.1f}cm)")
                        if cross_over_budget:
                            log_warn(
                                self,
                                f"长直线端点横向修正 "
                                f"{self._checkpoint_corr_cross_m*100:+.1f}cm "
                                f"超建议吸收预算 "
                                f"{self.long_straight_commit_cross_warn*100:.0f}cm，"
                                f"后续检查 ROW_ENTRY 是否收敛")
                        self._long_straight_seen = False
                        self._long_straight_safe = False
                        self._long_straight_pending_m = 0.0
                if not self._turn_armed:
                    return
            err = norm_angle(self.target_yaw - yaw)
            if abs(err) < self.turn_exit_rad:
                # 转到位: **必须在切状态这一帧就把零速发出去**, 再等 lightning 稳定。
                # 此前这里直接 return 不发指令, 而底盘(grinder_remote)的"指令超时停车"被
                # 注释掉了 = 继续执行上一条 ±rotate_angular, 于是 settle 的 1s 里机器人
                # 还在以 4.6°/s 转 → 每次转弯必然过冲 4.6~9.2° (2026-09-11 现场 [REALIGN]
                # 14.0°/-3.8°、[CORR] 残余 1.4~2.1cm 的根因)。
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                self.cmd_pub.publish(twist)
                self._drift_samples = []
                self._turn_settle = self.SETTLE_MAX_FRAMES   # 等 NDT 收敛稳定
                self._turn_settle_n = 0
                self._yaw_stable_cnt = 0
                self._settle_prev_yaw = yaw
                self.state = 'TURN_SETTLE'
                return
            else:
                # ── 转向发散保护 (见 TURN_DIVERGE_* 注释) ──
                # 走到这里说明"还在转": 纯旋转期间位姿不该平移, yaw 也不该不动。
                if self._guard_turn_divergence(yaw):
                    return
                # 重新对齐时降到 50% 速度, 防过冲
                sp = self.rotate_angular * 0.5 if self._realigning else self.rotate_angular
                twist.angular.z = (sp if err > 0 else -sp)

        # ============================================================
        #  TURN_SETTLE: 转到位后等 lightning 稳定
        # ============================================================
        elif self.state == 'TURN_SETTLE':
            # 保持零速: 本状态只等不发的话底盘会保持上一条旋转指令继续转
            self.cmd_pub.publish(Twist())
            # 每帧采样漂移 (odom 相对 TURN 起点的虚位移)
            if self._turn_start_x is not None and self.robot_x is not None:
                self._drift_samples.append((self.robot_x - self._turn_start_x,
                                            self.robot_y - self._turn_start_y))
            # yaw 稳定判据: 变化 <0.2°/帧 连续 SETTLE_STABLE_FRAMES 帧 → 提前结束。
            # 原实现固定等 30 帧, 定位没收敛完就开始采漂移, 采到的是转动位移而非漂移。
            if (self._settle_prev_yaw is not None
                    and abs(norm_angle(yaw - self._settle_prev_yaw)) < math.radians(0.2)):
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
                # 漂移补偿: 超上限会被拦下(不补偿), 但**照常进 TURN_WAIT** ——
                # 由那里的跳变保护等定位恢复; 等满仍不恢复才判定位故障停车
                self._publish_turn_drift(dx, dy)
                self._after_turn = 'finish'
                self._turn_wait = 30   # 校正生效等待加长, 解决"超时未生效"
                self._jump_wait = DRIFT_WAIT_MAX
                self.state = 'TURN_WAIT'
            return

        # ============================================================
        #  TURN_WAIT: 检测 odom 已回到起点 (校正生效) 后进下一状态
        # ============================================================
        elif self.state == 'TURN_WAIT':
            # 保持零速: 等校正生效期间同样不能停发指令(否则底盘保持上一条速度)
            self.cmd_pub.publish(Twist())
            # 校正生效标志: **原始位姿**(不是控制位姿)已回到 TURN 起点附近。
            # 2026-10-20: 转向期控制位姿被锚定在 turn_start, 用 x/y 算恒为 0,
            # 必须用 self.robot_x/y —— 那才是定位实际报出来的漂移量。
            rx, ry = self.robot_x, self.robot_y
            dist = math.hypot(rx - self._turn_start_x, ry - self._turn_start_y)
            # ── 跳变保护 ── 原地转是纯旋转, 物理上不可能位移 >TURN_DRIFT_MAX。
            # 超出说明是定位跳变而不是漂移: 补进 odom_offset 会把坐标基准永久拉偏,
            # 所以先不发补偿, 继续等定位自己恢复(最多 DRIFT_WAIT_MAX 帧≈3s);
            # 等满仍未恢复则降级并暂停(2026-10-19 起由 _loc_degraded 停车)。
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
                    # 等满等待窗口定位仍未回到起点: 基准已不可信, 不能补偿。
                    # 2026-10-19: 原"只降级告警、继续作业"改为暂停 —— 带着错基准
                    # 开下一行, 整行都会按错坐标追线(15:14 现场 0.6m 就是这么来的)。
                    # 行末一致性校验: 原地转是纯旋转, 物理位移应≈0。定位报的位移
                    # 超此上限, 说明位姿已和行末基准不一致。
                    # 2026-10-20 分级: 先看是不是"车真的动了" ——
                    #   * 单帧突跳 >5cm 或偏差 >80cm: 车可能真滑了/被撞了, turn_start
                    #     已不是真值, 停车转人工(绝不拿旧锚点硬压);
                    #   * 30~80cm 且全程无突跳: 判为定位水平慢漂(现场 61.7cm/40s),
                    #     用 turn_start 这个物理真值请求重新定位, 收敛后自动继续作业。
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
                if self._after_turn == 'finish':
                    # 用校正后的真实位置(turn_start)算 cross/进度, 避免漂移残差带入 FOLLOW。
                    # 降级分支已在上面的 _loc_degraded 里停车返回, 走不到这里。
                    self._finish_turn(self._turn_start_x, self._turn_start_y, yaw)
                elif self._after_turn == 'go_drive':
                    self.state = 'GO_DRIVE'
            return

        # ============================================================
        #  ROW_END_HEAL: 行末水平慢漂 → 按 turn_start 原地重定位, 收敛后继续作业
        # ============================================================
        elif self.state == 'ROW_END_HEAL':
            # 保持零速(w 也清掉): 等定位纠正期间车不能动, 否则锚点就不是真值了
            self.cmd_pub.publish(Twist())
            if self._anchor_x is None:
                self.state = 'IDLE'
                return
            # loc_server 的 /loc_healing 要先起来再落回才能判收敛 —— 转向发散时
            # 锚点可能本来就在旁边(yaw 卡死但位置没跑), 不这样会"立刻成功"空转。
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
                # 残余(≤30cm)按原有转向漂移口径补进累计校正, 让 /odom_base 与
                # turn_start 这个物理真值对齐 —— 和正常转向的收尾完全一致。
                # 被拦下(累计超限)就不能带着错基准开下一行, 与 TURN_WAIT 收尾同口径。
                # 转向发散是强制重启后重新初始化的, 位姿已经就在锚点, 不需要再补;
                # 跳变自愈的残余由 FOLLOW 的纠偏自然收敛, 也不补(避免把基准再拉偏)。
                if (dev > 0.02 and self._heal_resume == 'row_end'
                        and not self._publish_turn_drift(
                            self.robot_x - self._turn_start_x,
                            self.robot_y - self._turn_start_y)):
                    if self.master_running:
                        log_warn(self, "path_follower 定位残差仅记录, 不暂停作业")
                    return
                self._clear_anchor()
                if self._heal_resume == 'jump':
                    self._finish_jump_heal(dev, yaw)
                    return
                if self._heal_resume == 'turn':
                    # 发散期间实际转了多少已经不可知: 丢掉旧航向基准, 重新锁起点重来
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
                if self._after_turn == 'finish':
                    self._finish_turn(self._turn_start_x, self._turn_start_y, yaw)
                elif self._after_turn == 'go_drive':
                    self.state = 'GO_DRIVE'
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
                # ---- 阶段1: 原地转到偏角 (只转一次) ----
                err = norm_angle(self._turn_adjust_target - yaw)
                if abs(err) < self.turn_adjust_exit:
                    # 转到位 → 不直接直行, 先零速保持几帧(见 hold)。底盘"指令超时停车"
                    # 已被注释掉(见 grinder_remote), 必须让它确实收到停车帧, 否则会带着
                    # 残余角速度进直行 = 起步画弧。
                    self._turn_adjust_phase = 'hold'
                    self._turn_adjust_hold = self.TURN_ADJUST_HOLD_FRAMES
                else:
                    twist.angular.z = (self.turn_adjust_angular if err > 0
                                       else -self.turn_adjust_angular)

            elif phase == 'hold':
                # ---- 交接: 零速保持 + 残差复检 (本帧 twist 保持零速) ----
                # 保持期内航向若又漂出阈值(停机后定位重收敛, 2026-09-12 实测 0.6~1.2°),
                # 退回 rotating 重转: 直行段不做任何转向, 残差带进去只能靠 FOLLOW 收。
                # 退回判据留 0.5° 迟滞, 免得在阈值上逐帧来回切。
                err = norm_angle(self._turn_adjust_target - yaw)
                if abs(err) >= self.turn_adjust_exit + math.radians(0.5):
                    self._turn_adjust_phase = 'rotating'
                else:
                    self._turn_adjust_hold -= 1
                    if self._turn_adjust_hold <= 0:
                        self._turn_adjust_phase = 'driving'
                        self._turn_adjust_start_x = x
                        self._turn_adjust_start_y = y

            elif phase == 'driving':
                # ---- 阶段2: 纯直行, 不转向, 靠偏角斜插上线 ----
                twist.linear.x = self.vx * self.turn_adjust_speed
                twist.angular.z = 0.0  # 坚决不转向, 杜绝来回搓

                # 已走距离
                traveled = math.hypot(x - self._turn_adjust_start_x,
                                     y - self._turn_adjust_start_y)

                transition_reason = None
                if self.path_pts is not None:
                    p0 = self.path_pts[0]; p1 = self.path_pts[-1]
                    seg_len, s, cross = line_projection(p0, p1, x, y)
                    # 本段剩余里程 → 判障用(快到转弯收 1m, 见 _check_obstacle)
                    self._seg_remain = max(0.0, seg_len - s)

                    # 按实际横偏和本次真实斜插角计算需要走的距离。参数是
                    # 安全上限，不是固定行程；同时给段末保留转向回线空间。
                    max_dist = PathUtils.turn_adjust_budget(
                        cross, seg_len, self.turn_adjust_max_dist,
                        self._turn_adjust_angle)

                    # 已上线 → 进 FOLLOW
                    if abs(cross) < 0.015:
                        transition_reason = f"已上线(cross={cross:+.4f}m, traveled={traveled:.3f}m)"

                    # 接近段尾 → 进 FOLLOW, 防止短路径走过
                    elif s >= seg_len - 0.05:
                        transition_reason = f"近段尾(s={s:.3f}/{seg_len:.3f}m)"
                else:
                    max_dist = self.turn_adjust_max_dist

                # ---- 安全保护: 超过距离上限强制进 FOLLOW, 防止一直走 ----
                if transition_reason is None and traveled > max_dist:
                    transition_reason = f"安全限制! 已走{traveled:.3f}m > {max_dist:.3f}m"

                if transition_reason is not None:
                    # ⚠ 这里**不能**做漂移补偿: 本阶段的位移是"斜插上线的受控直行"
                    # (最多 max_dist=0.6m), 不是里程计漂移。曾把 x-_turn_start_x 当漂移
                    # 补进 odom_offset, 每次都凭空把坐标基准拉后 0.15~0.6m —— 是 2026-09-12
                    # 累计 (+0.80,+2.10)=2.25m、机器人大范围跑偏的**主因**(见文件头)。
                    # 主 TURN 的旋转漂移已在 TURN_SETTLE/TURN_WAIT 补偿完毕, 直接进 FOLLOW。
                    self.state = 'FOLLOW'
                    self._seed_follow_new_row(norm_angle(self.target_yaw - yaw))
                    print(f"[TURN_ADJUST] {transition_reason} → FOLLOW", flush=True)


        # ============================================================
        #  FOLLOW: 路径跟踪 (需要 master_running)
        # ============================================================
        elif self.state == 'FOLLOW':
            if not self.master_running:
                if self.loop_cnt % 60 == 0: log_warn(self, "等待 CMD start...")
                return
            if self.path_pts is None or len(self.path_pts) < 2: return

            pts = self.path_pts
            # 直线参数方程: P0→P1。seg_len / s(投影弧长) / cross_track(横向偏差, >0 在左侧)
            # 三个量口径统一在 control_law.line_projection
            p0 = pts[0]; p1 = pts[-1]
            seg_len, s, cross_track = line_projection(p0, p1, x, y)
            line_dir = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            wheel_fresh = (
                self._wheel_fb_ts is not None
                and time.monotonic() - self._wheel_fb_ts <= 1.0
            )
            confidence_fresh = (
                self._loc_confidence_ts is not None
                and time.monotonic() - self._loc_confidence_ts <= 3.0
            )
            low_conf_threshold = (
                self.long_straight_low_conf_exit_raw_threshold
                if self._low_obs_active
                else self.long_straight_low_conf_raw_threshold
            )
            ndt_low_confidence = (
                confidence_fresh
                and self._loc_confidence_raw
                < low_conf_threshold
            )
            self._long_straight_pending_m = math.hypot(
                self.robot_x - self._ctrl_x, self.robot_y - self._ctrl_y)
            self._long_straight_safe = (
                self.long_straight_low_conf_enabled
                and long_straight_observability_safe(
                    self.state,
                    self.master_running,
                    seg_len,
                    s,
                    wheel_fresh,
                    self._loc_healing,
                    self._lat_warn,
                    ndt_low_confidence,
                    self.long_straight_min_length,
                    self.long_straight_checkpoint_margin,
                    self._seg_linear_dev_m,
                    self.long_straight_max_segment_dev,
                    self._loc_status_following_dr(),
                )
            )
            if self._long_straight_safe:
                self._long_straight_seen = True
                self._long_straight_dir = (math.cos(line_dir), math.sin(line_dir))
            # 本段剩余里程 → 判障用(快到转弯收 1m, 见 _check_obstacle)
            self._seg_remain = max(0.0, seg_len - s)
            # 记本行最后一帧的横向偏差: 行末用它判"上一行是否在容差带内收住",
            # 决定进下一行时要不要清掉横向积分(见 _finish_turn)
            self._row_end_cross = cross_track
            # 横偏发散告警/停车(见 _update_lateral): 超过停车线时它已自行发过零速和自停原因
            lat_scale, lat_stop = self._update_lateral(cross_track)
            if lat_stop:
                return
            control_cross, control_yaw, low_obs = (
                self._low_observability_guidance(cross_track, wheel_fresh))

            # 终点判定: 只用行走距离(投影), 到终点容差内就停 (不再卡横向 2D 距离)
            # (曾有个 _turn_traveled_s 同时从 s 与 seg_len 里减掉 —— 代数上恒等抵消,
            #  对判据零影响, 已删。真要防"走过"得有独立锚点, 不是这种写法。)
            # 2026-10-14: 容差随段长自适应。原硬编码 0.02 对 12m 长行无害(2cm 欠冲落在
            # 行末、且是纵向), 但对 ~0.55m 的竖直过渡段(行末纵移), 2cm 纵向欠冲 = 下一行
            # 横向偏差 —— 实测四条过渡段全部欠冲 ~2cm(seg3 +1.8/seg5 -2.6/seg7 -1.9/
            # seg9 -2.3cm), 直接造成各行入口 cross 偏 ~2cm、行距 ±1.2cm。短段收紧到 5mm
            # (下限), 长段仍 2cm 行为不变。判据仅为"停得晚一点", s 单调增必然满足, 不会卡死。
            tol = min(0.02, max(0.005, seg_len * 0.01))
            dist_to_end = math.hypot(x - p1[0], y - p1[1])
            arrive = s >= seg_len - tol
            if arrive:
                self.end_cnt += 1
                if self.end_cnt >= self.end_needed:
                    print(f"[SEG_DONE] trigger=proj over={s-seg_len:+.4f} d2end={dist_to_end:.4f} cross={cross_track:+.4f}", flush=True)
                    self.cmd_pub.publish(Twist())
                    self.done_pub.publish(String(data='done'))
                    self.path_received = False; self.state = 'IDLE'
                    self._long_straight_safe = False
                    self._lat_reset()
                    return
            elif s < seg_len - tol:  # 还没到终点才扣
                self.end_cnt = max(0, self.end_cnt - 1)

            # 纠偏: 大偏差动态弧线斜插, 小偏差微调 (1.0cm 带内不纠偏, 见 cross_deadband 说明)
            # 绕障: 跟踪目标线横向平移 _avoid_offset (detour 模式由 _update_detour 更新),
            # 用"等效横向偏差"驱动纠偏 → 机器人沿平移后的线通过障碍, 障碍解除后回正。
            # 控制律本体(含绕障时放开的限幅)在 control_law.LateralController.follow。
            v, w_cmd, cross_bias, heading_err, integ = self._ctl.follow(
                control_cross, line_dir, control_yaw, seg_len, s,
                avoid_offset=self._avoid_offset,
                low_observability=low_obs)

            # 2026-10-25: 取消段末减速(原实现最后 0.30m 线性降到 35%)。
            # 该减速当初是为了缩短刹车滑行, 避免滑行位移被 TURN_SETTLE 当成转向漂移;
            # 现在 TURN 已在"车真正停稳(8mm/0.17s 连续 3 次)"后才锁转向起点, 该隐患
            # 已独立兜住。客户明确要求全程匀速 —— 磨削量与行走速度相关, 段末 30cm
            # 半速会造成这一段过度磨削(实测末 0.3m 耗时 4.6~5.2s, 按中段车速应 2.8s)。
            # 代价: 行末滑行由 2~5cm 增至 ~7cm(≈0.6s×车速), 落在计划末点之外。
            twist.linear.x = float(v) * lat_scale
            twist.angular.z = float(w_cmd)

            # 周期打印: 2秒一次; 默认关(见 debug_log 参数), 现场排查时可即时打开
            if self.loop_cnt % 60 == 0 and self.get_parameter('debug_log').value:
                print(f"[DBG] cross={cross_track:+.4f}m cbias={math.degrees(cross_bias):+.2f}° "
                      f"herr={math.degrees(heading_err):+.2f}° integ={math.degrees(integ):+.2f}° "
                      f"w={w_cmd:+.4f}", flush=True)

            # 到点打印: 仅靠近终点时打印 (d2end<0.3m); 节流到 2Hz —— 30Hz 逐帧打印
            # 会在最后 0.3m 刷出几十行/秒
            if dist_to_end < 0.3 and self.loop_cnt % 15 == 0:
                over = s - seg_len
                print(f"[ARRIVE] over={over:+.4f} d2end={dist_to_end:.4f} cross={cross_track:+.4f} "
                      f"arrive={arrive} ecnt={self.end_cnt}/{self.end_needed}", flush=True)

        # ============================================================
        #  统一打印 + 发布
        # ============================================================
        # 障碍源断流检测(>OBS_TIMEOUT_SEC 没收到 /tracked_humans) → fail-safe
        # (obstacles 故意不清空: 上报的 distance 留最后已知值, 由上报里的
        #  obstacle_source_ok 区分"真没障碍"与"感知失效"; 判障走 _obs_stale,
        #  不依赖这份旧数据。实现见 _update_obs_stale)
        self._update_obs_stale()

        # 停障检测(带滞后): 门控在 _obstacle_hit_now(判定区随状态变),
        # 状态机在 _stop_hysteresis(8帧建停 / 15s 锁定 / 15帧恢复 / 恢复即开让位窗口)
        self._stop_hysteresis(self._obstacle_hit_now())

        # 障碍响应: stop 模式零速; detour 模式(作业路径 FOLLOW)改为横向绕行,
        # 只有"绕不动"(距段尾太近/障碍过宽/尝试超时)才退化成零速。
        # TURN_ADJUST 不绕行(正在斜插上线, 横移会偏出目标线), 一律零速等障碍离开。
        # 原地转向(GO_TURN/TURN)自 2026-10-16 起不判障 ⟹ 不再产生 obstacle_stop, 转就
        # 转到底(见 _obstacle_hit_now); 下面这拍零速对它已无意义。
        if self.obstacle_stop:
            if (self.obstacle_mode == 'detour' and self.state == 'FOLLOW'
                    and self._update_detour()):
                # 绕行中: 保留状态机的航向, 前进速度降到 _AVOID_SPEED_SCALE
                twist.linear.x = float(self.vx * _AVOID_SPEED_SCALE)
            else:
                twist = Twist()      # 零速
        else:
            self._release_avoid()    # 障碍解除 → 横移量缓慢回正
            # 停障恢复让位(2026-09-28): 车原地等磨盘起转到速再走, 见 _vfd_resume_hold
            if self._vfd_resume_hold():
                twist = Twist()
        # 远跳变冻结期间: 按 DR 降速直行(控制位姿冻结, 不拿错坐标追线)
        if self._ctrl_jump_hold_since is not None and twist.linear.x > 0.0:
            twist.linear.x = min(twist.linear.x,
                                 float(self.vx) * CTRL_JUMP_SLOW_SCALE)
        self._publish_auto_cmd(twist)

        # 避障状态上报: 状态翻转立即发一条, 否则每 1s(30帧) 心跳一条 ——
        # 上层靠它填 feedback 的 obstacle_detected, 晚了就失去意义
        if (self.obstacle_stop != self._last_obstacle_stop
                or self._obs_stale != self._last_obs_stale
                or self.loop_cnt % 30 == 0):
            self._last_obstacle_stop = self.obstacle_stop
            self._last_obs_stale = self._obs_stale
            self._publish_obstacle_status()


# 整定参数文件(由后端参数设置页保存时渲染, 见 app/services/robot_param_apply.py)。
# 由节点自己定位并注入 --params-file, 而不是写进启动命令(start.sh 4e-7 / pf_ctl.sh):
# 后者会把"参数来源"分散到多处, 漏改一处就复现 2026-09-12 的漂移事故 —— 当时把增益
# 写在部署脚本命令行、而 start.sh 不带, 同一台车"部署启动"与"重启启动"跑在不同增益
# (带宽 0.148 vs 0.097 rad/s, 蛇形周期 42s vs 65s)。放节点里则启动方式无关、唯一来源。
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
    rclpy.shutdown()


if __name__ == '__main__':
    main()
