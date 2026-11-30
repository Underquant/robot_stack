"""
统一的机器人状态实体 — 单例模式
所有模块通过 robot_state 读写共享状态，替代原先散落在 __init__.py / twist_node.py / slam.py 的全局变量。

持久化：关键状态字段通过 state.json 持久化，启动时自动恢复。
"""
import json
import logging
import math
import os
import time
import threading
from dataclasses import dataclass, field
from typing import Any

from .state_defs import (  # noqa: F401
    RobotMode, RobotStatus, _locked_prop,
    _locked_prop_autosave, _locked_prop_ro,
    _normalize_angle,
)
# 变频器默认值来自**机型专属包**（ros/vendors/grinder）。新主控若不需要该机型，
# 删掉 vendors/grinder 后这里走降级分支（0.0），通用骨架照常可用。
try:
    from ..vendors.grinder.vfd_hw import VFD_SPEED_DEFAULT
except ImportError:  # pragma: no cover —— 仅在删除机型包后触发
    VFD_SPEED_DEFAULT = 0.0

logger = logging.getLogger(__name__)

# 工艺参数（grinder_params.json）注入点 —— get_grinder_snapshot 要读它拼磨盘上装状态，
# 但那份服务以"分区/分组/字段 + 前端渲染元信息"为主、属上层工程，故不整体下沉，改由
# 上层工程启动时注册读取函数（与 robot_err / log_events / vfd_hw 同样的分工：本库收口，
# 上层工程注入）。
_grinder_params_provider = None


def set_grinder_params_provider(provider):
    """注册 {group_key: {field: value}} 读取函数（上层工程启动时注册）"""
    global _grinder_params_provider
    _grinder_params_provider = provider


def _group_values(group_key):
    """读一组工艺参数；未注册 provider 或读取失败一律返回空 dict（快照缺项走默认值）"""
    provider = _grinder_params_provider
    if provider is None:
        return {}
    try:
        return provider(group_key) or {}
    except Exception:
        logger.warning("读取工艺参数 %s 失败", group_key, exc_info=True)
        return {}


@dataclass
class RobotState:
    """机器人运行时状态的唯一真相源"""

    # ── 模式 ──（互斥，同时只能处于一种）
    _robot_mode: RobotMode = RobotMode.IDLE

    # ── 运行状态 ──（在线/离线/异常 + 异常原因）
    _robot_status: RobotStatus = RobotStatus.OFFLINE  # 初始离线，ROS 启动后变 ONLINE
    _robot_status_reason: str = "ROS 尚未初始化"

    # ── 指令层 ──
    _command_linear: float = 0.0
    _command_angular: float = 0.0

    # ── 里程计 ──
    _odom_x: float = 0.0
    _odom_y: float = 0.0
    _odom_yaw: float = 0.0
    _odom_linear: float = 0.0
    _odom_angular: float = 0.0
    _total_distance: float = 0.0

    # ── map 帧位置（通过 TF map→base_link 获取，有定位时可用）──
    _map_x: float = 0.0
    _map_y: float = 0.0
    _map_yaw: float = 0.0
    _map_pose_available: bool = False

    # Snapshot taken when mapping starts. Used only as a fallback when the
    # authoritative lightning index.txt functional start is unavailable.
    _slam_start_x: float = 0.0
    _slam_start_y: float = 0.0
    _slam_start_yaw: float = 0.0

    # ── 导航 ──
    _force_broadcast: bool = False    # 强制 ws 立即广播（导航结束时设置）
    _reset_snapshot: bool = False     # 有新客户端连接，广播需重置快照发全量
    # 参数版本号：任一客户端保存/恢复默认参数后 +1，随 WS 状态包下发；
    # 其它 App 据此自动重拉参数（多端参数页同步）
    _params_rev: int = 0
    _nav_strategy: str = "manual"     # "manual"(本地比例控制) | "action"(Action 服务器)
    _nav_active: bool = False
    _nav_stage: str = "idle"          # idle | rotating | moving | arrived | failed
    _nav_goal_x: float = 0.0
    _nav_goal_y: float = 0.0

    # ── 导航避障反馈（由 nav_action feedback 回调写入）──
    _nav_obstacle_detected: bool = False   # 是否检测到障碍物
    _nav_obstacle_distance: float = 0.0    # 障碍物距离 (m)
    _nav_obstacle_direction: str = ""      # 障碍物方向 (front/left/right)
    _nav_progress: int = 0                 # 导航进度 0~100
    _nav_action_stage: str = ""            # Action 服务器反馈的当前阶段
    # 缓存导航距离/角度（由 _nav_control_step 在每个 tick 更新，避免重复计算）
    _nav_distance: float = 0.0
    _nav_angle_error: float = 0.0
    _nav_target_angle: float = 0.0
    # 导航开始时间戳（用于计算导航耗时，由 set_nav_goal 记录，cancel_nav 清零）
    _nav_start_time: float = 0.0
    # 导航反馈时间戳（由 feedback 回调更新，用于超时检测；0.0 表示已到达）
    _nav_feedback_time: float = 0.0
    # 导航最终结果消息（到达/失败原因，由 action result 写入，供同步接口返回）
    _nav_result_msg: str = ""

    @property
    def force_broadcast(self) -> bool:
        with self._lock:
            return self._force_broadcast

    @force_broadcast.setter
    def force_broadcast(self, value: bool) -> None:
        with self._lock:
            self._force_broadcast = value

    @property
    def reset_snapshot(self) -> bool:
        with self._lock:
            return self._reset_snapshot

    @reset_snapshot.setter
    def reset_snapshot(self, value: bool) -> None:
        with self._lock:
            self._reset_snapshot = value

    @property
    def params_rev(self) -> int:
        with self._lock:
            return self._params_rev

    def bump_params_rev(self) -> int:
        """参数已变更：版本 +1 并请求立即广播（其它 App 收到后自动重拉参数）"""
        with self._lock:
            self._params_rev += 1
            self._force_broadcast = True
            return self._params_rev

    # ── 建图 ──
    _slam_server_online: bool = False
    _map_save_path: str = ""
    _selected_map: str = ""  # 当前前台选中的地图名
    _selected_map_display_name: str = ""  # 当前地图的显示名称
    _map_feedback_time: float = 0.0  # 建图 feedback 时间戳，用于超时检测；0.0 表示未建图

    # ── 地图元数据（选中地图时缓存，用于验证目标点是否在地图内）──
    _map_width: int = 0           # 像素宽度
    _map_height: int = 0          # 像素高度
    _map_resolution: float = 0.0  # 米/像素
    _map_origin_x: float = 0.0    # 地图原点 x (米)
    _map_origin_y: float = 0.0    # 地图原点 y (米)

    # ── 原点标定状态 ──
    _origin_required: bool = True  # 切换地图后为 True，标定原点后为 False
    # 启动时从状态文件恢复了"已标定"(origin_required=False) → 置本标记，
    # 待首次收到 /lightning/confidence 才确认有效（见 ros_twist._check_confidence_timeout）：
    # 后端重启不重启 lightning，定位仍在，不该要求重新标原点；但整机断电后
    # lightning 冷启动(未收 /initialpose 不发置信度)，此时恢复的"已标定"不成立。
    _origin_verify_pending: bool = False

    # ── 多端同步（急停锁存 / 地图视角朝向）──
    _estop_active: bool = False      # 急停锁存：True=急停中, False=正常（仅运行时，重启不恢复）
    _map_view_yaw_deg: float = 0.0   # 地图 2D 视角朝向（度），客户端旋转后上报，供其它客户端对齐

    # ── 连接 ──
    _connected_clients: list[Any] = field(default_factory=list)

    # ── 底盘状态 ──（由 twist_node 回调写入）
    _chassis_soc: int = 0           # 电池电量百分比
    _chassis_voltage: float = 0.0   # 电池总电压
    _chassis_current: float = 0.0   # 电池电流
    _chassis_capacity: float = 0.0  # 剩余容量 Ah
    _chassis_charging: bool = False # 是否充电中
    _charge_conflict: bool = False  # 已插枪但导航/作业仍在跑（由看门狗先停任务）
    _chassis_temp_high: float = 0.0 # 电池最高温度 °C
    _chassis_temp_low: float = 0.0  # 电池最低温度 °C
    _chassis_gear: int = 0          # 档位
    _chassis_velocity: float = 0.0  # 底盘实际速度 m/s
    _chassis_steering: float = 0.0  # 转向角 度
    _chassis_brake: int = 0         # 刹车值
    _chassis_error_level: int = 0   # 故障等级（0=正常）

    # ── 升降平台 ──
    _lift_state: int = 0            # 0=停止, 1=升起中, 2=下降中

    # ── 作业机专用：VFD 磨片电机 ──
    _vfd_cmd: str = "stop"          # "fwd" / "stop"
    _vfd_target_speed: float = float(VFD_SPEED_DEFAULT)  # 设定转速 RPM（默认值唯一来源 vfd_hw）
    _vfd_target_freq: float = 0.0   # 设定频率 Hz
    _vfd_run_status: str = "STOP"   # RUN / STOP / FAULT
    _vfd_bus_voltage: float = 0.0   # 母线电压 V
    _vfd_current: float = 0.0       # 电机电流 A
    _vfd_run_speed: float = 0.0     # 实际转速 RPM

    # ── 作业机专用：辅助设备开关（磨盘升降/洒水/风机/灯光）──
    _aux_grind_lift: bool = False
    _aux_water: bool = False
    _aux_fan: bool = False
    _aux_light: bool = False

    # ── 作业机专用：路径方案 + 作业参数 ──
    _path_variant: int = 0          # 0~23（0~7 弓字与主控一致；8~15 螺旋；16~23 错位交错光栅）
    _edge_sweep: bool = False       # 贴边补扫：主路径完成后沿边界补扫一圈
    _working_width: float = 2.0     # 作业宽度 m
    _robot_width: float = 2.5       # 机器人宽度 m
    _work_speed: float = 0.05       # 作业巡航速度 m/s (对应 path_follower 参数 vx)
    _turn_speed: float = 0.08       # 作业转向角速度 rad/s (对应 path_follower 参数 rotate_angular)
    _obstacle_mode: str = "stop"    # 停障开关: "stop"=开(默认) / "off"=关。2026-09-28 起语义
                                    #   由「避障模式」改为开/关(detour 绕障已停用)。事实来源是
                                    #   执行端 /obstacle_status 回执, 由 ros_twist 镜像到本字段
                                    #   (作业收尾车机会自动复位为 stop, 见 region_server
                                    #   ._reset_obstacle_mode); App 自动页「避障」行按它回填 chip
    _servo_mode: str = "manual"     # "manual" 手动 / "auto" 自动（话题 /mode，grinder_remote 订阅）
    _segment_progress: str = ""     # 段进度文本 "3/12 已完成 25%"
    _job_state: str = "idle"        # 作业状态 (车机 /job_state): idle/ready/running/paused
                                    #   idle=无路径; ready=有路径未开始; running=执行中;
                                    #   paused=停止后可续。App 据此显示"已暂停"与"继续作业"
    _resume_interrupted: bool = False  # load_from_json 判定的"上次作业被断电/重启打断"
                                    #   (乐观判定, 与车机 job_state 一起构成 resume_pending)
    _ndt_confidence_raw: float = 0.0  # Lightning NDT 原始分 0~5
    # ── NDT 置信度防抖状态（set_ndt_confidence/reset_ndt_confidence 维护）──
    _ndt_conf_damped: float = 0.0     # 防抖后的置信度原始分（写入 _ndt_confidence_raw 的值）
    _ndt_conf_damped_t: float = 0.0   # 上次防抖更新时间戳
    _NDT_CONF_DECAY_PER_SEC: float = 0.1  # 下降限速：每秒最多降 0.1 原始分（约 3.0→2.0 需 10s）
    _ndt_confidence_instant: float = 0.0
    _ndt_confidence_instant_ts: float = 0.0
    _loc_status: int | None = None
    _loc_status_seen_ts: float = 0.0
    _robot_seen: bool = False       # 是否已收到 odom（主控 robot_seen，开始导航硬门槛之一）
    _full_path_pts: list = field(default_factory=list)      # 完整路径点 [[x,y],...]（/full_path Marker）
    _full_path_variant: int = -1     # 已生成路径的 variant（避免重复生成）
    _segment_labels: list = field(default_factory=list)     # 段标签 [(idx,x,y),...]（/segment_labels MarkerArray）
    _vfd_status_str: str = ""        # VFD 运行状态文本（/vfd/status String，主控用 String）
    _region_polygon: list = field(default_factory=list)     # 框选区域多边形 [[x,y,z],...]（模拟模式生成 full_path 用）
    _region_stats: dict | None = None  # 最近一次框选区域的估算统计（estimate_region_stats 结果，WS 推送/回填用）

    # ── 轮速（/wheel_rpm Float32MultiArray: [左轮, 右轮]）──
    _wheel_rpm: list = field(default_factory=lambda: [0.0, 0.0])

    # ── 左右电机反馈（/grinder/left_speed|right_speed|left_fault|right_fault Int16）──
    _grinder_left_speed: float = 0.0
    _grinder_right_speed: float = 0.0
    _grinder_left_fault: int = 0
    _grinder_right_fault: int = 0

    # ── 作业电机电气反馈（/grinder/* 新接口 Int16，Modbus 0x401D~0x4023）──
    _grinder_left_voltage: float = 0.0    # 左电机电压 V
    _grinder_right_voltage: float = 0.0   # 右电机电压 V
    _grinder_left_current: float = 0.0    # 左电机输出电流 A
    _grinder_right_current: float = 0.0   # 右电机输出电流 A
    _grinder_bus_voltage: float = 0.0     # 变频器母线电压 V
    _grinder_vfd_current: float = 0.0     # 变频器输出电流 A
    _grinder_disc_rpm: float = 0.0        # 作业电机转速 RPM

    # ── 统计 ──
    _message_count: int = 0
    _start_time: float = field(default_factory=time.time)

    # 线程锁（RLock 允许同一线程重入，因为持久化方法会在锁内被调用）
    _lock: threading.RLock = field(default_factory=threading.RLock, repr=False)

    # ──────────────── 模式（互斥切换） ────────────────

    @property
    def robot_mode(self) -> RobotMode:
        with self._lock:
            return self._robot_mode

    @property
    def robot_mode_str(self) -> str:
        """返回字符串形式，方便 JSON 序列化"""
        with self._lock:
            return self._robot_mode.value

    def set_mode(self, mode: RobotMode) -> bool:
        """
        切换机器人模式，自动清理被退出模式的状态。

        规则：
          - IDLE ↔ 其他模式（manual/mapping/navigation）双向切换
          - 非 IDLE 模式之间不能直接切换，必须先回到 IDLE
          - 充电中不能切换到非 IDLE 模式（禁止导航、建图、手动操作）
        返回 True 表示切换成功，False 表示模式相同无需切换。
        """
        with self._lock:
            if self._robot_mode == mode:
                return False
            # 充电中不能切换到非 IDLE 模式
            if self._chassis_charging and mode != RobotMode.IDLE:
                return False
            # 非 IDLE/CHARGING 模式之间不能直接切换
            if self._robot_mode not in (RobotMode.IDLE, RobotMode.CHARGING) and mode != RobotMode.IDLE:
                return False
            old_mode = self._robot_mode
            # 退出旧模式：清理旧模式的状态
            if old_mode in (RobotMode.NAVIGATION, RobotMode.JOB):
                self._nav_active = False
                self._nav_stage = "idle"
                self._command_linear = 0.0
                self._command_angular = 0.0
            elif old_mode == RobotMode.MAPPING:
                pass
            elif old_mode == RobotMode.MANUAL:
                self._command_linear = 0.0
                self._command_angular = 0.0
            # 进入新模式
            self._robot_mode = mode
            self._auto_save()
            return True

    # ──────────────── 运行状态管理 ────────────────

    @property
    def robot_status(self) -> RobotStatus:
        with self._lock:
            return self._robot_status

    @property
    def robot_status_str(self) -> str:
        with self._lock:
            return self._robot_status.value

    @property
    def robot_status_reason(self) -> str:
        with self._lock:
            return self._robot_status_reason

    def set_online(self) -> None:
        """标记机器人在线"""
        with self._lock:
            self._robot_status = RobotStatus.ONLINE
            self._robot_status_reason = ""
            self._auto_save()

    def set_offline(self, reason: str = "ROS 已关闭") -> None:
        """标记机器人离线"""
        with self._lock:
            self._robot_status = RobotStatus.OFFLINE
            self._robot_status_reason = reason
            self._auto_save()

    def set_abnormal(self, reason: str) -> None:
        """标记机器人异常"""
        with self._lock:
            self._robot_status = RobotStatus.ABNORMAL
            self._robot_status_reason = reason
            self._auto_save()

    # ════════════════ 属性访问器（线程安全 — 使用 _locked_prop 工厂） ════════════════

    # ── 指令速度 ──
    command_linear = _locked_prop('_command_linear', doc='线速度指令')
    command_angular = _locked_prop('_command_angular', doc='角速度指令')

    def set_command(self, linear: float, angular: float) -> None:
        """同时设置线速度和角速度（一次加锁）"""
        with self._lock:
            self._command_linear = linear
            self._command_angular = angular

    # ── 里程计 ──
    odom_x = _locked_prop('_odom_x', cast=float)
    odom_y = _locked_prop('_odom_y', cast=float)
    odom_yaw = _locked_prop('_odom_yaw', cast=float)
    odom_linear = _locked_prop('_odom_linear', cast=float)
    odom_angular = _locked_prop('_odom_angular', cast=float)
    total_distance = _locked_prop('_total_distance', cast=float)

    def add_distance(self, delta: float) -> None:
        with self._lock:
            self._total_distance += delta

    # ── map 帧位置（由 TF 回调写入）──
    map_x = _locked_prop('_map_x', cast=float)
    map_y = _locked_prop('_map_y', cast=float)
    map_yaw = _locked_prop('_map_yaw', cast=float)
    map_pose_available = _locked_prop('_map_pose_available', cast=bool)

    slam_start_x = _locked_prop('_slam_start_x', cast=float)
    slam_start_y = _locked_prop('_slam_start_y', cast=float)
    slam_start_yaw = _locked_prop('_slam_start_yaw', cast=float)

    # ── 导航 ──
    nav_strategy = _locked_prop('_nav_strategy')
    nav_active = _locked_prop('_nav_active', cast=bool)
    nav_stage = _locked_prop('_nav_stage')
    nav_feedback_time = _locked_prop_ro('_nav_feedback_time')
    nav_goal_x = _locked_prop('_nav_goal_x', cast=float)
    nav_goal_y = _locked_prop('_nav_goal_y', cast=float)
    nav_result_msg = _locked_prop('_nav_result_msg')

    def begin_job(self, stage: str = "running", servo="auto") -> None:
        """标记一次自动作业/续打开始：切入 JOB 模式（"路径中"）并置 nav_active。

        顶层模式必须跟着进 JOB —— 否则作业期间 robot_mode 还是 idle，App 状态栏
        显示"空闲"、手动摇杆/建图入口的门禁也全部按空闲放行，状态直接打架。
        只在 IDLE/JOB 时接管（已在导航/建图/充电中不抢模式，由上层门禁先拦）。
        """
        if servo is not None:
            self.servo_mode = servo
        # 作业真正开起来 → 上次中断留下的"待用户确认"标记作废(App 弹框已消费)
        self._resume_interrupted = False
        self.nav_active = True
        self.nav_stage = stage
        with self._lock:
            if self._robot_mode in (RobotMode.IDLE, RobotMode.JOB):
                self._robot_mode = RobotMode.JOB
            self._auto_save()

    def end_job(self, stage: str = "idle", servo="manual") -> None:
        """标记作业/续打结束：置 nav_active=False 并把 JOB 模式回 IDLE（servo=None 时不动）。"""
        if servo is not None:
            self.servo_mode = servo
        self.nav_active = False
        self.nav_stage = stage
        with self._lock:
            if self._robot_mode == RobotMode.JOB:
                self._robot_mode = RobotMode.IDLE
            self._auto_save()

    def clear_resume_pending(self) -> None:
        """消费掉"上次作业被中断"的待确认标记（用户选了放弃 / 手动结束作业）"""
        self._resume_interrupted = False
        with self._lock:
            self._auto_save()

    def _recompute_nav_geometry(self) -> None:
        """重算距目标点距离 / 目标方位角 / 角度偏差（调用方须持有 self._lock）"""
        dx = self._nav_goal_x - self._map_x
        dy = self._nav_goal_y - self._map_y
        self._nav_distance = math.sqrt(dx * dx + dy * dy)
        target_angle = math.atan2(dy, dx)
        self._nav_target_angle = target_angle
        self._nav_angle_error = _normalize_angle(target_angle - self._map_yaw)

    def update_robot_nav_start(self, goal_x: float = 0.0, goal_y: float = 0.0) -> bool:
        """导航开始：标记导航中（发送指令前调用，只能在 IDLE 模式启动）"""
        with self._lock:
            if self._robot_mode != RobotMode.IDLE and self._robot_mode != RobotMode.NAVIGATION:
                return False
            self._robot_mode = RobotMode.NAVIGATION
            self._nav_active = True
            self._nav_goal_x = goal_x
            self._nav_goal_y = goal_y
            self._nav_stage = "rotating"
            self._nav_start_time = time.time()
            self._nav_obstacle_detected = False
            self._nav_obstacle_distance = 0.0
            self._nav_obstacle_direction = ""
            self._nav_progress = 0
            self._nav_action_stage = ""
            self._nav_feedback_time = time.time()
            self._nav_result_msg = ""
            # 计算初始距离和角度偏差
            self._recompute_nav_geometry()
        self._force_broadcast = True
        return True

    def update_robot_nav_step(self, progress: int = 0, fb: dict | None = None) -> None:
        """导航进行中：更新进度、距离、反馈数据和反馈时间戳（收到正常 feedback 时调用）"""
        with self._lock:
            self._nav_progress = progress
            self._nav_feedback_time = time.time()
            # 计算距目标点剩余距离和角度偏差
            self._recompute_nav_geometry()
            if fb:
                if "obstacle_detected" in fb:
                    self._nav_obstacle_detected = bool(fb["obstacle_detected"])
                if "obstacle_distance" in fb:
                    self._nav_obstacle_distance = float(fb["obstacle_distance"])
                if "obstacle_direction" in fb:
                    self._nav_obstacle_direction = str(fb["obstacle_direction"])
                if "stage" in fb:
                    self._nav_action_stage = str(fb["stage"])
            self._auto_save()

    def set_obstacle_status(self, detected: bool, distance: float = 0.0) -> None:
        """写入执行端上报的避障状态（nav/region feedback 透传）

        nav_obstacle_detected/distance 只有 getter（_locked_prop_ro），且原本仅由
        导航的 update_robot_nav_step 更新；区域作业走 _watch_job 的 feedback，
        不经那条路径 → 作业中停障 App 永远看不到。故新增此带锁写入口。
        """
        with self._lock:
            changed = self._nav_obstacle_detected != bool(detected)
            self._nav_obstacle_detected = bool(detected)
            self._nav_obstacle_distance = float(distance)
        if changed:
            # 状态翻转立即推一次 WS: 停障是时效性事件, 不能等周期广播
            self._force_broadcast = True

    def update_robot_nav_finish(self, msg: str = "到达目标点") -> None:
        """导航到达结束：设置 arrived 状态并切回 IDLE（一次加锁）"""
        with self._lock:
            self._nav_active = False
            self._nav_stage = "arrived"
            self._nav_feedback_time = 0.0
            self._nav_distance = 0.0
            self._nav_angle_error = 0.0
            self._nav_target_angle = 0.0
            self._nav_start_time = 0.0
            self._nav_result_msg = msg
            self._command_linear = 0.0
            self._command_angular = 0.0
            if self._robot_mode == RobotMode.NAVIGATION:
                self._robot_mode = RobotMode.IDLE
        self._force_broadcast = True

    def update_robot_nav_cancel(self) -> None:
        """导航取消：回到 IDLE 模式（一次加锁）"""
        with self._lock:
            self._nav_active = False
            self._nav_stage = "idle"
            self._nav_feedback_time = 0.0
            self._nav_distance = 0.0
            self._nav_angle_error = 0.0
            self._nav_target_angle = 0.0
            self._nav_start_time = 0.0
            self._nav_result_msg = ""
            self._command_linear = 0.0
            self._command_angular = 0.0
            if self._robot_mode == RobotMode.NAVIGATION:
                self._robot_mode = RobotMode.IDLE
        self._force_broadcast = True

    def update_robot_nav_err(self, msg: str = "") -> None:
        """导航失败/超时：标记 failed 并切回 IDLE（一次加锁）"""
        with self._lock:
            self._nav_active = False
            self._nav_stage = "failed"
            self._nav_feedback_time = 0.0
            self._nav_distance = 0.0
            self._nav_angle_error = 0.0
            self._nav_target_angle = 0.0
            self._nav_start_time = 0.0
            self._nav_result_msg = msg
            self._command_linear = 0.0
            self._command_angular = 0.0
            if self._robot_mode == RobotMode.NAVIGATION:
                self._robot_mode = RobotMode.IDLE
        self._force_broadcast = True

    # ════════════════════ 建图生命周期 ════════════════════

    @property
    def map_feedback_time(self) -> float:
        with self._lock:
            return self._map_feedback_time

    @map_feedback_time.setter
    def map_feedback_time(self, value: float) -> None:
        """线程安全写入；0.0=未建图，>0=最近一次建图 feedback 时间戳"""
        with self._lock:
            self._map_feedback_time = float(value)

    def update_robot_map_err(self) -> None:
        """建图失败/超时：切回 IDLE"""
        with self._lock:
            self._map_feedback_time = 0.0
            if self._robot_mode == RobotMode.MAPPING:
                self._robot_mode = RobotMode.IDLE
        self._force_broadcast = True

    def get_nav_cache(self) -> tuple[float, float, float]:
        """读取缓存的距离/角度（由 get_nav_status 等调用）"""
        with self._lock:
            return self._nav_distance, self._nav_angle_error, self._nav_target_angle

    @property
    def nav_elapsed(self) -> float:
        """导航已耗时（秒），未导航时返回 0"""
        with self._lock:
            if self._nav_start_time <= 0 or not self._nav_active:
                return 0.0
            return time.time() - self._nav_start_time

    # ── 导航避障反馈 ──

    nav_obstacle_detected = _locked_prop_ro('_nav_obstacle_detected')
    nav_obstacle_distance = _locked_prop_ro('_nav_obstacle_distance')
    nav_obstacle_direction = _locked_prop_ro('_nav_obstacle_direction')
    nav_progress = _locked_prop_ro('_nav_progress')
    nav_action_stage = _locked_prop_ro('_nav_action_stage')

    # 建图（is_mapping 是 robot_mode 的便捷属性）
    @property
    def is_mapping(self) -> bool:
        with self._lock:
            return self._robot_mode == RobotMode.MAPPING

    slam_server_online = _locked_prop('_slam_server_online', cast=bool)
    map_save_path = _locked_prop('_map_save_path')
    selected_map = _locked_prop_autosave('_selected_map')
    selected_map_display_name = _locked_prop_autosave('_selected_map_display_name')

    # ── 地图元数据 ──
    map_width = _locked_prop('_map_width', cast=int)
    map_height = _locked_prop('_map_height', cast=int)
    map_resolution = _locked_prop('_map_resolution', cast=float)
    map_origin_x = _locked_prop('_map_origin_x', cast=float)
    map_origin_y = _locked_prop('_map_origin_y', cast=float)
    # 标定原点/切图后必须立即落盘：该标记决定重启后是否要求重标原点，
    # 用普通 autosave 的 5s 防抖会被后续写入顶掉（防抖是"跳过"而非"延后"），
    # 故绕过防抖强制写一次
    @property
    def origin_required(self) -> bool:
        with self._lock:
            return self._origin_required

    @origin_required.setter
    def origin_required(self, value) -> None:
        with self._lock:
            self._origin_required = bool(value)
            self._last_save_time = 0.0  # 解除防抖，确保本次一定写盘
            self._auto_save()

    origin_verify_pending = _locked_prop('_origin_verify_pending', cast=bool)

    # 急停锁存 / 地图视角朝向：多端同步用的运行时状态，**不落盘**
    # （重启后急停锁存不应自动恢复，视角由客户端重新上报）
    @property
    def estop_active(self) -> bool:
        with self._lock:
            return self._estop_active

    @estop_active.setter
    def estop_active(self, value) -> None:
        with self._lock:
            self._estop_active = bool(value)

    @property
    def map_view_yaw_deg(self) -> float:
        with self._lock:
            return self._map_view_yaw_deg

    @map_view_yaw_deg.setter
    def map_view_yaw_deg(self, value) -> None:
        with self._lock:
            self._map_view_yaw_deg = float(value)

    def set_map_metadata(self, width: int, height: int, resolution: float, origin_x: float, origin_y: float) -> None:
        """批量设置地图元数据（选中/加载地图时调用）"""
        with self._lock:
            self._map_width = width
            self._map_height = height
            self._map_resolution = resolution
            self._map_origin_x = origin_x
            self._map_origin_y = origin_y

    def set_selected_map(self, name: str, display_name: str = "") -> None:
        """设置选中地图，同时缓存显示名称（自动从地图 boundary 读取，或回退为 name）"""
        resolved_display_name = display_name
        if not resolved_display_name and name:
            try:
                from ..core.ros_slam import _read_map_display_name
                from ..config import MAP_SAVE_DIR
                map_path = self._map_save_path or MAP_SAVE_DIR
                map_dir = os.path.join(map_path, name)
                resolved_display_name = _read_map_display_name(map_dir, name)
            except Exception:
                resolved_display_name = name
        with self._lock:
            self._selected_map = name
            self._selected_map_display_name = resolved_display_name or name
            self._origin_required = True  # 切换地图后需要重新标定原点
            self._last_save_time = 0.0    # 解除防抖：该标记必须立刻落盘
            self._auto_save()

    # 连接
    @property
    def client_count(self) -> int:
        with self._lock:
            return len(self._connected_clients)

    def add_client(self, ws: Any) -> None:
        with self._lock:
            self._connected_clients.append(ws)
            self._reset_snapshot = True    # 标记：有新客户端，下次广播需发全量

    def remove_client(self, ws: Any) -> None:
        with self._lock:
            if ws in self._connected_clients:
                self._connected_clients.remove(ws)

    def get_clients_snapshot(self) -> list[Any]:
        """获取客户端列表快照（用于广播遍历）"""
        with self._lock:
            return list(self._connected_clients)

    # 统计
    message_count = _locked_prop_ro('_message_count')

    def increment_message_count(self) -> None:
        with self._lock:
            self._message_count += 1

    @property
    def start_time(self) -> float:
        return self._start_time  # 不可变，无需锁

    @property
    def uptime_seconds(self) -> float:
        return time.time() - self._start_time

    # ──────────────── 底盘状态 ────────────────

    chassis_soc = _locked_prop_ro('_chassis_soc')
    chassis_voltage = _locked_prop_ro('_chassis_voltage')
    chassis_current = _locked_prop_ro('_chassis_current')
    chassis_gear = _locked_prop_ro('_chassis_gear')
    chassis_velocity = _locked_prop_ro('_chassis_velocity')
    chassis_steering = _locked_prop_ro('_chassis_steering')
    chassis_brake = _locked_prop_ro('_chassis_brake')
    chassis_error_level = _locked_prop_ro('_chassis_error_level')
    is_charging = _locked_prop_ro('_chassis_charging')
    charge_conflict = _locked_prop_ro('_charge_conflict')

    # ── 升降平台 ──

    lift_state = _locked_prop('_lift_state', cast=int)

    def get_lift_snapshot(self) -> dict[str, int]:
        """获取升降状态快照"""
        with self._lock:
            return {"state": self._lift_state}

    # ── 作业机专用：VFD 磨片电机 ──

    vfd_cmd = _locked_prop('_vfd_cmd')
    vfd_target_speed = _locked_prop('_vfd_target_speed', cast=float)
    vfd_target_freq = _locked_prop('_vfd_target_freq', cast=float)
    vfd_run_status = _locked_prop('_vfd_run_status')
    vfd_bus_voltage = _locked_prop('_vfd_bus_voltage', cast=float)
    vfd_current = _locked_prop('_vfd_current', cast=float)
    vfd_run_speed = _locked_prop('_vfd_run_speed', cast=float)

    # 左右电机反馈（/grinder/* Int16，servo_node 发布）
    grinder_left_speed = _locked_prop('_grinder_left_speed', cast=float)
    grinder_right_speed = _locked_prop('_grinder_right_speed', cast=float)
    grinder_left_fault = _locked_prop('_grinder_left_fault', cast=int)
    grinder_right_fault = _locked_prop('_grinder_right_fault', cast=int)

    # 作业电机电气反馈（/grinder/* 新接口 Int16，Modbus 0x401D~0x4023）
    grinder_left_voltage = _locked_prop('_grinder_left_voltage', cast=float)
    grinder_right_voltage = _locked_prop('_grinder_right_voltage', cast=float)
    grinder_left_current = _locked_prop('_grinder_left_current', cast=float)
    grinder_right_current = _locked_prop('_grinder_right_current', cast=float)
    grinder_bus_voltage = _locked_prop('_grinder_bus_voltage', cast=float)
    grinder_vfd_current = _locked_prop('_grinder_vfd_current', cast=float)
    grinder_disc_rpm = _locked_prop('_grinder_disc_rpm', cast=float)

    def set_vfd_cmd(self, cmd: str) -> None:
        """设置 VFD 命令并更新模拟运行状态（具体数值计算由 simulation 模块统一维护）"""
        # 延迟导入避免循环：simulation 依赖 robot_state 单例
        from .simulation import calc_vfd_run_values

        with self._lock:
            self._vfd_cmd = cmd
            run_status, run_speed, voltage, current = calc_vfd_run_values(
                self._vfd_target_speed, cmd
            )
            self._vfd_run_status = run_status
            self._vfd_run_speed = run_speed
            self._vfd_bus_voltage = voltage
            self._vfd_current = current

    def set_vfd_speed(self, rpm: float) -> None:
        """设置 VFD 转速（模拟模式下直接生效）"""
        with self._lock:
            self._vfd_target_speed = float(rpm)
            if self._vfd_cmd == "fwd":
                self._vfd_run_speed = float(rpm)

    def set_vfd_freq(self, freq: float) -> None:
        with self._lock:
            self._vfd_target_freq = float(freq)

    def get_vfd_snapshot(self) -> dict:
        with self._lock:
            # 新接口优先：/grinder/bus_voltage、/grinder/vfd_current、/grinder/disc_rpm 有数据时覆盖旧 /vfd/* 话题
            bus_v = self._grinder_bus_voltage if self._grinder_bus_voltage else self._vfd_bus_voltage
            cur = self._grinder_vfd_current if self._grinder_vfd_current else self._vfd_current
            disc_rpm = self._grinder_disc_rpm if self._grinder_disc_rpm else self._vfd_run_speed
            return {
                "cmd": self._vfd_cmd,
                "target_speed_rpm": self._vfd_target_speed,
                "target_freq_hz": self._vfd_target_freq,
                "status": self._vfd_run_status,
                "bus_voltage_v": bus_v,
                "current_a": cur,
                "run_speed_rpm": disc_rpm,
                # 左右电机反馈（/grinder/* Int16）
                "left_speed_rpm": self._grinder_left_speed,
                "right_speed_rpm": self._grinder_right_speed,
                "left_fault": self._grinder_left_fault,
                "right_fault": self._grinder_right_fault,
                # 作业电机电气反馈（/grinder/* 新接口 Int16）
                "left_voltage_v": self._grinder_left_voltage,
                "right_voltage_v": self._grinder_right_voltage,
                "left_current_a": self._grinder_left_current,
                "right_current_a": self._grinder_right_current,
                "disc_rpm": disc_rpm,
            }

    # ── 作业机专用：辅助设备开关（磨盘升降/洒水/风机/灯光）──

    aux_grind_lift = _locked_prop('_aux_grind_lift', cast=bool)
    aux_water = _locked_prop('_aux_water', cast=bool)
    aux_fan = _locked_prop('_aux_fan', cast=bool)
    aux_light = _locked_prop('_aux_light', cast=bool)
    region_stats = _locked_prop('_region_stats')

    def get_region_stats(self) -> dict | None:
        """获取最近一次框选区域的估算统计（无区域时返回 None）"""
        with self._lock:
            return dict(self._region_stats) if self._region_stats else None

    def get_aux_snapshot(self) -> dict:
        """获取 4 个辅助开关状态"""
        with self._lock:
            return {
                "grind_lift": self._aux_grind_lift,
                "water": self._aux_water,
                "fan": self._aux_fan,
                "light": self._aux_light,
            }

    def get_io_status(self) -> dict:
        """生成 IO 状态表（DO 数字输出 / DI 数字输入）

        模拟映射：取值从当前状态字段推导，供状态页展示；
        真实硬件接入后由 IO 板话题回写后同样走此结构。
        """
        with self._lock:
            _online = self._robot_status == RobotStatus.ONLINE
            _lift_up = self._lift_state == 1    # 1=升起中 → 上限位
            _lift_down = self._lift_state == 2  # 2=下降中 → 下限位
            _vfd_running = self._vfd_run_status == "RUN"
            do = [
                {"name": "DO02", "label": "打磨升降", "value": self._aux_grind_lift},
                {"name": "DO03", "label": "风扇开关", "value": self._aux_fan},
                {"name": "DO04", "label": "吸尘", "value": self._aux_fan},
                {"name": "DO05", "label": "洒水", "value": self._aux_water},
                {"name": "DO06", "label": "开机", "value": _online},
                {"name": "DO07", "label": "电源", "value": self._chassis_charging},
                {"name": "DO08", "label": "收线", "value": False},
                {"name": "DO09", "label": "急停", "value": False},   # 暂无急停标志字段，默认 false
                {"name": "DO10", "label": "打灰", "value": _vfd_running},
                {"name": "DO11", "label": "灯光", "value": self._aux_light},
            ]
            di = [
                {"name": "DI01", "label": "急停1", "value": False},  # 暂无急停标志字段，默认 false
                {"name": "DI02", "label": "急停2", "value": False},
                {"name": "DI03", "label": "绿色按钮", "value": False},
                {"name": "DI04", "label": "开机", "value": _online},
                {"name": "DI05", "label": "定位", "value": self._map_pose_available},
                {"name": "DI06", "label": "下限位", "value": _lift_down},
                {"name": "DI07", "label": "上限位", "value": _lift_up},
                {"name": "DI08", "label": "下降", "value": _lift_down},
                {"name": "DI09", "label": "检测", "value": True},
                {"name": "DI10", "label": "安全触边", "value": self._nav_obstacle_detected},
                {"name": "DI11", "label": "左触边", "value": False},
                {"name": "DI12", "label": "右触边", "value": False},
                {"name": "DI13", "label": "打灰电机有电流", "value": self._vfd_current > 1.0},
            ]
            return {"do": do, "di": di}

    # ── 作业机专用：路径方案 + 作业参数 ──

    path_variant = _locked_prop_autosave('_path_variant', cast=int)
    edge_sweep = _locked_prop_autosave('_edge_sweep', cast=bool)
    working_width = _locked_prop_autosave('_working_width', cast=float)
    robot_width = _locked_prop_autosave('_robot_width', cast=float)
    work_speed = _locked_prop_autosave('_work_speed', cast=float)
    turn_speed = _locked_prop_autosave('_turn_speed', cast=float)
    obstacle_mode = _locked_prop_autosave('_obstacle_mode')
    servo_mode = _locked_prop_autosave('_servo_mode')
    segment_progress = _locked_prop('_segment_progress')
    job_state = _locked_prop('_job_state')
    ndt_confidence_raw = _locked_prop('_ndt_confidence_raw', cast=float)
    ndt_confidence_instant = _locked_prop('_ndt_confidence_instant', cast=float)
    ndt_confidence_instant_ts = _locked_prop('_ndt_confidence_instant_ts', cast=float)
    loc_status = _locked_prop('_loc_status')
    robot_seen = _locked_prop('_robot_seen', cast=bool)

    def set_loc_status(self, status: int) -> None:
        with self._lock:
            self._loc_status = int(status)
            self._loc_status_seen_ts = time.monotonic()

    def localization_state(self, max_age_s: float = 3.0) -> tuple[str, str]:
        """Return ``(state, source)`` from Lightning's authoritative status."""
        now = time.monotonic()
        with self._lock:
            if self._loc_status is not None and self._loc_status_seen_ts > 0.0:
                if now - self._loc_status_seen_ts > max_age_s:
                    return "lost", "none"
                if self._loc_status == 2:
                    return "healthy", "lidar"
                if self._loc_status == 3:
                    return "degraded", "dr"
                if self._loc_status == 1:
                    return "initializing", "lidar"
                return "lost", "none"
            if self._map_pose_available and self._ndt_confidence_instant > 0.0:
                return "healthy", "lidar_legacy"
            return "lost", "none"

    def localization_ok(self, max_age_s: float = 3.0) -> bool:
        return self.localization_state(max_age_s=max_age_s)[0] == "healthy"

    @property
    def resume_pending(self) -> bool:
        """是否有"上次作业被中断、待用户确认继续/放弃"的现场。

        两个来源任取其一（只读组合量，不落盘）：
          - 后端乐观判定 `_resume_interrupted`：落盘的 nav_stage 是 running/resuming，
            说明上次是"作业执行中"被断电/重启打断的（见 load_from_json）；
          - 车机实况 `job_state == "paused"`：segment_planner 从断点恢复现场后会重发
            paused（/job_state 是 TRANSIENT_LOCAL，后端重新订阅即能收到）。
        只认这两个，不认 ready —— 仅框选/切方案生成的路径不该弹"是否继续作业"。
        """
        return bool(self._resume_interrupted) or self.job_state == "paused"

    def set_ndt_confidence(self, raw: float) -> None:
        """防抖写入 NDT 置信度原始分：上升立即跟随，下降限速衰减。

        目的：抗物理干扰（雷达遮挡/粉尘/打滑等导致的瞬时掉分），
        避免定位/作业时置信度"慢慢往下掉"而频繁误判/中断。
        下降限速 _NDT_CONF_DECAY_PER_SEC 原始分/秒；持续真实退化仍会最终跟随。
        """
        with self._lock:
            now = time.time()
            raw = float(raw)
            self._ndt_confidence_instant = raw
            self._ndt_confidence_instant_ts = now
            if self._ndt_conf_damped_t <= 0:
                damped = raw
            elif raw >= self._ndt_conf_damped:
                damped = raw
            else:
                dt = max(0.0, now - self._ndt_conf_damped_t)
                damped = max(raw, self._ndt_conf_damped - self._NDT_CONF_DECAY_PER_SEC * dt)
            self._ndt_conf_damped = damped
            self._ndt_conf_damped_t = now
            self._ndt_confidence_raw = damped
            # 收到有效置信度 = 定位确实在工作 → 启动时恢复的"已标定"确认有效
            self._origin_verify_pending = False

    def reset_ndt_confidence(self) -> None:
        """重置 NDT 置信度（重新定位时调用）：同步归零防抖状态，避免旧值误判"""
        with self._lock:
            self._ndt_conf_damped = 0.0
            self._ndt_conf_damped_t = 0.0
            self._ndt_confidence_raw = 0.0
            self._ndt_confidence_instant = 0.0
            self._ndt_confidence_instant_ts = 0.0

    vfd_status_str = _locked_prop('_vfd_status_str')
    full_path_pts = _locked_prop('_full_path_pts')
    full_path_variant = _locked_prop('_full_path_variant', cast=int)
    segment_labels = _locked_prop('_segment_labels')
    region_polygon = _locked_prop('_region_polygon')

    def set_full_path(self, pts: list) -> None:
        """写入完整路径点 [[x,y],...]（/full_path Marker 回调）；坐标保留 2 位小数

        列表元素可为 None：表示被障碍物截断的段边界（模拟模式路径裁剪产生），
        前端绘制时在此断开折线；广播 JSON 序列化为 null 原样透传。
        路径属"断电重启要回填"的作业现场，变化即强制落盘（车机开机只发一次，
        后端错过就再也没有了）。
        """
        out = []
        for p in pts:
            if p is None:
                out.append(None)
            else:
                out.append([round(float(p[0]), 2), round(float(p[1]), 2)])
        with self._lock:
            self._full_path_pts = out
            self._full_path_variant = int(self._path_variant) if out else -1
            # Path generation is an explicit UI event.  Do not wait for the
            # idle 10s heartbeat or for an unrelated grinder field to change.
            self._force_broadcast = True
        self._auto_save(force=True)

    def set_region_polygon(self, polygon: list) -> None:
        """写入框选区域多边形；只有选区真正变化时才作废旧路径。

        每次都清空会导致一个常见竞态：App 为刷新而补推同一选区时，车机可能已经先
        发布新 /full_path，后端随后又在 set_region_polygon 里把刚收到的路径清掉，
        最终只剩区域、没有规划线。
        """
        normalized = [
            [round(float(p[0]), 2), round(float(p[1]), 2)] +
            (list(p[2:]) if len(p) > 2 else [])
            for p in polygon
        ]
        with self._lock:
            region_changed = normalized != self._region_polygon
            self._region_polygon = normalized
            if region_changed:
                self._full_path_pts = []
                self._full_path_variant = -1
                # 框选/清除区域是用户动作，别的手机要尽快看到同一个区域轮廓，
                # 不能等空闲心跳（最长 10s）。锁内直接置位，避免再走 property 重复加锁。
                self._force_broadcast = True
        if region_changed:
            self._auto_save(force=True)

    def set_segment_labels(self, labels: list) -> None:
        """写入段标签 [(idx,x,y),...]（/segment_labels MarkerArray 回调）；坐标保留 2 位小数"""
        with self._lock:
            self._segment_labels = [(int(l[0]), round(float(l[1]), 2), round(float(l[2]), 2)) for l in labels]

    def set_path_variant(self, v: int) -> None:
        with self._lock:
            # 主控范围 0~7，扩展 8~23（螺旋/错位光栅），规范化到 [0,23]
            try:
                vv = int(v) % 24
            except (TypeError, ValueError):
                vv = 0
            self._path_variant = vv
            self._auto_save()

    def set_working_params(self, working_width: float | None = None, robot_width: float | None = None,
                           work_speed: float | None = None, turn_speed: float | None = None) -> None:
        with self._lock:
            if working_width is not None:
                self._working_width = float(working_width)
            if robot_width is not None:
                self._robot_width = float(robot_width)
            if work_speed is not None:
                self._work_speed = float(work_speed)
            if turn_speed is not None:
                self._turn_speed = float(turn_speed)
            self._auto_save()

    def get_param_group(self, group_key: str) -> dict:
        """读一组工艺参数（公开入口）—— 供本库内其它模块按需取用

        例：job_utils.can_start_navigation 读 grinder_1_4_3 的
        ndt_confidence_threshold。与内部 _group_values 同一实现。
        注意：这里必须是**实例方法** —— state/__init__.py 用
        ``from .robot_state import robot_state`` 把子模块名覆盖成了实例，
        所以 ``from ..state import robot_state`` 拿到的是实例而不是模块，
        模块级函数在该命名空间下访问不到。
        """
        return _group_values(group_key)

    def get_grinder_snapshot(self) -> dict:
        # 磨盘上装实时状态数据源：工艺参数（grinder_params.json，由 app 注入）+ 辅助升降开关
        _g132 = _group_values("grinder_1_3_2")
        _g135 = _group_values("grinder_1_3_5")
        _g122 = _group_values("grinder_1_2_2")
        _gear = str(_g122.get("head_pressure_gear", "auto"))
        _pressure_level = {"auto": 0, "1": 1, "2": 2, "3": 3}.get(_gear, 0)
        with self._lock:
            return {
                "path_variant": self._path_variant,
                "edge_sweep": self._edge_sweep,
                "working_width": self._working_width,
                "robot_width": self._robot_width,
                "obstacle_mode": self._obstacle_mode,
                "servo_mode": self._servo_mode,
                "segment_progress": self._segment_progress,
                "job_state": self._job_state,
                "ndt_confidence_raw": round(self._ndt_confidence_raw, 3),
                "robot_seen": self._robot_seen,
                "full_path_pts": list(self._full_path_pts),
                "full_path_variant": self._full_path_variant,
                "segment_labels": list(self._segment_labels),
                "vfd_status": self._vfd_status_str,
                "region_polygon": list(self._region_polygon),
                # ── 磨盘上装实时状态（数据源：工艺参数 + aux 升降开关）──
                # 后端仅维护磨盘升降开关（布尔），映射：开=升(复位中)，关=停止
                "head_lift_state": 1 if self._aux_grind_lift else 0,
                # 磨盘累计使用时间（h）→ 前端期望分钟
                "grinder_runtime_min": round(float(_g135.get("disc_total_hours", 0) or 0) * 60.0, 1),
                "grinder_wear_pct": round(float(_g135.get("disc_wear_stat", 0) or 0), 1),
                "pressure_level": _pressure_level,
                "current_pressure": round(float(_g132.get("grind_pressure", 0) or 0), 1),
            }

    def update_chassis_fb(self, ctrl_fb: dict | None = None, bms_fb: dict | None = None, error_fb: dict | None = None) -> None:
        """批量更新底盘反馈（twist_node 回调调用）"""
        with self._lock:
            if ctrl_fb:
                self._chassis_gear = ctrl_fb.get("gear", self._chassis_gear)
                self._chassis_velocity = ctrl_fb.get("velocity", self._chassis_velocity)
                self._chassis_steering = ctrl_fb.get("steering", self._chassis_steering)
                self._chassis_brake = ctrl_fb.get("brake", self._chassis_brake)
            if bms_fb:
                self._chassis_soc = bms_fb.get("soc", self._chassis_soc)
                self._chassis_voltage = bms_fb.get("voltage", self._chassis_voltage)
                self._chassis_current = bms_fb.get("current", self._chassis_current)
                self._chassis_capacity = bms_fb.get("capacity", self._chassis_capacity)
                self._chassis_temp_high = bms_fb.get("temp_high", self._chassis_temp_high)
                self._chassis_temp_low = bms_fb.get("temp_low", self._chassis_temp_low)
                new_charging = bms_fb.get("charging", self._chassis_charging)
                self._chassis_charging = new_charging
                # 充电流转：CHARGING 只与 IDLE 互换，且每帧同步（不只在变化时）——
                # 任务结束后回到 IDLE，下一帧 BMS 就能自动切到 CHARGING。
                # 任务进行中(NAVIGATION/JOB)不切模式：否则"充电中"会与"导航中/路径中"
                # 同时成立；改为置冲突标记，由看门狗先停任务再走正常流转。
                if self._robot_mode == RobotMode.CHARGING and not new_charging:
                    self._robot_mode = RobotMode.IDLE
                elif new_charging and self._robot_mode == RobotMode.IDLE:
                    self._robot_mode = RobotMode.CHARGING
                self._charge_conflict = bool(
                    new_charging
                    and self._robot_mode in (RobotMode.NAVIGATION, RobotMode.JOB))
            if error_fb:
                self._chassis_error_level = error_fb.get("error_fb_level", self._chassis_error_level)
            self._auto_save()

    def get_chassis_fb_snapshot(self) -> dict[str, dict]:
        """获取底盘反馈快照"""
        with self._lock:
            return {
                "ctrl_fb": {
                    "gear": self._chassis_gear,
                    "velocity": self._chassis_velocity,
                    "steering": self._chassis_steering,
                    "brake": self._chassis_brake,
                },
                "bms_fb": {
                    "soc": self._chassis_soc,
                    "voltage": self._chassis_voltage,
                    "current": self._chassis_current,
                    "capacity": self._chassis_capacity,
                    "charging": self._chassis_charging,
                    "temp_high": self._chassis_temp_high,
                    "temp_low": self._chassis_temp_low,
                },
                "error_fb": {
                    "error_fb_level": self._chassis_error_level,
                },
            }

    # ──────────────── 持久化（JSON 文件，防抖写入）───────────────

    _SAVE_INTERVAL: float = 5.0       # 写入间隔秒数
    _last_save_time: float = 0.0      # 上次实际写入时间

    @staticmethod
    def _get_state_file() -> str:
        """获取状态文件路径"""
        from ..config import DATA_DIR
        import os
        return os.path.join(DATA_DIR, "state.json")

    def _to_dict_unsafe(self) -> dict[str, Any]:
        """导出可持久化的状态字段（调用方必须持有 _lock）"""
        return {
            "robot_mode": self._robot_mode.value,
            "robot_status": self._robot_status.value,
            "robot_status_reason": self._robot_status_reason,
            "total_distance": self._total_distance,
            "nav_strategy": self._nav_strategy,
            "nav_active": self._nav_active,
            "nav_stage": self._nav_stage,
            "nav_goal_x": self._nav_goal_x,
            "nav_goal_y": self._nav_goal_y,
            "slam_server_online": self._slam_server_online,
            "map_save_path": self._map_save_path,
            "selected_map": self._selected_map,
            "selected_map_display_name": self._selected_map_display_name,
            "message_count": self._message_count,
            "start_time": self._start_time,
            # 底盘状态
            "chassis_soc": self._chassis_soc,
            "chassis_voltage": self._chassis_voltage,
            "chassis_current": self._chassis_current,
            "chassis_capacity": self._chassis_capacity,
            "chassis_charging": self._chassis_charging,
            "chassis_temp_high": self._chassis_temp_high,
            "chassis_temp_low": self._chassis_temp_low,
            "chassis_gear": self._chassis_gear,
            "chassis_velocity": self._chassis_velocity,
            "chassis_steering": self._chassis_steering,
            "chassis_brake": self._chassis_brake,
            "chassis_error_level": self._chassis_error_level,
            # 升降平台
            "lift_state": self._lift_state,
            # 作业机专用
            "vfd_cmd": self._vfd_cmd,
            "vfd_target_speed": self._vfd_target_speed,
            "vfd_target_freq": self._vfd_target_freq,
            "vfd_run_status": self._vfd_run_status,
            "vfd_bus_voltage": self._vfd_bus_voltage,
            "vfd_current": self._vfd_current,
            "vfd_run_speed": self._vfd_run_speed,
            # 作业电机电气反馈（/grinder/* 新接口 Int16）
            "grinder_left_voltage": self._grinder_left_voltage,
            "grinder_right_voltage": self._grinder_right_voltage,
            "grinder_left_current": self._grinder_left_current,
            "grinder_right_current": self._grinder_right_current,
            "grinder_bus_voltage": self._grinder_bus_voltage,
            "grinder_vfd_current": self._grinder_vfd_current,
            "grinder_disc_rpm": self._grinder_disc_rpm,
            "path_variant": self._path_variant,
            "working_width": self._working_width,
            "robot_width": self._robot_width,
            "work_speed": self._work_speed,
            "turn_speed": self._turn_speed,
            "obstacle_mode": self._obstacle_mode,
            "servo_mode": self._servo_mode,
            "segment_progress": self._segment_progress,
            "ndt_confidence_raw": self._ndt_confidence_raw,
            # 作业选区与其统计必须落盘: 后端重启后 /region/start 前的 sync_region_to_robot
            # 会拿它补推车机 —— 丢了就变成"空多边形=全图模式", 会把车机刚恢复的断点路径
            # 整个重算掉(见 utils/robot_ops.sync_region_to_robot)。
            "region_polygon": list(self._region_polygon),
            "region_stats": self._region_stats,
            # 原点标定状态必须落盘，否则 load_from_json 读不到 → 重启后恒为 True 要求重标
            "origin_required": self._origin_required,
            "wheel_rpm": list(self._wheel_rpm),
        }

    def to_dict(self) -> dict[str, Any]:
        """导出可持久化的状态字段（线程安全）"""
        with self._lock:
            return self._to_dict_unsafe()

    def snapshot(self) -> dict[str, Any]:
        """一次性快照所有状态字段（线程安全，仅一次锁操作）

        用于 WebSocket 广播等需要批量获取多个属性的场景，
        替代逐个访问属性导致的多次加锁/解锁开销。
        """
        with self._lock:
            return {
                "command_linear": self._command_linear,
                "command_angular": self._command_angular,
                "odom_x": self._odom_x,
                "odom_y": self._odom_y,
                "odom_yaw": self._odom_yaw,
                "odom_linear": self._odom_linear,
                "odom_angular": self._odom_angular,
                "total_distance": self._total_distance,
                "map_x": self._map_x,
                "map_y": self._map_y,
                "map_yaw": self._map_yaw,
                "map_pose_available": self._map_pose_available,
                "nav_strategy": self._nav_strategy,
                "nav_active": self._nav_active,
                "nav_stage": self._nav_stage,
                "nav_feedback_time": self._nav_feedback_time,
                "nav_goal_x": self._nav_goal_x,
                "nav_goal_y": self._nav_goal_y,
                "nav_progress": self._nav_progress,
                "nav_action_stage": self._nav_action_stage,
                "nav_obstacle_detected": self._nav_obstacle_detected,
                "nav_obstacle_distance": self._nav_obstacle_distance,
                "nav_obstacle_direction": self._nav_obstacle_direction,
                "nav_elapsed": self.nav_elapsed,
                "robot_mode": self._robot_mode.value,
                "robot_mode_str": self._robot_mode.value,
                "robot_status": self._robot_status.value,
                "robot_status_str": self._robot_status.value,
                "robot_status_reason": self._robot_status_reason,
                "is_mapping": self._robot_mode == RobotMode.MAPPING,
                "slam_server_online": self._slam_server_online,
                "map_save_path": self._map_save_path,
                "selected_map": self._selected_map,
                "selected_map_display_name": self._selected_map_display_name,
                "map_width": self._map_width,
                "map_height": self._map_height,
                "map_resolution": self._map_resolution,
                "map_origin_x": self._map_origin_x,
                "map_origin_y": self._map_origin_y,
                "origin_required": self._origin_required,
                "estop_active": self._estop_active,
                "map_view_yaw_deg": self._map_view_yaw_deg,
                "message_count": self._message_count,
                "start_time": self._start_time,
                "client_count": len(self._connected_clients),
                "chassis_soc": self._chassis_soc,
                "chassis_voltage": self._chassis_voltage,
                "chassis_current": self._chassis_current,
                "chassis_gear": self._chassis_gear,
                "chassis_velocity": self._chassis_velocity,
                "chassis_steering": self._chassis_steering,
                "chassis_brake": self._chassis_brake,
                "chassis_error_level": self._chassis_error_level,
                "chassis_charging": self._chassis_charging,
                "lift_state": self._lift_state,
                # 作业机专用
                "vfd_cmd": self._vfd_cmd,
                "vfd_target_speed": self._vfd_target_speed,
                "vfd_target_freq": self._vfd_target_freq,
                "vfd_run_status": self._vfd_run_status,
                "vfd_bus_voltage": self._vfd_bus_voltage,
                "vfd_current": self._vfd_current,
                "vfd_run_speed": self._vfd_run_speed,
                "path_variant": self._path_variant,
                "working_width": self._working_width,
                "robot_width": self._robot_width,
                "obstacle_mode": self._obstacle_mode,
                "servo_mode": self._servo_mode,
                "segment_progress": self._segment_progress,
                "job_state": self._job_state,
                "ndt_confidence_raw": self._ndt_confidence_raw,
                "wheel_rpm": list(self._wheel_rpm),
            }

    # ── 轮速 wheel_rpm ──
    def set_wheel_rpm(self, left: float, right: float) -> None:
        with self._lock:
            self._wheel_rpm = [float(left or 0.0), float(right or 0.0)]

    def _auto_save(self, force: bool = False) -> None:
        """关键状态变更后调用，防抖写入 JSON 文件
        在锁内收集数据，锁外执行文件 I/O 避免阻塞

        force=True 跳过节流：作业路径/选区这类"断电后必须能回填"的现场数据不常变，
        但很可能紧跟在别的状态变更之后（5s 内），走节流就永远落不了盘。
        """
        now = time.time()
        if not force and now - self._last_save_time < self._SAVE_INTERVAL:
            return  # 防抖：上次写入不足 5 秒，跳过
        # 在锁内收集数据快照（RLock 允许重入）
        with self._lock:
            data = self._to_dict_unsafe()
            self._last_save_time = now
        # 锁外执行文件 I/O
        try:
            state_file = self._get_state_file()
            with open(state_file, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception:
            logger.warning("自动保存状态到JSON文件失败")

    def load_from_json(self) -> None:
        """从 JSON 文件恢复状态"""
        try:
            state_file = self._get_state_file()
            if not os.path.exists(state_file):
                return
            with open(state_file, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception:
            logger.warning("从JSON文件加载状态失败")
            return

        if not data:
            return

        with self._lock:
            mode_map = {m.value: m for m in RobotMode}
            status_map = {s.value: s for s in RobotStatus}
            if data.get("robot_mode") in mode_map:
                self._robot_mode = mode_map[data["robot_mode"]]
            if data.get("robot_status") in status_map:
                self._robot_status = status_map[data["robot_status"]]
            self._robot_status_reason = str(data.get("robot_status_reason", ""))
            self._total_distance = float(data.get("total_distance", 0.0))
            self._nav_strategy = str(data.get("nav_strategy", "manual"))
            self._nav_active = bool(data.get("nav_active", False))
            self._nav_stage = str(data.get("nav_stage", "idle"))
            self._nav_goal_x = float(data.get("nav_goal_x", 0.0))
            self._nav_goal_y = float(data.get("nav_goal_y", 0.0))
            # ── 上次作业被断电/重启打断的判定 ──
            # 落盘时 nav_stage 是 running/resuming 说明上次是"作业执行中"退出的, 而整机
            # 断电后车机侧 path_follower 也一并停了, 作业不可能还在跑。残留的 nav_active
            # 与 JOB 模式会让 App 显示"作业中", 还会让 check_task_start_available 拒绝
            # "继续作业" —— 这里统一复位为空闲, 并置 resume_pending 供 App 弹框询问:
            #   继续 → App 调 /region/start(0x1503), 车机从断点段接着走;
            #   放弃 → App 调 /region/abort(0x1509), 作废车机现场并清掉本标记。
            if self._nav_active and self._nav_stage in ("running", "resuming"):
                self._resume_interrupted = True
                self._nav_active = False
                self._nav_stage = "idle"
                if self._robot_mode == RobotMode.JOB:
                    self._robot_mode = RobotMode.IDLE
            self._slam_server_online = bool(data.get("slam_server_online", False))
            self._map_save_path = str(data.get("map_save_path", ""))
            self._selected_map = str(data.get("selected_map", ""))
            self._selected_map_display_name = str(data.get("selected_map_display_name", ""))
            if self._selected_map and not self._selected_map_display_name:
                try:
                    from ..core.ros_slam import _read_map_display_name
                    from ..config import MAP_SAVE_DIR
                    map_path = self._map_save_path or MAP_SAVE_DIR
                    map_dir = os.path.join(map_path, self._selected_map)
                    self._selected_map_display_name = _read_map_display_name(map_dir, self._selected_map)
                except Exception:
                    self._selected_map_display_name = self._selected_map
            self._message_count = int(data.get("message_count", 0))
            self._start_time = float(data.get("start_time", self._start_time))
            # 底盘状态
            self._chassis_soc = int(data.get("chassis_soc", 0))
            self._chassis_voltage = float(data.get("chassis_voltage", 0.0))
            self._chassis_current = float(data.get("chassis_current", 0.0))
            self._chassis_capacity = float(data.get("chassis_capacity", 0.0))
            self._chassis_charging = bool(data.get("chassis_charging", False))
            self._chassis_temp_high = float(data.get("chassis_temp_high", 0.0))
            self._chassis_temp_low = float(data.get("chassis_temp_low", 0.0))
            self._chassis_gear = int(data.get("chassis_gear", 0))
            self._chassis_velocity = float(data.get("chassis_velocity", 0.0))
            self._chassis_steering = float(data.get("chassis_steering", 0.0))
            self._chassis_brake = int(data.get("chassis_brake", 0))
            self._chassis_error_level = int(data.get("chassis_error_level", 0))
            # 升降平台
            self._lift_state = int(data.get("lift_state", 0))
            # 作业机专用
            self._vfd_cmd = str(data.get("vfd_cmd", "stop"))
            self._vfd_target_speed = float(data.get("vfd_target_speed", VFD_SPEED_DEFAULT))
            self._vfd_target_freq = float(data.get("vfd_target_freq", 0.0))
            self._vfd_run_status = str(data.get("vfd_run_status", "STOP"))
            self._vfd_bus_voltage = float(data.get("vfd_bus_voltage", 0.0))
            self._vfd_current = float(data.get("vfd_current", 0.0))
            self._vfd_run_speed = float(data.get("vfd_run_speed", 0.0))
            self._grinder_left_voltage = float(data.get("grinder_left_voltage", 0.0))
            self._grinder_right_voltage = float(data.get("grinder_right_voltage", 0.0))
            self._grinder_left_current = float(data.get("grinder_left_current", 0.0))
            self._grinder_right_current = float(data.get("grinder_right_current", 0.0))
            self._grinder_bus_voltage = float(data.get("grinder_bus_voltage", 0.0))
            self._grinder_vfd_current = float(data.get("grinder_vfd_current", 0.0))
            self._grinder_disc_rpm = float(data.get("grinder_disc_rpm", 0.0))
            self._path_variant = int(data.get("path_variant", 1))
            self._edge_sweep = bool(data.get("edge_sweep", False))
            self._working_width = float(data.get("working_width", 2.0))
            self._robot_width = float(data.get("robot_width", 2.5))
            self._work_speed = float(data.get("work_speed", 0.05))
            self._turn_speed = float(data.get("turn_speed", 0.08))
            # 停障开关默认「开」: 后端重启从存档加载时一律取 stop(安全侧兜底)。语义 2026-09-28
            # 由「避障模式」改为开/关 —— stop/off 都是合法值, 这里不采纳 off 是刻意的:
            # 上次作业关掉停障后若忘了开, 重启就整场不判障, 属静默失效。正常运行中本字段的
            # 事实来源是执行端 /obstacle_status 回执(见 ros_twist._grinder_obstacle_cb),
            # 作业收尾车机也会复位回 stop, 故这里置 stop 不影响作业中的实时状态。
            self._obstacle_mode = "stop"
            self._servo_mode = str(data.get("servo_mode", "manual"))
            self._segment_progress = str(data.get("segment_progress", ""))
            self._ndt_confidence_raw = float(data.get("ndt_confidence_raw", 0.0))
            # 作业选区/统计：与 segment_progress 一样是"作业现场"的一部分, 重启后
            # 继续作业时要靠它补推车机(见 _to_dict_unsafe 里同名注释)
            poly = data.get("region_polygon")
            self._region_polygon = list(poly) if isinstance(poly, list) else []
            stats = data.get("region_stats")
            self._region_stats = stats if isinstance(stats, dict) else None
            # 原点标定状态：后端重启不会重启 lightning，定位/置信度都还在，
            # 恢复"已标定"就无需重新标原点（此前漏恢复 → 重启后恒为 True 要求重标）。
            # 但恢复的 False 需经"确实收到置信度"确认，否则整机断电后 lightning
            # 冷启动会误判已标定 → 见 ros_twist._check_confidence_timeout 的兜底翻转。
            self._origin_required = bool(data.get("origin_required", True))
            self._origin_verify_pending = not self._origin_required


# ── 全局单例 ──
robot_state = RobotState()
