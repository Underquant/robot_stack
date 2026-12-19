#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
研磨机遥控器 Modbus RTU 命令节点

通过标准 Modbus RTU 协议控制整机 (众辰遥控器):
- 左右轮速度 (差速驱动)
- 磨盘转速 / 开关 / 升降
- 工作模式 / 照明
- 读取实时速度 / 故障码 / 电机复位

寄存器表 (保持寄存器, 0x4010 ~ 0x4023):
  0x4010 左轮速度      int16 R/W  (-32768 ~ 32767)
  0x4011 右轮速度      int16 R/W  (-32768 ~ 32767)
  0x4012 磨盘转速      int16 R/W  (-32768 ~ 32767)
  0x4013 磨盘开关      int16 R/W  (0x0001=开始, 0x0000=关闭)
  0x4014 工作模式      int16 R/W  (0x0001=自动, 0x0002=手动)
  0x4015 磨盘升降      int16 R/W  (0x0001=下降, 0x0002=升起)
  0x4016 照明控制      int16 R/W  (0x0001=开, 0x0000=关)
  0x4017 左电机实时速度 int16 R
  0x4018 右电机实时速度 int16 R
  0x4019 左电机故障码  int16 R
  0x401A 右电机故障码  int16 R
  0x401B 左电机复位    int16 R/W
  0x401C 右电机复位    int16 R/W
  0x401D 左电机电压    int16 R
  0x401E 右电机电压    int16 R
  0x401F 左电机输出电流 int16 R
  0x4020 右电机输出电流 int16 R
  0x4021 变频器母线电压 int16 R
  0x4022 变频器输出电流 int16 R
  0x4023 研磨电机转速  int16 R
    
节点图:
  /cmd_vel_out         (Twist)    │
  /grinder/disc_speed   (Int16)    ├──→ grinder_remote ──→ RS485 Modbus
  /grinder/disc_switch  (Int16)    │
  /grinder/work_mode   (Int16)    │
  /grinder/disc_lift   (Int16)    │
  /grinder/light       (Int16)    │
  /grinder/reset       (Int16)   ──┘
  grinder_remote ──→ /grinder/left_speed /grinder/right_speed
                      /grinder/left_fault /grinder/right_fault
                      /wheel/vel (Twist)  /wheel/odom (Odometry)
                      /chassis/state (ChassisState)
  /livox/imu (Imu) ──→ (可选, use_imu_yaw=True 时取 angular_velocity.z 作 ω)
"""

import struct
import time
import threading
from collections import deque
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, Int16
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rs_interfaces.msg import ChassisState


# ============================================================
#  CRC16 (Modbus)
# ============================================================
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def pack_frame(addr: int, func: int, reg: int, val: int = 0, count: int = 1) -> bytes:
    """构建 Modbus RTU 帧 (06H 写 / 03H 读)"""
    data = struct.pack('>BBHH', addr, func, reg, val if func == 0x06 else count)
    return data + struct.pack('<H', crc16(data))


def pack_write_multi(addr: int, reg: int, values) -> bytes:
    """构建 0x10 批量写保持寄存器帧：一条写多个连续寄存器。

    0x4010(左轮)/0x4011(右轮) 地址相邻，用一条 0x10 写两轮，可以把
    `_set_wheels` 的 2 帧(≈40ms) 压到 1 帧(≈20ms)。设备若不支持 0x10
    会回异常帧，调用方 `_write_wheels_batch` 检测后自动回退两条 0x06。
    帧结构: addr,0x10,reg_hi,reg_lo,qty_hi,qty_lo,bytecount,data...,crc
    """
    vals = [int(v) & 0xFFFF for v in values]
    body = struct.pack('>BBHHB', addr, 0x10, reg, len(vals), 2 * len(vals))
    body += struct.pack('>' + 'H' * len(vals), *vals)
    return body + struct.pack('<H', crc16(body))


# ============================================================
#  寄存器地址
# ============================================================
REG_LWHEEL    = 0x4010  # 左轮速度 (int16, R/W)
REG_RWHEEL    = 0x4011  # 右轮速度 (int16, R/W)
REG_DISC_SPD  = 0x4012  # 磨盘转速 (int16, R/W)
REG_DISC_SW   = 0x4013  # 磨盘开关 (0x0001=开始, 0x0000=关闭)
REG_WORKMODE  = 0x4014  # 工作模式 (0x0001=自动, 0x0002=手动)
REG_DISC_LIFT = 0x4015  # 磨盘升降 (0x0001=下降, 0x0002=升起)
REG_LIGHT     = 0x4016  # 照明 (0x0001=开, 0x0000=关)
REG_L_SPD_FB  = 0x4017  # 左电机实时速度 (只读)
REG_R_SPD_FB  = 0x4018  # 右电机实时速度 (只读)
REG_L_FAULT   = 0x4019  # 左电机故障码 (只读)
REG_R_FAULT   = 0x401A  # 右电机故障码
REG_L_RESET   = 0x401B  # 左电机复位
REG_R_RESET   = 0x401C  # 右电机复位
REG_L_VOLT    = 0x401D  # 左电机电压 (只读)
REG_R_VOLT    = 0x401E  # 右电机电压 (只读)
REG_L_CUR     = 0x401F  # 左电机输出电流 (只读)
REG_R_CUR     = 0x4020  # 右电机输出电流 (只读)
REG_BUS_VOLT  = 0x4021  # 变频器母线电压 (只读)
REG_VFD_CUR   = 0x4022  # 变频器输出电流 (只读)
REG_DISC_RPM  = 0x4023  # 研磨电机转速 (只读)

# 0x4017/0x4018 的反馈口径（2026-10-25 实车核对）：
#   写入 0x4010/0x4011 = 660 时，实测 0.083 m/s；
#   同一时刻反馈寄存器约为 -654，说明寄存器直接给 motor RPM，不是 RPM×10，
#   且反馈符号与写入方向相反。此前按 RPM×10 再除以减速比，`/wheel_rpm` 会
#   从约 5.2 变成 0.52 RPM，`/wheel/vel` 也从约 0.082 变成 0.008 m/s。
# 这两个量只描述当前底盘协议。若以后更换驱动器，先实测再调整，不能把
# `/wheel/vel` 和 `/wheel/odom` 的尺度、方向同时改错。
FEEDBACK_MOTOR_RPM_SCALE = 1.0
# 2026-11-28 标定：指令前进（LIO 确认车在前进）时 /grinder/*_speed 为 -0.0975 m/s，
# 反馈符号仍然是反的 → 改为 +1。判据：前进时 /wheel/vel.linear.x 必须为正。
FEEDBACK_MOTOR_RPM_SIGN = 1.0

# ── 磨盘转速 0x4012 的口径（2026-12-12 现场修复）─────────────────────────────
# 与 lk_Ros2grinder 同一款变频器/主控：寄存器 0x4012 收的是"额定转速百分比"
# (0~100, 100 = VFD_RPM_FULL rpm)，**不是 rpm**。App / HTTP / 话题 / 状态回显
# 一律用 rpm，只有写寄存器这一刻折算成百分比（对齐参考项目 sbkit 的
# vfd_hw.vfd_speed_to_pct）。此前把 App 的 350 原值写进 0x4012，变频器当成
# 350% 饱和，现场表现为"声音和显示转速明显不成比例"。
VFD_RPM_FULL = 1500.0


def rpm_to_vfd_pct(rpm: float, full: float = VFD_RPM_FULL) -> int:
    """目标转速 rpm -> 0x4012 百分比整数(0~100)。换算只此一处。"""
    if full <= 0:
        return 0
    pct = int(round(float(rpm) / full * 100.0))
    return max(0, min(100, pct))


class GrinderRemote(Node):
    def __init__(self):
        super().__init__('grinder_remote')

        # ---- 串口 / 差分参数 ----
        self.declare_parameter('port', '/dev/ttyS3')
        self.declare_parameter('baud', 19200)
        self.declare_parameter('slave_id', 1)
        self.declare_parameter('timeout', 0.015)
        self.declare_parameter('poll_rate', 10.0)         # 反馈轮询 Hz（coverage 速度环反馈）
        # 底盘统一速度接口。上游 safety_guard 将手动和自动速度汇合到这里。
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_out')
        self.declare_parameter('wheel_vel_topic', '/wheel/vel')
        self.declare_parameter('wheel_odom_topic', '/wheel/odom')
        self.declare_parameter('chassis_state_topic', '/chassis/state')
        self.declare_parameter('wheel_radius', 0.153)      # 轮半径 m
        self.declare_parameter('wheel_separation', 0.765)  # 轮距 m
        self.declare_parameter('reduction_ratio', 125.0)  # 减速比 (与 servo_node 一致)
        # 反馈寄存器换算系数(参数页「底盘运动参数」下发, 见 robot_param_apply.GROUP_FIELDS):
        # 0x401D/0x401E 电压原始值是 0.1V 单位(2400 => 240.0V), 故默认 /10;
        # 0x401F/0x4020 电流现场实测无需换算, 默认 1.0(保持原值)。
        # 不同批次的驱动器标度可能不同, 现场按实测值改这两个系数即可, 不必改代码。
        self.declare_parameter('volt_scale', 0.1)         # 电压: 原始值 × 系数 = V
        self.declare_parameter('current_scale', 1.0)      # 电流: 原始值 × 系数 = A
        # 前进方向反转 —— 参数页「系统设置 → 底盘运动参数」下发(见
        # app/services/robot_param_apply.py 的 GROUP_FIELDS)，现场自己勾选即可，不必上 SSH。
        # 出厂 / 既有部署一律 false，落成 false 时本节点与改动前逐位一致。
        # 适用场景: 整机(或雷达/IMU 那套坐标系)相对驱动轮组绕 z 转过 180°，"指令前进"实际
        #   后退 —— 换底盘布局(如万向轮从车头挪到车尾、驱动轮改到中间)后最容易撞上。
        # **角速度刻意不反**: 上面那个 180° 是绕 z 的旋转，ω 的旋向不变；把 ω 一起反会把
        #   "原地转向反向"这个**独立**故障掩盖成"前进反了"，现场就再也看不出真正的病因。
        #   转向也反了要单独加开关，别在这里一起反。
        self.declare_parameter('drive_reverse', False)
        # 故障码中哪些位算"真故障"（会让 safety_guard 停车）。0xFFFF=任意非零都算；
        # 0 = 不把故障码作为停车条件（只发布话题供查看）。按驱动器手册设置。
        self.declare_parameter('fault_mask', 0xFFFF)
        self.declare_parameter('max_rpm', 3000)           # 轮速上限 RPM
        self.declare_parameter('cmd_timeout', 1.0)        # 超时停车 s
        self.declare_parameter('write_rate', 20.0)        # 轮速写串口频率 Hz（每次写左右轮约 30 ms）
        # ---- 串口预算优化（2026-12-10）----
        # 诊断量(电压/电流/母线/研磨转速，共7帧)是纯 App 看板，不参与控制/安全，
        # 原本跟随轮速轮询、约 2Hz 读一次，一轮 9 帧≈180ms，每秒吃掉 360ms 串口预算，
        # 把轮速反馈从名义 poll_rate 饿死到实测 ~4.6Hz。拆成独立低频读。
        self.declare_parameter('diag_rate', 0.5)          # 展示用诊断量读取频率 Hz（默认 0.5，原约 2Hz）
        self.declare_parameter('fault_rate', 2.0)         # 故障码读取频率 Hz（安全相关，保持 2Hz）
        # 磨盘变频器满刻度 rpm：0x4012 收到的是百分比(100=满刻度)，App 话题仍是 rpm。
        # 现场若铭牌额定转速不是 1500，只改这个参数即可，不用改代码。
        self.declare_parameter('disc_rpm_full', VFD_RPM_FULL)
        # 0x4010/0x4011 相邻，用一条 0x10 批量写替代两条 0x06，把每次写 40ms→20ms。
        # 设备不支持时自动回退两条 0x06（见 _write_wheels_batch），故默认开启。
        self.declare_parameter('batch_write', True)
        # ---- 轮式里程计 (2026-10-24: 供定位退化时做 DR 兜底) ----
        self.declare_parameter('odom_frame', 'odom')      # 轮式里程计父坐标系
        self.declare_parameter('base_frame', 'base_footprint') # 轮式里程计子坐标系
        # 角速度来源: 可选陀螺仪替代轮速差算 ω
        self.declare_parameter('use_imu_yaw', True)        # True=ω 用 IMU 角速度
        self.declare_parameter('imu_topic', '/livox/imu')  # 陀螺仪话题 (Livox 内置 IMU)
        self.declare_parameter('imu_yaw_invert', False)  # 2026-11-28 标定：左转 z 为正（旧注释"左转为负"已不成立）     # livox_frame 竖装: 左转时 angular_velocity.z 为负, 里程计左转为正, 需取反
        self.declare_parameter('imu_stale_timeout', 0.2)   # IMU 超时(秒)无新数据则回退轮速差

        # /wheel/odom 零速死区。停车时反馈仍可能有 ±0.02 rad/s 角速度噪声，
        # 只用于里程计积分，不改变 /wheel/vel 的原始反馈。
        self.declare_parameter('odom_linear_deadband', 0.003)
        self.declare_parameter('odom_angular_deadband', 0.025)

        self._port = self.get_parameter('port').value
        self._baud = self.get_parameter('baud').value
        self._slave = self.get_parameter('slave_id').value
        self._timeout = self.get_parameter('timeout').value
        self._rate = self.get_parameter('poll_rate').value
        self._cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self._wheel_vel_topic = self.get_parameter('wheel_vel_topic').value
        self._wheel_odom_topic = self.get_parameter('wheel_odom_topic').value
        self._chassis_state_topic = self.get_parameter('chassis_state_topic').value
        self._wheel_r = self.get_parameter('wheel_radius').value
        self._wheel_sep = self.get_parameter('wheel_separation').value
        self._reduction = self.get_parameter('reduction_ratio').value
        self._volt_scale = float(self.get_parameter('volt_scale').value)
        self._current_scale = float(self.get_parameter('current_scale').value)
        self._drive_reverse = bool(self.get_parameter('drive_reverse').value)
        self._fault_mask = int(self.get_parameter('fault_mask').value) & 0xFFFF
        self._max_rpm = self.get_parameter('max_rpm').value
        self._cmd_timeout = self.get_parameter('cmd_timeout').value
        self._diag_rate = max(0.1, float(self.get_parameter('diag_rate').value))
        self._fault_rate = max(0.1, float(self.get_parameter('fault_rate').value))
        self._disc_rpm_full = float(self.get_parameter('disc_rpm_full').value)
        self._batch_write = bool(self.get_parameter('batch_write').value)
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._odom_linear_deadband = abs(
            float(self.get_parameter('odom_linear_deadband').value))
        self._odom_angular_deadband = abs(
            float(self.get_parameter('odom_angular_deadband').value))
        self._use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self._imu_topic = self.get_parameter('imu_topic').value
        self._imu_yaw_invert = bool(self.get_parameter('imu_yaw_invert').value)
        self._imu_stale = self.get_parameter('imu_stale_timeout').value

        # ---- 串口 ----
        import serial
        # 反馈轮询线程要捕获的异常类型(模块是局部导入, 不能在这里写 serial.SerialException)
        self._serial_exc = (serial.SerialException, OSError)
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=self._timeout)
        except self._serial_exc as e:
            # 打不开串口 = 底盘彻底不可用, 必须让日志一眼看出原因(而不是只留 traceback)
            self.get_logger().fatal(f"串口打开失败 {self._port}@{self._baud}: {e!r}")
            raise
        # 可重入: 轮速反馈在一个短临界区内连续读左右轮，内部 _transaction 仍复用
        # 同一把锁；写命令等这约 20ms 的读窗口结束后再发，避免 30Hz 写把读永久饿死。
        self._lock = threading.RLock()
        self.get_logger().info(f"遥控器串口: {self._port} {self._baud}bps ID={self._slave}")
        self._batch_read_ok = True  # 先假设设备支持一帧多寄存器读，读失败一次后自动回退
        self._batch_write_ok = self._batch_write  # 0x10 批量写: 设备不支持时回退两条 0x06

        # ---- 订阅 ----
        # 速度指令只订阅安全层的统一输出。depth=1 只保留最新一条，避免串口
        # 轮询变慢时把旧速度排队发送。
        _vel_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                              reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, self._cmd_vel_topic, self._on_cmd_vel, _vel_qos)
        self.create_subscription(Int16, '/grinder/disc_speed', self._disc_speed_cb, 10)
        self.create_subscription(Int16, '/grinder/disc_switch', self._disc_switch_cb, 10)
        self.create_subscription(Int16, '/grinder/work_mode', self._work_mode_cb, 10)
        self.create_subscription(Int16, '/grinder/disc_lift', self._disc_lift_cb, 10)
        self.create_subscription(Int16, '/grinder/light', self._light_cb, 10)
        self.create_subscription(Int16, '/grinder/reset', self._reset_cb, 10)
        # 可选: 订阅陀螺仪, use_imu_yaw=True 时用 IMU 角速度替代轮速差算 ω。
        # /livox/imu 是 MID360 内置 IMU, 约 200Hz, frame_id=livox_frame:
        #   - 只取 angular_velocity.z (单位 rad/s) 当车体 yaw 角速度;
        #   - 前提是 livox_frame 的 z 轴与 base_link z 轴平行(本车雷达竖装, 已实测左转 z 为负);
        #     若雷达改斜装, z 分量就不再是纯 yaw, 需把角速度从 livox_frame 旋转到 base_link;
        #   - orientation 默认不发(0,0,0,1), 本节点不使用也不依赖它。
        if self._use_imu_yaw:
            self.create_subscription(Imu, self._imu_topic, self._imu_cb, 10)
            self.get_logger().info(
                f"里程计 ω 使用陀螺仪 {self._imu_topic} "
                f"(livox_frame.z, 取反={self._imu_yaw_invert})")

        # ---- 发布 ----
        self._lspd_pub = self.create_publisher(Int16, '/grinder/left_speed', 10)
        self._rspd_pub = self.create_publisher(Int16, '/grinder/right_speed', 10)
        self._wheel_rpm_pub = self.create_publisher(Float32MultiArray, '/wheel_rpm', 10)
        self._lfault_pub = self.create_publisher(Int16, '/grinder/left_fault', 10)
        self._rfault_pub = self.create_publisher(Int16, '/grinder/right_fault', 10)
        self._vel_pub = self.create_publisher(Twist, self._wheel_vel_topic, 10)
        # 轮式里程计: 由轮速反馈积分出的位姿 + 速度
        self._odom_pub = self.create_publisher(Odometry, self._wheel_odom_topic, 10)
        self._state_pub = self.create_publisher(ChassisState, self._chassis_state_topic, 10)
        self._lvolt_pub = self.create_publisher(Int16, '/grinder/left_voltage', 10)
        self._rvolt_pub = self.create_publisher(Int16, '/grinder/right_voltage', 10)
        self._lcur_pub = self.create_publisher(Int16, '/grinder/left_current', 10)
        self._rcur_pub = self.create_publisher(Int16, '/grinder/right_current', 10)
        self._busvolt_pub = self.create_publisher(Int16, '/grinder/bus_voltage', 10)
        self._vfdcur_pub = self.create_publisher(Int16, '/grinder/vfd_current', 10)
        self._discrpm_pub = self.create_publisher(Int16, '/grinder/disc_rpm', 10)
        # ---- 状态 ----
        self._last_cmd_time = None
        self._wheels_active = False
        self._diag_counter = 0       # 展示用诊断量降频读计数器（独立于轮速轮询）
        self._fault_counter = 0      # 故障码降频读计数器（独立于展示诊断量）
        self._diag_t = 0.0           # 上次读展示诊断量的单调时刻
        self._fault_t = 0.0          # 上次读故障码的单调时刻
        self._timeout_warned = False # cmd_vel 超时告警边沿触发标志
        self._poll_err_warned = False # 串口轮询异常告警边沿触发标志
        self._write_requested = threading.Event()  # 写命令优先标志
        self._stop_event = threading.Event()       # 轮询线程停止标志
        self._rx_active = False                    # 读事务接收中标志
        # ---- 轮式里程计累计状态 (在反馈轮询线程里积分) ----
        self._odom_x = 0.0     # 累计位姿 x (m)
        self._odom_y = 0.0     # 累计位姿 y (m)
        self._odom_yaw = 0.0   # 累计航向 (rad)
        self._odom_t = None    # 上一次积分时刻 (monotonic 秒)
        # ---- 陀螺仪角速度缓存 ----
        self._imu_omega = None  # IMU 绕 z 角速度 (rad/s)
        self._imu_t = None      # IMU 最近一次数据时刻 (monotonic 秒)

        # ---- 固定频率写轮速（与 ROS 指令频率解耦）----
        self._pending_cmd = None
        self._last_written = None
        self.create_timer(1.0 / max(1.0, float(self.get_parameter('write_rate').value)), self._write_tick)
        # ---- 看门狗 ----
        self.create_timer(0.2, self._watchdog)

        # ---- 反馈轮询: 独立线程, 可被写命令打断 ----
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()
        # ---- 轮速写入: 独立线程，避免阻塞 ROS 单线程执行器（见 _write_tick 注释）----
        self._write_queue = deque(maxlen=1)
        self._write_thread = threading.Thread(target=self._write_loop, daemon=True)
        self._write_thread.start()

    # ------------------------------------------------------------
    #  底层收发 (与 zhongchen 变频器同款, 滑动 CRC 校验)
    # ------------------------------------------------------------
    def _transaction(self, frame: bytes, expected_len: int, timeout: float = 0.02,
                     interruptible: bool = False) -> bytes:
        """串口收发事务。
        interruptible=True 仅表示"尚未发帧时可以给写命令让路"；一旦读请求已经
        发出，必须收完这一帧或等满 20ms，不能从中间丢弃。原实现每个控制周期都
        0.5ms 检查写请求并清空接收缓冲，30Hz 时会把读应答反复切碎，导致车在动
        但 /wheel/vel 断流。整次事务持锁，写命令最多等当前一帧读超时。
        """
        if interruptible:
            # 30Hz 控制帧与 5Hz 轮询刚好处于固定相位时，轮询可能每次都撞上写
            # 请求。不能看到一次 set 就整轮放弃，否则会永久饿死反馈；最多等
            # 一个控制帧周期，在写间隙抓一次完整读事务。
            wait_until = time.monotonic() + 0.03
            while (self._write_requested.is_set()
                   and time.monotonic() < wait_until):
                time.sleep(0.0005)
            if self._write_requested.is_set():
                return b''
        with self._lock:  # 锁只保护发帧
            if interruptible and self._write_requested.is_set():
                return b''  # 还没发帧，本轮读可让路
            time.sleep(0.004)  # Modbus RTU 帧间隔(3.5 字符时间)
            self._ser.reset_input_buffer()
            self._ser.write(frame)
            if interruptible:
                self._rx_active = True
            try:
                t0 = time.time()
                resp = b''
                while len(resp) < expected_len and (time.time() - t0) < timeout:
                    if interruptible:
                        n = self._ser.in_waiting
                        if n > 0:
                            chunk = self._ser.read(min(n, expected_len - len(resp)))
                            if chunk:
                                resp += chunk
                        else:
                            time.sleep(0.0005)
                    else:
                        chunk = self._ser.read(expected_len - len(resp))
                        if chunk:
                            resp += chunk
                return resp
            finally:
                if interruptible:
                    self._rx_active = False

    def _read_reg(self, reg: int, count: int = 1, interruptible: bool = True):
        # count 必须按关键字传: pack_frame 的第 4 个形参是 val(写值), 位置传参会把
        # 读数量塞进写值槽, 帧里永远编码 1 个寄存器
        req = pack_frame(self._slave, 0x03, reg, count=count)
        expected = 5 + count * 2
        resp = self._transaction(req, expected, interruptible=interruptible)
        if len(resp) < expected:
            return None
        for offset in range(min(4, len(resp) - expected + 1)):
            if resp[offset:offset + 3] != bytes((self._slave, 0x03, count * 2)):
                continue
            end = offset + expected
            if end > len(resp):
                continue
            data = resp[offset:end - 2]
            if crc16(data) == struct.unpack('<H', resp[end - 2:end])[0]:
                p = offset + 3
                return resp[p:p + count * 2]
        return None

    def _read_regs_block(self, reg: int, count: int, timeout: float = 0.02):
        """一帧读多个连续寄存器(0x03, count>1)。设备若不支持会返回 None，调用方应回退逐个读。
        0x4017/0x4018(左/右轮速反馈)相邻，一帧读 2 个寄存器可以把轮速反馈从 2 帧/40ms
        压到 1 帧/20ms——这是频率上不去时唯一能再压缩的地方(单帧耗时是设备响应延迟，
        改不动)。
        """
        req = pack_frame(self._slave, 0x03, reg, count=count)
        expected = 5 + count * 2
        resp = self._transaction(req, expected, timeout=timeout, interruptible=False)
        if len(resp) < expected:
            return None
        if resp[0:3] != bytes((self._slave, 0x03, count * 2)):
            return None
        data = resp[0:expected - 2]
        if crc16(data) != struct.unpack('<H', resp[expected - 2:expected])[0]:
            return None
        raw = resp[3:3 + count * 2]
        out = []
        for i in range(count):
            v = struct.unpack('>H', raw[i * 2:i * 2 + 2])[0]
            out.append(v - 0x10000 if v >= 0x8000 else v)
        return out

    def _write_reg(self, reg: int, val: int) -> bool:
        req = pack_frame(self._slave, 0x06, reg, val & 0xFFFF)
        self._write_requested.set()  # 请求写优先, 让轮询读让路
        deadline = time.time() + 0.03
        while self._rx_active and time.time() < deadline:
            time.sleep(0.0005)  # 等当前读帧收完/超时(最多 20ms)
        try:
            resp = self._transaction(req, 8)
        finally:
            self._write_requested.clear()
        return resp == req  # 06H 应答回显地址、功能码、寄存器、写入值及 CRC

    def _read_int16(self, reg: int, interruptible: bool = True):
        """读有符号 int16 (速度可为负)"""
        raw = self._read_reg(reg, 1, interruptible=interruptible)
        if raw is None or len(raw) < 2:
            return None
        val = struct.unpack('>H', raw)[0]
        if val >= 0x8000:
            val -= 0x10000
        return val

    def _read_uint16(self, reg: int, interruptible: bool = True):
        """读无符号 int16 (故障码)"""
        raw = self._read_reg(reg, 1, interruptible=interruptible)
        if raw is None or len(raw) < 2:
            return None
        return struct.unpack('>H', raw)[0]

    # ------------------------------------------------------------
    #  差速驱动
    # ------------------------------------------------------------
    @staticmethod
    def _now() -> float:
        """单调时钟(秒)。

        看门狗的超时判据不能用 ROS/系统时钟: use_sim_time 打开而 /clock 缺失时
        now() 恒 0 ⇒ dt 恒 0 ⇒ 永远不触发停车; NTP 回拨会让 dt 变负, 同样停不住。
        """
        return time.monotonic()

    def _write_wheels_batch(self, rpmL: int, rpmR: int):
        """一条 0x10 写左右两轮(0x4010/0x4011)。返回 None=设备不支持需回退。

        0x10 正常应答是回显 addr/func/起始寄存器/数量(共 6 字节)+CRC2=8 字节。
        设备不支持该功能的标准应答是 addr/0x90/异常码/CRC=5 字节；此时
        置 _batch_write_ok=False 永久回退，避免每周期浪费 20ms 探测。
        """
        req = pack_write_multi(self._slave, REG_LWHEEL, [rpmL, rpmR])
        self._write_requested.set()
        deadline = time.time() + 0.03
        while self._rx_active and time.time() < deadline:
            time.sleep(0.0005)
        try:
            resp = self._transaction(req, 8)
        finally:
            self._write_requested.clear()
        # 应答 8B = addr/func/reg_hi/reg_lo/qty_hi/qty_lo + CRC2。
        # 注意 CRC 要对「应答的前 6 字节」算，不能拿请求里同位置的数据字节比。
        if (len(resp) >= 8 and resp[0:6] == req[0:6]
                and crc16(resp[0:6]) == struct.unpack('<H', resp[6:8])[0]):
            return True
        if len(resp) >= 2 and resp[1] == (0x10 | 0x80):
            self._batch_write_ok = False
            self.get_logger().warn(
                '设备不支持 0x10 批量写(回 0x90 异常)，轮速写入回退为两条 0x06(2×20ms)')
            return None
        return None  # 超时/CRC 不符: 也回退，本轮用两条 0x06 保证可靠

    def _set_wheels(self, rpmL, rpmR) -> bool:
        # 最后一道闸：无论上游是否已夹过，这里再保证一次有限整数再落到串口。
        if not (math.isfinite(rpmL) and math.isfinite(rpmR)):
            self.get_logger().error(
                f"轮速指令非有限值(rpmL={rpmL} rpmR={rpmR}), 按停车处理")
            rpmL = rpmR = 0
        rpmL = self._clamp_rpm(rpmL)
        rpmR = self._clamp_rpm(rpmR)
        if self._batch_write_ok:
            if self._write_wheels_batch(rpmL, rpmR):
                return True
        ok1 = self._write_reg(REG_LWHEEL, rpmL)
        ok2 = self._write_reg(REG_RWHEEL, rpmR)
        if ok1 and ok2:
            return True
        # 左右轮是两帧独立写: 只有一侧写成功 = 直行变原地转; 停车时只有一侧为 0 =
        # 原地旋转而不是停住。写同值是幂等的, 失败侧重试一次。
        time.sleep(0.005)
        if not ok1:
            ok1 = self._write_reg(REG_LWHEEL, rpmL)
        if not ok2:
            ok2 = self._write_reg(REG_RWHEEL, rpmR)
        if not (ok1 and ok2):
            self.get_logger().error(
                f"轮速寄存器写入失败(左={'OK' if ok1 else 'FAIL'} "
                f"右={'OK' if ok2 else 'FAIL'}) rpmL={rpmL} rpmR={rpmR}")
        return ok1 and ok2

    def _on_cmd_vel(self, msg: Twist):
        """只缓存最新指令；串口由 _write_tick 以固定频率写出。
        safety_guard 以 50 Hz 发布，而 19200bps 下写左右两轮约 30 ms，
        在回调里直接写会排队/阻塞执行器，导致指令滞后、左右轮更新错开（走蛇形）。"""
        self._last_cmd_time = self._now()
        self._pending_cmd = msg

    def _write_tick(self):
        """只把最新指令放进队列，由独立的写线程执行真正的串口 I/O。

        2026-11-28 现场复现：此前 _write_tick 由 ROS 定时器直接调用 _write_rpm，
        而 rclpy.spin(node) 是单线程执行器——定时器、订阅回调、参数服务全部排在
        同一个队列里串行执行。_write_rpm→_set_wheels 一旦遇到写失败重试（额外
        0.004s 帧间隔 + 等满 timeout，两帧失败最多可堆到约 80ms，连续多次失败
        会累积得更久），就会整段阻塞执行器：期间 _on_cmd_vel 完全不会被调用，
        _last_cmd_time 不再刷新，看门狗真的等不到新指令，与现场"cmd_vel 超时
        20s、车在转向阶段卡死"的现象一致——且因为执行器queue 迟早会清空，
        ros2 param get 这类独立服务调用恰好在阻塞解除后才被处理，看起来"节点仍
        在响应"，更容易误判为别的原因。
        去重逻辑不变：命令没有实质变化（按整数 RPM 判断）时不排队，减少写线程
        的串口占用，给反馈轮询让路。
        """
        msg = self._pending_cmd
        if msg is None:
            return
        self._pending_cmd = None
        rpmL, rpmR = self._twist_to_rpm(msg)
        key = (rpmL, rpmR)
        if key == self._last_written:
            return
        self._last_written = key
        self._write_queue.append((rpmL, rpmR))

    def _write_loop(self):
        """独立线程：真正执行串口写入，任何阻塞/重试都不会卡住 ROS 执行器。"""
        backoff = 0.5
        while not self._stop_event.is_set():
            try:
                if self._write_queue:
                    rpmL, rpmR = self._write_queue.popleft()
                    # 队列里只保留最新一条：转向/刹车这类连续变化的指令，执行器
                    # 排队期间若已有更新的值到达，旧值直接丢弃，不会越写越滞后。
                    self._write_queue.clear()
                    self._write_rpm(rpmL, rpmR)
                self._stop_event.wait(0.01)
            except self._serial_exc as e:
                self.get_logger().error(f"轮速写入线程串口异常: {e!r}",
                                        throttle_duration_sec=10.0)
                self._stop_event.wait(backoff)
            except Exception:
                import traceback as _tb
                self.get_logger().error(
                    "轮速写入线程异常(非串口):\n" + _tb.format_exc(),
                    throttle_duration_sec=10.0)
                self._stop_event.wait(backoff)

    def _twist_to_rpm(self, msg: Twist):
        """Twist → (左轮, 右轮) 目标 RPM（未限幅的浮点值，供 _write_tick 做整数去抖）。"""
        v = msg.linear.x
        omega = msg.angular.z
        if self._drive_reverse:
            v = -v
        r = self._wheel_r
        L = self._wheel_sep
        vL = -v + omega * L / 2.0
        vR =  v + omega * L / 2.0
        rpmL =  vL / (2 * math.pi * r) * 60 * self._reduction
        rpmR = -vR / (2 * math.pi * r) * 60 * self._reduction
        # 电机实际转向与指令相反, 统一取反 (与 servo_node 一致)
        return self._clamp_rpm(-rpmL), self._clamp_rpm(-rpmR)

    def _clamp_rpm(self, rpm: float) -> int:
        if not math.isfinite(rpm):
            return 0
        return int(max(-self._max_rpm, min(self._max_rpm, rpm)))

    def _write_rpm(self, rpmL: int, rpmR: int):
        stopped = self._set_wheels(rpmL, rpmR) and rpmL == rpmR == 0
        self._wheels_active = not stopped

    def _apply_twist(self, msg: Twist):
        # 兼容：watchdog／destroy_node 等仍需要"按 Twist 直接下发一次"的入口
        rpmL, rpmR = self._twist_to_rpm(msg)
        self._write_rpm(rpmL, rpmR)

    # ------------------------------------------------------------
    #  磨盘 / 开关等回调
    # ------------------------------------------------------------
    def _disc_speed_cb(self, msg: Int16):
        # App 话题是 rpm；0x4012 要的是额定转速百分比(100=满刻度)。
        # 缺了这步换算时 350rpm 被当成 350% 写进去 → 变频器饱和、声音与显示转速不符。
        pct = rpm_to_vfd_pct(msg.data, self._disc_rpm_full)
        self._write_reg(REG_DISC_SPD, pct)

    def _disc_switch_cb(self, msg: Int16):
        self._write_reg(REG_DISC_SW, msg.data)

    def _work_mode_cb(self, msg: Int16):
        self._write_reg(REG_WORKMODE, msg.data)

    def _disc_lift_cb(self, msg: Int16):
        self._write_reg(REG_DISC_LIFT, msg.data)

    def _light_cb(self, msg: Int16):
        self._write_reg(REG_LIGHT, msg.data)

    def _reset_cb(self, msg: Int16):
        if msg.data == 1:
            self._write_reg(REG_L_RESET, 1)
        elif msg.data == 2:
            self._write_reg(REG_R_RESET, 1)

    def _imu_cb(self, msg: Imu):
        """缓存陀螺仪绕 z 的角速度(车体转向)。线速度仍来自轮速, 不在此处理。"""
        self._imu_omega = float(msg.angular_velocity.z)
        self._imu_t = self._now()

    # ------------------------------------------------------------
    #  看门狗: cmd_vel 超时停车
    # ------------------------------------------------------------
    def _watchdog(self):
        if self._last_cmd_time is None or not self._wheels_active:
            return
        dt = self._now() - self._last_cmd_time
        if dt > self._cmd_timeout:
            # 超时必须真的写 0 速。此前这两行被注释掉了, 只留下面那条日志 ——
            # 于是"cmd_vel 超时, 车轮停车"只是句空话, 底盘会永久保持最后一次写入的轮速:
            #   * path_follower 转弯对准后 1~2s 不发指令(见其 TURN_SETTLE/TURN_WAIT),
            #     机器人就多转 4.6~9.2°;
            #   * path_follower 崩了/被 kill, 机器人会带着最后速度一直跑。
            # _wheels_active=False 让每次超时只写一次, 不重复占用串口。
            stopped = self._set_wheels(0, 0)
            self._wheels_active = not stopped
            # 边沿触发: 超时期间 0.2s 轮询一次, 只在刚进入超时时报一条,
            # 否则 idle 状态下每秒刷 5 条, 一小时能刷出 1.2MB 日志
            if not self._timeout_warned:
                self._timeout_warned = True
                self.get_logger().warn(f"cmd_vel 超时 {dt:.1f}s，发送零速指令")
        else:
            self._timeout_warned = False  # 收到新指令, 重新武装

    # ------------------------------------------------------------
    #  反馈轮询
    # ------------------------------------------------------------
    def _poll_loop(self):
        """反馈轮询线程: 独立于 executor, 避免阻塞控制回调。

        整个循环体必须兜住串口异常: 485 掉线(拔线/对端断电)时 pyserial 抛
        SerialException, 未捕获就是线程静默死亡 —— 之后反馈话题永久停更、
        App 上"实时速度"定格在最后一次读数, 而节点本身还活着且仍能收指令,
        现场表现为"车还能动但看不到状态", 极难定位。这里捕获后退避重连,
        并在边沿打一条 error。
        """
        backoff = 0.5  # 异常后的重试间隔(比正常轮询周期慢, 给对端恢复时间)
        while not self._stop_event.is_set():
            try:
                self._poll()
                if self._poll_err_warned:
                    self.get_logger().info("串口轮询恢复正常")
                    self._poll_err_warned = False
                self._stop_event.wait(1.0 / self._rate)
            except self._serial_exc as e:
                if not self._poll_err_warned:
                    self._poll_err_warned = True
                    self.get_logger().error(f"串口轮询异常, 反馈暂停: {e!r}")
                else:
                    self.get_logger().error(
                        f"串口轮询异常, 尝试重连: {e!r}",
                        throttle_duration_sec=30.0)
                try:
                    self._reopen_serial()
                except self._serial_exc as e2:
                    self.get_logger().error(
                        f"串口重连失败 {self._port}: {e2!r}",
                        throttle_duration_sec=30.0)
                self._stop_event.wait(backoff)
            except Exception:
                # 任何非串口异常(如本文件自身的 bug)都不能让这个线程静默死掉——
                # 一旦死掉, /wheel/vel 会永久停更, 而节点和车仍在正常运行, 现场
                # 表现为"频率卡在一个固定值不再变化", 和真正的串口问题难以区分。
                # 打完整 traceback 后退避重试, 不中止线程。
                # rclpy 的 logger.error() 不接受 exc_info 参数(与标准 logging 不同,
                # 传了会在异常处理路径里再抛一次 TypeError)，必须自己把 traceback
                # 格式化进消息字符串。
                import traceback as _tb
                self.get_logger().error(
                    "轮询线程异常(非串口):\n" + _tb.format_exc(),
                    throttle_duration_sec=10.0)
                self._stop_event.wait(backoff)

    def _reopen_serial(self):
        """重开串口(485 掉线恢复)。持锁, 避免与写事务并发操作同一个 fd。"""
        with self._lock:
            try:
                if self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
            self._ser.open()

    def _poll(self):
        # 设备不支持批量读(一次读多个连续寄存器只回 1 个), 改为逐个读
        # 核心 4 个(速度+故障)每次读, 诊断 7 个(电压/电流/转速)降频到 1Hz 读,
        # 尽量减少串口占用时间以降低控制延迟
        # 逐个读，任一失败立即放弃本轮(设备不响应时尽快释放串口给写命令)
        # 左右轮速作为一个受保护的短读窗口：期间不允许写线程插入。两次读在
        # 19200bps 下约 16ms，控制端最多晚一帧，但反馈不会再被连续写命令饿死。
        with self._lock:
            # 0x4017/0x4018 相邻：优先一帧读两个寄存器(~20ms)，设备不支持批量读
            # 时('_batch_read_ok' 置 False 后)自动回退逐个读(~40ms)，不反复探测。
            pair = self._read_regs_block(REG_L_SPD_FB, 2) if self._batch_read_ok else None
            if pair is not None:
                ls, rs = pair
            else:
                if self._batch_read_ok:
                    self._batch_read_ok = False
                    self.get_logger().warn('设备不支持一帧读取多寄存器(0x03 count=2)，'
                                           '轮速反馈回退为逐个读(~40ms/次)')
                ls = self._read_int16(REG_L_SPD_FB, interruptible=False)
                if ls is None:
                    return
                rs = self._read_int16(REG_R_SPD_FB, interruptible=False)
                if rs is None:
                    return
        # 轮速反馈心跳必须在核心速度读成功后立即发布。故障码/电压等诊断读
        # 即使随后被写命令插入，也不能让运动中的 /wheel/vel 再次断流。
        # 0x4017/0x4018 已是电机 RPM；符号与写入寄存器相反。
        # `/grinder/*_speed`、`/wheel_rpm`、`/wheel/vel`、`/wheel/odom`
        # 必须共用这里的换算，避免一个话题正、另一个话题负或缩小 10 倍。
        ls_rpm = self._feedback_motor_rpm(ls)
        rs_rpm = self._feedback_motor_rpm(rs)
        self._lspd_pub.publish(Int16(data=int(ls_rpm)))
        self._rspd_pub.publish(Int16(data=int(rs_rpm)))
        # App 轮速显示使用轮端 RPM（电机 RPM / 减速比），与 /wheel/odom 的线速度口径一致。
        wheel_rpm = Float32MultiArray()
        wheel_rpm.data = [float(ls_rpm / self._reduction), float(rs_rpm / self._reduction)]
        self._wheel_rpm_pub.publish(wheel_rpm)
        self._publish_wheel_vel(ls_rpm, rs_rpm)

        # 故障码/电压/电流/转速都是看板用的次要数据，不应该和轮速反馈抢占串口预算
        # （实测每帧 ~20ms；轮速反馈必须保持高频率，故障码、诊断量一起降频到约 1~2Hz）。
        # Lflt/Rflt 必须在循环体外初始化为 None：下面的 debug 日志每次轮询都会引用它们，
        # 不在降频窗口内的那几次如果不初始化就是 UnboundLocalError —— 这个异常不是
        # self._serial_exc，不会被 _poll_loop 的 try/except 捕获，会直接杀死轮询线程，
        # 现场表现为 "/wheel/vel 频率卡住不动"（线程已死，ros2 topic hz 只是在统计它
        # 死前残留的最后几条消息）。
        # 故障码和展示诊断量必须与轮速反馈解耦、各走各的时间节流：
        # 原实现把两者绑在同一轮 poll 里约 2Hz 读，一轮 9 帧≈180ms，
        # 每秒 360ms 串口预算被看板数据吃掉，poll_rate=8Hz 实测只有 ~4.6Hz。
        # 现在故障码(安全相关)独立按 fault_rate=2Hz，展示量按 diag_rate=0.5Hz。
        lv = rv = lc = rc = bv = vc = dr = Lflt = Rflt = None
        t_now = self._now()

        if t_now - self._fault_t >= 1.0 / self._fault_rate:
            self._fault_t = t_now
            Lflt = self._read_uint16(REG_L_FAULT)
            Rflt = self._read_uint16(REG_R_FAULT) if Lflt is not None else None
            if Lflt is not None and Rflt is not None:
                self._lfault_pub.publish(Int16(data=self._to_int16(Lflt)))
                self._rfault_pub.publish(Int16(data=self._to_int16(Rflt)))
                self._publish_chassis_state(Lflt, Rflt)

        if t_now - self._diag_t >= 1.0 / self._diag_rate:
            self._diag_t = t_now
            # 电压 0x401D/0x401E 原始值是 0.1V 单位(2400 => 240.0V), 电流 0x401F/0x4020
            # 现场实测无需换算 —— 系数走参数页「底盘运动参数」的 volt_scale / current_scale。
            lv = self._scale_int(self._read_int16(REG_L_VOLT), self._volt_scale)
            rv = self._scale_int(self._read_int16(REG_R_VOLT), self._volt_scale)
            lc = self._scale_int(self._read_int16(REG_L_CUR), self._current_scale)
            rc = self._scale_int(self._read_int16(REG_R_CUR), self._current_scale)
            bv = self._read_int16(REG_BUS_VOLT)
            vc = self._read_int16(REG_VFD_CUR)
            dr = self._read_int16(REG_DISC_RPM)
            # 注: 7 帧≈140ms，按 diag_rate=0.5Hz(2s 周期)读一次，仅占 70ms/s，
            # 不再与轮速反馈抢占串口预算。
            for pub, v in ((self._lvolt_pub, lv), (self._rvolt_pub, rv),
                           (self._lcur_pub, lc), (self._rcur_pub, rc),
                           (self._busvolt_pub, bv), (self._vfdcur_pub, vc),
                           (self._discrpm_pub, dr)):
                if v is not None:
                    pub.publish(Int16(data=v))

        self.get_logger().debug(
            f"左电压={lv} 右电压={rv} 左电流={lc} 右电流={rc} "
            f"母线电压={bv} 变频电流={vc} 研磨转速={dr}",
            throttle_duration_sec=2.0)
        self.get_logger().debug(
            f"左轮={ls} 右轮={rs} 左轮故障={Lflt} 右轮故障={Rflt}",
            throttle_duration_sec=2.0)

    @staticmethod
    def _feedback_motor_rpm(raw: int) -> float:
        """0x4017/0x4018 原始值 → 与下发同符号的电机 RPM。"""
        return float(raw) * FEEDBACK_MOTOR_RPM_SCALE * FEEDBACK_MOTOR_RPM_SIGN

    @staticmethod
    def _scale_int(raw, scale: float):
        """寄存器原始值 × 换算系数 → Int16 话题可发的整数 (读失败返回 None)"""
        if raw is None:
            return None
        return int(round(raw * scale))

    @staticmethod
    def _to_int16(raw: int) -> int:
        """把 uint16 寄存器转换成 ROS Int16 可表示的同一位模式。"""
        return raw if raw < 0x8000 else raw - 0x10000

    def _publish_chassis_state(self, left_fault: int, right_fault: int):
        """把 Modbus 状态转换成安全层使用的统一底盘状态。"""
        state = ChassisState()
        state.header.stamp = self.get_clock().now().to_msg()
        # 寄存器表只有变频器母线电压，电池和急停字段使用消息默认值。
        state.motor_fault = bool((left_fault | right_fault) & self._fault_mask)
        state.error_code = (int(left_fault) << 16) | int(right_fault)
        self._state_pub.publish(state)

    def _publish_wheel_vel(self, motor_rpmL: float, motor_rpmR: float):
        """由左右轮真实电机转速(转每分钟, RPM)算线速度/角速度, 发 /wheel/vel 并积分出 /wheel/odom。

        入参是 `_feedback_motor_rpm()` 转换后的电机 RPM, 与
        `/grinder/left_speed`、`/grinder/right_speed` 同口径。
        """
        r = self._wheel_r
        L = self._wheel_sep
        # 电机转速(RPM) 两级换算成轮线速度(m/s):
        #   ① ÷减速比 → 轮转速(转每分钟);  ② ×2π/60 ×轮半径 → m/s
        rpmL = motor_rpmL / self._reduction   # 电机 rpm → 轮 rpm
        rpmR = motor_rpmR / self._reduction
        vL = rpmL * (2 * math.pi * r) / 60.0
        vR = rpmR * (2 * math.pi * r) / 60.0
        # 正解必须与逆解用同一套符号: 逆解最终写入的是
        #   L = (v - ωL/2)·k,  R = (v + ωL/2)·k   (直行时 L==R, 左转时 L<R)
        # 即"寄存器正值 = 该轮前进", 左右同号。反馈寄存器 0x4017/0x4018 是同一路
        # 电机的实时转速, 与写入同号, 所以这里不能再取反 —— 取反会让线速度与
        # /cmd_vel 语义相反, 而角速度仍正确, 车在 DR 里就成了"倒着走但转向正常"。
        v = (vL + vR) / 2.0
        # 与命令侧同口径: drive_reverse 只作用于线速度, 角速度不动。两侧必须**一起**改 ——
        # 只反命令不反反馈, 本话题报出的线速度就与 /cmd_vel_* 的语义相反(当前无订阅者,
        # 但别把陷阱留在一条对外发布的话题上)。
        if self._drive_reverse:
            v = -v
        # 角速度来源: 优先陀螺仪(无轮打滑误差), 未启用或数据超时回退轮速差。
        # 现场实测 IMU 左转时 z 为负, 而里程计约定左转为正, 故 imu_yaw_invert=True 取反。
        if (self._use_imu_yaw and self._imu_omega is not None and self._imu_t is not None
                and (self._now() - self._imu_t) < self._imu_stale):
            omega = -self._imu_omega if self._imu_yaw_invert else self._imu_omega
        else:
            omega = (vR - vL) / L
        vel = Twist()
        vel.linear.x = float(v)
        vel.angular.z = float(omega)
        self._vel_pub.publish(vel)
        v_odom = 0.0 if abs(v) < self._odom_linear_deadband else v
        omega_odom = 0.0 if abs(omega) < self._odom_angular_deadband else omega

        # ---- 轮式里程计积分 ----
        # 只发 Odometry 消息、不发 odom→base_link 的 TF: 本车已由 LiDAR SLAM 直接
        # 发布 map→base_link, 再发 odom→base_link 会让 base_link 有两个父系, TF 树冲突。
        now = self._now()
        if self._odom_t is None:
            self._odom_t = now
            return  # 首帧只记时间戳, 没有 dt 不积分
        dt = now - self._odom_t
        self._odom_t = now
        # 保护: 反馈轮询被打断(写命令让路 / 485 重连)时 dt 可能异常大,
        # 夹到 1s 上限, 避免单次积分出一个大台阶。
        dt = min(max(dt, 0.0), 1.0)
        # 中值积分: 本周期内航向近似为 yaw + ω·dt/2, 转弯时位置更接近真值
        self._odom_x += v_odom * math.cos(self._odom_yaw + omega_odom * dt / 2.0) * dt
        self._odom_y += v_odom * math.sin(self._odom_yaw + omega_odom * dt / 2.0) * dt
        self._odom_yaw += omega_odom * dt
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = float(self._odom_x)
        odom.pose.pose.position.y = float(self._odom_y)
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = self._yaw_to_quat(self._odom_yaw)
        # /wheel/odom 的速度字段使用死区后的值，避免下游再次把静止噪声当成运动；
        # /wheel/vel 仍保留底盘原始反馈。
        odom.twist.twist.linear.x = float(v_odom)
        odom.twist.twist.angular.z = float(omega_odom)
        self._odom_pub.publish(odom)

    @staticmethod
    def _yaw_to_quat(yaw: float) -> Quaternion:
        """yaw (绕 z 的航向角, 弧度) → 四元数 (x=y=0, z=sin(yaw/2), w=cos(yaw/2))"""
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    def destroy_node(self):
        self._stop_event.set()
        if self._poll_thread.is_alive():
            self._poll_thread.join(timeout=1.0)
        if self._write_thread.is_alive():
            self._write_thread.join(timeout=1.0)
        # 退出前必须先写 0 速: 轮速寄存器在底盘侧是"保持"语义, 节点被 Ctrl-C /
        # systemd 重启时若不停轮, 底盘会带着最后写入的速度继续跑。轮询线程已停,
        # 此时串口无争用。写失败也不能阻塞退出, 故整体兜住异常。
        try:
            if self._ser.is_open:
                self._set_wheels(0, 0)
                self._ser.close()
        except Exception as e:
            self.get_logger().warn(f"退出时停车/关串口失败: {e!r}")
        super().destroy_node()


def main():
    rclpy.init()
    node = GrinderRemote()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
