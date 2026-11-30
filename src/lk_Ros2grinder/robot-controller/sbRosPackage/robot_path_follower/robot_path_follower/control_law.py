# -*- coding: utf-8 -*-
"""path_follower 的控制律 — 纯逻辑, 无 ROS / 无 I/O / 不打印

把 FOLLOW(路径跟踪) 与 GO_DRIVE(斜插上线) 两段的角速度生成从 path_follower.py
里抽出来, 让
  * 生产节点  robot_path_follower.path_follower
  * 离线复现  _archive/_site_diag/_pf_sim.py
共用同一份实现。

为什么要抽: 这段控制律此前有 2~3 份拷贝(生产 1 份 + 仿真脚本若干), 副本一旦不同步
就会造出"看起来成立"的假结论 —— 历史上曾因 sim 副本的常量与生产版本不一致, 反解
出恒定的 ~1.5° 矛盾值, 骗过一整个分析周期。抽成一份后, 离线 A/B(改分支/改增益)与
线上行为必然一致, 且线上调参只需改一处。

设计约束: 只吃传入的标量, 不订阅话题、不读参数服务器、不打印、不 publish。
"""

import math

# 绕障(横向平移追踪)时放开的限幅 —— 常规贴线纠偏只有 0.08/0.05 rad 的偏角与
# 0.05 rad/s 的角速度, 挪不动 0.35m 的横移量(转 20° 要 12s), 绕障等不了。
AVOID_MAX_BIAS = 0.35       # 绕障时航向偏角上限 (rad, ~20°)
AVOID_MAX_ANGULAR = 0.15    # 绕障时角速度上限 (rad/s)


def norm_angle(a):
    """把角度规整到 (-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


def line_projection(p0, p1, x, y):
    """机器人 (x, y) 相对直线 p0→p1 的投影, 返回 (seg_len, s, cross)

    这三个量是 path_follower 状态机的高频输入, 此前在 _finish_turn / TURN_ADJUST /
    GO_DRIVE / FOLLOW 四个分支里各写了一遍(逐字符相同), 任一处改了判据就会与控制律
    的输入口径分叉 —— 与模块头写的"副本不同步造假结论"是同一类风险。

        seg_len  线段长 (m)
        s        沿程位置 (m): p0 处为 0, p1 处为 seg_len
        cross    横向偏差 (m): >0 = 机器人在线段左侧(与绕障横移同号)

    段长退化为 0(p0 == p1)时用 1e-6 兜底, 与原各分支写法一致; 三个量的运算顺序也
    保持原样, 避免抽出来之后产生 1 ulp 级差异。

    线段朝向(atan2(dy, dx))不入返回值: 它只被 GO_DRIVE/FOLLOW 的转向分支用到, 就地
    算一行比让所有调用点都解包第四个值更清楚。
    """
    dx_l = p1[0] - p0[0]
    dy_l = p1[1] - p0[1]
    seg_len = math.hypot(dx_l, dy_l)
    den = max(seg_len, 1e-6)
    dx_r = x - p0[0]
    dy_r = y - p0[1]
    return (seg_len,
            (dx_r * dx_l + dy_r * dy_l) / den,
            -(dx_r * dy_l - dy_r * dx_l) / den)


class LateralController:
    """横向(cross→航向偏置) + 航向(PD + 慢积分前馈) 串级控制律

    内部状态 5 个, 全部由本类持有:
        _prev_heading_err  D 项用的上一拍航向误差
        _cross_integral    横向积分(折算成航向偏置), 默认跨段继承; 上一行末偏出
                           容差带时由 seed_follow(reset_integral=True) 清零
        _heading_err_ema   航向误差 EMA(α=0.25, τ≈3 帧), 进 FOLLOW 时清零
        _prev_w            上一拍角速度命令(斜率限用), 状态切换时清空
        _cross_filt        横向偏差一阶低通(cross_filter_tau=0 时不用), 进 FOLLOW 时重播种

    构造参数一一对应 path_follower 的 ROS 参数, 见那边的 declare_parameter。
    """

    def __init__(self, vx, kp_h, kd_h, ki_h, ki_limit, kp_l, crab_ff,
                 deadband, correct_max_angular, angular_slew, dt=1.0 / 30.0,
                 cross_deadband=0.010, d_filter_tau=0.25, curv_ff=0.0,
                 cross_filter_tau=0.0):
        """deadband = 航向死区(rad); cross_deadband = 横向软死区带宽(m)

        两个默认值刻意与 path_follower 的 ROS 参数默认保持一致(0.010 / 0.25s):
        此前默认是历史值 0.01 / 0.0, 离线脚本漏传就会跑在与线上不同的律上 ——
        正是模块头警告过的"副本不同步造假结论"(曾凭空反解出恒定 ~1.5° 的矛盾)。

        d_filter_tau: D 项(航向误差微分)的一阶低通时间常数(s)。0 = 不滤波(历史行为,
        逐位一致)。>0 时把微分的噪声增益从 1/dt 压到 1/tau —— 它压的是 D 通道的
        量测噪声。注意原注释"低通是为了让 kd_h 能调到有阻尼的量级"的前提已被证伪
        (2026-09-14, 见 _d_term): kd_h 在这条回路上不构成阻尼通道, 低通只影响噪声代价。

        curv_ff: 直行偏航漂移前馈(rad/m)。
        crab_ff 补的是"车体斜走"这个常量**偏置**, curv_ff 补的是左右轮有效速度不匹配
        造成的**恒定角速率**(开环 ω≡0 直行时车身仍在慢慢转)。标定口径与取值见
        path_follower 的 curv_deg_per_m 注释; 传 0(默认) = 逐位退回到历史行为。

        刻意放在形参末尾并给默认值: 离线脚本 _pf_sim.py 等按位置传参的调用点不受影响。

        cross_filter_tau: 横向偏差进控制律前的一阶低通时间常数(s), 0 = 直通(历史行为)。
        2026-10-17 实测: /odom_base 单帧位移 median 2.2mm、p99 13.4mm(真实应 1.3mm),
        定位噪声经横向回路放大成 0.311Hz、±0.026rad/s 的转向指令 = 现场 2~3s 一次
        的左右摆。离线回放 A/B: τ=1.0s 时 w σ 13.0→9.3mrad/s、0.25~0.7Hz 幅值 -38%,
        而慢速真实回线(0.02~0.08Hz)衰减 <5%。绕障时旁路本滤波(detour 需要快速响应)。
        """
        self.vx = float(vx)
        self.kp_h = float(kp_h)
        self.kd_h = float(kd_h)
        self.ki_h = float(ki_h)
        self.ki_limit = float(ki_limit)
        self.kp_l = float(kp_l)
        self.crab_ff = float(crab_ff)
        self.curv_ff = float(curv_ff)
        self.deadband = float(deadband)                  # 航向死区 (rad)
        self.cross_deadband = float(cross_deadband)      # 横向软死区带宽 (m)
        self.correct_max_angular = float(correct_max_angular)
        self.angular_slew = float(angular_slew)
        self.dt = float(dt)
        self.d_filter_tau = float(d_filter_tau)
        # 一阶低通系数: tau=0 时取 1.0 ⇒ 直通(与历史行为逐位一致)
        self._alpha_d = (self.dt / (self.d_filter_tau + self.dt)
                         if self.d_filter_tau > 0.0 else 1.0)
        # 横向偏差低通: 同上, tau=0 ⇒ 1.0 直通
        self.cross_filter_tau = float(cross_filter_tau)
        self._alpha_cross = (self.dt / (self.cross_filter_tau + self.dt)
                             if self.cross_filter_tau > 0.0 else 1.0)
        self._cross_filt = None
        # 全部状态清零 (节点启动时)
        self._prev_heading_err = 0.0
        self._cross_integral = 0.0
        self._heading_err_ema = 0.0
        self._d_filt = 0.0
        self._prev_w = None

    # ============================================================
    #  状态管理 (由状态机在合适的时机调用)
    # ============================================================

    def reset_slew(self):
        """状态切换时清斜率限, 让新段从头开始 (只压中途突变, 不压初始纠偏)"""
        self._prev_w = None

    def seed_follow(self, heading_err, reset_integral=False):
        """TURN / TURN_ADJUST → FOLLOW 交接: 播种 D 项历史, EMA 重来, 积分默认保留

        积分默认不重置是刻意的: crab 角是车体系常量, 补偿应跨段继承。
        2026-10-19: 增加 reset_integral —— 若上一行末仍偏出容差带, 这份积分可能是在
        追一个错的基准(定位偏了/回线没完成), 由调用方(path_follower._seed_follow_new_row)
        在进新行前清零, 避免把错误前馈带进下一行。
        """
        self._prev_heading_err = float(heading_err)
        self._heading_err_ema = 0.0
        self._d_filt = 0.0
        if reset_integral:
            self._cross_integral = 0.0
        # 横向低通不跨段继承: 新段首帧直接播种, 否则 τ=1s 的滞后会把上一段的
        # 偏差当作起点, 入段 ~1s 内纠偏迟钝
        self._cross_filt = None

    # ============================================================
    #  控制律本体
    # ============================================================

    def go_drive(self, cross_track, line_dir, yaw):
        """GO_DRIVE: 起点已对准后的直行段 —— 航向 PD + 横向容差带。

        本段没有横向纠偏通道(横向偏差不参与转向), 唯一的转向是"沿 line_dir 保持
        航向"的 PD —— 它吃原始 yaw(不套 EMA、不套 0.1° 航向死区), 所以量测噪声
        直接变成角速度输出 = 用户看到的直行抖动。

        容差带(2026-09-13): |cross| < cross_deadband 时**完全不给纠偏转向**, 机器人绝对
        直行; 偏差在带内既不扩大也不缩小。越出带宽才恢复航向 PD。
        D 项在带内**照常推进**(仍吃真实 heading_err), 否则出带首帧的差商尖峰会顶出
        一帧角速度(go_drive 不套斜率限, 这个尖峰挡不住)。
        取共享的 cross_deadband(与 FOLLOW 同一带宽、同一参数), 不再用历史 2mm 常数。

        带内唯一的旋转输出是 _w_ff()(轮比漂移前馈, 默认 0 ⟹ 逐位同历史行为):
        见该函数说明 —— ω 恒为 0 在左右轮不匹配的车上物理上并不等于"直行"。

        带内的代价: 进带时若 GO_TURN 留有航向残差, 该残差在带内不再被收敛, 横向
        会漂到带宽边缘才被 PD 刹住 ⟹ 入点横向最多偏约 1.5cm(在容差内)。
        返回 (v, w)。
        """
        heading_err = norm_angle(line_dir - self.crab_ff - yaw)
        d_err = self._d_term(heading_err)     # 无论是否带内都推进, 保证出带无尖峰
        if abs(cross_track) < self.cross_deadband:
            # 容差带内: 不纠偏 —— 但已知的轮比漂移前馈照发。带内"不给转向"的本意是
            # 不追量测噪声/不把偏差伺服回 0; 而 ω=0 在左右轮不匹配的车上会**物理地**
            # 转出这条带(curv_ff 就是实测出来的那个速率), 那与带的本意正相反。
            # curv_ff=0(默认)时以下逐位等于历史行为 `w = 0`。
            return float(self.vx), self._w_ff()
        w_cmd = self.kp_h * heading_err + self.kd_h * d_err
        return float(self.vx), self._clamp_w(w_cmd + self._w_ff())

    def follow(self, cross_track, line_dir, yaw, seg_len, s,
               avoid_offset=0.0, low_observability=False):
        """FOLLOW: 沿当前段跟踪, 匀速前进 + 纠偏。

        容差带内(|cross| < cross_deadband, 绕障除外)横向回路整体静默:
        P 偏置为 0、积分既不累积也不注入 ⟹ 航向对齐时 w 只剩 _w_ff()(轮比漂移前馈,
        默认 0 ⟹ 恒为 0), 机器人绝对直行, 带内偏差既不扩大也不缩小。
        带外才按软死区/动态弧线纠偏。

        返回 (v, w, cross_bias, heading_err, cross_integral); 后三项只供 [DBG]
        日志使用, 不参与控制。
        """
        # 绕障: 跟踪目标线横向平移 avoid_offset(detour 模式由 _update_detour 更新),
        # 用"等效横向偏差"驱动纠偏 → 机器人沿平移后的线通过障碍, 障碍解除后回正。
        # 2026-09-13 试过的"3 帧中值+限速跟踪"/"台阶拒绝+保持"是针对**台阶**的,
        # 离线 A/B 判负 —— 挡台阶的正确位置在位姿入口, 见 _update_ctrl_pose。
        # 2026-10-17 新增的是**宽带噪声**低通(cross_filter_tau), 与台阶处理无关:
        # 定位噪声 σ 数 mm 被 1.25rad/m 的横向增益放大成 0.3Hz 转向摆动。
        cross_ctrl = cross_track - avoid_offset
        avoiding = abs(avoid_offset) > 1e-3
        if avoiding:
            # 绕障要快速跟随 detour 的横向平移, 低通会拖慢入障/回正, 直接旁路
            self._cross_filt = cross_ctrl
        elif low_observability:
            # 低置信长直线：PathFollower 提供锁存或平滑过渡后的横偏，
            # 控制律不再自行追 NDT 横向噪声。
            self._cross_filt = cross_ctrl
        elif self.cross_filter_tau > 0.0:
            if self._cross_filt is None:
                self._cross_filt = cross_ctrl      # 首帧播种, 避免从 0 爬升
            else:
                self._cross_filt += self._alpha_cross * (cross_ctrl - self._cross_filt)
            cross_ctrl = self._cross_filt

        band = self._band(avoiding)              # 横向软死区带宽 (绕障时为 0)
        in_band = abs(cross_ctrl) < band         # 容差带内: 横向回路整体静默
        cross_bias = self._lateral_bias(cross_ctrl, seg_len, s, avoiding)
        # 减掉 crab_ff: 先让"报出偏航"多转一个车体斜走角, 实际运动方向才落在线上。
        # 这项是常量, 直接把静差补掉, 不再依赖慢积分(见 crab_deg 的标定注释)。
        heading_err = norm_angle(line_dir - cross_bias - self.crab_ff - yaw)
        # EMA 平滑航向误差: 加强滤波减少抖动 (α=0.25, τ≈3 帧)
        self._heading_err_ema = self._heading_err_ema * 0.75 + heading_err * 0.25
        heading_err = self._heading_err_ema
        # 航向微死区: 0.1° 只挡传感器本底噪声
        if abs(heading_err) < self.deadband:
            heading_err = 0.0
        # 积分: 接近线时累积恒定补偿; cross 变号(过线)时砍半防过冲加剧 S 型
        if (self._cross_integral > 0) != (cross_ctrl > 0):
            self._cross_integral *= 0.5
        # cross 小(<5cm) 才累积, 压惯性; cross 大时保持不动, 由 P 负责快速回线。
        # 2026-09-12: 原门限 1.5cm 使 3~4cm 稳态偏差时积分永不出力(永远走不到
        # 1.5cm 内), 放到 5cm 让积分在稳态偏差区间也能积出恒定补偿抵消 crab 角。
        # 2026-09-13: 带内**冻结**累积(带内本就无意把偏差收小), 否则积分会把容差段
        # 里的偏差慢慢伺服回 0, 与"既不扩大也不缩小"矛盾。
        if (not low_observability and not in_band
                and abs(cross_ctrl) < 0.05):
            self._cross_integral += cross_ctrl * self.dt * self.ki_h
            self._cross_integral = float(
                max(-self.ki_limit, min(self.ki_limit, self._cross_integral)))
        # 积分作为前馈偏置注入 heading_err (左偏→积分正→heading 更负→右转压惯性)。
        # 带内也**不注入**: 已积的补偿(≤ki_limit=1.72°)如果照旧注入, 带内航向对齐时
        # 仍会输出角速度 —— 这是除 P 通道外唯一残留的"容差内仍纠偏"通路。
        if not in_band:
            heading_err = norm_angle(heading_err - self._cross_integral)
        d_err = self._d_term(heading_err)
        # PD + 慢积分前馈 + 轮比漂移前馈: P/D 响应瞬态, 慢积分抵消恒定惯性,
        # w_ff 抵消开环就在转的那部分(见 _w_ff)。加在限幅**之前**, 故总输出仍受限。
        w_cmd = self.kp_h * heading_err + self.kd_h * d_err + self._w_ff()
        # 绕障时放开角速度上限: 常规上限转过 20° 需要 12s, 绕障等不了
        w_lim = AVOID_MAX_ANGULAR if avoiding else self.correct_max_angular
        w_cmd = float(max(-w_lim, min(w_lim, w_cmd)))
        w_cmd = self._slew(w_cmd)   # 角速度斜率限制, 防中途突然甩
        return (float(self.vx), float(w_cmd), cross_bias, heading_err,
                self._cross_integral)

    # ============================================================
    #  内部工具
    # ============================================================

    def _clamp_w(self, w, lim=None):
        """角速度限幅(lim 缺省取 correct_max_angular)"""
        lim = self.correct_max_angular if lim is None else float(lim)
        return float(max(-lim, min(lim, w)))

    def _w_ff(self):
        """左右轮不匹配造成的偏航漂移前馈(rad/s)

        口径: 开环 ω≡0 直行实测 ψ(s) = ψ0 + c·s(c = curv_ff, rad/m; 标定见
        lidar_offset_calib 的第二步), 即车身在以 c·vx 的速率自己转。物理偏航率
        ≈ 指令 w + c·vx ⟹ 取 w = -c·vx 把它抵消。

        vx 会经 /work_speed 实时改(path_follower._work_speed_cb 里 `_ctl.vx = v`),
        故**每次调用现算**, 不能在构造时算死。

        本函数是唯一一条不走 follow/go_drive 限幅的输出路径(go_drive 的容差带分支),
        所以自带上限: |w_ff| ≤ correct_max_angular —— 即便现场把 curv_deg_per_m 拉到
        量程上限、vx 又拉满, 前馈本身也不会超过正常纠偏的最大角速度。
        """
        return self._clamp_w(-self.curv_ff * self.vx)

    def _d_term(self, heading_err):
        """D 项的微分 + 可选一阶低通; 同时推进 _prev_heading_err。

        ⚠ 2026-09-14 更正 —— 本节原先自述"heading_err 的微分里含 -yaw' = -w, 所以
        **D 项是这条横向回路唯一可用的阻尼通道**, kd_h 只能取 0.15 ⟹ ζ≈0.03 ⟹ 欠阻尼
        谐振", 该论断**不成立**, 已由离线扫描证伪(_archive/_site_diag/_pf_sim.py 段 10,
        与生产共用同一份本文件)。勿再据此调大 kd_h。

        真实结构: herr = line_dir - cross_bias - crab_ff - yaw, 其微分含 -ψ̇ = -w, 而 w
        恰恰是本拍要求解的角速度 ⟹ 与 w = kp_h·herr + kd_h·(d herr/dt) 构成代数环。
        小偏差下 cross_bias ≈ (kp_l/0.08)·cross, 解出:

            w = [ kp_h·herr - kd_h·(kp_l/0.08)·vx·(ψ+crab) ] / (1 + kd_h)

        第二项的系数 kd_h·0.375·0.05 ≈ 0.019·kd_h, 比 kp_h = 0.35 小两个数量级 ⟹ kd_h
        实际只做了一件事: **把回路总增益除以 (1+kd_h)**, 效果等价于降 kp_h(离线实测
        kd .15→.80 时 3cm 残差收敛 39.0→39.4s, 正是"增益被压低"的特征), 不是加阻尼。

        回路的阻尼来自 herr 里的 -yaw 本身: y' = vx·(ψ+crab) ⟹ kp_h·herr 已含
        ≈ -(kp_h/vx)·y' 的速率反馈; 按二阶约化(忽略慢积分)得 ζ ≈ 2(过阻尼), 与原注释
        的 0.03 差两个数量级 ⟹ 并不存在"只能靠 D 补阻尼"的欠阻尼模态。现场摆动也不是
        该模态被激起: herr 谱峰在 7.3~15s, 比回路模态(当前 kp_l=0.03 ⟹ ω_n = 0.081
        rad/s ⟹ T ≈ 78s)快 5~11 倍 ⟹ 是外部扰动(位姿慢漂移)原样穿透, 回路以 ~45% 的
        跟随增益把它复制成真实横移(离线段 9)。

        离线代价实测(σ_pos=6mm: 漂移 1.2cm / 2.4cm 两档): kd_h 0.15→0.80, σ_摆 恒为
        0.27cm / 0.49cm 不动, 而 |w|均 涨 1.9~2.2 倍 —— 加 kd 只把量测噪声更多地送进
        执行器, 不换来任何精度的改善。

        低通本身仍保留: 它把噪声增益从 1/dt 拉到 1/tau, 代价是相位滞后(tau=0.25s 在
        0.08 rad/s 处只有 ~1°)。d_filter_tau = 0 时逐位等价于历史行为。
        """
        d_raw = (heading_err - self._prev_heading_err) / self.dt
        self._prev_heading_err = heading_err
        if self.d_filter_tau <= 0.0:
            return d_raw
        self._d_filt += (d_raw - self._d_filt) * self._alpha_d
        return self._d_filt

    def _band(self, avoiding):
        """横向软死区带宽(m) —— 单一来源, follow 与 _lateral_bias 共用

        绕障时取 0: 那时目标是横移后的线, 容差会拖慢绕障, 且绕障段角速度限幅已放开。
        """
        return 0.0 if avoiding else self.cross_deadband

    def _lateral_bias(self, cross_ctrl, seg_len, s, avoiding):
        """横向偏差 → 航向偏置 (三段硬分支 + 小偏差软死区)

        低偏差用固定 0.08m 分母 (kp_l/0.08 = 1.25 rad/m), 大偏差改成朝前方
        lookahead 处的虚拟点斜插(动态弧线), 避免生硬回正。

        横向软死区(2026-09-13): 带内 |cross| < cross_deadband 一律不纠偏 —— 地坪研磨
        允许 1~2cm 残差, 而回路把量测噪声(cross σ≈6mm)当真实误差伺服, 正是"直行持续
        小幅转向/抖动"的来源。带外先减掉带宽再算 ⟹ 输出从 0 连续起振, 不像硬死区在
        边界整段跳变(1cm 硬死区被噪声反复过界触发翻转, 历史 A/B 已判负)。
        带宽 1.5cm → 1.0cm (2026-09-14 现场实测): 软死区一旦把带内放开, 偏差就被
        "养"到带边才被刹住 —— 同一个作业里 |cross| 的 σ 由 0.93cm(带宽 0)抬到
        1.13~1.38cm、带内占比由 90% 掉到 64%(另一段 38%), 即稳态残差整体上移半个
        带宽, 用户看到的就是这条游走。收到 1.0cm 仍给容差, 但不再放养到 1.5cm。
        绕障时带宽取 0(满力纠偏): 那时目标是横移后的线, 容差会拖慢绕障。

        注: 两个分支的限幅不同(2.9° / 4.6°), 在 |cross|=5cm 处存在 1.72° 的阶跃。
        2026-09-13 离线 A/B 判过(_archive/_site_diag/_pf_ab.py, 基线取线上配置
        cross_deadband=0 + d_filter_tau=0.25): 换连续式(SoftClip)后 σ / p-p / |w| 与
        现状重合(差异 ≤0.01cm), 反而把 5~10cm 大偏差段的纠偏力削掉(4.58°→2.6~3.5°),
        "大行首残差"工况稳态 p-p 0.37→0.49cm ⟹ 该阶跃不构成自激, **维持分支式不改**。
        现场 cross 峰-峰 3.9~5.3cm 与它无关(离线本底 σ 仅 0.37~0.45cm): 主导是位姿链的
        TF 台阶, 见 path_follower 文件头。
        """
        band = self._band(avoiding)       # 绕障不减死区, 满力纠偏
        abs_c = abs(cross_ctrl)
        if abs_c < band:                  # 软死区带内: 容差不纠偏, 输出 0
            return 0.0
        if abs_c > 0.05:
            # 大偏差: 朝前方 lookahead 处的虚拟点斜插(动态弧线), 避免生硬回正。
            # 此支路刻意不减死区: 它是"绕障回线/大行首残差"的主力纠偏力, 削弱会明显
            # 拖慢回线(见本函数注: 历史 A/B 已判 SoftClip 削大偏差段为负收益),
            # 且 1.5cm 带宽对 >5cm 偏差的相对影响本就很小。
            remaining = max(0.15, seg_len - s)
            lookahead = min(0.5, max(0.15, remaining * 0.5))
            bias = math.atan2(cross_ctrl, lookahead)
            # 2026-09-12 实测: 限幅 1.7° 时日志 cbias 只出现 -1.72°, 输出被卡死;
            # 而 crab 角(运动方向-报出偏航)系统性 -1.98° 是物理所需 → 放到 4.6°。
            bias_max = AVOID_MAX_BIAS if avoiding else 0.08   # 绕障 20°, 常规 4.6°
        else:
            # 减死区(而非带内归零): 带外偏置从 0 连续起振, 无边界跳变
            cross_eff = math.copysign(abs_c - band, cross_ctrl)
            bias = math.atan2(self.kp_l * cross_eff, 0.08)
            # 1~5cm 偏差同样被 1.15° 卡死 → 放到 2.9°。
            bias_max = AVOID_MAX_BIAS if avoiding else 0.05   # 常规 2.9°
        return float(max(-bias_max, min(bias_max, bias)))

    def _slew(self, w):
        """角速度斜率限制: 每帧最多变 angular_slew·dt, 防瞬时角速度跳变(中途甩)"""
        if self._prev_w is None:
            self._prev_w = w
            return w
        max_dw = self.angular_slew * self.dt
        w = float(max(self._prev_w - max_dw, min(self._prev_w + max_dw, w)))
        self._prev_w = w
        return w
