# -*- coding: utf-8 -*-
"""路径跟踪控制律。

只包含无 ROS、无 I/O 的纯逻辑; 几何与控制曲线见 PathUtils。
角速度输出均经过斜率限制和幅值限幅。
"""

import math

from .path_utils import PathUtils

# 绕障时允许更大的转角和角速度。
AVOID_MAX_BIAS = 0.35       # 绕障时航向偏角上限 (rad, ~20°)
AVOID_MAX_ANGULAR = 0.15    # 绕障时角速度上限 (rad/s)

# 兼容既有导入; 新代码应直接使用 PathUtils。
norm_angle = PathUtils.norm_angle
line_projection = PathUtils.line_projection
segment_end_speed_scale = PathUtils.segment_end_speed_scale


class LateralController:
    """横向偏差到航向偏置, 再输出角速度的有状态控制器。"""

    def __init__(self, vx, kp_h, kd_h, ki_h, ki_limit, kp_l, crab_ff,
                 deadband, correct_max_angular, angular_slew, dt=1.0 / 30.0,
                 cross_deadband=0.010, d_filter_tau=0.25, curv_ff=0.0,
                 cross_filter_tau=0.0, cross_filter_dist=0.0):
        """控制参数与 ROS 参数对应; 滤波时间常数为 0 表示直通。"""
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
        # D 项一阶低通系数: tau=0 时取 1.0, 即直通
        self._alpha_d = (self.dt / (self.d_filter_tau + self.dt)
                         if self.d_filter_tau > 0.0 else 1.0)
        # 横向偏差低通系数: tau=0 时取 1.0, 即直通
        self.cross_filter_tau = float(cross_filter_tau)
        # 按等效距离折算时间常数(0 = 只用 cross_filter_tau):
        # tau = min(cross_filter_tau, dist/vx), 只降不升, 慢速行为不变
        self.cross_filter_dist = float(cross_filter_dist)
        self._refresh_cross_alpha()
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
        """清除斜率限状态, 使新段首帧不继承上一拍的角速度。"""
        self._prev_w = None

    def seed_follow(self, heading_err, reset_integral=False):
        """进入 FOLLOW 时重置 D 项和滤波器; 按需清空横向积分。"""
        self._prev_heading_err = float(heading_err)
        self._heading_err_ema = 0.0
        self._d_filt = 0.0
        if reset_integral:
            self._cross_integral = 0.0
        # 横向低通不跨段继承, 首帧重新播种, 避免沿用上一段的滞后起点
        self._cross_filt = None

    def _refresh_cross_alpha(self):
        """按当前速度计算横向低通系数。"""
        tau = self.cross_filter_tau
        if self.cross_filter_dist > 0.0 and abs(self.vx) > 1e-3:
            tau_v = self.cross_filter_dist / abs(self.vx)
            tau = min(tau, tau_v) if tau > 0.0 else tau_v
        self._alpha_cross = (self.dt / (tau + self.dt)) if tau > 0.0 else 1.0

    # ============================================================
    #  控制律本体
    # ============================================================

    def follow(self, cross_track, line_dir, yaw, seg_len, s, avoid_offset=0.0):
        """计算 FOLLOW 线速度和角速度。

        返回 ``(v, w, cross_bias, heading_err, cross_integral)``。
        """
        # 绕障: 跟踪目标线横向平移 avoid_offset(detour 由 _update_detour 更新), 解除后回正
        cross_ctrl = cross_track - avoid_offset
        avoiding = abs(avoid_offset) > 1e-3
        # vx 可能经 /work_speed 在作业中变化, 每拍按当前速度重算低通滞后
        self._refresh_cross_alpha()
        if avoiding:
            # 绕障要快速跟随 detour 的横向平移, 低通会拖慢入障/回正, 直接旁路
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
        # 减 crab_ff: 报出偏航多转一个车体斜走角, 实际运动方向才落在线; 常量直接补静差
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
        # cross < 5cm 才累积(门限 1.5cm 时 3~4cm 稳态偏差积不出力); 带内冻结防伺服回 0
        if not in_band and abs(cross_ctrl) < 0.05:
            self._cross_integral += cross_ctrl * self.dt * self.ki_h
            self._cross_integral = float(
                max(-self.ki_limit, min(self.ki_limit, self._cross_integral)))
        # 积分作为前馈偏置注入 heading_err, 饱和 ±ki_limit; 带内不注入, 容差内仍会纠偏
        if not in_band:
            heading_err = norm_angle(heading_err - self._cross_integral)
        d_err = self._d_term(heading_err)
        # PD + 慢积分前馈 + 轮比漂移前馈, 加在限幅之前, 总输出仍受限
        w_cmd = self.kp_h * heading_err + self.kd_h * d_err + self._w_ff()
        # 绕障时放开角速度上限: 常规 0.05 rad/s 转 20° 需 12s
        w_lim = AVOID_MAX_ANGULAR if avoiding else self.correct_max_angular
        w_cmd = float(max(-w_lim, min(w_lim, w_cmd)))
        w_cmd = self._slew(w_cmd)   # 角速度斜率限制, 防中途突然甩
        return (float(self.vx), float(w_cmd), cross_bias, heading_err,
                self._cross_integral)

    # ============================================================
    #  内部工具
    # ============================================================

    def _clamp_w(self, w, lim=None):
        """角速度限幅, lim 缺省取 correct_max_angular。"""
        lim = self.correct_max_angular if lim is None else float(lim)
        return float(max(-lim, min(lim, w)))

    def _w_ff(self):
        """计算轮速不匹配造成的偏航漂移前馈。"""
        return self._clamp_w(-self.curv_ff * self.vx)

    def _d_term(self, heading_err):
        """计算航向误差的微分项, 可选一阶低通。"""
        d_raw = (heading_err - self._prev_heading_err) / self.dt
        self._prev_heading_err = heading_err
        if self.d_filter_tau <= 0.0:
            return d_raw
        self._d_filt += (d_raw - self._d_filt) * self._alpha_d
        return self._d_filt

    def _band(self, avoiding):
        """横向软死区带宽 (m), follow 与 _lateral_bias 共用。

        绕障时取 0: 目标已是横移后的线, 容差会拖慢绕障。
        """
        return 0.0 if avoiding else self.cross_deadband

    def _lateral_bias(self, cross_ctrl, seg_len, s, avoiding):
        """把横向偏差转换为航向偏置; 小偏差微调, 大偏差朝前方虚拟点斜插。"""
        band = self._band(avoiding)       # 绕障带宽取 0, 满力纠偏
        abs_c = abs(cross_ctrl)
        if abs_c < band:                  # 软死区带内: 容差不纠偏, 输出 0
            return 0.0
        if abs_c > 0.05:
            # 大偏差: 朝前方 lookahead 虚拟点斜插, 不减死区(绕障回线/大行首残差主力)
            remaining = max(0.15, seg_len - s)
            lookahead = min(0.5, max(0.15, remaining * 0.5))
            bias = math.atan2(cross_ctrl, lookahead)
            # 限幅 4.6°: 1.7° 时 cbias 卡死在 -1.72°, 而 crab 角需 -1.98°
            bias_max = AVOID_MAX_BIAS if avoiding else 0.08   # 绕障 20°, 常规 4.6°
        else:
            # 减死区(而非带内归零): 带外偏置从 0 连续起振, 无边界跳变
            cross_eff = math.copysign(abs_c - band, cross_ctrl)
            bias = math.atan2(self.kp_l * cross_eff, 0.08)
            # 限幅 2.9°: 1.15° 时 1~5cm 偏差的偏置被卡死
            bias_max = AVOID_MAX_BIAS if avoiding else 0.05   # 常规 2.9°
        return float(max(-bias_max, min(bias_max, bias)))

    def _slew(self, w):
        """角速度斜率限制: 每帧最多变 angular_slew·dt, 防瞬时跳变。"""
        if self._prev_w is None:
            self._prev_w = w
            return w
        max_dw = self.angular_slew * self.dt
        w = float(max(self._prev_w - max_dw, min(self._prev_w + max_dw, w)))
        self._prev_w = w
        return w
