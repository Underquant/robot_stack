"""运动段控制器（纯 Python，无 ROS 依赖，可离线单测）。

每段都是“静止 → 静止”：直线段 Line(a→b) 或原地旋转 Turn(→heading)。

上层（轨迹）
  MotionProfile：S 型 / 梯形速度插值，给出参考 位置 s_ref(t)、速度 v_ff(t)
  摩擦前馈：FrictionFF(v_ref)
下层（双闭环）
  位置环：纵向 P（s_ref - s → 速度修正，限幅）；
          横向 过阻尼二阶：w = -k1·ψ - (k1/2ζ)²·e / v      （ζ > 1 → 无振荡收敛）
          旋转 P（θ_ref - θ → 角速度修正）
  速度环：PI(v_ref - v_meas)，积分限幅 + 条件积分防饱和；角速度同理
时间缩放：实际位置落后参考超过 track_err_max（被挡、collision_monitor 减速）→ 冻结曲线时间，
          参考不会“跑远”；冻结累计超过 stall_time → BLOCKED。
完成判定：曲线结束 且 位置误差 < 容差 且 实测速度≈0 持续 settle_time → DONE。
"""
import math
from dataclasses import dataclass

import numpy as np

from .friction import FrictionFF
from .pid import PI, clamp
from .profile import MotionProfile

SEG_RUNNING, SEG_DONE, SEG_BLOCKED = 'running', 'done', 'blocked'
RUNNING, DONE, BLOCKED = SEG_RUNNING, SEG_DONE, SEG_BLOCKED   # 兼容别名


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class MotionParams:
    # ---- 轨迹（上层）----
    v_max: float = 0.35
    w_max: float = 0.6
    a_max: float = 0.5          # 线加速度 m/s²
    j_max: float = 1.5          # 线加加速度 m/s³；<= 0 → 梯形
    alpha_max: float = 1.2      # 角加速度 rad/s²
    jerk_ang: float = 4.0       # 角加加速度 rad/s³；<= 0 → 梯形
    # ---- 位置环 ----
    kp_s: float = 1.2           # 纵向位置 P（1/s）
    v_corr_max: float = 0.15    # 纵向位置环最大速度修正 m/s
    k_heading: float = 2.0      # 横向闭环 k1（航向误差增益）
    zeta: float = 1.3           # 横向闭环阻尼比（> 1 过阻尼）
    v_sched_min: float = 0.12   # 横向增益调度用的最小速度
    kp_yaw: float = 2.5         # 旋转角度 P（1/s）
    w_corr_max: float = 0.6     # 角度环最大角速度修正 rad/s
    reverse_max: float = 0.05   # 位置环允许的最大倒车速度（越过终点时回拉）
    # ---- 速度环（PI + 防饱和）----
    kp_v: float = 0.3
    ki_v: float = 0.8
    i_v: float = 0.08
    kp_w: float = 0.3
    ki_w: float = 0.8
    i_w: float = 0.15
    # ---- 摩擦前馈 ----
    fc_v: float = 0.0           # 库仑项 m/s（实车：刚好起步的最小线速度指令）
    fv_v: float = 0.0           # 粘滞项（无量纲比例）
    fc_w: float = 0.0
    fv_w: float = 0.0
    # ---- 完成 / 堵转 ----
    goal_tol: float = 0.03
    yaw_tol: float = 0.02
    stop_v: float = 0.02
    stop_w: float = 0.05
    settle_time: float = 0.25
    finish_timeout: float = 3.0
    track_err_max: float = 0.15
    yaw_err_max: float = 0.3
    stall_time: float = 4.0
    # ---- 时延补偿 ----
    pose_latency: float = 0.10  # 定位位姿相对“现在”的延迟 s：用实测速度外推补偿（防止行末/转弯过冲）
    actuator_tau: float = 0.12  # 底盘速度响应时间常数 s：加速度前馈 u += tau·a_ref，抵消执行滞后


class SegmentController:
    def __init__(self, params: MotionParams = None):
        self.p = params or MotionParams()
        self.kind = None
        self._new_loops()

    def _new_loops(self):
        p = self.p
        self.pi_v = PI(p.kp_v, p.ki_v, p.i_v, out_limit=p.v_max + p.v_corr_max)
        self.pi_w = PI(p.kp_w, p.ki_w, p.i_w, out_limit=p.w_max + p.w_corr_max)
        self.ff_v = FrictionFF(p.fc_v, p.fv_v)
        self.ff_w = FrictionFF(p.fc_w, p.fv_w)

    # ------------------------------------------------------------------ start
    def start_line(self, a, b):
        self.kind = 'line'
        self.a, self.b = np.asarray(a, float), np.asarray(b, float)
        d = self.b - self.a
        self.L = float(np.linalg.norm(d))
        self.dir = d / max(self.L, 1e-9)
        self.heading = math.atan2(d[1], d[0])
        self.prof = MotionProfile(self.L, self.p.v_max, self.p.a_max, self.p.j_max)
        self._reset_run()

    def start_turn(self, yaw_now, target):
        self.kind = 'turn'
        self.yaw0 = float(yaw_now)
        self.target = float(target)
        self.delta = wrap(self.target - self.yaw0)
        self.prof = MotionProfile(self.delta, self.p.w_max, self.p.alpha_max, self.p.jerk_ang)
        self._reset_run()

    def _reset_run(self):
        self._new_loops()
        self.t = 0.0
        self.t_after = 0.0
        self.frozen = 0.0
        self.still = 0.0
        self.err = 0.0
        self.status = SEG_RUNNING

    def stop(self):
        self.kind = None

    @property
    def active(self):
        return self.kind is not None and self.status == SEG_RUNNING

    # ------------------------------------------------------------------ update
    def update(self, pose, v_meas, w_meas, dt, meas_ok=True):
        """pose=(x, y, yaw)。返回 (v_cmd, w_cmd, status)。"""
        if self.kind is None:
            return 0.0, 0.0, SEG_DONE
        if self.status != SEG_RUNNING:
            return 0.0, 0.0, self.status
        pose = self._predict(pose, v_meas, w_meas)
        if self.kind == 'line':
            v_ref, w_ref, err, lag, tol = self._line_refs(pose, v_meas)
        else:
            v_ref, w_ref, err, lag, tol = self._turn_refs(pose)

        # 时间缩放：严重滞后时冻结参考时间
        if lag:
            self.frozen += dt
            if self.frozen > self.p.stall_time:
                return self._finish(SEG_BLOCKED)
        else:
            self.frozen = 0.0
            self.t += dt
        if self.t >= self.prof.duration:
            self.t_after += dt

        # 完成判定：曲线走完 + 到位 + 静止并保持
        if self.t >= self.prof.duration and abs(err) < tol:
            still = abs(v_meas) < self.p.stop_v and abs(w_meas) < self.p.stop_w
            self.still = self.still + dt if (still or not meas_ok) else 0.0
            if self.still >= self.p.settle_time:
                return self._finish(SEG_DONE)
            v_ref, w_ref = 0.0, 0.0
        if self.t_after > self.p.finish_timeout:
            return self._finish(SEG_DONE if abs(err) < 4 * tol else SEG_BLOCKED)

        # 速度环（PI + 防饱和）+ 摩擦前馈
        lead = self.p.actuator_tau * getattr(self, 'a_ref', 0.0) if self.t < self.prof.duration else 0.0
        lead_v, lead_w = (lead, 0.0) if self.kind == 'line' else (0.0, lead)
        ffv = v_ref + lead_v + self.ff_v(v_ref)
        ffw = w_ref + lead_w + self.ff_w(w_ref)
        if meas_ok:
            v_cmd = self.pi_v.update(v_ref - v_meas, dt, ff=ffv)
            w_cmd = self.pi_w.update(w_ref - w_meas, dt, ff=ffw)
        else:
            self.pi_v.reset()
            self.pi_w.reset()
            v_cmd, w_cmd = ffv, ffw
        if v_ref == 0.0 and w_ref == 0.0:                   # 停稳阶段：不让积分残留推车
            self.pi_v.reset()
            self.pi_w.reset()
            v_cmd = w_cmd = 0.0
        v_cmd = clamp(v_cmd, -self.p.reverse_max, self.p.v_max + self.p.v_corr_max)
        w_cmd = clamp(w_cmd, -(self.p.w_max + self.p.w_corr_max), self.p.w_max + self.p.w_corr_max)
        return v_cmd, w_cmd, SEG_RUNNING

    def _predict(self, pose, v, w):
        L = self.p.pose_latency
        if L <= 0.0:
            return pose
        x, y, th = pose
        th_m = th + 0.5 * w * L
        return x + v * math.cos(th_m) * L, y + v * math.sin(th_m) * L, th + w * L

    def _finish(self, status):
        self.status = status
        return 0.0, 0.0, status

    def _line_refs(self, pose, v_meas):
        p = self.p
        x, y, yaw = pose
        rel = np.array([x, y]) - self.a
        s = float(rel @ self.dir)
        e = float(self.dir[0] * rel[1] - self.dir[1] * rel[0])       # 横向误差，左正
        psi = wrap(yaw - self.heading)                                 # 航向误差
        s_ref, v_ff, a_ff = self.prof.sample(self.t)
        self.a_ref = a_ff
        err_s = s_ref - s
        lag = err_s > p.track_err_max and self.t < self.prof.duration
        v_ref = v_ff + clamp(p.kp_s * err_s, -p.v_corr_max, p.v_corr_max)
        v_ref = clamp(v_ref, -p.reverse_max, p.v_max + p.v_corr_max)
        # 横向：二阶系统 e'' + k1 e' + k2 v² e = 0，k2 由 ζ 反算 → 过阻尼
        v_s = max(abs(v_ref), abs(v_meas), p.v_sched_min)
        k1 = p.k_heading
        wn = k1 / (2.0 * p.zeta)
        w_ref = -k1 * psi - (wn * wn) * e / v_s * (1.0 if v_ref >= 0 else -1.0)
        w_ref *= min(1.0, abs(v_ref) / 0.05) if abs(psi) < 0.2 else 1.0   # 接近停车时不靠横向项原地打转
        w_ref = clamp(w_ref, -p.w_corr_max, p.w_corr_max)
        self.err = self.L - s
        return v_ref, w_ref, self.err, lag, p.goal_tol

    def _turn_refs(self, pose):
        p = self.p
        yaw = pose[2]
        th_ref, w_ff, a_ff = self.prof.sample(self.t)
        self.a_ref = a_ff
        err = wrap(self.yaw0 + th_ref - yaw)
        lag = abs(err) > p.yaw_err_max and self.t < self.prof.duration
        w_ref = w_ff + clamp(p.kp_yaw * err, -p.w_corr_max, p.w_corr_max)
        self.err = wrap(self.target - yaw)
        return 0.0, w_ref, self.err, lag, p.yaw_tol
