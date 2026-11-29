"""运动段控制器（纯 Python，无 ROS 依赖，可离线单测）。

2026-11-29 架构调整（研磨机电机自带速度 PID，不再需要我们自己的下层闭环）：
  - 纵向速度不再规划/闭环：直行段速度恒为 p.v_cmd（阶跃给定，假设电机瞬间到位），
    不再有 S 型/梯形轨迹、不再有速度环 PI、不再有摩擦前馈、不再有加速度前馈。
  - 原地旋转独立成状态：到达目标朝向前只转不走（"先转圈再直行"），用简单 P(I)
    角速度控制收敛到 yaw_tol 内才切换到直行；旋转段角速度同样是恒定目标速度，
    只做到位判断，不做角加速度规划（研磨机原地转向电机响应同样当作理想阶跃）。
  - 直行段只做"贴线"的横向微调：横向误差 e + 航向误差 psi → 角速度修正 w_corr，
    由 LateralController（lateral.py，PID/LQR/MPC 可切换）给出，叠加在恒定纵向
    速度 v_cmd 上输出 (v_cmd, w_corr)。

每段仍是"静止 → 静止"的调用方式不变：Line(a→b) 或 Turn(→heading)，对上层
（coverage_node / runner）接口保持兼容，只是内部不再做轨迹插值。
"""
import math
from dataclasses import dataclass

import numpy as np

from .lateral import LateralController, LateralParams

RUNNING, DONE, BLOCKED = 'running', 'done', 'blocked'
SEG_RUNNING, SEG_DONE, SEG_BLOCKED = RUNNING, DONE, BLOCKED   # 兼容别名


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


@dataclass
class MotionParams:
    # ---- 直行：恒定纵向速度（电机自带 PID，瞬间到位，不做加减速规划）----
    v_cmd: float = 0.10         # 直行恒定线速度 m/s（正=前进）；被 /speed/current 覆盖
    # ---- 原地旋转：恒定角速度 + 简单 P(I) 收敛判定 ----
    w_cmd: float = 0.20         # 旋转恒定角速度 rad/s（方向按误差符号自动取反）
    kp_turn: float = 0.0        # >0 时旋转阶段改用 P 控制（w = clamp(kp_turn*err, -w_cmd, w_cmd)）而非恒速阶跃
    # ---- 横向控制器（直行阶段贴线）----
    lateral_kind: str = 'pid'   # pid | lqr | mpc
    lateral: LateralParams = None   # None = 使用 LateralParams() 默认值
    # ---- 完成 / 堵转判定 ----
    goal_tol: float = 0.03      # 直行段到位距离容差 m
    yaw_tol: float = 0.02       # 原地旋转到位角度容差 rad（沿用标定时的现有值）
    stop_v: float = 0.02
    stop_w: float = 0.05
    settle_time: float = 0.25   # 到位后静止保持多久判定 DONE
    finish_timeout: float = 3.0 # 到位判定窗口超时（防止抖动在容差边界反复进出）
    stall_time: float = 4.0     # 落后参考（原地不动）累计超过此时间 → BLOCKED


class SegmentController:
    def __init__(self, params: MotionParams = None):
        self.p = params or MotionParams()
        self.kind = None
        self._new_lateral()

    def _new_lateral(self):
        lp = self.p.lateral or LateralParams()
        self._lat = LateralController.create(self.p.lateral_kind, lp)

    # ------------------------------------------------------------------ start
    def start_line(self, a, b):
        self.kind = 'line'
        self.a, self.b = np.asarray(a, float), np.asarray(b, float)
        d = self.b - self.a
        self.L = float(np.linalg.norm(d))
        self.dir = d / max(self.L, 1e-9)
        self.heading = math.atan2(d[1], d[0])
        self._new_lateral()
        self._reset_run()

    def start_turn(self, yaw_now, target):
        self.kind = 'turn'
        self.yaw0 = float(yaw_now)
        self.target = float(target)
        self.delta = wrap(self.target - self.yaw0)
        self._reset_run()

    def _reset_run(self):
        self.t_after = 0.0
        self.frozen = 0.0
        self.still = 0.0
        self.err = 0.0
        self.status = SEG_RUNNING
        self._last_s = 0.0          # 直行：上次测得的已走距离（卡住检测用）
        self._last_yaw_err = None   # 原地旋转：上次的角度误差（卡住检测用）

    def stop(self):
        self.kind = None

    @property
    def active(self):
        return self.kind is not None and self.status == SEG_RUNNING

    # ------------------------------------------------------------------ update
    def update(self, pose, v_meas, w_meas, dt, meas_ok=True):
        """pose=(x, y, yaw)。返回 (v_cmd, w_cmd, status)。

        v_meas/w_meas/meas_ok 保留在接口里是为了兼容旧调用方签名，但本版本不再用
        它们做速度闭环（电机自带 PID，v_cmd/w_cmd 直接是指令，不是参考）；仅用于
        完成判定时判断"车是否真的停住了"（如果测量源不可用，直接按指令是否为零判断）。
        """
        if self.kind is None:
            return 0.0, 0.0, SEG_DONE
        if self.status != SEG_RUNNING:
            return 0.0, 0.0, self.status
        if self.kind == 'line':
            v_cmd, w_cmd, err, lag = self._line_step(pose, dt)
        else:
            v_cmd, w_cmd, err, lag = self._turn_step(pose, dt)

        if lag:
            self.frozen += dt
            if self.frozen > self.p.stall_time:
                return self._finish(SEG_BLOCKED)
        else:
            self.frozen = 0.0

        tol = self.p.goal_tol if self.kind == 'line' else self.p.yaw_tol
        if abs(err) < tol:
            self.t_after += dt
            still = (abs(v_meas) < self.p.stop_v and abs(w_meas) < self.p.stop_w) if meas_ok \
                else (v_cmd == 0.0 and w_cmd == 0.0)
            self.still = self.still + dt if still else 0.0
            if self.still >= self.p.settle_time:
                return self._finish(SEG_DONE)
            if self.t_after > self.p.finish_timeout:
                return self._finish(SEG_DONE)
            v_cmd, w_cmd = 0.0, 0.0
        else:
            self.t_after = 0.0
        self.err = err
        return v_cmd, w_cmd, SEG_RUNNING

    def _finish(self, status):
        self.status = status
        return 0.0, 0.0, status

    def _line_step(self, pose, dt):
        """恒定纵向速度 + 横向控制器微调。到达终点前方 goal_tol 内开始减速到 0
        （不做曲线，只是简单的"接近即停"，避免冲过终点太远才反应）。
        卡住检测：指令非零但实测的已走距离 s 没有按期望速度推进（被卡住/撞到障碍物时，
        电机的"理想阶跃"假设不成立，必须靠外部测量——也就是这里的位姿反馈——发现，
        不能指望电机侧自己报告"转不动"）。"""
        p = self.p
        x, y, yaw = pose
        rel = np.array([x, y]) - self.a
        s = float(rel @ self.dir)                                    # 已走距离
        e = float(self.dir[0] * rel[1] - self.dir[1] * rel[0])        # 横向误差，左正
        psi = wrap(yaw - self.heading)                                 # 航向误差
        remain = self.L - s
        v_cmd = 0.0 if remain <= p.goal_tol else math.copysign(p.v_cmd, p.v_cmd)
        v_for_lateral = v_cmd if abs(v_cmd) > 1e-6 else p.v_cmd
        w_corr = self._lat.update(e, psi, v_for_lateral, dt)
        expected_ds = abs(p.v_cmd) * dt * 0.3     # 允许的最小推进速度（期望值的 30%）
        lag = v_cmd != 0.0 and (s - self._last_s) < expected_ds
        self._last_s = s
        self.err = remain
        return v_cmd, w_corr, remain, lag

    def _turn_step(self, pose, dt):
        """卡住检测：角度误差没有按期望角速度收敛（车被卡住转不动）。"""
        p = self.p
        yaw = pose[2]
        err = wrap(self.target - yaw)
        if p.kp_turn > 0.0:
            w_cmd = clamp(p.kp_turn * err, -p.w_cmd, p.w_cmd)
        else:
            w_cmd = 0.0 if abs(err) < p.yaw_tol else math.copysign(p.w_cmd, err)
        expected_derr = abs(p.w_cmd) * dt * 0.3
        actual_derr = abs(err) - abs(self._last_yaw_err) if self._last_yaw_err is not None else -1.0
        lag = w_cmd != 0.0 and self._last_yaw_err is not None and -actual_derr < expected_derr
        self._last_yaw_err = err
        return 0.0, w_cmd, err, lag
