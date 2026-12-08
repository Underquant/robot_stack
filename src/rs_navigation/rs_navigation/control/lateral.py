"""横向控制器统一接口：输入横向误差 e（左正）、航向误差 psi（弧度），输出角速度修正 w_corr。

统一假设（2026-11-29 架构调整，研磨机电机自带速度 PID，不再做纵向/底层闭环）：
  - 纵向速度不受控：直行段速度恒为给定值 v_cmd（阶跃给定，电机瞬间到位），
    控制器只做"贴线"的横向微调，不改变 v。
  - 原地旋转阶段不用本模块：旋转是独立状态，由 turn_to_heading() 简单 P/PID 控制角速度
    转到目标朝向，收敛后才进入直行状态（先转圈再直行，不再边转边走）。
  - 所有控制器共享同一个状态空间：[e, psi]，e 的导数近似 edot = v * sin(psi) ≈ v * psi
    （小角度），psi 的导数就是角速度指令本身（w_cmd ≈ psi_dot，忽略执行滞后，因为电机响应
    已假设为理想阶跃）。

三种实现可通过 LateralController.create(kind, params) 切换，接口完全一致：
    ctrl = LateralController.create('pid', LateralParams(...))
    w_corr = ctrl.update(e, psi, v, dt)
    ctrl.reset()
"""
import logging
import math
from dataclasses import dataclass, field
from typing import List

import numpy as np

log = logging.getLogger(__name__)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


@dataclass
class LateralParams:
    w_max: float = 0.3          # 角速度修正上限 rad/s
    v_ref: float = 0.10         # 名义线速度 m/s（LQR/MPC 线性化、增益调度用；实际 v 由调用方传入）
    # ---- PID ----
    kp_e: float = 2.5           # 横向误差增益
    kp_psi: float = 1.8         # 航向误差增益
    ki_e: float = 0.0           # 横向误差积分（通常不需要，驱动轮差速无稳态横向偏差源）
    i_limit: float = 0.2
    kd_e: float = 0.0           # 横向误差微分（噪声敏感，默认关闭）
    # ---- LQR ----
    lqr_q_e: float = 6.0        # 状态代价权重：横向误差
    lqr_q_psi: float = 1.0      # 状态代价权重：航向误差
    lqr_r: float = 0.6          # 控制代价权重：角速度
    # ---- MPC（线性时不变模型 + 有限时域，纯 numpy QP 用显式解析解简化为状态反馈的滚动优化）----
    mpc_horizon: int = 25
    mpc_dt: float = 0.08
    mpc_q_e: float = 6.0
    mpc_q_psi: float = 1.0
    mpc_r: float = 0.3


class LateralController:
    """基类：子类实现 _update(e, psi, v, dt) -> w_corr（未限幅）。"""

    def __init__(self, params: LateralParams = None):
        self.p = params or LateralParams()

    def reset(self):
        pass

    def update(self, e: float, psi: float, v: float, dt: float) -> float:
        w = self._update(e, psi, v, dt)
        w_clamped = clamp(w, -self.p.w_max, self.p.w_max)
        if w_clamped != w:
            log.debug('lateral output saturated: raw=%.4f clamped=%.4f w_max=%.3f e=%.4f psi=%.4f',
                      w, w_clamped, self.p.w_max, e, psi)
        return w_clamped

    def _update(self, e, psi, v, dt):
        raise NotImplementedError

    @staticmethod
    def create(kind: str, params: LateralParams = None) -> 'LateralController':
        kind = kind.lower()
        if kind not in _REGISTRY:
            log.error('unknown lateral controller kind=%r, available=%s', kind, list(_REGISTRY))
            raise ValueError(f'未知横向控制器: {kind!r}，可选 {list(_REGISTRY)}')
        log.info('lateral controller created: kind=%s w_max=%.3f v_ref=%.3f', kind, (params or LateralParams()).w_max,
                 (params or LateralParams()).v_ref)
        return _REGISTRY[kind](params)


class PidLateral(LateralController):
    """PID：两个独立通道（横向位置 P(I)(D) + 航向 P）相加，和原 segment_controller 的
    过阻尼二阶形式等价但参数更直观，便于现场快速调试。"""

    def reset(self):
        self._i = 0.0
        self._prev_e = None

    def __init__(self, params=None):
        super().__init__(params)
        self.reset()

    def _update(self, e, psi, v, dt):
        p = self.p
        self._i = clamp(self._i + e * dt, -p.i_limit, p.i_limit) if p.ki_e else 0.0
        d = 0.0
        if p.kd_e and self._prev_e is not None and dt > 1e-9:
            d = (e - self._prev_e) / dt
        self._prev_e = e
        # e 是"左正"的横向误差，要把车往线上拉需要反向转（右偏时左转，即 w 增大→左转）
        return -(p.kp_e * e + p.ki_e * self._i + p.kd_e * d) - p.kp_psi * psi


class LqrLateral(LateralController):
    """LQR：线性化模型 ẋ = A x + B u，x=[e, psi]，u=w_corr，A=[[0, v],[0, 0]]，B=[[0],[1]]。
    v 用 lqr_v_ref（名义速度）线性化一次，离线解代数 Riccati 方程得到定常增益 K，
    update() 时只做 u = -K x，不每步重算（研磨机速度恒定，不需要在线重新线性化）。
    避免引入 scipy：2x2/2x1 系统用解析解（一维输入 LQR 的标准闭式解）。
    """

    def __init__(self, params=None):
        super().__init__(params)
        self._k = None
        self._v_for_k = None

    def reset(self):
        pass

    def _gain(self, v):
        """一维输入 LQR 解析解：对 A=[[0,v],[0,0]], B=[[0],[1]]，Q=diag(q_e,q_psi), R=r 的
        代数 Riccati 方程 A^T P + P A - P B R^-1 B^T P + Q = 0 手动展开求解。
        设 P=[[p11,p12],[p12,p22]]，代入化简得到一组二次/线性方程，解析求根。
        """
        p = self.p
        q_e, q_psi, r = p.lqr_q_e, p.lqr_q_psi, p.lqr_r
        v = max(abs(v), 1e-3)
        # p22 由 2 v p12 - p22^2 / r + q_psi = 0 以及 p12 的方程联立：
        #   方程组（由 ARE 展开，A12=v，其余 A 项为 0，B2=1）：
        #     -p12^2 / r + q_e = 0                      → p12 = sqrt(q_e r)
        #     v p11 - p12 p22 / r + 0 = 0                → p11 = p12 p22 / (v r)
        #     2 v p12 - p22^2 / r + q_psi = 0            → p22^2 = r (2 v p12 + q_psi)
        p12 = math.sqrt(q_e * r)
        p22 = math.sqrt(max(0.0, r * (2.0 * v * p12 + q_psi)))
        k_e = p12 / r
        k_psi = p22 / r
        return k_e, k_psi

    def _update(self, e, psi, v, dt):
        if self._v_for_k is None or abs(v - self._v_for_k) > 0.03:
            self._k = self._gain(v if abs(v) > 1e-3 else self.p.v_ref)
            self._v_for_k = v
            log.debug('LQR gain recomputed for v=%.3f: k_e=%.4f k_psi=%.4f', v, *self._k)
        k_e, k_psi = self._k
        return -(k_e * e + k_psi * psi)


class MpcLateral(LateralController):
    """简化线性 MPC：有限时域、恒定参考（贴线，终态 e=psi=0），无硬约束（约束交给外层 w_max clamp）。
    模型：x_{k+1} = A x_k + B u_k（欧拉离散，A=[[1, v*dt],[0,1]], B=[[0],[dt]]）。
    代价：sum_k x_k^T Q x_k + u_k^T R u_k，时域末端加权终端代价 = Q。
    每步用动态规划（离散 LQR 的有限时域递推：Riccati 反向迭代）求出当前最优 u0，
    滚动时域重新求解（标准 MPC 做法），避免引入 QP 求解器依赖。
    """

    def __init__(self, params=None):
        super().__init__(params)
        self._cache_v = None
        self._K_seq = None

    def reset(self):
        pass

    def _solve_gains(self, v, dt, N):
        """有限时域 LQR 反向 Riccati 递推，返回长度 N 的增益序列 K_0..K_{N-1}（只用 K_0）。"""
        p = self.p
        A = np.array([[1.0, v * dt], [0.0, 1.0]])
        B = np.array([[0.0], [dt]])
        Q = np.diag([p.mpc_q_e, p.mpc_q_psi])
        R = np.array([[p.mpc_r]])
        P = Q.copy()
        Ks = []
        for _ in range(N):
            BtP = B.T @ P
            K = np.linalg.solve(R + BtP @ B, BtP @ A)       # 1x2
            Ks.append(K)
            P = Q + A.T @ P @ A - A.T @ P @ B @ K
        Ks.reverse()
        return Ks

    def _update(self, e, psi, v, dt):
        p = self.p
        v_lin = v if abs(v) > 1e-3 else p.v_ref
        if self._K_seq is None or self._cache_v is None or abs(v_lin - self._cache_v) > 0.03:
            self._K_seq = self._solve_gains(v_lin, p.mpc_dt, p.mpc_horizon)
            self._cache_v = v_lin
            log.debug('MPC gain sequence recomputed for v=%.3f (horizon=%d, dt=%.3f)', v_lin, p.mpc_horizon, p.mpc_dt)
        K0 = self._K_seq[0]
        x = np.array([[e], [psi]])
        u = -(K0 @ x)[0, 0]
        return u


_REGISTRY = {'pid': PidLateral, 'lqr': LqrLateral, 'mpc': MpcLateral}
