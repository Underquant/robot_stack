"""Smith-PID 横向控制器的行为回归测试。

这里用确定性的离散对象做闭环步进，目的是锁住控制器的代码行为
（预测/跳变抑制/退化/限幅），不是用来代替实车调参。
对象：psi_dot = w(t-theta), e_dot = v*psi。
"""
import math

from rs_navigation.control import LateralController, LateralParams
from rs_navigation.control.lateral import PidLateral, SmithPidLateral

V = 0.10
DT = 0.02
THETA = 0.44
WMAX = 0.3


def closed_loop(ctrl, theta, e0=0.10, T=25.0, dt=DT, v=V):
    """确定性闭环：返回 (峰值|e|, 末值e, 末8s均值|e|, 末8s w翻转次数)。"""
    n = max(1, int(round(theta / dt)))
    buf = [0.0] * n
    psi, e = 0.0, e0
    es, ws = [], []
    for _ in range(int(T / dt)):
        w = ctrl.update(e, psi, v, dt)
        wd = buf[0]
        buf.append(w)
        buf.pop(0)
        psi += wd * dt
        e += v * psi * dt
        es.append(e)
        ws.append(w)
    k = int(8.0 / dt)
    tail, tw = es[-k:], ws[-k:]
    flips = sum(1 for a, b in zip(tw, tw[1:]) if a * b < 0 and abs(a - b) > 0.01)
    return max(abs(x) for x in es), tail[-1], sum(abs(x) for x in tail) / len(tail), flips


def test_registry_can_create_smith_pid():
    ctrl = LateralController.create('smith_pid', LateralParams())
    assert isinstance(ctrl, SmithPidLateral)


def test_zero_dead_time_degenerates_to_plain_pid():
    """theta=0 且关闭跳变抑制时，Smith-PID 与普通 PID 逐步输出完全一致。"""
    p = LateralParams(kp_e=4.0, kp_psi=1.8, ki_e=0.0, w_max=WMAX,
                      dead_time=0.0, smith_enable=True, jump_reject_tol=0.0)
    plain = PidLateral(p)
    smith = SmithPidLateral(p)
    for e, psi in [(0.05, 0.0), (0.03, 0.01), (-0.01, 0.02), (0.0, -0.01)]:
        assert abs(plain.update(e, psi, V, DT) - smith.update(e, psi, V, DT)) < 1e-12


def test_smith_enable_false_matches_plain_pid():
    """关闭补偿开关后行为退化为普通 PID（跳变抑制也关掉）。"""
    p = LateralParams(kp_e=4.0, kp_psi=1.8, ki_e=0.0, w_max=WMAX,
                      dead_time=0.44, smith_enable=False, jump_reject_tol=0.0)
    plain = PidLateral(p)
    smith = SmithPidLateral(p)
    for e, psi in [(0.05, 0.0), (0.03, 0.01), (-0.01, 0.02)]:
        assert abs(plain.update(e, psi, V, DT) - smith.update(e, psi, V, DT)) < 1e-12


def test_delay_compensation_tames_aggressive_gain():
    """激进增益下普通 PID 在 0.44s 延迟里振荡，Smith 补偿后应干净收敛。

    这是 Smith 结构存在的唯一理由：把纯滞后移出反馈环，让带宽上限不再被 θ 卡死。
    """
    wn, zeta = 4.0, 1.0
    kpe, kps = wn * wn / V, 2 * zeta * wn
    base = dict(kp_e=kpe, kp_psi=kps, ki_e=0.0, w_max=WMAX)
    plain = closed_loop(PidLateral(LateralParams(**base)), THETA)
    smith = closed_loop(
        SmithPidLateral(LateralParams(**base, dead_time=THETA)), THETA)

    assert plain[2] > 0.02 and plain[3] >= 1, plain   # 普通 PID：末段持续摆动
    assert smith[2] < 0.005 and smith[3] == 0, smith  # Smith：干净收敛、无翻转


def test_robust_to_dead_time_mismatch():
    """模型 θ 与实际 θ 偏差 ±0.16s 时仍不发散（中等增益 wn=1）。"""
    for theta_model, theta_real in [(0.44, 0.44), (0.44, 0.30), (0.44, 0.60),
                                    (0.30, 0.44), (0.60, 0.44)]:
        p = LateralParams(kp_e=10.0, kp_psi=2.0, ki_e=0.0, w_max=WMAX,
                          dead_time=theta_model)
        r = closed_loop(SmithPidLateral(p), theta_real)
        assert r[2] < 0.005 and r[3] <= 1, (theta_model, theta_real, r)


def test_pose_jump_is_clipped():
    """定位单拍跳变 0.08m 时，抑制逻辑把测量偏差压到阈值内，w 不顶满限幅。"""
    base = dict(kp_e=4.0, kp_psi=1.8, ki_e=0.0, w_max=WMAX,
                smith_enable=False)  # 关预测，只测跳变抑制
    gated = SmithPidLateral(LateralParams(**base, jump_reject_tol=0.02))
    raw = SmithPidLateral(LateralParams(**base, jump_reject_tol=0.0))
    for c in (gated, raw):
        c.update(0.01, 0.0, V, DT)
    w_gated = gated.update(0.08, 0.0, V, DT)
    w_raw = raw.update(0.08, 0.0, V, DT)

    assert abs(w_raw) >= WMAX - 1e-9          # 无抑制：直接顶限幅
    assert abs(w_gated) < WMAX - 0.05          # 有抑制：明显不顶满
    assert abs(w_gated) < abs(w_raw)


def test_jump_reject_zero_disables():
    """jump_reject_tol<=0 时不做任何跳变抑制。"""
    p = LateralParams(kp_e=4.0, kp_psi=1.8, ki_e=0.0, w_max=WMAX,
                      smith_enable=False, jump_reject_tol=0.0)
    smith = SmithPidLateral(p)
    plain = PidLateral(p)
    smith.update(0.01, 0.0, V, DT)
    plain.update(0.01, 0.0, V, DT)
    assert abs(smith.update(0.08, 0.0, V, DT) - plain.update(0.08, 0.0, V, DT)) < 1e-12


def test_history_stores_clamped_command():
    """Smith 预测用的历史必须存限幅后的实际指令，否则预测量会偏离真实执行。"""
    p = LateralParams(kp_e=100.0, kp_psi=1.0, ki_e=0.0, w_max=WMAX,
                      dead_time=0.44)
    c = SmithPidLateral(p)
    w = c.update(0.5, 0.0, V, DT)
    assert abs(w) <= WMAX + 1e-12
    assert abs(c._w_hist[-1] - w) < 1e-12


def test_integral_and_derivative_still_work():
    """积分/微分项在 Smith 结构下仍然可用（默认关闭，这里显式打开验证路径）。"""
    p = LateralParams(kp_e=4.0, kp_psi=1.8, ki_e=0.5, i_limit=0.2,
                      kd_e=0.05, w_max=WMAX, dead_time=0.0,
                      jump_reject_tol=0.0)
    c = SmithPidLateral(p)
    w1 = c.update(0.02, 0.0, V, DT)
    w2 = c.update(0.02, 0.0, V, DT)
    assert c._i > 0.0
    assert w2 != w1
    c.reset()
    assert c._i == 0.0 and len(c._w_hist) == 0
