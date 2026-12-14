"""2026-11-29 架构调整后的控制测试：恒定速度直行/原地旋转 + 横向控制器贴线。

旧版测试覆盖的 S 型轨迹 / 速度环 PI 已随同一套代码删除，不再适用。
"""
import math

import numpy as np

from rs_navigation.control import BLOCKED, DONE, LateralParams, MotionParams, SegmentController


def sim(ctrl, start, pose0, dt=0.02, steps=8000, block_at=None):
    """简化仿真：恒速阶跃当作电机瞬间执行，无延迟/无一阶滞后（与新架构假设一致）。"""
    x, y, th = pose0
    start(ctrl, th)
    hist = []
    for _ in range(steps):
        v, w, st = ctrl.update((x, y, th), 0.0, 0.0, dt, meas_ok=False)
        if block_at is not None and x >= block_at:
            v = min(v, 0.0)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        hist.append((x, y, th))
        if st != 'running':
            return st, np.array(hist)
    return 'timeout', np.array(hist)


def test_line_converges_and_finishes():
    for kind in ('pid', 'lqr', 'mpc'):
        c = SegmentController(MotionParams(v_cmd=0.1, lateral_kind=kind, lateral=LateralParams()))
        st, h = sim(c, lambda c_, th: c_.start_line((0, 0), (2, 0)), (0, 0.05, 0.0))
        assert st == DONE, f'{kind}: 未完成 ({st})'
        assert h[:, 0].max() - 2.0 < 0.05, f'{kind}: 行驶距离偏差过大'
        assert abs(h[-1, 1]) < 0.01, f'{kind}: 终点横向误差过大 {h[-1, 1]}'


def sim_turn(ang, delay=0.4, tau=0.15, dt=0.02, noise=0.004):
    """带执行延迟（纯延迟+一阶滞后）和 IMU 噪声的旋转闭环；2026-11-29 bag：延迟 0.3~0.5s。"""
    rng = np.random.default_rng(1)
    c = SegmentController(MotionParams())
    yaw = w = 0.0
    buf, pbuf = [0.0] * int(delay / dt), [0.0] * 5
    c.start_turn(yaw, ang)
    st, flips, last = 'running', 0, 0
    for _ in range(4000):
        pbuf.append(yaw)
        ym = pbuf.pop(0)
        _, u, st = c.update((0, 0, ym), 0.0, w + rng.normal(0, noise), dt, meas_ok=True)
        if u != 0 and np.sign(u) != last:
            flips += last != 0
            last = np.sign(u)
        buf.append(u)
        w += (buf.pop(0) - w) * dt / tau
        yaw += w * dt
        if st != 'running':
            break
    return st, abs((ang - yaw + math.pi) % (2 * math.pi) - math.pi), flips


def test_turn_converges_under_actuator_delay():
    """回归测试：旧 bang-bang 在 0.4s 延迟下 66 次翻转、永不收敛（"一直原地摇摆"）。"""
    for ang in (math.radians(20), math.pi / 2, -math.pi / 2, math.radians(179)):
        for delay in (0.25, 0.4, 0.55):
            st, err, flips = sim_turn(ang, delay)
            assert st == DONE, f'{math.degrees(ang):.0f}° delay={delay}: {st}'
            assert err < 0.04, f'末端误差 {math.degrees(err):.2f}°'
            assert flips <= 2, f'指令方向翻转 {flips} 次（极限环）'


def test_turn_tail_latches_zero_no_reverse_brake():
    """2026-12-09 实车 72.6° 转向 35.6s（8.9s 已到位、后 26s 全是尾部反向刹车）。

    实车序列回放：旧逻辑 25 次方向翻转、到位后 93% 周期仍在下令；纯 PID 89 次（最差）；
    "进容差即闩锁零指令" 0 次、到位后仅 1% 非零命令。这里固化闩锁行为，防止回退。
    """
    p = MotionParams()
    c = SegmentController(p)
    c.start_turn(0.0, math.radians(72.6))
    # 进入容差 → 直接零；随后误差在容差内抖动（模拟 IMU 噪声）也必须保持零
    cmds = []
    for e in (0.05, 0.02, -0.01, 0.03, 0.0):
        cmds.append(c._delayed_turn_p(e, 0.12, True, p.yaw_tol))
    assert all(abs(u) < 1e-9 for u in cmds), f'容差内不应再下令: {cmds}'
    # 冲过 3 倍容差（≈10°）才重新接管纠偏
    assert c._delayed_turn_p(0.25, 0.0, True, p.yaw_tol) > 0.0

    # 端到端：闩锁后仍能 DONE，且不出现极限环
    st, err, flips = sim_turn(math.radians(72.6), delay=0.44)
    assert st == DONE and err < 0.06 and flips <= 2


def test_blocked_detected():
    c = SegmentController(MotionParams(v_cmd=0.5, stall_time=1.0))
    st, _ = sim(c, lambda c_, th: c_.start_line((0, 0), (5, 0)), (0, 0, 0), block_at=1.0)
    assert st == BLOCKED


def sim_line(h_deg, y0, delay=0.4, tau=0.15, dt=0.02, start_delay=0.5, L=2.0):
    """直行闭环：执行延迟 delay + 起步额外滞后 start_delay（2026-11-29 bag 实测底盘 0.3~0.5s 才起步）。"""
    rng = np.random.default_rng(1)
    c = SegmentController(MotionParams(lateral=LateralParams()))
    x, y, yaw, v, w = 0.0, y0, math.radians(h_deg), 0.0, 0.0
    vb, wb, pb = [0.0] * int((delay + start_delay) / dt), [0.0] * int(delay / dt), [(x, y, yaw)] * 5
    c.start_line((0, 0), (L, 0))
    st = 'running'
    for _ in range(6000):
        pb.append((x, y, yaw))
        vc, wc, st = c.update(pb.pop(0), 0.0, w + rng.normal(0, 0.004), dt, meas_ok=True)
        vb.append(vc)
        wb.append(wc)
        v += (vb.pop(0) - v) * dt / tau
        w += (wb.pop(0) - w) * dt / tau
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        if st != 'running':
            break
    return st, x, y


def test_line_survives_actuator_startup_lag():
    """回归：旧卡住检测把底盘起步前的 0.3~0.5s 当成"被挡"，直行只活 0.14~1.2s、实走 4mm，
    runner 再先转向后直行，于是"原地摇摆"。"""
    for h, y0 in ((0, 0.0), (5, 0.05), (15, 0.0), (30, 0.0), (60, 0.1), (-45, -0.05)):
        st, x, y = sim_line(h, y0)
        assert st == DONE, f'h={h} y0={y0}: {st}'
        assert abs(x - 2.0) < 0.06 and abs(y) < 0.02, (x, y)


def test_line_aligns_before_driving():
    """航向偏差大于 align_tol 时不应带着偏差前进。"""
    c = SegmentController(MotionParams(lateral=LateralParams()))
    c.start_line((0, 0), (2, 0))
    v, w, _ = c.update((0.0, 0.0, math.radians(60)), 0.0, 0.0, 0.02, meas_ok=True)
    assert v == 0.0 and w < 0.0


def sim_line_actuator_delay(h_deg, delay=0.4, dt=0.02, steps=12000, L=2.0, **mp_kwargs):
    """直行闭环：用一阶滞后模拟执行延迟（不同于 sim_line 的纯延迟队列写法，更贴近
    这次新 bag 的"原地对准反复横跳"现象——角速度指令翻转后车还要晚 delay 才跟上）。"""
    mp = MotionParams(lateral=LateralParams(), **mp_kwargs)
    c = SegmentController(mp)
    x, y, th = 0.0, 0.0, math.radians(h_deg)
    w_actual = 0.0
    c.start_line((0, 0), (L, 0))
    st = 'running'
    hist = []
    for _ in range(steps):
        v, w_cmd, st = c.update((x, y, th), 0.0, w_actual, dt, meas_ok=True)
        w_actual += (w_cmd - w_actual) * (dt / max(delay, 1e-6))
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w_actual * dt
        hist.append((x, y, th, st))
        if st != 'running':
            break
    return st, x, y, hist


def test_line_align_converges_under_actuator_delay():
    """回归测试（2026-11-29 新 bag）：_line_step 的"原地对准"分支之前用裸 -kp_psi*psi，
    没有执行延迟补偿，在 0.3~0.5s 真实执行延迟下会在 align_tol(20°)/align_release(11.5°)
    两个阈值间反复横跳，±5~6° 摆动近 80s 不收敛、也不报堵转。现在改用与 _turn_step 同款
    的 _delayed_turn_p()（注意调用处要传 -psi，_delayed_turn_p 的误差语义是"目标-当前"，
    和 psi="当前-目标"符号相反，传错符号会转向误差增大的方向，仿真会一直饱和转到 90°+
    收不回来——这是修复过程中实际复现过的一个具体回归点）。"""
    for h_deg in (25, -30, 40, -55):
        st, x, y, hist = sim_line_actuator_delay(h_deg, delay=0.4,
                                                   kp_turn=1.2, turn_delay=0.40,
                                                   align_tol=0.35, align_release=0.20,
                                                   align_min_hold=0.8)
        assert st == DONE, f'h={h_deg}: 未收敛 ({st})，耗时步数={len(hist)}'
        assert abs(x - 2.0) < 0.06 and abs(y) < 0.03, f'h={h_deg}: 终点偏差过大 x={x:.3f} y={y:.3f}'


def test_osc_stuck_detects_persistent_oscillation():
    """回归测试：旧卡住检测只比较"这一步 |err| 是否比上一步小"，车在容差外来回摆动时
    偶然一步变小就会让 lag 判 False，frozen 清零，stall_time 永远攒不满（新 bag 实测
    近 80s 不收敛也不报堵转）。_osc_stuck() 用滑动窗口看净收敛量，应该能在
    osc_window 量级的时间内识别出"持续摆动、不收敛"。"""
    c = SegmentController(MotionParams(osc_window=2.5, osc_min_progress=0.3, yaw_tol=0.04))
    c._reset_run()
    t, dt, stuck_at = 0.0, 0.02, None
    for _ in range(1000):
        t += dt
        err = 0.4 + 0.1 * math.sin(2 * math.pi * t / 1.5)   # 持续在 0.3~0.5rad 摆动，不收敛
        if c._osc_stuck(t, err, 0.04):
            stuck_at = t
            break
    assert stuck_at is not None, '持续振荡应该在有限时间内被识别为卡住'
    assert stuck_at < 4.0, f'识别耗时过长: {stuck_at:.2f}s'


def test_osc_stuck_does_not_false_positive_on_large_target():
    """回归测试：_osc_stuck 若用"相对初始误差的收敛百分比"判断，大角度目标（例如接近
    180° 的转向）本身需要更长时间才能走完同样比例的误差，会被误判成卡住——这正是本次
    修复过程中 test_turn_converges_under_actuator_delay 的 179° 用例复现过的回归点
    （w_cmd=0.2rad/s 恒速转向，2.5s 窗口只能走 0.5rad，相对 179°≈3.12rad 的初始误差只有
    16% 收敛比例，若用相对百分比判断会被误判为卡住）。改为绝对收敛量后不应再误判。"""
    c = SegmentController(MotionParams(w_cmd=0.2, osc_window=2.5, osc_min_progress=0.3, yaw_tol=0.04))
    c._reset_run()
    t, dt = 0.0, 0.02
    err = math.radians(179)
    for _ in range(200):   # 模拟按 w_cmd 恒速收敛（正常匀速转大角度，不应被判卡住）
        t += dt
        err -= 0.2 * dt
        assert not c._osc_stuck(t, err, 0.04), f't={t:.2f} err={math.degrees(err):.1f}deg: 被误判为卡住'


def test_turn_and_line_align_share_delay_compensation():
    """回归测试：_turn_step 与 _line_step 的"原地对准"分支现在共用 _delayed_turn_p()，
    两处的收敛行为（是否 bang-bang、是否有延迟预测）应该一致，不应该再出现"turn 段修过
    bang-bang 问题，但 line 段的对准分支还在用裸比例控制"的不对称状态。"""
    mp = MotionParams(kp_turn=1.2, turn_delay=0.40, yaw_tol=0.04, align_release=0.20)
    c = SegmentController(mp)
    # 两处都应该是朝着减小误差的方向转，且都不是简单的 bang-bang 恒定幅值（除非在 w_min 死区）
    w_turn = c._delayed_turn_p(0.3, 0.0, True, mp.yaw_tol)
    w_align = c._delayed_turn_p(0.3, 0.0, True, mp.align_release)
    assert w_turn > 0 and w_align > 0, '相同误差下两处应该是同一套函数、同一个方向'
    assert abs(w_turn - w_align) < 1e-9, '相同输入下 turn 和 align 的延迟补偿计算应完全一致'


def test_delays_scale_with_speed():
    """2026-12-13：delay 与速度比例联动。慢车提前量/延迟补偿按同比例缩短，
    速度变时自动跟着变；标定速度下仍等于原值（保证旧行为不回归）。"""
    p = MotionParams(v_cmd=0.03, w_cmd=0.1)
    # 默认标定：stop 在 v=0.10 下 0.50s → v=0.03 时 0.15s；turn 在 w=0.20 下 0.40s → w=0.1 时 0.20s
    assert abs(p.eff_stop_delay() - 0.15) < 1e-9, p.eff_stop_delay()
    assert abs(p.eff_turn_delay() - 0.20) < 1e-9, p.eff_turn_delay()
    # 标定速度下等于原值
    assert abs(MotionParams(v_cmd=0.10, w_cmd=0.20).eff_stop_delay() - 0.50) < 1e-9
    assert abs(MotionParams(v_cmd=0.10, w_cmd=0.20).eff_turn_delay() - 0.40) < 1e-9
    # 零速/非法标定退回原值，不除零
    assert MotionParams(v_cmd=0.0, stop_delay=0.5).eff_stop_delay() == 0.5
    assert MotionParams(v_cmd=0.03, stop_delay=0.5, v_ref_stop=0.0).eff_stop_delay() == 0.5
    # 制动距离本身：v × eff = v²/v_ref —— 慢车提前量等比缩短
    q = MotionParams(v_cmd=0.06, w_cmd=0.15)
    assert abs(q.v_cmd * q.eff_stop_delay() - 0.06 * 0.30) < 1e-9


def test_transit_expands_to_own_turn_line_no_nav2():
    """回归测试：transit 段必须直接展开成自有 turn+line，不再发 plan 动作请求 Nav2。

    12-11 实测 Nav2 把 goal(1.594,0.42) 量化到 (1.619,0.445)，造成 3.5cm 端点断点，
    且首行 rms 被抬高到 0.0152（后三行仅 0.003~0.005）。直接走规划折线点后，
    末段终点必须严格等于下一段 sweep 起点。"""
    from rs_navigation.coverage.runner import CoverageRunner
    from rs_navigation.coverage.boustrophedon import Step

    # 初始 transit：机器人 (1.793,0.099) → 首行起点 (1.594,0.42)，末段故意放一个 2cm 短段
    pts = np.array([[1.793, 0.099], [1.700, 0.300], [1.594, 0.420]])
    runner = CoverageRunner([Step('transit', pts, 0.0)], lambda a, b: None)
    acts = runner._expand(runner.steps[0])
    assert all(a[0] != 'plan' for a in acts), 'transit 不应再请求 Nav2 全局规划'
    assert sum(1 for a in acts if a[0] == 'line') == 2, '折线应展开成两段直线'
    assert acts[0][0] == 'turn' and acts[2][0] == 'turn', '每段直线前应先原地对正'
    last_line = [a for a in acts if a[0] == 'line'][-1]
    np.testing.assert_allclose(last_line[2], pts[-1], atol=1e-9,
                               err_msg='末段终点必须严格等于下一段 sweep 起点（短段不可被过滤）')


def test_path_actions_keeps_short_last_segment():
    """_path_actions 的中间短段可丢弃，但末段连着下一段起点，任何长度都必须保留。"""
    from rs_navigation.coverage.runner import CoverageRunner

    pts = np.array([[0.0, 0.0], [0.01, 0.0], [1.0, 0.0]])  # 中间段仅 1cm
    acts = CoverageRunner([], lambda a, b: None)._path_actions(pts, 0.0)
    lines = [a for a in acts if a[0] == 'line']
    assert len(lines) == 1, '中间 1cm 短段应被丢弃'
    np.testing.assert_allclose(lines[0][2], pts[-1], atol=1e-9, err_msg='末段终点不可丢失')
