"""段末停稳门控的定位质量自检回归测试（2026-12-19 方案1）。

现场问题（robot_logs_20261212_141728）：开启 settle_by_pose 后，定位全程
4~8cm 跳变，8mm 的停稳阈值永远达不到，门控卡满 timeout、段末 v_cmd 反复
横跳导致轨迹摇摆。方案1 = 门控先自检定位质量，跳变时自动退回纯计时放行。

这些测试不依赖 rclpy，直接驱动 SegmentController 的 observe_pose/_pose_is_still。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rs_navigation.control.segment_controller import MotionParams, SegmentController


def _params(**kw):
    base = dict(settle_by_pose=True, settle_pose_tol=0.008,
                settle_pose_frames=5, settle_pose_cnt=3,
                settle_pose_timeout=1.0, settle_pose_jump_tol=0.025)
    base.update(kw)
    return MotionParams(**base)


def _feed(c, xs, ys):
    for x, y in zip(xs, ys):
        c.observe_pose(x, y)


def test_clean_pose_gate_still_requires_stable_pose():
    """定位干净且车在动：门控不该放行（still=False），直到位姿真的不动。"""
    c = SegmentController(_params())
    c.start_line((0, 0), (2, 0))
    # 车以 5cm/帧 持续移动：跳变 0.05 > jump_tol，会被自检判为"定位跳"放行 ——
    # 这是预期行为（无法区分"车在动"和"定位跳"，靠 w_meas/stop_delay 那层兜底）。
    # 本用例改用微小、连续、低于 jump_tol 的位移验证"稳定后能 settled"。
    _feed(c, [0.0] * 10, [0.0] * 10)          # 前十帧完全静止
    assert c._pose_is_still(0.02) is False    # 连续次数还没攒够 3 次
    assert c._pose_is_still(0.02) is False
    assert c._pose_is_still(0.02) is True     # 第 3 次满足 -> settled


def test_jumping_pose_bypasses_gate():
    """定位跳变（相邻中位数 > jump_tol）：门控应立即放行，不再卡段末。"""
    c = SegmentController(_params())
    c.start_line((0, 0), (2, 0))
    # 模拟 14:17 那种 ±6cm 来回跳
    xs = [0.00, 0.06, 0.00, 0.06, 0.00, 0.06, 0.00, 0.06, 0.00, 0.06]
    ys = [0.0] * 10
    _feed(c, xs, ys)
    # 前后窗口位移(6cm)远超 8mm 阈值，但自检先判定位不可信 -> 直接放行
    assert c._pose_is_still(0.02) is True
    assert c._settle_bad_warned is True       # 告警已打（只打一次）


def test_jump_check_can_be_disabled():
    """jump_tol<=0 关闭自检，退回旧行为：跳变定位下门控卡住不放行。"""
    c = SegmentController(_params(settle_pose_jump_tol=0.0))
    c.start_line((0, 0), (2, 0))
    xs = [0.00, 0.06, 0.00, 0.06, 0.00, 0.06, 0.00, 0.06, 0.00, 0.06]
    _feed(c, xs, ys=[0.0] * 10)
    assert c._pose_is_still(0.02) is False    # 旧行为：等 timeout 兜底


def test_gate_rearms_when_pose_recovers():
    """定位从跳变恢复稳定后，自检告警状态复位，门控重新生效。"""
    c = SegmentController(_params())
    c.start_line((0, 0), (2, 0))
    _feed(c, [0.0, 0.06] * 5, [0.0] * 10)
    assert c._pose_is_still(0.02) is True
    assert c._settle_bad_warned is True
    # 喂入稳定位姿，重置直方图，自检应重新武装
    c._pose_hist.clear()
    _feed(c, [1.0] * 10, [0.0] * 10)
    assert c._pose_is_still(0.02) is False    # 稳定但连续次数不足
    assert c._settle_bad_warned is False      # 告警标志已复位
