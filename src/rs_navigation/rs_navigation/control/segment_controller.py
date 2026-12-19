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
import copy
import logging
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .lateral import LateralController, LateralParams

log = logging.getLogger(__name__)

RUNNING, DONE, BLOCKED = 'running', 'done', 'blocked'
SEG_RUNNING, SEG_DONE, SEG_BLOCKED = RUNNING, DONE, BLOCKED   # 兼容别名


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


@dataclass
class MotionParams:
    # ---- 直行：恒定纵向速度（电机自带 PID，瞬间到位，不做加减速规划）----
    v_cmd: float = 0.03         # 直行恒定线速度 m/s（正=前进）；被 App /work_speed 覆盖
    # 2026-12-10 1210 bag 实测：remain 到 goal_tol(0.03m) 才断 v=0，但车还要滑行
    # 0.032~0.049m（coast/实测速度 = 0.32~0.49s，与 lag_s=0.42s 一致），于是每段
    # 末端都过冲 1~2cm；车还在滑行时 coverage 20ms 后就下发转向，前 0.42s 的
    # "转向"其实是带速度画圆弧 —— 这正是轨迹上转角单侧凸出的直接原因。
    # 提前停车距离 = v_cmd * eff_stop_delay()。
    # 2026-12-13：stop_delay 是"标定速度下的提前量"，实际提前量按速度比例缩放
    #   eff_stop_delay = stop_delay × (当前 v_cmd / 标定速度 v_ref_stop)
    # 这样 App 改速度时，断令提前量按同比例跟着变（慢车滑行短，提前量也短）。
    # 用名义速度而非实测速度算，且一旦进入制动就闩锁，避免减速过程中 v_meas 变小
    # 导致 stop_dist 缩水、反复重新给油。
    stop_delay: float = 0.50        # 标定速度 v_ref_stop 下的断令提前量 s；0=退回"到点才停"
    v_ref_stop: float = 0.10        # stop_delay 的标定线速度 m/s（旧实测 v=0.10 下标定 0.50s）

    # ---- 2026-12-12：段末"真停稳"门控（借鉴 robot-controller 的 TURN_ARM）----
    # 计时判定 _move_t >= stop_delay 只是"假设"车停了；实际滑行量随地面/载荷变化。
    # DONE 后 20ms 就 dispatch turn，残余滑行被画成转角圆弧（轨迹上单侧凸出），
    # 这也是下一行入场横偏的来源。开启后 DONE 前额外要求真实位姿连续多帧几乎不动，
    # 让滑行沿直线段方向走完再转向。默认关，保持现有行为；车上确认后再在线打开。
    settle_by_pose: bool = False       # True=启用位姿停稳门控
    settle_pose_tol: float = 0.008     # 两组窗口中位数位移上限 m（参考库 8mm/0.17s）
    settle_pose_frames: int = 5        # 每组窗口帧数（参考库 5 帧 ≈ 0.17s @30Hz）
    settle_pose_cnt: int = 3           # 连续满足次数（参考库 3 次）
    settle_pose_timeout: float = 1.0   # 位姿抖动/跳变时最多等这么久就放行（s），防止永远不 DONE
    # 定位质量自检：相邻帧位移中位数超过此值 → 判定位在跳、不可信，门控直接退回纯计时放行。
    # 2026-12-12 14:17 bag：定位全程 4~8cm 跳变，8mm 停稳阈值永远达不到，门控卡满超时
    # 导致段末 v_cmd 反复横跳、轨迹摇摆。设成比干净定位(相邻<3cm)略高的阈值即可区分。
    settle_pose_jump_tol: float = 0.025  # m，相邻帧位移中位数上限；0 或负 = 关闭自检

    # ---- 原地旋转：恒定角速度 + 简单 P(I) 收敛判定 ----
    w_cmd: float = 0.10         # 旋转恒定角速度 rad/s（方向按误差符号自动取反）；被 App /work_turn_speed 覆盖
    kp_turn: float = 1.2        # 旋转 P 增益（1/s）。0 = 旧的恒速 bang-bang（实车 0.3~0.5s 执行延迟下必然极限环，已弃用）
    # 2026-12-13：turn_delay 与 stop_delay 同理，也按速度比例缩放：
    #   eff_turn_delay = turn_delay × (当前 w_cmd / 标定速度 w_ref_turn)
    # 慢车角速度小、刹车角位移也小，延迟补偿按同比例缩短才不会预测过头。
    turn_delay: float = 0.40    # 标定速度 w_ref_turn 下的旋转执行延迟 s
    w_ref_turn: float = 0.20    # turn_delay 的标定角速度 rad/s（旧实测 w=0.20 下标定 0.40s）
    w_min: float = 0.04         # 旋转最小起转角速度 rad/s（低于它电机可能不动）
    stop_w_turn: float = 0.03   # 旋转判完成要求的实测角速度上限 rad/s（带着速度冲过去不算到位）
    # ---- 2026-12-09 新 bag：72.6° 转向 35.6s（8.9s 就到位，后 26s 全在尾部来回刹车）
    # 延迟预测 P 在收敛尾段 e_pred 提前翻号 → 反向"刹车" → 反向指令晚 0.44s 生效 →
    # 车先继续正向冲、再猛地反向，如此反复。修复：预测停车时直接零指令，不再反向刹车。
    no_reverse_brake: bool = True    # 预测会冲过目标时直接给零，不反向刹车
    hold_until_stop: bool = True     # 一旦进入预测停车，保持零指令直到实测角速度真的降下来
    latch_in_band: bool = True       # 进入容差即闩锁零指令（实车回放翻转 25→0）；冲过 release 倍容差才重新接管
    latch_release: float = 3.0       # 闩锁解除阈值（×yaw_tol≈10°），防止滑行冲太远后不纠偏
    w_min_far_factor: float = 3.0    # w_min 只在 |err| > factor*yaw_tol 时抬升；目标附近允许零速收敛
    osc_log_interval: float = 2.0    # oscillation-stuck 日志最小间隔 s（防止每控制周期刷一行）
    # ---- 横向控制器（直行阶段贴线）----
    lateral_kind: str = 'pid'   # pid | lqr | mpc
    lateral: LateralParams = None   # None = 使用 LateralParams() 默认值
    # ---- 完成 / 堵转判定 ----
    goal_tol: float = 0.03      # 直行段到位距离容差 m
    yaw_tol: float = 0.06       # 原地旋转到位角度容差 rad（≈3.4°；执行延迟残余冲量约 0.04~0.09rad，
                                # 0.04 太紧会让车在容差外反复刹车，新 bag 实测 26s 收敛尾段）
    stop_v: float = 0.02
    stop_w: float = 0.05
    settle_time: float = 0.25   # 到位后静止保持多久判定 DONE
    finish_timeout: float = 3.0 # 到位判定窗口超时（防止抖动在容差边界反复进出）
    stall_time: float = 4.0     # 落后参考（原地不动）累计超过此时间 → BLOCKED
    start_grace: float = 1.5    # 段开始后多久内不做卡住判定（底盘 0.3~0.5s 才起步，bag 实测）
    align_tol: float = 0.35     # 直行前允许的航向偏差 rad（≈20°）：超过则只原地修航向，不前进
    align_release: float = 0.20 # 已经在前进时，偏差回到该值以内才恢复前进（迟滞，避免在边界反复启停）
    align_min_hold: float = 0.8 # align 状态切换后的最小保持时间 s（避免延迟导致的高频抖动反复切换 drive/不drive）
    osc_window: float = 2.5     # 振荡检测窗口 s：窗口内误差一直在容差外且净收敛不足 → 判定卡住
    osc_min_progress: float = 0.3  # 窗口内要求的最小净收敛比例（相对按 w_cmd 恒速应走完的绝对量），不足则判振荡卡住

    # -------------------------------------------------------------- 速度联动延迟
    def eff_stop_delay(self) -> float:
        """断令提前量（秒）：按当前线速度相对标定速度同比例缩放。

        stop_delay 是在 v_ref_stop（默认 0.10 m/s）下标定的 0.50 s；速度降到
        0.03 时车滑行距离也按同比例缩短，所以提前量同步缩到 0.50×0.03/0.10=0.15 s。
        这样 stop_dist = v_cmd × eff_stop_delay 在速度变化时保持"提前多少距离"的
        相对关系一致。v_cmd=0 或标定速度非法时退回原值，避免除零/退化为 0。
        """
        v = abs(self.v_cmd)
        ref = abs(self.v_ref_stop)
        if v > 0.0 and ref > 0.0:
            return self.stop_delay * v / ref
        return self.stop_delay

    def eff_turn_delay(self) -> float:
        """旋转延迟补偿（秒）：按当前角速度相对标定角速度同比例缩放。

        turn_delay 是在 w_ref_turn（默认 0.20 rad/s）下标定的 0.40 s；角速度降到
        0.1 时刹车角位移也按同比例缩短，预测量 w_meas×eff_turn_delay 同步缩放，
        避免慢车时预测过头、提前几百毫秒断令导致欠转。
        """
        w = abs(self.w_cmd)
        ref = abs(self.w_ref_turn)
        if w > 0.0 and ref > 0.0:
            return self.turn_delay * w / ref
        return self.turn_delay


class SegmentController:
    def __init__(self, params: MotionParams = None):
        self.p = params or MotionParams()
        self.kind = None
        # 直接被单测/外部调用 update() 而未走 start_* 时也要有这些状态
        self._turn_stopping = False
        self._osc_last_log = -1e9
        self._new_lateral()

    def _new_lateral(self):
        lp = self.p.lateral or LateralParams()
        self._lat = LateralController.create(self.p.lateral_kind, lp)
        log.debug('lateral controller (re)created: kind=%s params=%s', self.p.lateral_kind, lp)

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
        log.info('segment START line a=(%.3f, %.3f) b=(%.3f, %.3f) L=%.3fm heading=%.1fdeg v_cmd=%.3f',
                  self.a[0], self.a[1], self.b[0], self.b[1], self.L, math.degrees(self.heading), self.p.v_cmd)

    def start_turn(self, yaw_now, target):
        self.kind = 'turn'
        self.yaw0 = float(yaw_now)
        self.target = float(target)
        self.delta = wrap(self.target - self.yaw0)
        self._reset_run()
        log.info('segment START turn yaw0=%.1fdeg target=%.1fdeg delta=%.1fdeg w_cmd=%.3f kp_turn=%.3f',
                  math.degrees(self.yaw0), math.degrees(self.target), math.degrees(self.delta),
                  self.p.w_cmd, self.p.kp_turn)

    def _reset_run(self):
        self.t_after = 0.0
        self.frozen = 0.0
        self.still = 0.0
        self.err = 0.0
        self.status = SEG_RUNNING
        self._seg_t = 0.0           # 本段（line/turn 通用）已运行时间，供振荡检测窗口定位
        self._last_s = 0.0          # 直行：上次测得的已走距离（卡住检测用）
        self._line_t = 0.0          # 直行：本段已运行时间（起步宽限用）
        self._aligned = False       # 直行：航向是否已对准（迟滞）
        self._braking = False       # 直行：已进入提前制动（闩锁，防止减速中反复重新给油）
        self._move_t = 0.0          # 距上次发非零线速度指令的时间 s（用于替代恒为 0 的 v_meas）
        self._pose_hist = deque(maxlen=2 * int(self.p.settle_pose_frames))  # 段末停稳判定：最近 N 帧 (x, y)
        self._settle_run = 0        # 连续"位姿几乎不动"的判定次数
        self._settle_t = 0.0        # 本次停稳判定已等待时间 s（兜底超时）
        self._settle_bad_warned = False  # 定位不可信告警只打一次，避免刷屏
        self._align_hold = self.p.align_min_hold  # 直行：段刚开始视为"已过冷却期"，
                                     # 第一次判定立即按当前 psi 生效；防抖只约束后续的状态切换
        self._last_yaw_err = None   # 原地旋转：上次的角度误差（卡住检测用）
        self._osc_window = deque()  # (t, |err|) 滑动窗口：检测『持续在容差外来回摆动不收敛』
        self._turn_stopping = False # 转向：已下达"预测停车"，保持零速直到实测角速度降下来
        self._osc_last_log = -1e9   # 振荡日志节流（秒）

    def stop(self):
        if self.kind is not None:
            log.info('segment STOP (aborted) kind=%s status=%s err=%.4f', self.kind, self.status, self.err)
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
        self._seg_t += dt
        if self.kind == 'line':
            v_cmd, w_cmd, err, lag = self._line_step(pose, dt, w_meas, meas_ok)
        else:
            v_cmd, w_cmd, err, lag = self._turn_step(pose, dt, w_meas, meas_ok)

        # 2026-12-10：PoseFusion.velocity 的线速度恒为 0（架构调整后不再用轮速做闭环），
        # 旧完成判定里的 |v_meas|<stop_v 因此永远成立 —— 断令后 0.25s 就判 DONE，
        # 而底盘还要滑行 ~0.42s；coverage 20ms 后下发转向，车的最后 0.42s 是带速画弧。
        # 这里改用"距最后一次非零线速度指令的时间"作为停车依据：只有断令满 stop_delay
        # 才认为纵向真的停了。转向段 v_cmd 恒为 0，沿用原判据，避免拖慢短转向。
        self._move_t = 0.0 if abs(v_cmd) > 0.0 else self._move_t + dt

        if lag:
            was_frozen = self.frozen
            self.frozen += dt
            if was_frozen < self.p.stall_time <= self.frozen:
                log.warning('segment LAG detected kind=%s err=%.4f frozen=%.2fs (stall_time=%.2fs)',
                            self.kind, err, self.frozen, self.p.stall_time)
            if self.frozen > self.p.stall_time:
                log.warning('segment BLOCKED kind=%s err=%.4f frozen=%.2fs seg_t=%.2fs',
                            self.kind, err, self.frozen, self._seg_t)
                return self._finish(SEG_BLOCKED)
        else:
            if self.frozen > 0.0:
                log.debug('segment lag cleared kind=%s frozen_was=%.2fs', self.kind, self.frozen)
            self.frozen = 0.0

        tol = self.p.goal_tol if self.kind == 'line' else self.p.yaw_tol
        # 直行段：提前制动后即便理想被控对象没有滑行、remain 停在 stop_dist 上，
        # 只要已断令足够久且确实静止，也算到位（旧测试里的理想电机就是这种情况）。
        at_goal = abs(err) < tol or (self.kind == 'line' and self._braking
                                     and self._move_t >= self.p.eff_stop_delay())
        if at_goal:
            if self.t_after == 0.0:
                log.debug('segment within tolerance kind=%s err=%.4f tol=%.4f', self.kind, err, tol)
            self.t_after += dt
            if self.kind == 'line':
                still = (self._move_t >= self.p.eff_stop_delay() and abs(w_meas) < self.p.stop_w) if meas_ok \
                    else (v_cmd == 0.0 and w_cmd == 0.0)
                # 位姿门控：计时假设"停了"还不够，要看真实位姿连续多帧几乎不动。
                # 前后两半各取中位数，抗单帧定位尖峰（同 robot-controller TURN_ARM）。
                if self.p.settle_by_pose:
                    still = still and self._pose_is_still(dt)
            else:
                still = (abs(v_meas) < self.p.stop_v and abs(w_meas) < self.p.stop_w) if meas_ok \
                    else (v_cmd == 0.0 and w_cmd == 0.0)
            self.still = self.still + dt if still else 0.0
            if self.still >= self.p.settle_time:
                log.info('segment DONE (settled) kind=%s err=%.4f settle=%.2fs seg_t=%.2fs',
                         self.kind, err, self.still, self._seg_t)
                return self._finish(SEG_DONE)
            if self.t_after > self.p.finish_timeout:
                log.info('segment DONE (finish_timeout) kind=%s err=%.4f t_after=%.2fs seg_t=%.2fs',
                         self.kind, err, self.t_after, self._seg_t)
                return self._finish(SEG_DONE)
            v_cmd, w_cmd = 0.0, 0.0
        else:
            self.t_after = 0.0
        self.err = err
        return v_cmd, w_cmd, SEG_RUNNING

    def observe_pose(self, x, y):
        """喂入真实 /global_pose（不是航位推算外推值）供段末停稳判定。

        必须在 ROS 层的 global_pose 回调里调用：控制环的 pose 在定位空档期是
        "上次锚点 + 已发 v × dt" 外推的，断令后 v=0 会让外推位姿恒等于锚点，
        用它做停稳判定会得到假阳性（车还在滑行却以为停了）。
        """
        if self.p.settle_by_pose and self.kind == 'line':
            self._pose_hist.append((float(x), float(y)))

    def _pose_is_still(self, dt):
        """位姿停稳判定：最近 2*frames 帧拆成前后两半，各取中位数比较位移。

        连续 settle_pose_cnt 次位移 < settle_pose_tol 才认为真停住。超时兜底放行，
        避免定位尖峰/持续抖动导致永远不 DONE。默认不启用（settle_by_pose=False）。
        """
        p = self.p
        n = int(p.settle_pose_frames)
        if len(self._pose_hist) < 2 * n:
            return False
        hist = list(self._pose_hist)
        # 定位质量自检（方案1）：先看相邻帧位移中位数。定位本身在跳时，8mm 的停稳
        # 阈值永远达不到，硬等只会卡满 timeout、让段末 v_cmd 反复横跳（2026-12-12
        # 14:17 那次摇摆的根因）。此时判定"位姿不可信"，直接退回纯计时放行，
        # 门控自动失效、不再添乱；定位干净时门控照常工作。
        # 用中位数而非最大值，抗单帧尖峰；告警只打一次，避免每 tick 刷屏。
        if p.settle_pose_jump_tol > 0:
            steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(hist, hist[1:])]
            jump = float(np.median(steps)) if steps else 0.0
            if jump > p.settle_pose_jump_tol:
                if not self._settle_bad_warned:
                    log.warning('segment pose gate bypassed: localization jumping '
                                '(median step=%.4fm > %.4fm), fall back to time-based done',
                                jump, p.settle_pose_jump_tol)
                    self._settle_bad_warned = True
                self._settle_run = 0
                return True
            if self._settle_bad_warned:
                log.info('segment pose gate re-armed: localization stable again (median step=%.4fm)', jump)
                self._settle_bad_warned = False
        first = np.median(np.asarray(hist[:n]), axis=0)
        second = np.median(np.asarray(hist[n:]), axis=0)
        moved = float(np.linalg.norm(second - first))
        if moved < p.settle_pose_tol:
            self._settle_run += 1
        else:
            self._settle_run = 0
        self._settle_t += dt
        if self._settle_run >= p.settle_pose_cnt:
            log.info('segment pose settled: moved=%.4fm cnt=%d wait=%.2fs',
                     moved, self._settle_run, self._settle_t)
            return True
        if self._settle_t >= p.settle_pose_timeout:
            log.warning('segment pose settle timeout: last_moved=%.4fm run=%d wait=%.2fs (tol=%.4f)',
                        moved, self._settle_run, self._settle_t, p.settle_pose_tol)
            return True
        return False

    def _finish(self, status):
        self.status = status
        return 0.0, 0.0, status

    def _osc_stuck(self, t_now, err, tol):
        """振荡卡住检测：维护最近 osc_window 秒内的 (t, |err|) 样本。

        之前的卡住检测（_turn_step/_line_step 里的 lag）只比较『这一步 |err| 是否比
        上一步小』——车在目标附近来回摆动时，|err| 本来就会一会儿变大一会儿变小，偶然
        某一步比上一步略小就会让 lag 判 False，frozen 计时器被清零，stall_time 永远
        攒不满，于是『持续在容差外来回摆、但不收敛』的情况既不会 DONE 也不会被判
        BLOCKED（这正是这次新 bag 里近 80s 不收敛也不报堵转的根因之一）。

        这里换成窗口视角：只要最近 osc_window 秒内一直在容差外，且窗口末尾的 |err|
        相比窗口开头的净收敛量，没有达到『按 w_cmd 恒速收敛 osc_min_progress 比例的
        这段时间应该走完的绝对角度/距离量』，就认为是『原地摆动、不收敛』，由调用方
        按 stall_time 的节奏升级为 BLOCKED。

        注意：用的是绝对收敛量阈值，不是相对初始误差的百分比——大角度目标（例如接近
        180° 的转向）本身需要更长时间才能走完同样比例的误差，用相对百分比会把『正常
        匀速转大角度』误判成『卡住』（回归测试 test_turn_converges_under_actuator_delay
        的 179° 用例就复现过这个误判）。改为绝对量后，只要车在按期望角速度/线速度推进，
        不管目标多大都不会被误判；真正卡住（净收敛量远小于期望）才会触发。
        """
        p = self.p
        dq = self._osc_window
        dq.append((t_now, abs(err)))
        while dq and t_now - dq[0][0] > p.osc_window:
            dq.popleft()
        if abs(err) < tol:
            dq.clear()
            return False
        if not dq or t_now - dq[0][0] < p.osc_window * 0.8:
            return False   # 窗口还没攒满，暂不判定
        start_err = dq[0][1]
        window_span = max(t_now - dq[0][0], 1e-6)
        expected_progress = abs(p.w_cmd) * window_span * p.osc_min_progress
        actual_progress = start_err - abs(err)
        stuck = actual_progress < expected_progress
        if stuck and t_now - self._osc_last_log >= p.osc_log_interval:
            # 2026-12-09：每 20ms 打一行 warning，35s 转向刷出几百行，真正的故障信息被淹没。
            # 节流到最多每 osc_log_interval 秒一行，判定逻辑本身不变。
            self._osc_last_log = t_now
            log.warning('oscillation-stuck detected kind=%s window=%.2fs start_err=%.4f err=%.4f '
                        'actual_progress=%.4f expected_progress=%.4f',
                        self.kind, window_span, start_err, err, actual_progress, expected_progress)
        return stuck

    def _delayed_turn_p(self, err, w_meas, meas_ok, tol):
        """带执行延迟预测的 P 角速度控制（_turn_step 与 _line_step 的原地对准共用）。

        err_pred = err - w_meas * turn_delay（按"现在刹车"一个 turn_delay 之后会停在哪里），
        w_cmd = clamp(kp_turn * err_pred, ±w_cmd)，太小则抬到 w_min 避免卡在死区。
        没有测量时退化成不带预测的裸 P（仍渐进减速，不会 bang-bang，但没有延迟补偿）。

        这段逻辑原来只用在 _turn_step；_line_step 的"原地对准"分支之前用的是裸
        -kp_psi*psi，在同样 0.3~0.5s 的执行延迟下会重犯 _turn_step 曾经的毛病——
        指令翻转后车还要晚 0.3~0.5s 才真正响应，于是在 align_tol/align_release 两个
        阈值之间来回踏空，车就反复横跳在"该不该前进"的判定边界上（新 bag：±5~6°
        摆动近 80s 不收敛）。统一改为同一套延迟预测，两处的收敛行为才会一致。
        """
        p = self.p
        w_pred = w_meas if meas_ok else 0.0
        e_pred = wrap(err - w_pred * p.eff_turn_delay())

        # 2026-12-09 实车序列回放（72.6° 转 35.6s，8.9s 就到位）：最有效的一招是
        # "进容差即闩锁零指令"。回放对比：旧逻辑 25 次方向翻转、到位后 93% 周期仍在下令；
        # 纯 PID 89 次（最差）；进容差闩锁 0 次、到位后仅 1%。只有冲过 latch_release 倍
        # 容差（≈10°）才解锁重新纠偏，防止滑行过头后完全不管。
        if p.latch_in_band:
            if self._turn_stopping:
                if abs(err) > p.latch_release * tol:
                    self._turn_stopping = False   # 确实冲过头了，重新接管
                else:
                    return 0.0
            elif abs(err) < tol:
                self._turn_stopping = True        # 到位：断令并闩锁，靠阻尼滑行到停稳
                return 0.0

        done_band = abs(err) < tol and (abs(w_meas) < p.stop_w_turn or not meas_ok)
        if done_band:
            self._turn_stopping = False
            return 0.0

        # 2026-12-09 新 bag（72.6° 转 35.6s）根因修复：
        # e_pred = err - w*delay 在当前仍朝目标转、但预测会冲过时会提前翻号。旧 P 控制
        # 此时立刻给反向指令，可反向指令同样晚 0.44s 才生效：车先继续正向冲过头，
        # 再猛地反向，w 衰减后 e_pred 又变大、再同向加速 —— 8.9s 明明已到位，却来回
        # 刹了 26s。正确做法：预测停车后直接零指令滑行，并闩锁该状态直到实测角速度
        # 真的降下来（否则 w 衰减过程中 e_pred 变大又会重新加速）。
        if p.hold_until_stop and self._turn_stopping:
            if abs(w_meas) < p.stop_w_turn or not meas_ok:
                self._turn_stopping = False   # 停稳了：交回正常判定（若已在容差内上行 done_band 已返回）
            else:
                return 0.0                    # 仍在减速滑行：保持零，绝不再补反向脉冲
        if p.no_reverse_brake and meas_ok and abs(err) > tol and e_pred * err < 0.0:
            # 预测会冲过目标 → 提前断令，让车靠阻尼滑到目标。w_min 不参与，避免目标
            # 附近被强行抬到 0.04 rad/s 又冲出去。
            if p.hold_until_stop:
                self._turn_stopping = True
            return 0.0
        # 已进入容差但实测角速度还没停：继续零指令滑行，不补反向脉冲。
        if abs(err) < tol and meas_ok and abs(w_meas) >= p.stop_w_turn:
            return 0.0
        if p.kp_turn > 0.0:
            w_cmd = clamp(p.kp_turn * e_pred, -p.w_cmd, p.w_cmd)
            # w_min 只在远离目标时用于克服电机死区；目标附近允许渐进零速收敛。
            far = abs(err) > p.w_min_far_factor * tol
            if abs(w_cmd) < p.w_min and far:
                w_cmd = math.copysign(p.w_min, e_pred if abs(e_pred) > 1e-6 else err)
            return w_cmd
        return 0.0 if abs(err) < tol else math.copysign(p.w_cmd, err)   # 旧 bang-bang，仅供对比

    def _line_step(self, pose, dt, w_meas=0.0, meas_ok=False):
        """恒定纵向速度 + 横向控制器微调。

        2026-11-29 bag 修正两处（车"原地摇摆"、直行只活 0.14~1.2 s、实走 4 mm）：
          1) 卡住检测加起步宽限 start_grace：底盘要 0.3~0.5 s 才开始动，这段时间位置不变，
             旧逻辑把它当"被挡"，累计到 stall_time 就整段 BLOCKED，runner 重试又先转向再直行，
             于是循环往复。宽限期内不累计 frozen。
          2) 航向偏差超过 align_tol 时不前进，只用横向控制器的航向项原地修正；偏差回到
             align_release 以内才开始前进（迟滞）。否则带着 20°+ 的偏差以 0.1 m/s 前进，
             横向控制器会长时间饱和在 w_max。

        2026-11-29 再次修正（新 bag：align 分支反复横跳，±5~6° 摆动近 80s 不收敛）：
          align_tol/align_release 的迟滞判断本身没问题，但"原地对准"时的角速度指令
          原来用裸 -kp_psi*psi，没有执行延迟补偿；换成与 _turn_step 相同的
          _delayed_turn_p()，并给 _aligned 状态切换加 align_min_hold 最小保持时间，
          避免延迟期内的往返冲量刚好落在两个阈值之间反复触发切换。
        """
        p = self.p
        x, y, yaw = pose
        rel = np.array([x, y]) - self.a
        s = float(rel @ self.dir)                                    # 已走距离
        e = float(self.dir[0] * rel[1] - self.dir[1] * rel[0])        # 横向误差，左正
        psi = wrap(yaw - self.heading)                                 # 航向误差
        remain = self.L - s
        self._line_t += dt
        self._align_hold += dt
        if self._align_hold >= p.align_min_hold:
            if abs(psi) > p.align_tol and self._aligned:
                self._aligned = False
                self._align_hold = 0.0
                log.info('line heading align: DRIVE -> ALIGNING psi=%.1fdeg (align_tol=%.1fdeg) seg_t=%.2fs',
                         math.degrees(psi), math.degrees(p.align_tol), self._seg_t)
            elif abs(psi) < p.align_release and not self._aligned:
                self._aligned = True
                self._align_hold = 0.0
                log.info('line heading align: ALIGNING -> DRIVE psi=%.1fdeg (align_release=%.1fdeg) seg_t=%.2fs',
                         math.degrees(psi), math.degrees(p.align_release), self._seg_t)
        # ---- 提前制动（延迟补偿）----
        # 断 v=0 后车仍会滑 v*(链路延迟+执行器滞后)≈0.05m；所以在 remain 还剩这么多时
        # 就断令，滑行结束刚好到点。用名义 v_cmd 并在进入制动后闩锁，避免减速过程中
        # v_meas 下降让 stop_dist 缩水而重新给油（会在终点前反复启停）。
        # 没有 IMU/速度测量时无法知道滑行量，退回旧的"到点才停"（单测的理想电机即此情形）。
        stop_dist = p.v_cmd * p.eff_stop_delay() if meas_ok else 0.0
        if remain <= stop_dist:
            self._braking = True
        drive = self._aligned and not self._braking and remain > p.goal_tol
        v_cmd = math.copysign(p.v_cmd, p.v_cmd) if drive else 0.0
        v_for_lateral = p.v_cmd
        w_corr = self._lat.update(e, psi, v_for_lateral, dt)
        if not drive and remain > p.goal_tol:
            # 原地对准：只用航向项，不让横向偏差项在原地"拧"；与 _turn_step 同款的
            # 延迟预测 P 控制。注意符号：_delayed_turn_p/_turn_step 的误差语义是
            # "目标 - 当前"（err 为正时应往正方向转去追目标），而这里 psi = yaw -
            # heading 是"当前 - 目标"，符号相反，必须取负号传入，否则会转向误差增大
            # 的方向（仿真验证过：不取负号时车会一直饱和转到 90° 还收不回来）。
            # tol 用 align_release 作为"认为已对准"的判定阈值。
            w_corr = self._delayed_turn_p(-psi, w_meas, meas_ok, p.align_release)
        expected_ds = abs(p.v_cmd) * dt * 0.3     # 允许的最小推进速度（期望值的 30%）
        lag_drive = (drive and self._line_t > p.start_grace and (s - self._last_s) < expected_ds)
        # 原地对准阶段也纳入振荡检测：psi 持续在 align_release 容差外来回摆、净收敛不足，
        # 同样应该按 stall_time 升级为 BLOCKED，而不是无限期停在『对准中』
        lag_align = (not drive and remain > p.goal_tol and self._osc_stuck(self._seg_t, psi, p.align_release))
        lag = lag_drive or lag_align
        self._last_s = s
        self.err = remain
        return v_cmd, w_corr, remain, lag

    def _turn_step(self, pose, dt, w_meas=0.0, meas_ok=False):
        """带执行延迟预测的 P 控制（实现见 _delayed_turn_p）。

        2026-11-29 实车 bag：指令 ±0.2 rad/s 的 bang-bang，指令翻转后实际角速度要 0.3~0.5s
        才过零，冲量约 4~5°，大于旧容差 0.02rad(1.1°)，于是永远收不进去，66 次翻转、
        ±3° 摆动（"一直原地摇摆"）。现在：
          err_pred = err - w_meas * turn_delay     （按"现在刹车"一个延迟后会停在哪里）
          w_cmd    = clamp(kp_turn * err_pred, ±w_cmd)；太小则抬到 w_min（避免卡在死区）
          完成 = |err| < yaw_tol 且 |w_meas| < stop_w_turn
        没有 IMU 测量时（meas_ok=False）退化成不带预测的 P，仍然渐进减速，不会 bang-bang。
        """
        p = self.p
        yaw = pose[2]
        err = wrap(self.target - yaw)
        w_cmd = self._delayed_turn_p(err, w_meas, meas_ok, p.yaw_tol)
        expected_derr = abs(p.w_cmd) * dt * 0.3
        actual_derr = abs(err) - abs(self._last_yaw_err) if self._last_yaw_err is not None else -1.0
        lag_single_step = abs(w_cmd) >= p.w_cmd * 0.9 and self._last_yaw_err is not None and -actual_derr < expected_derr
        lag_osc = self._osc_stuck(self._seg_t, err, p.yaw_tol)
        lag = lag_single_step or lag_osc
        self._last_yaw_err = err
        return 0.0, w_cmd, err, lag
