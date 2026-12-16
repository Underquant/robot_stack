"""覆盖任务执行顺序（纯 Python 状态机，不依赖 ROS）。

把规划出的 Step 序列展开成动作，交给节点执行，再根据结果决定下一步：
  ('turn', heading)                 原地转到绝对航向
  ('line', a, b, kind)              直线段（kind: sweep | lateral | transit）
  ('plan', goal_xy, heading, why)   请求全局规划器给出到 goal 的路径（转移 / 绕障）

策略
  清扫行、横移：先原地对正，再直线；行被挡（BLOCKED）→ 在行上找障碍后方的回归点，
               规划一条绕行路线过去，对正后继续本行剩余部分。
  转移（去起点、区域之间）：直接用规划器算好的避障折线点（A*+shortcut，见
               boustrophedon.add_transit），逐段“对正 + 直线”，全程走自有 SegmentController；
               不再请求 Nav2 全局规划——它会把 goal 吸附到 5cm 代价地图栅格，
               使转移终点偏离下一段起点（12-11 实测 3.5cm 断点）。
               某段被挡（BLOCKED）→ 才回退到 Nav2 重新规划同一目标（异常兜底，不改正常口径）。
  失败：同一步重试 max_retries 次后跳过；连续跳过 max_skips 次 → FAILED。
"""
import logging
import math

import numpy as np

log = logging.getLogger(__name__)

IDLE, RUNNING, DONE, FAILED = 'IDLE', 'RUNNING', 'DONE', 'FAILED'


class CoverageRunner:
    def __init__(self, steps, find_rejoin, max_retries=2, max_skips=3, min_turn=0.03,
                 idx=0, idx_to=-1, approach=None):
        self.steps = list(steps)
        self.find_rejoin = find_rejoin          # (a, b) -> 回归点 or None
        self.max_retries, self.max_skips, self.min_turn = max_retries, max_skips, min_turn
        self.idx = max(0, min(int(idx), len(self.steps) - 1)) if self.steps else 0
        # idx_to: 本次作业要跑到的最后一个 step 索引(绝对、闭区间); <0 = 无限制(跑到末尾)。
        # 对齐 segment_planner 的 /job_seg_range(from/to) 语义: 起始 step 用 idx 直接设, 这里只管终点。
        self.idx_to = idx_to if idx_to < 0 else max(self.idx, min(int(idx_to), len(self.steps) - 1))
        # 进段（对齐 segment_planner._plan_approach_to）：从中间段起步时，先让全局规划器
        # 把车从当前位置送到该段起点，再开始作业——否则执行端只有第 N 段那条直线，
        # 会从当前位置直接斜插上线，横穿未磨区。approach=(goal_xy, heading)；None=不进段。
        # 进段动作独立于 step 队列：不推进 idx、不参与重试/跳过计数。
        self.approach = approach
        self.approach_active = False
        self.approach_queue = []
        self._approach_inflight = False          # 当前下发的动作属于进段（含其展开的 turn/line）
        self.queue = []                         # 当前步骤展开后的动作
        self.current = None
        self.retries = 0
        self.skips = 0
        self.status = RUNNING
        self.detouring = False
        self.log = []
        log.info('CoverageRunner init: %d steps, idx=%d idx_to=%s max_retries=%d max_skips=%d',
                 len(self.steps), self.idx, self.idx_to if self.idx_to >= 0 else 'end',
                 self.max_retries, self.max_skips)

    # ------------------------------------------------------------------ public
    @property
    def progress(self):
        return self.idx, len(self.steps)

    def _limit(self):
        """本次作业的步骤上限(闭区间, 绝对索引); 无范围时 = 最后一步"""
        last = len(self.steps) - 1
        return last if self.idx_to < 0 or self.idx_to > last else self.idx_to

    def set_range(self, idx_from, idx_to):
        """切换本次作业区间(对齐 segment_planner._apply_seg_range): 起步索引直接改当前 step,
        未开始执行的动作队列清空重新展开。只在空闲(current is None)时调用，否则会把
        正在跑的动作打断。"""
        last = len(self.steps) - 1
        self.idx = max(0, min(int(idx_from), last))
        self.idx_to = idx_to if idx_to < 0 else max(self.idx, min(int(idx_to), last))
        self.queue = []
        self.current = None
        self.retries = 0
        self.skips = 0
        self.detouring = False
        if self.status == DONE:          # 重新指定范围可以让已完成的作业再跑一段
            self.status = RUNNING
        log.info('CoverageRunner range set: idx=%d idx_to=%s status=%s',
                 self.idx, self.idx_to if self.idx_to >= 0 else 'end', self.status)

    def next_action(self, yaw_now=None):
        while self.status == RUNNING:
            # 进段优先：先发 plan[approach] 让全局规划器算「当前位置 → 新起点」，
            # 返回的折线展开到独立队列走完，全程不推进 idx（进段不是作业 step）。
            if self.approach is not None or self.approach_queue:
                if self.approach_queue:
                    act = self.approach_queue.pop(0)
                    if act[0] == 'turn' and yaw_now is not None and abs(_wrap(act[1] - yaw_now)) < self.min_turn:
                        if not self.approach_queue:
                            self.approach = None
                        continue
                    self.current = act
                    self._approach_inflight = True
                    return act
                if not self.approach_active:
                    self.approach_active = True
                    self.current = ('plan', self.approach[0], self.approach[1], 'approach')
                    self._approach_inflight = True
                    return self.current
                # approach_active 但队列空 = 上一条进段动作刚走完，转入正常作业
                self.approach = None
            self._approach_inflight = False
            if not self.queue:
                if self.idx > self._limit():
                    self.status = DONE
                    log.info('CoverageRunner DONE: all steps up to idx_to=%s completed',
                             self.idx_to if self.idx_to >= 0 else 'end')
                    return None
                step = self.steps[self.idx]
                self.queue = self._expand(step)
                self.retries = 0
                self.detouring = False
                log.info('CoverageRunner step %d/%d kind=%s expanded -> %d action(s): %s',
                         self.idx, len(self.steps) - 1, step.kind, len(self.queue),
                         [a[0] for a in self.queue])
            act = self.queue.pop(0)
            if act[0] == 'turn' and yaw_now is not None and abs(_wrap(act[1] - yaw_now)) < self.min_turn:
                log.debug('CoverageRunner skip trivial turn (|delta|<%.3f) at step %d', self.min_turn, self.idx)
                if not self.queue:                  # 跳过的是本步最后一个动作 → 本步完成
                    self._step_done()
                continue
            self.current = act
            log.debug('CoverageRunner action dispatched: %s (step %d)', act[0], self.idx)
            return act
        return None

    def on_result(self, ok, pose=None, path=None):
        """ok: 动作是否成功；plan 动作成功时 path 为 (N, 2) 路径点（已拉直）。"""
        act = self.current
        self.current = None
        if act is None:
            return
        # 进段结果：成功→折线展开进独立队列（不推进 idx）；失败→放弃进段继续作业，
        # 避免一次规划失败把整个作业卡死（现场 Nav2 短暂不可用时可自恢复）。
        if self._approach_inflight:
            self._approach_inflight = False
            if act[0] == 'plan':
                if ok and path is not None:
                    self.approach_queue = self._path_actions(path, None)
                    log.info('CoverageRunner approach OK, %d action(s) to segment start',
                             len(self.approach_queue))
                else:
                    log.warning('CoverageRunner approach failed, continue at step %d without approach',
                                self.idx)
            if not self.approach_queue:
                self.approach = None
            return
        if ok:
            log.debug('CoverageRunner action %s OK (step %d)', act[0], self.idx)
            if act[0] == 'plan':
                self.queue = self._path_actions(path, act[2]) + self.queue
                log.info('CoverageRunner plan action OK, expanded into %d path action(s)', len(self.queue))
            elif not self.queue:
                self._step_done()
            return
        self.retries += 1
        log.warning('CoverageRunner action %s FAILED (step %d, retry %d/%d)',
                    act[0], self.idx, self.retries, self.max_retries)
        if self.retries > self.max_retries:
            self._skip(f'{act[0]} failed {self.retries} times')
            return
        step = self.steps[self.idx]
        if act[0] == 'line' and act[3] in ('sweep', 'lateral'):
            a, b = np.asarray(act[1], float), np.asarray(act[2], float)
            rejoin = self.find_rejoin(a, b)
            if rejoin is None:
                self._skip('row blocked, no free rejoin point')
                return
            self.detouring = True
            rest = [] if np.linalg.norm(b - rejoin) < 0.05 else [('turn', step.heading), ('line', rejoin, b, act[3])]
            self.queue = [('plan', rejoin, step.heading, 'detour')] + rest
            log.info('CoverageRunner row blocked at step %d, detouring via rejoin point %s', self.idx, tuple(rejoin))
        elif act[0] == 'line':                     # 转移段被挡 → 重新规划同一目标
            goal = self._transit_goal()
            self.queue = [('plan', goal[0], goal[1], 'replan')]
            log.info('CoverageRunner transit blocked at step %d, replanning to %s', self.idx, goal[0])
        elif act[0] == 'plan':
            self.queue = [act] + self.queue        # 规划失败：稍后重试
            log.info('CoverageRunner plan action failed, will retry')
        else:
            self.queue = [act] + self.queue        # 转向失败：重试
            log.info('CoverageRunner turn action failed, will retry')

    # ------------------------------------------------------------------ internals
    def _expand(self, step):
        if step.kind == 'turn':
            return [('turn', step.heading)]
        if step.kind in ('sweep', 'lateral'):
            return [('turn', step.heading), ('line', step.points[0], step.points[-1], step.kind)]
        # transit：直接用规划折线点展开成「对正 + 直线」，全部走自有 SegmentController。
        # 不再发 plan 动作请求 Nav2 —— 后者把 goal 量化到代价地图栅格，使终点偏离
        # 下一段起点（12-11 实测 goal(1.594,0.42) → (1.619,0.445)，3.5cm 断点）。
        # 折线末点严格等于下一段 sweep 的起点，断点从根上消除。
        return self._path_actions(step.points, self._heading_after(self.idx))

    def _heading_after(self, i):
        for s in self.steps[i + 1:]:
            if s.kind in ('sweep', 'lateral'):
                return s.heading
            if s.kind == 'transit':
                break
        return self.steps[i].heading

    def _transit_goal(self):
        s = self.steps[self.idx]
        return s.points[-1], self._heading_after(self.idx)

    def _path_actions(self, path, final_heading):
        acts = []
        pts = np.asarray(path, float)
        segs = list(zip(pts[:-1], pts[1:]))
        for k, (a, b) in enumerate(segs):
            # 末段连着下一段起点，短段也必须保留，否则会重新引入端点断点
            if k < len(segs) - 1 and np.linalg.norm(b - a) < 0.05:
                continue
            acts += [('turn', math.atan2(b[1] - a[1], b[0] - a[0])), ('line', a, b, 'transit')]
        if final_heading is not None:
            acts.append(('turn', final_heading))
        return acts

    def _step_done(self):
        log.info('CoverageRunner step %d DONE -> advancing to %d/%d', self.idx, self.idx + 1, len(self.steps) - 1)
        self.idx += 1
        self.skips = 0
        self.detouring = False

    def _skip(self, why):
        self.log.append(f'skip step {self.idx}: {why}')
        log.warning('CoverageRunner SKIP step %d: %s (skips=%d/%d)', self.idx, why, self.skips + 1, self.max_skips)
        self.skips += 1
        self.queue = []
        self.detouring = False
        if self.skips >= self.max_skips:
            self.status = FAILED
            log.error('CoverageRunner FAILED: reached max_skips=%d at step %d', self.max_skips, self.idx)
            return
        self.idx += 1
        self.retries = 0


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi
