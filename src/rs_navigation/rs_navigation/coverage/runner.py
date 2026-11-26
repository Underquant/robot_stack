"""覆盖任务执行顺序（纯 Python 状态机，不依赖 ROS）。

把规划出的 Step 序列展开成动作，交给节点执行，再根据结果决定下一步：
  ('turn', heading)                 原地转到绝对航向
  ('line', a, b, kind)              直线段（kind: sweep | lateral | transit）
  ('plan', goal_xy, heading, why)   请求全局规划器给出到 goal 的路径（转移 / 绕障）

策略
  清扫行、横移：先原地对正，再直线；行被挡（BLOCKED）→ 在行上找障碍后方的回归点，
               规划一条绕行路线过去，对正后继续本行剩余部分。
  转移（去起点、区域之间）：请求全局规划 → 拉直成若干直线 → 逐段“对正 + 直线”；
               某段被挡 → 从当前位置重新规划同一目标。
  失败：同一步重试 max_retries 次后跳过；连续跳过 max_skips 次 → FAILED。
"""
import math

import numpy as np

IDLE, RUNNING, DONE, FAILED = 'IDLE', 'RUNNING', 'DONE', 'FAILED'


class CoverageRunner:
    def __init__(self, steps, find_rejoin, max_retries=2, max_skips=3, min_turn=0.03):
        self.steps = list(steps)
        self.find_rejoin = find_rejoin          # (a, b) -> 回归点 or None
        self.max_retries, self.max_skips, self.min_turn = max_retries, max_skips, min_turn
        self.idx = 0
        self.queue = []                         # 当前步骤展开后的动作
        self.current = None
        self.retries = 0
        self.skips = 0
        self.status = RUNNING
        self.detouring = False
        self.log = []

    # ------------------------------------------------------------------ public
    @property
    def progress(self):
        return self.idx, len(self.steps)

    def next_action(self, yaw_now=None):
        while self.status == RUNNING:
            if not self.queue:
                if self.idx >= len(self.steps):
                    self.status = DONE
                    return None
                self.queue = self._expand(self.steps[self.idx])
                self.retries = 0
                self.detouring = False
            act = self.queue.pop(0)
            if act[0] == 'turn' and yaw_now is not None and abs(_wrap(act[1] - yaw_now)) < self.min_turn:
                if not self.queue:                  # 跳过的是本步最后一个动作 → 本步完成
                    self._step_done()
                continue
            self.current = act
            return act
        return None

    def on_result(self, ok, pose=None, path=None):
        """ok: 动作是否成功；plan 动作成功时 path 为 (N, 2) 路径点（已拉直）。"""
        act = self.current
        self.current = None
        if act is None:
            return
        if ok:
            if act[0] == 'plan':
                self.queue = self._path_actions(path, act[2]) + self.queue
            elif not self.queue:
                self._step_done()
            return
        self.retries += 1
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
        elif act[0] == 'line':                     # 转移段被挡 → 重新规划同一目标
            goal = self._transit_goal()
            self.queue = [('plan', goal[0], goal[1], 'replan')]
        elif act[0] == 'plan':
            self.queue = [act] + self.queue        # 规划失败：稍后重试
        else:
            self.queue = [act] + self.queue        # 转向失败：重试

    # ------------------------------------------------------------------ internals
    def _expand(self, step):
        if step.kind == 'turn':
            return [('turn', step.heading)]
        if step.kind in ('sweep', 'lateral'):
            return [('turn', step.heading), ('line', step.points[0], step.points[-1], step.kind)]
        return [('plan', step.points[-1], self._heading_after(self.idx), 'transit')]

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
        for a, b in zip(pts[:-1], pts[1:]):
            if np.linalg.norm(b - a) < 0.05:
                continue
            acts += [('turn', math.atan2(b[1] - a[1], b[0] - a[0])), ('line', a, b, 'transit')]
        if final_heading is not None:
            acts.append(('turn', final_heading))
        return acts

    def _step_done(self):
        self.idx += 1
        self.skips = 0
        self.detouring = False

    def _skip(self, why):
        self.log.append(f'skip step {self.idx}: {why}')
        self.skips += 1
        self.queue = []
        self.detouring = False
        if self.skips >= self.max_skips:
            self.status = FAILED
            return
        self.idx += 1
        self.retries = 0


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi
