"""任务状态机（无 ROS 依赖）。导航执行器通过 NavigatorPort 抽象注入，可替换为 Nav2 / 其他规划器 / 仿真桩。"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, List, Optional


class S(str, Enum):
    IDLE = 'IDLE'
    RUNNING = 'RUNNING'
    PAUSED = 'PAUSED'
    RECOVERING = 'RECOVERING'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    CANCELED = 'CANCELED'


@dataclass
class Waypoint:
    x: float
    y: float
    yaw: float = 0.0
    action: str = ''          # 到点动作：'' / 'wait:5' / 'custom:xxx'
    speed: float = 0.0        # 0 = 默认


@dataclass
class Mission:
    mission_id: str
    waypoints: List[Waypoint]
    loops: int = 1
    max_retries: int = 2

    @staticmethod
    def from_dict(d):
        return Mission(d.get('mission_id', 'adhoc'), [Waypoint(**w) for w in d['waypoints']],
                       int(d.get('loops', 1)), int(d.get('max_retries', 2)))


class NavigatorPort(ABC):
    @abstractmethod
    def go(self, wp: Waypoint, done_cb: Callable[[bool, str], None]) -> None: ...

    @abstractmethod
    def cancel(self) -> None: ...


@dataclass
class MissionSM:
    nav: NavigatorPort
    on_change: Callable[['MissionSM'], None] = lambda sm: None
    state: S = S.IDLE
    mission: Optional[Mission] = None
    index: int = 0
    loop: int = 0
    retries: int = 0
    message: str = ''
    localization_ok: bool = False
    _pending: bool = field(default=False, repr=False)

    def _set(self, s, msg=''):
        self.state, self.message = s, msg
        self.on_change(self)

    # ---- commands ----
    def start(self, mission: Mission):
        if self.state in (S.RUNNING, S.PAUSED, S.RECOVERING):
            return False, f'busy: {self.state}'
        if not mission.waypoints:
            return False, 'empty mission'
        self.mission, self.index, self.loop, self.retries = mission, 0, 0, 0
        self._set(S.RUNNING, 'started')
        self._dispatch()
        return True, 'ok'

    def pause(self):
        if self.state != S.RUNNING:
            return False, 'not running'
        self.nav.cancel()
        self._pending = False
        self._set(S.PAUSED, 'paused')
        return True, 'ok'

    def resume(self):
        if self.state != S.PAUSED:
            return False, 'not paused'
        self._set(S.RUNNING, 'resumed')
        self._dispatch()
        return True, 'ok'

    def cancel(self):
        if self.state not in (S.RUNNING, S.PAUSED, S.RECOVERING):
            return False, 'nothing to cancel'
        self.nav.cancel()
        self._pending = False
        self._set(S.CANCELED, 'canceled')
        return True, 'ok'

    # ---- events ----
    def on_localization(self, ok: bool):
        self.localization_ok = ok
        if not ok and self.state == S.RUNNING:
            self.nav.cancel()
            self._pending = False
            self._set(S.RECOVERING, 'localization lost, waiting relocalization')
        elif ok and self.state == S.RECOVERING:
            self._set(S.RUNNING, 'localization recovered')
            self._dispatch()

    def _dispatch(self):
        if self.state != S.RUNNING or self._pending:
            return
        if not self.localization_ok:
            self._set(S.RECOVERING, 'waiting localization')
            return
        wp = self.mission.waypoints[self.index]
        self._pending = True
        self.on_change(self)
        self.nav.go(wp, self._on_done)

    def _on_done(self, ok: bool, msg: str):
        if not self._pending:
            return  # 已取消/暂停后的迟到回调
        self._pending = False
        if self.state != S.RUNNING:
            return
        if not ok:
            self.retries += 1
            if self.retries > self.mission.max_retries:
                self._set(S.FAILED, f'waypoint {self.index} failed: {msg}')
                return
            self.message = f'retry {self.retries}: {msg}'
            self._dispatch()
            return
        self.retries = 0
        self.index += 1
        if self.index >= len(self.mission.waypoints):
            self.loop += 1
            if self.mission.loops > 0 and self.loop >= self.mission.loops:
                self._set(S.SUCCEEDED, 'mission complete')
                return
            self.index = 0
        self._dispatch()
