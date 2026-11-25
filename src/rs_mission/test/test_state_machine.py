from rs_mission.state_machine import MissionSM, Mission, Waypoint, S, NavigatorPort


class FakeNav(NavigatorPort):
    def __init__(self):
        self.cb = None

    def go(self, wp, cb):
        self.cb = cb

    def cancel(self):
        self.cb = None


def test_full_run_and_loss():
    nav = FakeNav()
    sm = MissionSM(nav)
    sm.on_localization(True)
    assert sm.start(Mission('m', [Waypoint(1, 0), Waypoint(2, 0)]))[0]
    nav.cb(True, 'ok')
    assert sm.index == 1
    sm.on_localization(False)
    assert sm.state == S.RECOVERING
    sm.on_localization(True)
    assert sm.state == S.RUNNING
    nav.cb(True, 'ok')
    assert sm.state == S.SUCCEEDED


def test_retry_then_fail():
    nav = FakeNav()
    sm = MissionSM(nav)
    sm.on_localization(True)
    sm.start(Mission('m', [Waypoint(1, 0)], max_retries=1))
    nav.cb(False, 'x')
    nav.cb(False, 'x')
    assert sm.state == S.FAILED
