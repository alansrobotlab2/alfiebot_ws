"""Navigation.go against a pretend Nav2: how a drive ends."""
import threading
import time

from action_msgs.msg import GoalStatus
import pytest

from alfie_agent import navigation
from alfie_nav import progress


class Done:
    def __init__(self, value):
        self.value = value

    def done(self):
        return True

    def result(self):
        return self.value


class Result:
    """The goal's end: there once ``status`` is set."""

    def __init__(self):
        self.status = None
        self.result_ = type('R', (), {'error_msg': ''})()

    def done(self):
        return self.status is not None

    def result(self):
        return type('Res', (), {'status': self.status, 'result': self.result_})()


class Nav2:
    """Says ``left`` metres remain, one a tick, then ends with ``status``
    (None: goes on saying the last one)."""

    def __init__(self, left, status=None, tick=0.02):
        self.left, self.end, self.tick = left, status, tick
        self.accepted, self.cancelled, self.res = True, False, Result()

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        def run():
            for d in self.left:
                msg = type('M', (), {'feedback': type('F', (), {'distance_remaining': d})()})()
                feedback_callback(msg)
                time.sleep(self.tick)
            self.res.status = self.end
        threading.Thread(target=run, daemon=True).start()
        return Done(self)

    def get_result_async(self):
        return self.res

    def cancel_goal_async(self):
        self.cancelled = True
        return Done(None)


@pytest.fixture
def drive(monkeypatch):
    class Log:
        def info(self, text):
            pass
        warn = info

    def go(nav2, stall_s=0.5, cancelled=lambda: False, near=None):
        monkeypatch.setattr(navigation, 'Progress',
                            lambda now: progress.Progress(now, stall_s=stall_s))
        nav = navigation.Navigation.__new__(navigation.Navigation)
        nav.client, nav.map_frame = nav2, 'map'
        nav.node = type('N', (), {'get_logger': lambda self: Log()})()
        return nav.go(1.0, 2.0, 0.0, cancelled, near=near)
    return go


def test_a_drive_that_keeps_getting_closer_may_take_longer_than_a_stall(drive):
    nav2 = Nav2([40 - 0.3 * i for i in range(75)], GoalStatus.STATUS_SUCCEEDED)
    t0 = time.monotonic()
    assert drive(nav2) == 'arrived' and not nav2.cancelled
    assert time.monotonic() - t0 > 1.0


def test_one_that_does_not_is_given_up_on(drive):
    nav2 = Nav2([3.0, 2.5, 2.0])
    assert 'closer' in drive(nav2) and nav2.cancelled


def test_the_other_ends(drive):
    assert drive(Nav2([1.0], GoalStatus.STATUS_CANCELED)) == navigation.STOPPED
    assert 'blocked' in drive(Nav2([1.0], GoalStatus.STATUS_ABORTED))
    nav2 = Nav2([1.0])
    assert drive(nav2, cancelled=lambda: True) == 'cancelled' and nav2.cancelled


def test_walking_up_to_someone_he_stops_at_what_is_close_ahead(drive, monkeypatch):
    from alfie_agent.blocked import Blocked
    b = Blocked()
    b.update('obstacle 0.30 m ahead', time.monotonic())
    monkeypatch.setattr(navigation.Navigation, '_blocked', b, raising=False)
    monkeypatch.setattr(navigation.Navigation, 'pose', lambda self: (0.0, 0.0, 0.0))
    nav2 = Nav2([1.0])
    assert drive(nav2, near=(1.5, 0.0)) == 'arrived' and nav2.cancelled
    # Still far from them, or going to a place: whatever it is, not theirs.
    assert 'closer' in drive(Nav2([1.0]), near=(3.0, 0.0))
    assert 'closer' in drive(Nav2([1.0]))
