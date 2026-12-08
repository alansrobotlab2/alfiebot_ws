"""Reset policy of pico_link_monitor (no ROS, no USB)."""
import pytest

from alfie_bringup.pico_link_monitor import LinkWatch


@pytest.fixture
def w():
    return LinkWatch(silent_sec=5, retry_sec=10, max_retry_sec=40, max_resets=3)


def test_never_heard_is_left_alone(w):
    assert w.check('back', 1000, True) == (None, '')


def test_quiet_under_threshold(w):
    w.heard('back', 0)
    assert w.check('back', 4.9, True)[0] is None


def test_reset_then_backoff(w):
    w.heard('back', 0)
    assert w.check('back', 5, True)[0] == 'reset'
    assert w.check('back', 14, True)[0] is None        # waits retry_sec
    assert w.check('back', 15, True)[0] == 'reset'
    assert w.check('back', 34, True)[0] is None        # then 2x
    assert w.check('back', 35, True)[0] == 'reset'
    assert w.check('back', 75, True)[0] == 'gave_up'  # max_resets reached
    assert w.check('back', 500, True)[0] is None       # and stays quiet


def test_backoff_capped():
    w = LinkWatch(silent_sec=5, retry_sec=10, max_retry_sec=15, max_resets=9)
    w.heard('head', 0)
    w.check('head', 5, True)
    w.check('head', 15, True)
    assert w.check('head', 29, True)[0] is None
    assert w.check('head', 30, True)[0] == 'reset'


def test_missing_device_not_reset(w):
    w.heard('left_arm', 0)
    assert w.check('left_arm', 6, False)[0] == 'silent'
    assert w.check('left_arm', 7, False)[0] is None    # logged once
    assert w.check('left_arm', 8, True)[0] == 'reset'  # back on the bus


def test_message_clears_everything(w):
    w.heard('drive', 0)
    for t in (5, 15, 35, 75):
        w.check('drive', t, True)
    note = w.heard('drive', 80)
    assert 'drive: publishing again after 80.0 s silent, 3 USB reset(s)' == note
    assert w.check('drive', 84, True)[0] is None
    assert w.check('drive', 85, True)[0] == 'reset'


def test_boards_independent(w):
    w.heard('back', 0)
    w.heard('right_arm', 0)
    w.heard('right_arm', 4)
    assert w.check('back', 6, True)[0] == 'reset'
    assert w.check('right_arm', 6, True)[0] is None
