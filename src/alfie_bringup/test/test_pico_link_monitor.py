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


# ---- hub level --------------------------------------------------------------
from alfie_bringup.pico_link_monitor import HubWatch, split_port  # noqa: E402


def _run(h, port, states, t0=0):
    """Feed one state per second; return the time after the last sample."""
    t = t0
    for st in states:
        h.sample(port, st, t)
        t += 1
    return t


def test_split_port():
    assert split_port('1-4.1.3') == ('1-4.1', 3)
    assert split_port('1-4') is None


def test_hub_stuck_port_resets_hub():
    h = HubWatch(stuck_sec=30, retry_sec=60, max_resets=2)
    t = _run(h, '1-4.1.3', ['configured'] + ['default'] * 31)
    assert h.check('1-4.1', ['1-4.1.2', '1-4.1.3'], t)[0] == 'reset'


def test_hub_not_yet_stuck():
    h = HubWatch(stuck_sec=30)
    t = _run(h, '1-4.1.3', ['configured'] + ['default'] * 20)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] is None


def test_unplugged_board_leaves_hub_alone():
    h = HubWatch(stuck_sec=30)
    t = _run(h, '1-4.2.4', ['configured'] + ['not attached'] * 60)
    assert h.check('1-4.2', ['1-4.2.4'], t)[0] is None


def test_kernel_retry_cycle_still_counts_as_stuck():
    h = HubWatch(stuck_sec=30)
    t = _run(h, '1-4.1.2', ['configured'] + ['default', 'default', 'not attached'] * 12)
    assert h.check('1-4.1', ['1-4.1.2'], t)[0] == 'reset'


def test_stuck_at_startup_counts_from_first_sample():
    h = HubWatch(stuck_sec=30)
    t = _run(h, '1-4.1.3', ['default'] * 31)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] == 'reset'


def test_hub_backoff_give_up_and_recover():
    h = HubWatch(stuck_sec=30, retry_sec=60, max_retry_sec=600, max_resets=2)
    t = _run(h, '1-4.1.3', ['default'] * 31)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] == 'reset'
    t = _run(h, '1-4.1.3', ['default'] * 59, t)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] is None          # waiting 60 s
    t = _run(h, '1-4.1.3', ['default'] * 2, t)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] == 'reset'
    t = _run(h, '1-4.1.3', ['default'] * 121, t)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] == 'gave_up'
    t = _run(h, '1-4.1.3', ['configured'], t)
    action, detail = h.check('1-4.1', ['1-4.1.3'], t)
    assert action == 'recovered' and '2 hub reset(s)' in detail
    t = _run(h, '1-4.1.3', ['default'] * 31, t)
    assert h.check('1-4.1', ['1-4.1.3'], t)[0] == 'reset'       # fresh start


def test_back_gets_longer_silence_for_calibration():
    w = LinkWatch(silent_sec=5, silent_sec_by_board={'back': 25})
    w.heard('back', 0)
    w.heard('head', 0)
    assert w.check('back', 20, True)[0] is None        # homing: up to 20 s
    assert w.check('head', 20, True)[0] == 'reset'
    assert w.check('back', 25, True)[0] == 'reset'


def test_reenumerated_board_gets_time_to_publish():
    # 2026-12-09 08:41: silent for minutes, hub reset, board back on the bus,
    # and a device reset one second later.
    w = LinkWatch(silent_sec=5, retry_sec=10, reenum_grace_sec=20)
    w.heard('head', 0)
    assert w.check('head', 5, False)[0] == 'silent'     # off the bus
    w.reenumerated('head', 280)
    assert w.check('head', 281, True)[0] is None
    assert w.check('head', 299, True)[0] is None
    assert w.check('head', 300, True)[0] == 'reset'     # still nothing: reset
    note = w.heard('head', 310)
    assert note == 'head: publishing again after 310.0 s silent, 1 USB reset(s)'


def test_reenumeration_grace_is_at_least_the_silent_time():
    w = LinkWatch(silent_sec=5, silent_sec_by_board={'back': 25},
                  reenum_grace_sec=20)
    w.heard('back', 0)
    w.reenumerated('back', 100)
    assert w.check('back', 124, True)[0] is None
    assert w.check('back', 125, True)[0] == 'reset'


def test_reenumeration_of_unheard_board_is_ignored(w):
    w.reenumerated('drive', 10)
    assert w.check('drive', 1000, True) == (None, '')


def test_back_summary():
    from alfie_bringup.pico_link_monitor import back_summary
    assert back_summary(True, True, True) == 'calibration kept; IMU streaming'
    assert back_summary(True, False, False).startswith('calibration LOST')
    assert back_summary(True, False, False).endswith('IMU all-zero')
    assert back_summary(None, False, True) == 'not calibrated; IMU streaming'


def test_reset_runner_does_not_block_and_skips_busy_target():
    import threading
    from alfie_bringup.pico_link_monitor import ResetRunner
    release = threading.Event()
    calls, results = [], []

    def fake_reset(node):
        calls.append(node)
        if node == 'stuck':
            release.wait(5)
        elif node == 'bad':
            raise OSError('gone')

    r = ResetRunner(fake_reset)
    done = threading.Event()
    assert r.start('stuck', lambda e, s: (results.append(('stuck', e)), done.set()))
    assert r.busy_since('stuck') is not None
    assert not r.start('stuck', lambda e, s: None)       # never twice at once
    ok = threading.Event()
    assert r.start('hub', lambda e, s: (results.append(('hub', e)), ok.set()))
    assert ok.wait(2)                                    # hub reset not held up
    bad = threading.Event()
    assert r.start('bad', lambda e, s: (results.append(('bad', e)), bad.set()))
    assert bad.wait(2)
    release.set()
    assert done.wait(2)
    assert r.busy_since('stuck') is None
    assert ('hub', None) in results and ('bad', 'gone') in results
    assert calls.count('stuck') == 1


def test_links_report(tmp_path):
    """What pico_links says, from the monitor's own state (no ROS, no USB)."""
    from types import SimpleNamespace
    from alfie_bringup import pico_link_monitor as plm

    tty = tmp_path / 'ttyAlfieB'
    tty.write_text('')
    w = LinkWatch(silent_sec=5)
    w.heard('back', 100.0)
    w.check('back', 106.0, True)          # silent, first reset
    fake = SimpleNamespace(
        watch=w, usb_nodes={'back': '/dev/bus/usb/001/010'}, ports={'back': '1-4.1.3'},
        resets=plm.ResetRunner(lambda _n: None),
        hub_watch=plm.HubWatch())
    saved = dict(plm.PICOS)
    plm.PICOS.clear()
    plm.PICOS.update({'back': (str(tty), 'low/backstate', None),
                      'head': (str(tmp_path / 'gone'), 'low/headstate', None)})
    try:
        rep = plm.PicoLinkMonitor.links_report(fake, 107.0)
    finally:
        plm.PICOS.clear()
        plm.PICOS.update(saved)
    assert rep['boards']['back'] == {'age': 7.0, 'present': True, 'port': '1-4.1.3',
                                     'silent': True, 'resets': 1, 'gave_up': False,
                                     'resetting': False}
    assert rep['boards']['head']['age'] is None
    assert rep['boards']['head']['present'] is False
