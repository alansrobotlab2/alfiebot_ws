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
    hubs = plm.HubWatch()
    hubs.hubs['1-4.1'] = plm.HubState(resets=1)
    fake = SimpleNamespace(
        watch=w, usb_nodes={'back': '/dev/bus/usb/001/010'}, ports={'back': '1-4.1.3'},
        inflight={('hub', '1-4.1'): ('/dev/bus/usb/001/004', 95.0)},
        hub_watch=hubs)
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
    # a hub reset that has been in the kernel for 12 s
    assert rep['hubs'] == {'1-4.1': {'resets': 1, 'gave_up': False, 'pending': 12.0}}


# ---- hub first (2026-12-17) -------------------------------------------------
from alfie_bringup.pico_link_monitor import BoardView, LinkPolicy  # noqa: E402

HUB, HEAD, BACK = '1-4.1', '1-4.1.2', '1-4.1.3'


class Bench:
    """LinkPolicy with the monitor's own settings, fed one tick a second.

    Stands in for the node and the kernel: a reset the policy asks for stays
    "in the kernel" until the test finishes it."""

    def __init__(self):
        self.w = LinkWatch(silent_sec_by_board={'back': 25})
        self.h = HubWatch()
        self.policy = LinkPolicy(self.w, self.h)
        self.t = 0
        self.port = {'head': HEAD, 'back': BACK}
        self.present = {'head': True, 'back': True}
        self.state = {HEAD: 'configured', BACK: 'configured'}
        self.publishing = {'head': True, 'back': True}
        self.board_reset = {}      # board -> when its reset entered the kernel
        self.hub_reset = None      # when the hub reset entered the kernel
        self.hub_resets = True
        self.log = []              # (t, action)

    def step(self, n=1):
        for _ in range(n):
            self.t += 1
            for b, on in self.publishing.items():
                if on:
                    self.w.heard(b, self.t)
            boards = {
                b: BoardView(self.present[b], self.port[b],
                             self.t - self.board_reset[b] if b in self.board_reset else None)
                for b in self.port}
            pending = None if self.hub_reset is None else self.t - self.hub_reset
            for a in self.policy.tick(self.t, boards, dict(self.state),
                                      {HUB: pending}, self.hub_resets):
                self.log.append((self.t, a))
                if a[0] == 'reset_board':
                    self.board_reset[a[1]] = self.t
                elif a[0] == 'reset_hub':
                    self.hub_reset = self.t

    def did(self, kind, since=0):
        return [(t, a) for t, a in self.log if a[0] == kind and t >= since]

    def texts(self, kind):
        return [a[1] for _, a in self.did(kind)]

    def finish_board_reset(self, name):
        del self.board_reset[name]
        self.w.reset_finished(name, self.t)

    def hub_reset_runs(self):
        """The hub reset leaves the kernel: every board is a new USB device."""
        self.hub_reset = None
        self.h.reset_finished(HUB, self.t)
        for b in self.port:
            self.present[b] = True
            self.state[self.port[b]] = 'configured'
            self.w.reenumerated(b, self.t)


def test_2026_12_17_back_port_fails_head_is_left_to_the_hub_reset():
    b = Bench()
    b.step(2)
    # 18:24:02 the hub disables the back's port; the head, still enumerated,
    # is silent from the same second.
    b.publishing = {'head': False, 'back': False}
    b.present['back'] = False
    b.state[BACK] = 'not attached'
    b.step(5)                                   # t=7: the head is 5 s silent
    assert b.did('reset_board') == []           # 18:24:07 the old monitor reset it
    assert b.texts('warn') == [
        "head: silent 5.0 s, not resetting it: back's port 1-4.1.3 is not configured"]
    b.state[BACK] = 'default'                   # the kernel is enumerating it
    b.step(5)                                   # t=12
    assert [t for t, _ in b.did('reset_hub')] == [12]   # was 30 s; asked once
    # The reset waits behind the kernel's retries, as it did for 452 s.
    for _ in range(113):
        b.state[BACK] = 'default'
        b.step(3)
        b.state[BACK] = 'not attached'
        b.step(1)
    assert b.t == 464
    assert len(b.did('reset_hub')) == 1         # not asked for again
    assert b.did('reset_board') == [] and b.did('error') == []   # nor given up on
    assert b.h.hubs[HUB].resets == 1 and not b.h.hubs[HUB].gave_up
    waiting = [x for x in b.texts('warn') if 'waiting in the kernel' in x]
    assert [x.split(' for ')[1].split(' s;')[0] for x in waiting] == ['60', '120', '240']
    # 18:32:04 it runs: both boards are back on the bus within a second. The
    # back publishes 16 s later, the head 41 s later (the old monitor reset
    # the head at 20 s, which hung and started all of it again).
    b.hub_reset_runs()
    b.step(16)
    b.publishing['back'] = True
    b.step(25)
    b.publishing['head'] = True
    b.step(60)
    assert b.did('reset_board') == [] and len(b.did('reset_hub')) == 1
    assert b.texts('info') == ['hub 1-4.1: all ports configured after 1 hub reset(s)']
    assert b.did('error') == []


def test_board_silent_after_its_hub_reset_gets_60_s_then_its_own_reset():
    b = Bench()
    b.step(2)
    b.publishing['head'] = False
    b.present['head'] = False
    b.state[HEAD] = 'default'
    b.step(12)
    assert len(b.did('reset_hub')) == 1
    b.hub_reset_runs()
    b.step(59)
    assert b.did('reset_board') == []
    b.step(1)
    assert [(t, a[1]) for t, a in b.did('reset_board')] == [(b.t, 'head')]
    b.finish_board_reset('head')                # done in 0.2 s, as on 12-17 18:37:19
    b.step(29)                                  # the head needs 20 s to publish
    assert len(b.did('reset_board')) == 1
    b.step(1)
    assert len(b.did('reset_board')) == 2       # still nothing after 30 s
    assert len(b.did('reset_hub')) == 1


def test_lone_silent_board_on_a_calm_hub_is_reset_as_before():
    # 2026-12-07: enumerated, silent, nothing else wrong.
    b = Bench()
    b.step(2)
    b.publishing['head'] = False
    b.step(5)
    assert [(t, a[1]) for t, a in b.did('reset_board')] == [(7, 'head')]
    assert b.did('reset_hub') == []


def test_two_boards_silent_together_reset_the_hub_once_then_one_board_at_a_time():
    b = Bench()
    b.step(2)
    b.publishing = {'head': False, 'back': False}   # both still enumerated
    b.step(5)
    assert b.did('reset_board') == []
    assert [(t, a[2]) for t, a in b.did('reset_hub')] == [
        (7, 'hub 1-4.1: head and back went silent together, hub reset 1')]
    assert 'head: silent 5.0 s, not resetting it: back went silent with it' in b.texts('warn')
    b.step(1)
    b.hub_reset_runs()
    b.step(60)                                  # neither came back
    assert len(b.did('reset_hub')) == 1         # the hub has had its turn
    assert [(t, a[1]) for t, a in b.did('reset_board')] == [(b.t, 'head')]
    assert ('back: silent 66.0 s, not resetting it: head is being reset on the same hub'
            in b.texts('warn'))
    b.finish_board_reset('head')
    b.step(1)
    assert [a[1] for _, a in b.did('reset_board')] == ['head', 'back']


def test_board_reset_that_hangs_means_the_hub():
    b = Bench()
    b.step(2)
    b.publishing['head'] = False
    b.step(5)                                   # t=7: the head is reset, and it hangs
    b.step(4)
    assert b.did('reset_hub') == []
    b.step(1)                                   # 5 s in the kernel
    assert [(t, a[2]) for t, a in b.did('reset_hub')] == [
        (12, 'hub 1-4.1: the USB reset of head has hung for 5 s, hub reset 1')]
    b.publishing['back'] = False                # the back drops with it (18:32:25)
    b.step(40)
    assert [a[1] for _, a in b.did('reset_board')] == ['head']   # 18:32:51: the back was reset
    assert b.w.links['head'].resets == 1        # the hung reset is counted once


def test_unplugged_sibling_does_not_hold_a_board_reset():
    b = Bench()
    b.step(2)
    b.publishing['back'] = False
    b.present['back'] = False
    b.state[BACK] = 'not attached'              # cable pulled
    b.step(60)
    assert b.did('reset_hub') == []
    b.publishing['head'] = False
    b.step(5)
    assert [a[1] for _, a in b.did('reset_board')] == ['head']


def test_no_hub_resets_allowed_boards_are_not_held_for_one():
    b = Bench()
    b.hub_resets = False
    b.step(2)
    b.publishing = {'head': False, 'back': False}
    b.step(5)
    assert [a[1] for _, a in b.did('reset_board')] == ['head']
    assert b.did('reset_hub') == []


def test_busy_board_reset_is_not_counted_and_backoff_starts_when_it_ends():
    w = LinkWatch(silent_sec=5, retry_sec=30, max_resets=3)
    w.heard('head', 0)
    assert w.check('head', 5, True)[0] == 'reset'
    for t in range(6, 200):                     # 128 s in the kernel on 12-17
        assert w.check('head', t, True, busy=True)[0] is None
    assert w.links['head'].resets == 1
    w.reset_finished('head', 200)
    assert w.check('head', 229, True)[0] is None
    assert w.check('head', 230, True)[0] == 'reset'


def test_held_reset_is_not_counted_and_said_once_per_reason():
    w = LinkWatch(silent_sec=5)
    w.heard('head', 0)
    assert w.check('head', 5, True, hold='hub 1-4.1 is being reset') == (
        'held', 'silent 5.0 s, not resetting it: hub 1-4.1 is being reset')
    assert w.check('head', 6, True, hold='hub 1-4.1 is being reset')[0] is None
    assert w.check('head', 7, True, hold="back's port 1-4.1.3 is not configured")[0] == 'held'
    assert w.links['head'].resets == 0
    assert w.check('head', 8, True)[0] == 'reset'       # the hub is calm again


def test_pending_hub_reset_is_not_counted_or_given_up_on():
    # 2026-12-17 18:31:32: "3 hub resets did not bring back ...; giving up"
    # with one reset asked for and still waiting.
    h = HubWatch(stuck_sec=10, retry_sec=60, max_resets=3)
    t = _run(h, BACK, ['configured'] + ['default'] * 11)
    assert h.check(HUB, [BACK], t)[0] == 'reset'
    for _ in range(452):
        t = _run(h, BACK, ['default'], t)
        assert h.check(HUB, [BACK], t, pending=True) == (None, '')
    assert h.hubs[HUB].resets == 1 and not h.hubs[HUB].gave_up
    h.reset_finished(HUB, t)                    # it ran and did not help
    t = _run(h, BACK, ['default'] * 59, t)
    assert h.check(HUB, [BACK], t)[0] is None   # 60 s from when it ended
    t = _run(h, BACK, ['default'] * 2, t)
    assert h.check(HUB, [BACK], t)[0] == 'reset'


def test_port_trouble_starts_at_once_and_ends_for_an_empty_port():
    h = HubWatch(stuck_sec=10)
    t = _run(h, BACK, ['configured', 'not attached'])
    assert h.trouble(BACK, t - 1) and not h.stuck(BACK, t - 1)
    t = _run(h, BACK, ['not attached'] * 10, t)
    assert not h.trouble(BACK, t - 1)           # nothing came back: unplugged
    t = _run(h, BACK, ['default'], t)
    assert h.trouble(BACK, t - 1) and h.stuck(BACK, t - 1)
    t = _run(h, BACK, ['configured'], t)
    assert not h.trouble(BACK, t - 1)


# ---- the node's tick around the policy (fake USB, fake clock, no ROS) --------
def _fake_monitor(monkeypatch, reset_fn):
    """A PicoLinkMonitor without rclpy: its real _tick, _start_reset and
    links_report on a stand-in object, with sysfs and the clock faked."""
    import json
    import types
    from types import SimpleNamespace
    from alfie_bringup import pico_link_monitor as plm

    world = SimpleNamespace(
        t=0.0, logs=[], reports=[], params={'enabled': True, 'hub_reset_enabled': True},
        tty={'/dev/h': ('/dev/bus/usb/001/006', HEAD), '/dev/b': ('/dev/bus/usb/001/012', BACK)},
        state={HEAD: 'configured', BACK: 'configured'})
    monkeypatch.setattr(plm, 'PICOS', {'head': ('/dev/h', 'low/headstate', None),
                                       'back': ('/dev/b', 'low/backstate', None)})
    monkeypatch.setattr(plm, 'time', SimpleNamespace(monotonic=lambda: world.t,
                                                     time=lambda: 0.0))
    monkeypatch.setattr(plm, 'usb_node_for_tty', lambda tty: (world.tty.get(tty) or (None,))[0])
    monkeypatch.setattr(plm, 'usb_port_for_tty',
                        lambda tty: world.tty[tty][1] if tty in world.tty else None)
    monkeypatch.setattr(plm, 'port_state', lambda port: world.state.get(port))
    monkeypatch.setattr(plm, 'usb_node_for_device', lambda dev: '/dev/bus/usb/001/004')
    log = SimpleNamespace(**{lvl: (lambda m, lvl=lvl: world.logs.append((lvl, m)))
                             for lvl in ('info', 'warn', 'error')})
    node = SimpleNamespace(
        watch=LinkWatch(silent_sec_by_board={'back': 25}), hub_watch=HubWatch(),
        ports={'head': HEAD, 'back': BACK}, resets=plm.ResetRunner(reset_fn),
        inflight={}, finished=plm.queue.SimpleQueue(), usb_nodes={}, returning={},
        get_logger=lambda: log,
        get_parameter=lambda n: SimpleNamespace(value=world.params[n]),
        links_pub=SimpleNamespace(
            publish=lambda msg: world.reports.append(json.loads(msg.data))))
    node.policy = plm.LinkPolicy(node.watch, node.hub_watch)
    for method in ('_tick', '_in_kernel', '_start_reset', 'links_report'):
        setattr(node, method, types.MethodType(getattr(plm.PicoLinkMonitor, method), node))

    def tick(publishing=('head', 'back')):
        world.t += 1.0
        for b in publishing:
            node.watch.heard(b, world.t)
        node._tick()
    return node, world, tick


def _wait_finished(node):
    import time
    end = time.monotonic() + 2.0
    while node.finished.empty() and time.monotonic() < end:
        time.sleep(0.01)
    assert not node.finished.empty()


def test_node_board_reset_runs_and_its_end_starts_the_backoff(monkeypatch):
    calls = []
    node, world, tick = _fake_monitor(monkeypatch, calls.append)
    tick()
    for _ in range(5):
        tick(publishing=('back',))
    assert calls == ['/dev/bus/usb/001/006']
    assert ('warn', 'head: silent 5.0 s, reset 1: reset /dev/bus/usb/001/006 (/dev/h)') \
        in world.logs
    assert world.reports[-1]['boards']['head']['resetting'] is True
    _wait_finished(node)
    tick(publishing=('back',))                  # the tick after it left the kernel
    assert node.inflight == {}
    assert world.reports[-1]['boards']['head']['resetting'] is False
    assert node.watch.links['head'].next_reset == world.t + 30
    assert ('info', 'head: silent 5.0 s, reset 1: reset /dev/bus/usb/001/006 (/dev/h): done') \
        in world.logs


def test_node_hub_reset_waits_in_the_kernel_once(monkeypatch):
    import threading
    release = threading.Event()
    calls = []

    def reset(usb_node):
        calls.append(usb_node)
        release.wait(5)

    node, world, tick = _fake_monitor(monkeypatch, reset)
    tick()
    del world.tty['/dev/b']                     # the back's port fails
    world.state[BACK] = 'default'
    for _ in range(300):
        tick(publishing=())                     # the head is silent too
    assert calls == ['/dev/bus/usb/001/004']    # one hub reset, no board reset
    hub = world.reports[-1]['hubs'][HUB]
    assert hub['resets'] == 1 and hub['gave_up'] is False and hub['pending'] == 290.0   # asked at t=11
    assert not [m for lvl, m in world.logs if lvl == 'error']
    release.set()
    _wait_finished(node)
    world.tty['/dev/h'] = ('/dev/bus/usb/001/057', HEAD)    # both re-enumerate
    world.tty['/dev/b'] = ('/dev/bus/usb/001/058', BACK)
    world.state[BACK] = 'configured'
    for _ in range(60):                         # seen as new devices in the first
        tick(publishing=('back',))
    assert calls == ['/dev/bus/usb/001/004']    # the head has its 60 s
    assert world.reports[-1]['hubs'][HUB] == {'resets': 0, 'gave_up': False, 'pending': None}
    tick(publishing=('back',))
    assert calls[-1] == '/dev/bus/usb/001/057'  # then its own reset


def test_node_log_only_resets_nothing(monkeypatch):
    calls = []
    node, world, tick = _fake_monitor(monkeypatch, calls.append)
    world.params['enabled'] = False
    tick()
    for _ in range(5):
        tick(publishing=('back',))
    assert calls == []
    assert ('warn', 'head: silent 5.0 s, reset 1 (disabled, not resetting)') in world.logs
