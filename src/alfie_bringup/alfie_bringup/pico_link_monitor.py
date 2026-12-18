#!/usr/bin/env python3
"""
pico_link_monitor: bring a silent Pico back by resetting its USB device.

On 2026-12-07 at 19:46:23 the back Pico stopped reaching its micro-ROS agent
for 13 hours. The board was still enumerated and still running: its LED showed
dim blue (WAITING_AGENT), so both cores were alive and pinging. The agent read
0 bytes. The kernel logged `tegra-xusb: WARN Event TRB for slot 10 ep 4 with no
TDs queued?` in the same second. Restarting the agent (reopening the tty) did
not help. A USB reset of that one device (USBDEVFS_RESET) did, at once, without
rebooting the board or losing its calibration. A watchdog in the firmware
would never have fired, because the firmware never stopped.

This node watches the state topic of each of the five Picos. When one has
published before, has then been silent for `silent_sec`, and its
/dev/ttyAlfie<X> device is still present, it resets that USB device. A board
whose device is gone (unplugged, or in BOOTSEL for flashing) is left alone, and
so is a board that has not published since this node started, so a slow boot
does not get reset. Resets back off from `retry_sec` up to `max_retry_sec`
and stop after `max_resets` in a row, so a board that a reset does not fix is
not reset forever. Any message from the board clears all of that.

Second failure, hub level. On 2026-12-08 tilting the robot by hand rebooted
the back and head boards, and afterwards neither would enumerate, even after
their power was cycled: their hub ports sat at `default` (attached, never
addressed) with "device descriptor read/64, error -110" and "not accepting
address". The ReSpeaker and stereo camera on the same hub (1-4.1) kept
working. They are high-speed devices; the Picos are full-speed, and a USB 2.0
hub carries full-speed traffic through its Transaction Translator, so a wedged
TT strands exactly the Picos. A USB reset of the hub brought both boards back
at once. So this node also learns each board's hub port while the board is
present, and when such a port stays attached but not configured for
`hub_stuck_sec`, it resets that hub (retries from `hub_retry_sec`, doubling
up to `hub_max_retry_sec`, at most `hub_max_resets` in a row). A port that
reads `not attached` (unplugged, unpowered) is left alone, and so is a board
in BOOTSEL, which enumerates normally. Resetting hub 1-4.1 also drops the
ReSpeaker and the stereo camera for about a second.

Third lesson, 2026-12-09 08:41: a hub reset brought the back and head boards
back, and one second later this node reset both boards' USB devices, because
by its clock they had been silent for minutes. They had not had time to
publish (after a re-enumeration a board needs 7 to 12 s to reconnect to its
agent). Both resets failed in the kernel after 66 and 132 s, and the boards
were gone for another four and a half minutes, until the next hub reset. The
same reset followed every hub reset on 2026-12-08 and -09; that one time it
did harm. So a board whose USB device has just appeared anew (it rebooted or
re-attached, or its hub was reset) gets `reenum_grace_sec` before it can
count as silent again. The node logs each re-enumeration and, for the back,
whether the board kept its calibration and whether its IMU is streaming,
which tells a firmware reboot (calibration lost) from a USB re-attach (kept).

Fourth lesson, 2026-12-17 18:24: the hub disabled the back's port ("disabled
by hub (EMI?)") and the head, on the same hub, went silent in the same
second. This node reset the head's USB device 6 s later. That could not work
through a stuck hub: the reset hung for 128 s, failed, and left the head as a
second port the kernel kept trying to enumerate. The kernel then took the two
ports in turn, about 68 s each, and the hub reset this node had asked for
waited behind that for 452 s (a hub reset needs the hub's lock, which the
kernel holds while it retries a port). Meanwhile the node counted two hub
resets it had only skipped and "gave up" with its one real reset still
waiting. When that reset ran, all four devices were back within a second. The
head then needed more than the 20 s it was given to publish again, the node
reset it, that reset hung too, and the whole thing ran a second time (241 s).
So:

- Hub first. A board is reset only while its hub is calm: every watched port
  on it configured (or long empty) and no other reset in flight there.
  Otherwise the board is left to the hub reset.
- Two boards of one hub that go silent together, or a board reset that hangs,
  are a hub fault: the hub is reset, once for that silence, and only then the
  boards one at a time.
- A stuck port asks for the hub reset after 10 s, not 30. A healthy
  enumeration takes under a second and the kernel's first failure shows at
  15.6 s, so the reset is queued for the first gap in the kernel's retries.
- A reset still waiting in the kernel is not asked for again, not counted and
  not given up on. The wait before the next one starts when it finishes.
- A re-enumerated board gets 60 s, and the first retry after a board reset
  comes after 30 s (the head takes 20 s to publish after either).

Each second it publishes what it sees on `low/pico_links` (std_msgs/String,
latched), JSON {"stamp", "boards": {name: {"age", "present", "port",
"silent", "resets", "gave_up", "resetting"}}, "hubs": {hub: {"resets",
"gave_up", "pending"}}}; `age` is seconds since the board's last state
message (null: not heard since this node started), `pending` the seconds a
hub reset has been waiting in the kernel (null: none). health_monitor and the
Foxglove Status panel show it.

The device reset needs write access to /dev/bus/usb/BBB/DDD, which
99-alfie-pico.rules grants for the Pico vendor id (2e8a), so no sudo; the hub
reset needs the rule's 214b:7250 hub entry.
"""
import fcntl
import json
import os
import queue
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from std_msgs.msg import String

from alfie_msgs.msg import ArmState, BackState, HeadState, MecanumState
from alfie_bringup.spin import spin

USBDEVFS_RESET = 21780  # _IO('U', 20)

# name -> (udev symlink, state topic, message type). Same boards as the
# micro-ROS agents in launch/bringup_hw.launch.py.
PICOS = {
    'drive': ('/dev/ttyAlfieD', 'low/mecanumstate', MecanumState),
    'back': ('/dev/ttyAlfieB', 'low/backstate', BackState),
    'head': ('/dev/ttyAlfieH', 'low/headstate', HeadState),
    'left_arm': ('/dev/ttyAlfieL', 'low/left_arm/armstate', ArmState),
    'right_arm': ('/dev/ttyAlfieR', 'low/right_arm/armstate', ArmState),
}


def usb_node_for_tty(tty_path: str) -> Optional[str]:
    """/dev/ttyAlfieB -> /dev/bus/usb/001/010, or None if the tty is gone."""
    if not os.path.exists(tty_path):
        return None
    tty = os.path.basename(os.path.realpath(tty_path))
    # /sys/class/tty/ttyACM3/device is the CDC interface (1-4.1.3:1.0); its
    # parent is the USB device, which carries busnum/devnum.
    iface = os.path.realpath(f'/sys/class/tty/{tty}/device')
    dev = os.path.dirname(iface)
    try:
        with open(os.path.join(dev, 'busnum')) as f:
            bus = int(f.read())
        with open(os.path.join(dev, 'devnum')) as f:
            num = int(f.read())
    except (OSError, ValueError):
        return None
    return f'/dev/bus/usb/{bus:03d}/{num:03d}'


def usb_port_for_tty(tty_path: str) -> Optional[str]:
    """/dev/ttyAlfieB -> '1-4.1.3' (its hub port path), or None if gone."""
    if not os.path.exists(tty_path):
        return None
    tty = os.path.basename(os.path.realpath(tty_path))
    dev = os.path.dirname(os.path.realpath(f'/sys/class/tty/{tty}/device'))
    name = os.path.basename(dev)
    return name if '-' in name and ':' not in name else None


def split_port(port: str):
    """'1-4.1.3' -> ('1-4.1', 3); None for a root-hub port such as '1-4'."""
    if '.' not in port:
        return None
    hub, _, n = port.rpartition('.')
    return hub, int(n)


def port_state(port: str) -> Optional[str]:
    """Kernel state of a hub port: configured, suspended, default, not attached..."""
    hp = split_port(port)
    if hp is None:
        return None
    hub, n = hp
    try:
        with open(f'/sys/bus/usb/devices/{hub}/{hub}:1.0/{hub}-port{n}/state') as f:
            return f.read().strip()
    except OSError:
        return None


def usb_node_for_device(dev: str) -> Optional[str]:
    """'1-4.1' -> /dev/bus/usb/001/004."""
    d = f'/sys/bus/usb/devices/{dev}'
    try:
        with open(f'{d}/busnum') as f:
            bus = int(f.read())
        with open(f'{d}/devnum') as f:
            num = int(f.read())
    except (OSError, ValueError):
        return None
    return f'/dev/bus/usb/{bus:03d}/{num:03d}'


def usb_reset(node_path: str) -> None:
    fd = os.open(node_path, os.O_WRONLY)
    try:
        fcntl.ioctl(fd, USBDEVFS_RESET, 0)
    finally:
        os.close(fd)


class ResetRunner:
    """Runs each USB reset in its own thread.

    A reset can block in the kernel for a long time: on 2026-12-08 a device
    reset of the back queued behind the kernel's failing enumeration of the
    head on the same hub, and the monitor sat in uninterruptible sleep, unable
    to do the hub reset that would have fixed the head. With resets off the
    timer thread, the monitor keeps watching and a hub reset can go ahead
    while a device reset hangs. A target is never reset twice at once.
    """

    def __init__(self, reset_fn=None):
        self._reset = reset_fn or usb_reset
        self._lock = threading.Lock()
        self._busy: Dict[str, float] = {}   # node path -> start (monotonic)

    def busy_since(self, node_path: str) -> Optional[float]:
        with self._lock:
            return self._busy.get(node_path)

    def start(self, node_path: str, done: Callable[[Optional[str], float], None]) -> bool:
        """Reset node_path in the background; done(error or None, seconds).

        Returns False, starting nothing, if that node is already being reset."""
        with self._lock:
            if node_path in self._busy:
                return False
            self._busy[node_path] = time.monotonic()

        def run():
            t0 = time.monotonic()
            err = None
            try:
                self._reset(node_path)
            except OSError as e:
                err = str(e)
            finally:
                with self._lock:
                    self._busy.pop(node_path, None)
            done(err, time.monotonic() - t0)

        threading.Thread(target=run, name=f'usb_reset {node_path}', daemon=True).start()
        return True


@dataclass
class LinkState:
    last_msg: Optional[float] = None   # None: not heard since start
    enumerated: float = float('-inf')  # when its USB device last appeared anew
    silent_since: Optional[float] = None
    resets: int = 0                    # in a row, without a message between
    next_reset: float = 0.0
    gave_up: bool = False
    held: str = ''                     # why a due reset is being held back
    hub_tried: bool = False            # its hub was reset during this silence


class LinkWatch:
    """The reset policy, without ROS or USB, so it can be tested."""

    def __init__(self, silent_sec=5.0, retry_sec=30.0, max_retry_sec=300.0,
                 max_resets=6, silent_sec_by_board=None, reenum_grace_sec=60.0):
        self.silent_sec = silent_sec
        self.reenum_grace_sec = reenum_grace_sec
        self.silent_sec_by_board = dict(silent_sec_by_board or {})
        self.retry_sec = retry_sec
        self.max_retry_sec = max_retry_sec
        self.max_resets = max_resets
        self.links: Dict[str, LinkState] = {}

    def heard(self, name: str, now: float) -> Optional[str]:
        """Note a message. Returns a recovery note if the board had been silent."""
        s = self.links.setdefault(name, LinkState())
        note = None
        if s.silent_since is not None:
            note = (f'{name}: publishing again after '
                    f'{now - s.silent_since:.1f} s silent'
                    + (f', {s.resets} USB reset(s)' if s.resets else ''))
        self.links[name] = LinkState(last_msg=now)
        return note

    def reenumerated(self, name: str, now: float) -> None:
        """The board's USB device is a new one: let it start publishing."""
        s = self.links.get(name)
        if s is not None:
            s.enumerated = now

    def _backoff(self, resets: int) -> float:
        return min(self.retry_sec * 2 ** (resets - 1), self.max_retry_sec)

    def overdue(self, name: str, now: float) -> bool:
        """Silent past its own limit and past the wait after a re-enumeration."""
        s = self.links.get(name)
        if s is None or s.last_msg is None:
            return False
        silent = self.silent_sec_by_board.get(name, self.silent_sec)
        return (now - s.last_msg >= silent
                and now - s.enumerated >= max(silent, self.reenum_grace_sec))

    def quiet(self, name: str, now: float) -> bool:
        """Not publishing for half the silent time, and its hub not yet reset
        for it: with a second such board on the same hub, a hub fault."""
        s = self.links.get(name)
        if s is None or s.last_msg is None or s.hub_tried:
            return False
        return (now - s.last_msg >= self.silent_sec / 2
                and now - s.enumerated >= self.reenum_grace_sec)

    def hub_was_reset(self, name: str, now: float) -> None:
        """Its hub is being reset: if the board is not publishing, that hub
        reset has been tried for this silence (a message clears it)."""
        s = self.links.get(name)
        if (s is not None and s.last_msg is not None
                and now - s.last_msg >= self.silent_sec / 2):
            s.hub_tried = True

    def reset_finished(self, name: str, now: float) -> None:
        """The board's USB reset left the kernel: the wait before the next
        one counts from here, not from when it was asked for."""
        s = self.links.get(name)
        if s is not None and s.resets:
            s.next_reset = now + self._backoff(s.resets)

    def check(self, name: str, now: float, device_present: bool,
              busy: bool = False, hold: str = ''):
        """Return ('reset'|'gave_up'|'silent'|'held'|None, detail) for one board.

        busy: its own USB reset is still in the kernel (nothing is counted).
        hold: why it must not be reset now (its hub is in trouble); a due
        reset waits, uncounted, and 'held' is returned once per reason."""
        s = self.links.get(name)
        if not self.overdue(name, now):
            return None, ''
        first = s.silent_since is None
        if first:
            s.silent_since = s.last_msg
        if not device_present:
            return ('silent', 'device not present, not resetting') if first else (None, '')
        if s.gave_up or busy:
            return None, ''
        if hold:
            if hold == s.held:
                return None, ''
            s.held = hold
            return 'held', (f'silent {now - s.silent_since:.1f} s, '
                            f'not resetting it: {hold}')
        s.held = ''
        if now < s.next_reset:
            return None, ''
        if s.resets >= self.max_resets:
            s.gave_up = True
            return 'gave_up', f'{s.resets} USB resets did not bring it back'
        s.resets += 1
        s.next_reset = now + self._backoff(s.resets)
        return 'reset', f'silent {now - s.silent_since:.1f} s, reset {s.resets}'


GOOD_PORT_STATES = ('configured', 'suspended')

# Between the kernel's enumeration attempts a failing port reads `not
# attached` for a while. A port that showed something attached within this
# time still has a board on it.
ATTACHED_MEMORY_SEC = 30.0


@dataclass
class HubState:
    resets: int = 0
    next_reset: float = 0.0
    gave_up: bool = False


class HubWatch:
    """Hub-reset policy for ports stuck attached-but-unconfigured (no ROS/USB)."""

    def __init__(self, stuck_sec=10.0, retry_sec=60.0, max_retry_sec=600.0,
                 max_resets=3):
        self.stuck_sec = stuck_sec
        self.retry_sec = retry_sec
        self.max_retry_sec = max_retry_sec
        self.max_resets = max_resets
        self.last_good: Dict[str, float] = {}
        self.last_attached: Dict[str, float] = {}
        self.current: Dict[str, Optional[str]] = {}
        self.hubs: Dict[str, HubState] = {}

    def sample(self, port: str, state: Optional[str], now: float) -> None:
        self.current[port] = state
        self.last_good.setdefault(port, now)
        if state in GOOD_PORT_STATES:
            self.last_good[port] = now
        elif state is not None and state != 'not attached':
            self.last_attached[port] = now

    def _memory(self) -> float:
        return max(self.stuck_sec, ATTACHED_MEMORY_SEC)

    def stuck(self, port: str, now: float) -> bool:
        if now - self.last_good.get(port, now) < self.stuck_sec:
            return False
        # Something has been on the port recently, not just an empty socket.
        return now - self.last_attached.get(port, -1e18) < self._memory()

    def trouble(self, port: str, now: float) -> bool:
        """The port is not configured, and a board is on it or only just left.

        True from the first sample that is not good, so before `stuck`: the
        boards of that hub are not to be reset while this lasts. A port that
        has read only `not attached` for stuck_sec is an unplugged board and
        no trouble."""
        if port not in self.current or self.current[port] in GOOD_PORT_STATES:
            return False
        return (now - self.last_attached.get(port, -1e18) < self._memory()
                or now - self.last_good.get(port, -1e18) < self.stuck_sec)

    def _backoff(self, resets: int) -> float:
        return min(self.retry_sec * 2 ** (resets - 1), self.max_retry_sec)

    def reset_finished(self, hub: str, now: float) -> None:
        """The hub reset left the kernel: the wait before the next counts from here."""
        h = self.hubs.get(hub)
        if h is not None and h.resets:
            h.next_reset = now + self._backoff(h.resets)

    def check(self, hub: str, ports, now: float, pending: bool = False,
              suspect: str = ''):
        """Return ('reset'|'gave_up'|'recovered'|None, detail) for one hub.

        pending: a reset of this hub is still waiting in the kernel; nothing
        more is asked for, counted or given up on until it has run.
        suspect: a reason to reset the hub although no port is stuck."""
        h = self.hubs.setdefault(hub, HubState())
        stuck = [p for p in ports if self.stuck(p, now)]
        if not stuck and not suspect:
            if (h.resets and not pending
                    and all(now - self.last_good.get(p, 0) < 2 for p in ports)):
                n = h.resets
                self.hubs[hub] = HubState()
                return 'recovered', f'hub {hub}: all ports configured after {n} hub reset(s)'
            return None, ''
        if pending or h.gave_up or now < h.next_reset:
            return None, ''
        if h.resets >= self.max_resets:
            h.gave_up = True
            return 'gave_up', (f'hub {hub}: {h.resets} hub resets did not bring back '
                               f'{", ".join(stuck) or "its boards"}')
        h.resets += 1
        h.next_reset = now + self._backoff(h.resets)
        if stuck:
            worst = max(now - self.last_good[p] for p in stuck)
            why = (f'port(s) {", ".join(stuck)} attached but not enumerating '
                   f'for {worst:.0f} s')
        else:
            why = suspect
        return 'reset', f'hub {hub}: {why}, hub reset {h.resets}'


@dataclass
class BoardView:
    """What the node sees of one board in one tick."""
    present: bool                       # its tty, so its USB device, is there
    port: Optional[str] = None          # hub port path, e.g. '1-4.1.3'
    resetting: Optional[float] = None   # seconds its USB reset has been in the kernel


class LinkPolicy:
    """Each tick: which board or hub to reset, hub first (no ROS, no USB).

    A board is reset only while its hub is calm. A reset sent to a board
    through a hub that is stuck cannot work: it hangs, fails after a minute
    or two and leaves a second port for the kernel to retry, and the hub
    reset that would fix both waits behind all of it (2026-12-17).
    """

    def __init__(self, watch: LinkWatch, hub_watch: HubWatch,
                 reset_hang_sec: float = 5.0, pending_note_sec: float = 60.0):
        self.watch = watch
        self.hub_watch = hub_watch
        # A healthy board reset returns in 0.2 s. One still in the kernel
        # after this long is being failed by the hub.
        self.reset_hang_sec = reset_hang_sec
        self.pending_note_sec = pending_note_sec
        self._note_at: Dict[str, float] = {}   # hub -> pending time of the next note

    def tick(self, now: float, boards: Dict[str, BoardView],
             port_states: Dict[str, Optional[str]],
             hub_pending: Dict[str, Optional[float]],
             hub_resets: bool = True) -> List[tuple]:
        """Return the actions for this tick, in order:

        ('info'|'warn'|'error', text), ('reset_board', name, why),
        ('reset_hub', hub, why).

        port_states: kernel state of each board's hub port. hub_pending: for
        each hub, the seconds its reset has been in the kernel, or None.
        hub_resets: False when the node may not reset hubs (boards are then
        not held back for a reset that will never come)."""
        w, hw = self.watch, self.hub_watch
        out: List[tuple] = []
        owner: Dict[str, str] = {}            # port -> board
        by_hub: Dict[str, List[str]] = {}     # hub -> its watched ports
        for name, b in boards.items():
            hp = split_port(b.port) if b.port else None
            if hp is None:
                continue
            owner[b.port] = name
            by_hub.setdefault(hp[0], []).append(b.port)
        for port in owner:
            hw.sample(port, port_states.get(port), now)

        hold: Dict[str, str] = {}
        suspect: Dict[str, str] = {}
        for hub, ports in by_hub.items():
            names = [owner[p] for p in ports]
            h = hw.hubs.get(hub)
            hub_on = hub_resets and not (h is not None and h.gave_up)
            pending = hub_pending.get(hub)
            in_reset = [n for n in names if boards[n].resetting is not None]
            troubled = [p for p in ports if hw.trouble(p, now)]
            quiet = [n for n in names if boards[n].present and w.quiet(n, now)]
            together = (hub_on and len(quiet) >= 2
                        and any(w.overdue(n, now) for n in quiet))
            for n in names:
                others = [m for m in in_reset if m != n]
                if pending is not None:
                    hold[n] = f'hub {hub} is being reset'
                elif others:
                    hold[n] = f'{others[0]} is being reset on the same hub'
                elif troubled:
                    p = troubled[0]
                    whose = 'its' if owner[p] == n else f"{owner[p]}'s"
                    hold[n] = f'{whose} port {p} is not configured'
                elif together and n in quiet:
                    rest = ' and '.join(m for m in quiet if m != n)
                    hold[n] = f'{rest} went silent with it'
            if hub_on and pending is None:
                hung = [n for n in in_reset
                        if boards[n].resetting >= self.reset_hang_sec]
                if hung:
                    suspect[hub] = (f'the USB reset of {hung[0]} has hung for '
                                    f'{boards[hung[0]].resetting:.0f} s')
                elif together:
                    suspect[hub] = f'{" and ".join(quiet)} went silent together'

        hub_of = {owner[p]: split_port(p)[0] for p in owner}
        reset_now: Dict[str, str] = {}        # hub -> board reset in this tick
        for name, b in boards.items():
            why = hold.get(name, '')
            hub = hub_of.get(name)
            if not why and hub in reset_now:   # one board of a hub at a time
                why = f'{reset_now[hub]} is being reset on the same hub'
            action, detail = w.check(name, now, b.present,
                                     busy=b.resetting is not None, hold=why)
            if action == 'reset' and hub is not None:
                reset_now[hub] = name
            if action == 'silent':
                out.append(('warn', f'{name}: no state, {detail}'))
            elif action == 'held':
                out.append(('warn', f'{name}: {detail}'))
            elif action == 'gave_up':
                out.append(('error', f'{name}: {detail}; giving up until it '
                                     'publishes again (power-cycle the board)'))
            elif action == 'reset':
                out.append(('reset_board', name, f'{name}: {detail}'))

        for hub in sorted(by_hub):
            pending = hub_pending.get(hub)
            action, detail = hw.check(hub, sorted(by_hub[hub]), now,
                                      pending=pending is not None,
                                      suspect=suspect.get(hub, ''))
            if action == 'recovered':
                out.append(('info', detail))
            elif action == 'gave_up':
                out.append(('error', f'{detail}; giving up (power-cycle the hub)'))
            elif action == 'reset':
                for p in by_hub[hub]:
                    w.hub_was_reset(owner[p], now)
                out.append(('reset_hub', hub, detail))
            if pending is None:
                self._note_at.pop(hub, None)
            elif pending >= self._note_at.get(hub, self.pending_note_sec):
                self._note_at[hub] = 2 * self._note_at.get(hub, self.pending_note_sec)
                out.append(('warn', (
                    f'hub {hub}: its reset has been waiting in the kernel for '
                    f'{pending:.0f} s; it runs when the kernel stops retrying '
                    'the failing port')))
        return out


def imu_streaming(back_state) -> bool:
    """False for the all-zero IMU block the back board sends without a BNO085."""
    g = back_state.imu
    return any((g.linear_acceleration_x, g.linear_acceleration_y,
                g.linear_acceleration_z))


def back_summary(was_calibrated: Optional[bool], calibrated: bool,
                 imu_ok: bool) -> str:
    """What a back board that re-enumerated came back with."""
    if calibrated:
        cal = 'calibration kept'
    elif was_calibrated:
        cal = 'calibration LOST (the board rebooted): calibrate the back again'
    else:
        cal = 'not calibrated'
    return f'{cal}; IMU {"streaming" if imu_ok else "all-zero"}'


# After a re-enumeration, wait this long past the first state message before
# reporting on it: a board that rebooted publishes before its first IMU report.
SETTLE_SEC = 2.0


# Where the boards sat on 2026-12-08, used until a board is seen and its port
# learned, so a board already stuck when this node starts is still covered.
DEFAULT_PORTS = {
    'drive': '1-4.2.1', 'back': '1-4.1.3', 'head': '1-4.1.2',
    'left_arm': '1-4.2.4', 'right_arm': '1-4.2.3',
}


class PicoLinkMonitor(Node):
    def __init__(self):
        super().__init__('pico_link_monitor')
        self.declare_parameter('enabled', True)
        self.declare_parameter('silent_sec', 5.0)
        # A board takes up to 20 s to publish after a USB reset (the head,
        # 2026-12-17); a second reset before that only starts the wait over.
        self.declare_parameter('retry_sec', 30.0)
        self.declare_parameter('max_retry_sec', 300.0)
        self.declare_parameter('max_resets', 6)
        # The back board publishes nothing while it homes: its calibrate_back
        # service runs synchronously in the ROS loop for up to 20 s
        # (CALIBRATION_TIMEOUT_MS). On 2026-12-08 a 5 s limit reset its USB in
        # the middle of robot_init's calibration.
        self.declare_parameter('back_silent_sec', 25.0)
        # After its USB device appears anew a board takes 7 to 16 s to
        # publish, the head 20 s and more (41 s on 2026-12-17, with a reset
        # in between); resetting it before that only starts the wait over,
        # or worse (module docstring, third and fourth lessons).
        self.declare_parameter('reenum_grace_sec', 60.0)
        self.declare_parameter('hub_reset_enabled', True)
        # A healthy enumeration is done within a second; the kernel logs its
        # first failure after 15.6 s. The hub reset waits in the kernel for a
        # gap in those retries, so it is asked for early.
        self.declare_parameter('hub_stuck_sec', 10.0)
        self.declare_parameter('hub_retry_sec', 60.0)
        self.declare_parameter('hub_max_retry_sec', 600.0)
        self.declare_parameter('hub_max_resets', 3)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.watch = LinkWatch(p('silent_sec'), p('retry_sec'),
                               p('max_retry_sec'), p('max_resets'),
                               {'back': p('back_silent_sec')},
                               p('reenum_grace_sec'))
        self.hub_watch = HubWatch(p('hub_stuck_sec'), p('hub_retry_sec'),
                                  p('hub_max_retry_sec'), p('hub_max_resets'))
        self.policy = LinkPolicy(self.watch, self.hub_watch)
        self.ports: Dict[str, str] = dict(DEFAULT_PORTS)
        self.resets = ResetRunner()
        # ('board', name) or ('hub', hub) -> (USB node, start) of a reset
        # that is in the kernel; its thread reports the end on `finished`.
        self.inflight: Dict[tuple, tuple] = {}
        self.finished: queue.SimpleQueue = queue.SimpleQueue()
        self.usb_nodes: Dict[str, str] = {}      # board -> /dev/bus/usb/BBB/DDD
        # board -> [when it re-enumerated, first state message after that]
        self.returning: Dict[str, list] = {}
        self.back_calibrated: Optional[bool] = None
        for name, (_, topic, msg_type) in PICOS.items():
            self.create_subscription(msg_type, topic, self._on_state(name),
                                     qos_profile_sensor_data)
        self.links_pub = self.create_publisher(
            String, 'low/pico_links',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))
        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            f'watching {", ".join(PICOS)}; USB reset after '
            f'{p("silent_sec"):.0f} s silent (back {p("back_silent_sec"):.0f} s), hub reset after '
            f'{p("hub_stuck_sec"):.0f} s stuck'
            + ('' if p('enabled') else ' (DISABLED: log only)'))

    def _on_state(self, name: str) -> Callable:
        def cb(msg):
            now = time.monotonic()
            note = self.watch.heard(name, now)
            if note:
                self.get_logger().info(note)
            back = self.returning.get(name)
            if back is None:
                if name == 'back':
                    self.back_calibrated = msg.is_calibrated
                return
            if back[1] is None:
                back[1] = now
            if now - back[1] < SETTLE_SEC:
                return
            del self.returning[name]
            text = (f'{name}: publishing again {back[1] - back[0]:.1f} s after '
                    'its USB device re-enumerated')
            if name != 'back':
                self.get_logger().info(text)
                return
            text += '; ' + back_summary(self.back_calibrated, msg.is_calibrated,
                                        imu_streaming(msg))
            lost = self.back_calibrated and not msg.is_calibrated
            self.back_calibrated = msg.is_calibrated
            if lost or not imu_streaming(msg):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        return cb

    def _tick(self):
        now = time.monotonic()
        while True:                      # resets that have left the kernel
            try:
                key = self.finished.get_nowait()
            except queue.Empty:
                break
            self.inflight.pop(key, None)
            kind, name = key
            (self.watch if kind == 'board' else self.hub_watch).reset_finished(name, now)
        enabled = self.get_parameter('enabled').value
        hub_resets = bool(enabled and self.get_parameter('hub_reset_enabled').value)
        views: Dict[str, BoardView] = {}
        for name, (tty, _, _) in PICOS.items():
            usb = usb_node_for_tty(tty)
            if usb is not None and usb != self.usb_nodes.get(name):
                if name in self.usb_nodes:
                    self.get_logger().info(
                        f'{name}: USB device re-enumerated '
                        f'({self.usb_nodes[name]} -> {usb})')
                    self.watch.reenumerated(name, now)
                    self.returning[name] = [now, None]
                self.usb_nodes[name] = usb
            port = usb_port_for_tty(tty)
            if port and split_port(port) and port != self.ports.get(name):
                self.get_logger().info(f'{name}: on USB port {port}')
                self.ports[name] = port
            views[name] = BoardView(present=usb is not None,
                                    port=self.ports.get(name),
                                    resetting=self._in_kernel(('board', name), now))
        ports = set(self.ports.values())
        port_states = {p: port_state(p) for p in ports}
        hub_pending = {hp[0]: self._in_kernel(('hub', hp[0]), now)
                       for hp in map(split_port, ports) if hp is not None}
        log = self.get_logger()
        for action in self.policy.tick(now, views, port_states, hub_pending, hub_resets):
            kind = action[0]
            if kind in ('info', 'warn', 'error'):
                getattr(log, kind)(action[1])
            elif kind == 'reset_board':
                _, name, detail = action
                if not enabled:
                    log.warn(f'{detail} (disabled, not resetting)')
                    continue
                usb = self.usb_nodes[name]
                self._start_reset(('board', name), usb,
                                  f'{detail}: reset {usb} ({PICOS[name][0]})')
            elif kind == 'reset_hub':
                _, hub, detail = action
                if not hub_resets:
                    log.warn(f'{detail} (disabled, not resetting)')
                    continue
                node = usb_node_for_device(hub)
                if node is None:
                    log.error(f'{detail}: hub {hub} not found')
                    continue
                self._start_reset(('hub', hub), node, f'{detail}: reset {node}',
                                  ' (hub access: 99-alfie-pico.rules, 214b:7250)')
        self.links_pub.publish(String(data=json.dumps(self.links_report(now))))

    def _in_kernel(self, key: tuple, now: float) -> Optional[float]:
        """Seconds the reset of that board or hub has been running, or None."""
        entry = self.inflight.get(key)
        return None if entry is None else now - entry[1]

    def links_report(self, now: float) -> dict:
        """What pico_links says: every board's link and every hub's resets."""
        boards = {}
        for name, (tty, _, _) in PICOS.items():
            s = self.watch.links.get(name)
            boards[name] = {
                'age': (round(now - s.last_msg, 2)
                        if s is not None and s.last_msg is not None else None),
                'present': os.path.exists(tty),
                'port': self.ports.get(name),
                'silent': s is not None and s.silent_since is not None,
                'resets': s.resets if s is not None else 0,
                'gave_up': s.gave_up if s is not None else False,
                'resetting': ('board', name) in self.inflight,
            }
        hubs = {}
        for hub, h in self.hub_watch.hubs.items():
            entry = self.inflight.get(('hub', hub))
            hubs[hub] = {'resets': h.resets, 'gave_up': h.gave_up,
                         'pending': None if entry is None else round(now - entry[1], 1)}
        return {'stamp': time.time(), 'boards': boards, 'hubs': hubs}

    def _start_reset(self, key: tuple, node: str, what: str, hint: str = ''):
        """Reset that USB node in a thread; `key` is in `inflight` until the
        tick after it has left the kernel."""
        log = self.get_logger()

        def done(err, sec):
            took = f' (took {sec:.1f} s)' if sec >= 2.0 else ''
            if err:
                log.error(f'{what} failed{took}: {err}{hint}')
            else:
                log.info(f'{what}: done{took}')
            self.finished.put(key)

        since = self.resets.busy_since(node)
        if since is not None:
            # The policy does not ask twice; this is a reset of the same USB
            # node under another key (a board that changed ports).
            log.warn(f'{what}: skipped, a reset of {node} has been in the '
                     f'kernel for {time.monotonic() - since:.0f} s')
        elif self.resets.start(node, done):
            self.inflight[key] = (node, time.monotonic())
            log.warn(what)


def main(args=None):
    rclpy.init(args=args)
    node = PicoLinkMonitor()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
