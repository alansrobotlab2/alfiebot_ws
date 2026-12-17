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

Each second it publishes what it sees on `low/pico_links` (std_msgs/String,
latched), JSON {"stamp", "boards": {name: {"age", "present", "port",
"silent", "resets", "gave_up", "resetting"}}, "hubs": {hub: {"resets",
"gave_up"}}}; `age` is seconds since the board's last state message (null:
not heard since this node started). health_monitor and the Foxglove Status
panel show it.

The device reset needs write access to /dev/bus/usb/BBB/DDD, which
99-alfie-pico.rules grants for the Pico vendor id (2e8a), so no sudo; the hub
reset needs the rule's 214b:7250 hub entry.
"""
import fcntl
import json
import os
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional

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


class LinkWatch:
    """The reset policy, without ROS or USB, so it can be tested."""

    def __init__(self, silent_sec=5.0, retry_sec=10.0, max_retry_sec=300.0,
                 max_resets=6, silent_sec_by_board=None, reenum_grace_sec=20.0):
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

    def check(self, name: str, now: float, device_present: bool):
        """Return ('reset'|'gave_up'|'silent'|None, detail) for one board."""
        s = self.links.get(name)
        if s is None or s.last_msg is None:
            return None, ''
        silent = self.silent_sec_by_board.get(name, self.silent_sec)
        if (now - s.last_msg < silent
                or now - s.enumerated < max(silent, self.reenum_grace_sec)):
            return None, ''
        first = s.silent_since is None
        if first:
            s.silent_since = s.last_msg
        if not device_present:
            return ('silent', 'device not present, not resetting') if first else (None, '')
        if s.gave_up:
            return None, ''
        if now < s.next_reset:
            return None, ''
        if s.resets >= self.max_resets:
            s.gave_up = True
            return 'gave_up', f'{s.resets} USB resets did not bring it back'
        s.resets += 1
        s.next_reset = now + min(self.retry_sec * 2 ** (s.resets - 1),
                                 self.max_retry_sec)
        return 'reset', f'silent {now - s.silent_since:.1f} s, reset {s.resets}'


GOOD_PORT_STATES = ('configured', 'suspended')


@dataclass
class HubState:
    resets: int = 0
    next_reset: float = 0.0
    gave_up: bool = False


class HubWatch:
    """Hub-reset policy for ports stuck attached-but-unconfigured (no ROS/USB)."""

    def __init__(self, stuck_sec=30.0, retry_sec=60.0, max_retry_sec=600.0,
                 max_resets=3):
        self.stuck_sec = stuck_sec
        self.retry_sec = retry_sec
        self.max_retry_sec = max_retry_sec
        self.max_resets = max_resets
        self.last_good: Dict[str, float] = {}
        self.last_attached: Dict[str, float] = {}
        self.hubs: Dict[str, HubState] = {}

    def sample(self, port: str, state: Optional[str], now: float) -> None:
        self.last_good.setdefault(port, now)
        if state in GOOD_PORT_STATES:
            self.last_good[port] = now
        elif state is not None and state != 'not attached':
            self.last_attached[port] = now

    def stuck(self, port: str, now: float) -> bool:
        if now - self.last_good.get(port, now) < self.stuck_sec:
            return False
        # Something has been on the port recently, not just an empty socket.
        return now - self.last_attached.get(port, -1e18) < self.stuck_sec

    def check(self, hub: str, ports, now: float):
        """Return ('reset'|'gave_up'|'recovered'|None, detail) for one hub."""
        h = self.hubs.setdefault(hub, HubState())
        stuck = [p for p in ports if self.stuck(p, now)]
        if not stuck:
            if h.resets and all(now - self.last_good.get(p, 0) < 2 for p in ports):
                n = h.resets
                self.hubs[hub] = HubState()
                return 'recovered', f'hub {hub}: all ports configured after {n} hub reset(s)'
            return None, ''
        if h.gave_up or now < h.next_reset:
            return None, ''
        if h.resets >= self.max_resets:
            h.gave_up = True
            return 'gave_up', f'hub {hub}: {h.resets} hub resets did not bring back {", ".join(stuck)}'
        h.resets += 1
        h.next_reset = now + min(self.retry_sec * 2 ** (h.resets - 1), self.max_retry_sec)
        worst = max(now - self.last_good[p] for p in stuck)
        return 'reset', (f'hub {hub}: port(s) {", ".join(stuck)} attached but not '
                         f'enumerating for {worst:.0f} s, hub reset {h.resets}')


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
        self.declare_parameter('retry_sec', 10.0)
        self.declare_parameter('max_retry_sec', 300.0)
        self.declare_parameter('max_resets', 6)
        # The back board publishes nothing while it homes: its calibrate_back
        # service runs synchronously in the ROS loop for up to 20 s
        # (CALIBRATION_TIMEOUT_MS). On 2026-12-08 a 5 s limit reset its USB in
        # the middle of robot_init's calibration.
        self.declare_parameter('back_silent_sec', 25.0)
        # After its USB device appears anew a board takes 7 to 12 s to publish
        # (measured 2026-12-08 and -09); resetting it before that only starts
        # the wait over, or worse (module docstring, third lesson).
        self.declare_parameter('reenum_grace_sec', 20.0)
        self.declare_parameter('hub_reset_enabled', True)
        self.declare_parameter('hub_stuck_sec', 30.0)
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
        self.ports: Dict[str, str] = dict(DEFAULT_PORTS)
        self.resets = ResetRunner()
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
        enabled = self.get_parameter('enabled').value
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
            action, detail = self.watch.check(name, now, usb is not None)
            if action == 'silent':
                self.get_logger().warn(f'{name}: no state, {detail}')
            elif action == 'gave_up':
                self.get_logger().error(
                    f'{name}: {detail}; giving up until it publishes again '
                    '(power-cycle the board)')
            elif action == 'reset':
                if not enabled:
                    self.get_logger().warn(f'{name}: {detail} (disabled, not resetting)')
                    continue
                self._start_reset(usb, f'{name}: {detail}: reset {usb} ({tty})')
        self._tick_hubs(now, enabled)
        self.links_pub.publish(String(data=json.dumps(self.links_report(now))))

    def links_report(self, now: float) -> dict:
        """What pico_links says: every board's link and every hub's resets."""
        boards = {}
        for name, (tty, _, _) in PICOS.items():
            s = self.watch.links.get(name)
            usb = self.usb_nodes.get(name)
            boards[name] = {
                'age': (round(now - s.last_msg, 2)
                        if s is not None and s.last_msg is not None else None),
                'present': os.path.exists(tty),
                'port': self.ports.get(name),
                'silent': s is not None and s.silent_since is not None,
                'resets': s.resets if s is not None else 0,
                'gave_up': s.gave_up if s is not None else False,
                'resetting': usb is not None and self.resets.busy_since(usb) is not None,
            }
        hubs = {hub: {'resets': h.resets, 'gave_up': h.gave_up}
                for hub, h in self.hub_watch.hubs.items()}
        return {'stamp': time.time(), 'boards': boards, 'hubs': hubs}

    def _start_reset(self, node: str, what: str, hint: str = ''):
        log = self.get_logger()

        def done(err, sec):
            took = f' (took {sec:.1f} s)' if sec >= 2.0 else ''
            if err:
                log.error(f'{what} failed{took}: {err}{hint}')
            else:
                log.info(f'{what}: done{took}')

        since = self.resets.busy_since(node)
        if since is not None:
            log.warn(f'{what}: skipped, a reset of {node} has been stuck in the '
                     f'kernel for {time.monotonic() - since:.0f} s')
        elif self.resets.start(node, done):
            log.warn(what)

    def _tick_hubs(self, now: float, enabled: bool):
        for name, (tty, _, _) in PICOS.items():
            port = usb_port_for_tty(tty)
            if port and split_port(port) and port != self.ports.get(name):
                self.get_logger().info(f'{name}: on USB port {port}')
                self.ports[name] = port
        by_hub: Dict[str, list] = {}
        for port in set(self.ports.values()):
            hp = split_port(port)
            if hp is None:
                continue
            self.hub_watch.sample(port, port_state(port), now)
            by_hub.setdefault(hp[0], []).append(port)
        for hub, ports in sorted(by_hub.items()):
            action, detail = self.hub_watch.check(hub, sorted(ports), now)
            if action == 'recovered':
                self.get_logger().info(detail)
            elif action == 'gave_up':
                self.get_logger().error(f'{detail}; giving up (power-cycle the hub)')
            elif action == 'reset':
                if not (enabled and self.get_parameter('hub_reset_enabled').value):
                    self.get_logger().warn(f'{detail} (disabled, not resetting)')
                    continue
                node = usb_node_for_device(hub)
                if node is None:
                    self.get_logger().error(f'{detail}: hub {hub} not found')
                    continue
                self._start_reset(node, f'{detail}: reset {node}',
                                  ' (hub access: 99-alfie-pico.rules, 214b:7250)')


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
