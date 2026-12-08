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

The reset needs write access to /dev/bus/usb/BBB/DDD, which
99-alfie-pico.rules grants for the Pico vendor id (2e8a), so no sudo.
"""
import fcntl
import os
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from alfie_msgs.msg import ArmState, BackState, HeadState, MecanumState
from alfie_bringup.spin import spin

USBDEVFS_RESET = 21780  # _IO('U', 20)

# name -> (udev symlink, state topic, message type). Same boards as the
# micro-ROS agents in alfie_bringup.py.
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


def usb_reset(node_path: str) -> None:
    fd = os.open(node_path, os.O_WRONLY)
    try:
        fcntl.ioctl(fd, USBDEVFS_RESET, 0)
    finally:
        os.close(fd)


@dataclass
class LinkState:
    last_msg: Optional[float] = None   # None: not heard since start
    silent_since: Optional[float] = None
    resets: int = 0                    # in a row, without a message between
    next_reset: float = 0.0
    gave_up: bool = False


class LinkWatch:
    """The reset policy, without ROS or USB, so it can be tested."""

    def __init__(self, silent_sec=5.0, retry_sec=10.0, max_retry_sec=300.0,
                 max_resets=6):
        self.silent_sec = silent_sec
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

    def check(self, name: str, now: float, device_present: bool):
        """Return ('reset'|'gave_up'|'silent'|None, detail) for one board."""
        s = self.links.get(name)
        if s is None or s.last_msg is None:
            return None, ''
        if now - s.last_msg < self.silent_sec:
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


class PicoLinkMonitor(Node):
    def __init__(self):
        super().__init__('pico_link_monitor')
        self.declare_parameter('enabled', True)
        self.declare_parameter('silent_sec', 5.0)
        self.declare_parameter('retry_sec', 10.0)
        self.declare_parameter('max_retry_sec', 300.0)
        self.declare_parameter('max_resets', 6)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.watch = LinkWatch(p('silent_sec'), p('retry_sec'),
                               p('max_retry_sec'), p('max_resets'))
        for name, (_, topic, msg_type) in PICOS.items():
            self.create_subscription(msg_type, topic, self._on_state(name),
                                     qos_profile_sensor_data)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            f'watching {", ".join(PICOS)}; USB reset after '
            f'{p("silent_sec"):.0f} s silent'
            + ('' if p('enabled') else ' (DISABLED: log only)'))

    def _on_state(self, name: str) -> Callable:
        def cb(_msg):
            note = self.watch.heard(name, time.monotonic())
            if note:
                self.get_logger().info(note)
        return cb

    def _tick(self):
        now = time.monotonic()
        enabled = self.get_parameter('enabled').value
        for name, (tty, _, _) in PICOS.items():
            usb = usb_node_for_tty(tty)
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
                try:
                    usb_reset(usb)
                    self.get_logger().warn(f'{name}: {detail}: reset {usb} ({tty})')
                except OSError as e:
                    self.get_logger().error(f'{name}: {detail}: reset {usb} failed: {e}')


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
