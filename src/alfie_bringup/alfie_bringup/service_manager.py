"""Alfie's bringup services, for the Foxglove "Alfie Services" panel.

Reports the state of every alfie@<group> user service and starts, stops and
restarts them, the same as the `alfie` command (systemd/README.md). It runs in
the `foxglove` group, so it is up exactly when the panel can reach it.

Topics (std_msgs/String, JSON), all under the node's namespace (/alfie):
  services/status    latched, every `poll_s`: {"groups": [{"group", "description",
                     "boot", "active", "sub", "since", "pid", "memory", "cpu",
                     "restarts", "result"}, ...], "target": {...}, "stamp"}
                     cpu is percent of one core since the previous poll.
  services/request   from the panel: {"id", "action": start|stop|restart|logs,
                     "groups": [...] or "all"} ("all" only with restart)
  services/reply     to the panel: {"id", "ok", "error"?, "lines"?}

Every action goes to systemd with --no-block: the job runs in the user
manager whatever happens to this node, which matters when a restart takes down
the foxglove group this node is in. Refused: stopping the foxglove group (the
panel would cut itself off; use `alfie stop foxglove` in a shell) and stopping
everything (same).

The groups and their descriptions come from the `alfie` command and the README
next to it (systemd/), so a new group needs no change here.

Parameters
  alfie_command  path of the `alfie` script (default: ~/.local/bin/alfie, which
                 install.sh links to systemd/alfie)
  poll_s         status period (2.0)
"""
import json
import os
import queue
import re
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

FALLBACK_GROUPS = ['hw', 'init', 'camera', 'odom', 'audio', 'foxglove', 'groot_server',
                   'groot', 'agent', 'perception', 'depth', 'nav']
PROPS = ['Id', 'LoadState', 'ActiveState', 'SubState', 'UnitFileState', 'Result',
         'StateChangeTimestamp', 'MainPID', 'MemoryCurrent', 'CPUUsageNSec', 'NRestarts']
ACTIONS = ('start', 'stop', 'restart', 'logs')
NEVER_STOP = {'foxglove'}       # the panel's own way in
LOG_LINES = 80
SYSTEMCTL_TIMEOUT_S = 10.0


def read_groups(script):
    """The ALL_GROUPS list of the `alfie` script, or None."""
    try:
        with open(script, encoding='utf-8') as f:
            for line in f:
                m = re.match(r'\s*ALL_GROUPS=\(([^)]*)\)', line)
                if m:
                    return m.group(1).split()
    except OSError:
        pass
    return None


def read_descriptions(readme):
    """group -> description, from the README's "| `group` | what runs |" table."""
    out = {}
    try:
        with open(readme, encoding='utf-8') as f:
            for line in f:
                m = re.match(r'\|\s*`([a-z_]+)`\s*\|\s*(.+?)\s*\|\s*$', line)
                if m:
                    out.setdefault(m.group(1), m.group(2).replace('`', ''))
    except OSError:
        pass
    return out


def parse_show(text):
    """`systemctl show` output for several units -> list of property dicts."""
    units, cur = [], {}
    for line in text.splitlines():
        if not line.strip():
            if cur:
                units.append(cur)
                cur = {}
            continue
        k, _, v = line.partition('=')
        cur[k] = v
    if cur:
        units.append(cur)
    return units


def _int(v):
    try:
        return int(v)
    except (TypeError, ValueError):
        return None


class ServiceManager(Node):

    def __init__(self):
        super().__init__('service_manager', namespace='alfie')
        default_cmd = os.path.expanduser('~/.local/bin/alfie')
        script = str(self.declare_parameter('alfie_command', default_cmd).value)
        self.poll_s = float(self.declare_parameter('poll_s', 2.0).value)
        script = os.path.realpath(script)
        self.groups = read_groups(script) or FALLBACK_GROUPS
        self.descriptions = read_descriptions(os.path.join(os.path.dirname(script), 'README.md'))
        # A service gets XDG_RUNTIME_DIR from the user manager; a shell over ssh
        # may not, and systemctl --user needs it to find the manager.
        os.environ.setdefault('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, 'services/status', latched)
        self.reply_pub = self.create_publisher(String, 'services/reply', reliable)
        self.create_subscription(String, 'services/request', self._on_request, reliable)

        self.requests = queue.Queue()
        self.prev_cpu = {}          # unit -> (CPUUsageNSec, monotonic)
        self.running = True
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f'service manager: {len(self.groups)} groups from {script}, status every '
            f'{self.poll_s:.0f} s on {self.get_namespace()}/services/status')

    # --- ROS side ------------------------------------------------------------------

    def _on_request(self, msg):
        try:
            req = json.loads(msg.data)
            if not isinstance(req, dict):
                raise ValueError('not an object')
        except ValueError as e:
            self._reply({'id': None, 'ok': False, 'error': f'bad request: {e}'})
            return
        self.requests.put(req)

    def _reply(self, payload):
        self.reply_pub.publish(String(data=json.dumps(payload)))

    # --- worker: all systemctl calls happen here, one at a time --------------------

    def _work(self):
        next_poll = 0.0
        while self.running:
            try:
                req = self.requests.get(timeout=max(0.0, next_poll - time.monotonic()))
            except queue.Empty:
                req = None
            if req is not None:
                try:
                    self._reply(self._handle(req))
                except Exception as e:        # noqa: BLE001 - keep the worker alive
                    self._reply({'id': req.get('id'), 'ok': False, 'error': str(e)})
                next_poll = 0.0               # show the effect at once
                continue
            if time.monotonic() >= next_poll:
                try:
                    self._publish_status()
                except Exception as e:        # noqa: BLE001
                    self.get_logger().warn(f'status poll failed: {e}',
                                           throttle_duration_sec=60.0)
                next_poll = time.monotonic() + self.poll_s

    def _systemctl(self, *args):
        return subprocess.run(['systemctl', '--user', *args], capture_output=True, text=True,
                              timeout=SYSTEMCTL_TIMEOUT_S)

    def _handle(self, req):
        rid = req.get('id')
        action = req.get('action')
        groups = req.get('groups')
        if action not in ACTIONS:
            return {'id': rid, 'ok': False, 'error': f'unknown action {action!r}'}
        if groups == 'all':
            if action != 'restart':
                return {'id': rid, 'ok': False,
                        'error': f'{action} all is not offered here: it would stop Foxglove '
                                 'too. Use `alfie ' + action + '` in a shell.'}
            r = self._systemctl('restart', '--no-block', 'alfie.target')
            self.get_logger().info('panel: restart everything')
            return self._result(rid, r)
        if not isinstance(groups, list) or not groups:
            return {'id': rid, 'ok': False, 'error': 'no groups'}
        unknown = [g for g in groups if g not in self.groups]
        if unknown:
            return {'id': rid, 'ok': False, 'error': f'unknown group {", ".join(map(str, unknown))}'}
        units = [f'alfie@{g}.service' for g in groups]
        if action == 'logs':
            args = ['journalctl', '--user', '-n', str(LOG_LINES), '--no-pager', '-o', 'short-iso']
            for u in units:
                args += ['-u', u]
            r = subprocess.run(args, capture_output=True, text=True, timeout=SYSTEMCTL_TIMEOUT_S)
            lines = [ln[:400] for ln in r.stdout.splitlines()[-LOG_LINES:]]
            return {'id': rid, 'ok': r.returncode == 0, 'lines': lines,
                    **({} if r.returncode == 0 else {'error': r.stderr.strip()})}
        if action == 'stop' and NEVER_STOP & set(groups):
            return {'id': rid, 'ok': False,
                    'error': 'stopping foxglove would cut this panel off; restart it, or '
                             '`alfie stop foxglove` in a shell'}
        r = self._systemctl(action, '--no-block', *units)
        self.get_logger().info(f'panel: {action} {" ".join(groups)}')
        return self._result(rid, r)

    @staticmethod
    def _result(rid, r):
        if r.returncode == 0:
            return {'id': rid, 'ok': True}
        return {'id': rid, 'ok': False, 'error': r.stderr.strip() or f'exit {r.returncode}'}

    def _publish_status(self):
        units = [f'alfie@{g}.service' for g in self.groups]
        r = self._systemctl('show', '--timestamp=unix', '-p', ','.join(PROPS),
                            'alfie.target', *units)
        if r.returncode != 0:
            raise RuntimeError(r.stderr.strip())
        now = time.monotonic()
        by_id = {u.get('Id'): u for u in parse_show(r.stdout)}
        groups = []
        for g in self.groups:
            u = by_id.get(f'alfie@{g}.service', {})
            cpu_ns = _int(u.get('CPUUsageNSec'))
            cpu = None
            prev = self.prev_cpu.get(g)
            if cpu_ns is not None and prev is not None and now > prev[1] and cpu_ns >= prev[0]:
                cpu = round(100.0 * (cpu_ns - prev[0]) / 1e9 / (now - prev[1]), 1)
            self.prev_cpu[g] = (cpu_ns, now) if cpu_ns is not None else None
            mem = _int(u.get('MemoryCurrent'))
            since = u.get('StateChangeTimestamp', '')
            active = u.get('ActiveState', 'unknown')
            groups.append({
                'group': g,
                'description': self.descriptions.get(g, ''),
                'boot': u.get('UnitFileState') or 'disabled',
                'active': active,
                'sub': u.get('SubState', ''),
                'loaded': u.get('LoadState', ''),
                'result': u.get('Result', ''),
                # A unit never started reports its load time, which means nothing.
                'since': (float(since[1:]) if since.startswith('@') and active != 'inactive'
                          else None),
                'pid': _int(u.get('MainPID')) or None,
                # systemd reports "unset" as 2^64-1 (or [not set])
                'memory': mem if mem is not None and mem < 1 << 62 else None,
                'cpu': cpu,
                'restarts': _int(u.get('NRestarts')) or 0,
                'self': g == 'foxglove',
            })
        t = by_id.get('alfie.target', {})
        status = {'stamp': time.time(), 'groups': groups,
                  'target': {'active': t.get('ActiveState', 'unknown'),
                             'boot': t.get('UnitFileState') or 'disabled'}}
        self.status_pub.publish(String(data=json.dumps(status, separators=(',', ':'))))

    def destroy_node(self):
        self.running = False
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ServiceManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
