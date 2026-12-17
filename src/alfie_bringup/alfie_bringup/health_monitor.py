#!/usr/bin/env python3
"""
health_monitor: one answer to "is Alfie OK, and what is he doing?".

It reads what the rest of the stack already publishes, judges it, and
publishes the result once a second on `status` (std_msgs/String, latched,
JSON), for the Foxglove Status panel (and anything else that wants a summary
without subscribing to forty topics):

  stamp      wall time
  level      ok | warn | bad: the worst of `issues`
  headline   the worst issue, or what he is doing
  activity   {"kind", "text"}: what he is doing, in a few words
  issues     [{"level", "key", "text", "since"}], worst first
  events     [{"t", "level", "src", "text", "n"}], newest last: what changed
             lately (state transitions it saw, and every WARN/ERROR on
             /rosout, repeats folded into "n")
  ...        one block per card: bringup, estop, owners, agent, groot, nav,
             gesture, recording, picos, servos, back, base, imu, jetson,
             memory, gpu_mode, services; "ages" says how old each input is.

A card whose service group is stopped says so ("group": "stopped") and raises
no issue: groups are stopped on purpose (nav, GR00T). Silence from a group
that runs is an issue: most of Alfie's failures are a board or node going
quiet, not a bad value.

The judging lives in `Health`, which has no ROS in it, so it is tested
without a robot. The node only feeds it.

It runs in the hw group, always on: the event log has to be kept while no
panel is open. Its inputs are cheap (the 40 Hz robotlowstate callback only
keeps a reference; everything is read at the 1 Hz tick).

Parameters
  period_s        status period (1.0)
  events_kept     events in the status message (80)
"""
import ast
from collections import deque
import json
import re
import time
from typing import Any, Dict, List, Optional

RANK = {'ok': 0, 'info': 0, 'warn': 1, 'bad': 2}

# Order of RobotLowState.servo_state (master_low_status).
SERVO_NAMES = [
    'L shoulder yaw', 'L shoulder pitch', 'L elbow', 'L wrist pitch', 'L wrist roll',
    'L gripper',
    'R shoulder yaw', 'R shoulder pitch', 'R elbow', 'R wrist pitch', 'R wrist roll',
    'R gripper',
    'head yaw', 'head pitch', 'head roll',
]

# Feetech STS status register (0x41): which bit says what.
SERVO_STATUS_BITS = ['voltage', 'sensor', 'temperature', 'current', 'angle', 'overload']

BACK_ERRORS = {
    0: '', 1: 'invalid command', 2: 'motor fault', 3: 'encoder fault', 4: 'low battery',
    5: 'overtemperature', 6: 'communication', 7: 'motor stall', 8: 'driver fault',
    9: 'motor blocked', 10: 'load exceeded', 11: 'motor runaway',
}

BOARD_NAMES = {'drive': 'drive', 'back': 'back', 'head': 'head',
               'left_arm': 'left arm', 'right_arm': 'right arm'}

SUBSYSTEMS = ['base', 'back', 'head', 'left_arm', 'right_arm', 'eyes']
PART_NAMES = {'base': 'base', 'back': 'back', 'head': 'head', 'left_arm': 'left arm',
              'right_arm': 'right arm', 'eyes': 'eyes'}
# Mux sources worth a line in the event log when they take or release the body.
# (idle, gesture, agent and nav swap all the time; their story is told elsewhere.)
NOTABLE_SOURCES = {'vr': 'VR', 'tool': 'Servo Tool', 'editor': 'Gesture Editor',
                   'groot': 'GR00T', 'init': 'robot_init', 'joy': 'the joystick'}

# Thresholds (see CLAUDE.md and the memory notes they came from).
SERVO_TEMP = (55, 60)            # C: warn, bad (master_low_status warns at 60, e-stops at 65)
SERVO_VOLT = (11.0, 10.0)        # V: warn below, bad below (bus is 12.0 idle)
BOARD_TEMP = (60, 75)            # C, back and drive boards
JETSON_TEMP = (75, 85)           # C, CPU and GPU: as the watchdog (the Orin throttles at 99)
MEM_AVAILABLE_GB = (4.0, 2.0)    # warn below, bad below: OOM kills start the depth container
SWAP_USED_GB = 4.0               # warn above: 8 GB zram is only a safety net
DISK_PCT = (90, 97)
WIFI_DBM = -75                   # warn below, when on Wi-Fi
HYSTERESIS = 3.0                 # dead band to clear: C for temperatures, points for disk %
SERVO_VOLT_BAND = 0.3            # V: a sagging servo clears at 11.3, not 14
MEM_BAND_GB = 1.0                # GB: low memory clears at 5 GB available

# How old a periodic input may get before it counts as silent (s).
STALE_S = {
    'services': 10.0, 'mux': 5.0, 'picos': 5.0, 'agent': 5.0, 'low': 2.0,
    'jetson': 10.0, 'groot': 5.0, 'mecanum': 3.0,
}
# Which service group publishes each input (silence is only an issue while it runs).
INPUT_GROUP = {
    'mux': 'hw', 'picos': 'hw', 'low': 'hw', 'jetson': 'hw', 'mecanum': 'hw',
    'agent': 'agent', 'groot': 'groot', 'services': 'foxglove',
}

RESTART_RECENT_S = 600.0         # a restart is an issue for this long
REFUSAL_RECENT_S = 120.0
NEWS_S = 30.0                    # a latched/stamped happening older than this is not an event
LOG_DEDUP_S = 60.0               # the same line again within this folds into one event
LOG_EVENTS_PER_MIN = 30          # /rosout lines past this are counted, not listed
EVENTS_MAX = 300
NUMBER = re.compile(r'-?\d+(?:\.\d+)?')


def literal(text: str) -> Any:
    """groot_client publishes str(dict), not JSON."""
    try:
        return ast.literal_eval(text)
    except (ValueError, SyntaxError):
        return None


def loads(text: str) -> Any:
    try:
        return json.loads(text)
    except (ValueError, TypeError):
        return None


def parts_list(subsystems) -> str:
    return ', '.join(PART_NAMES.get(s, s) for s in subsystems)


class Health:
    """Alfie's state, judged. Feed it with `put`, read it with `snapshot`."""

    def __init__(self, events_kept: int = 80):
        self.events_kept = events_kept
        self.inputs: Dict[str, tuple] = {}         # key -> (time, value)
        self.events: deque = deque(maxlen=EVENTS_MAX)
        self.issue_since: Dict[str, float] = {}    # issue key -> first seen
        self.restarts_at: Dict[str, float] = {}    # group -> last restart seen
        self.latched_levels: Dict[str, str] = {}   # hysteresis states
        self._log_times: deque = deque()
        self._log_suppressed = 0
        self._recent_seen: Dict[str, float] = {}

    # ------------------------------------------------------------------ input

    def put(self, key: str, value: Any, now: float) -> None:
        old = self.inputs.get(key)
        self.inputs[key] = (now, value)
        handler = getattr(self, f'_on_{key}', None)
        if handler is not None:
            handler(old[1] if old else None, value, now)

    def get(self, key: str, default=None):
        v = self.inputs.get(key)
        return default if v is None else v[1]

    def age(self, key: str, now: float) -> Optional[float]:
        v = self.inputs.get(key)
        return None if v is None else round(now - v[0], 1)

    def event(self, now: float, level: str, src: str, text: str) -> None:
        self.events.append({'t': now, 'level': level, 'src': src, 'text': text, 'n': 1})

    def log(self, now: float, level: int, node: str, text: str) -> None:
        """Take a /rosout line at WARN (30) or above."""
        lvl = 'bad' if level >= 40 else 'warn'
        text = text.strip().splitlines()[0][:300] if text.strip() else ''
        # The watchdog repeats "CPU WARNING: 71.2°C" every second: lines that
        # differ only in their numbers fold into one, showing the latest.
        shape = NUMBER.sub('#', text)
        same = None
        for e in reversed(self.events):
            if now - e['t'] > LOG_DEDUP_S:
                break
            if e['src'] == node and NUMBER.sub('#', e['text']) == shape:
                same = e
                break
        if same is not None:      # moves to the end: the log stays in time order
            self.events.remove(same)
            same.update(n=same['n'] + 1, t=now, text=text,
                        level=max(same['level'], lvl, key=RANK.get))
            self.events.append(same)
            return
        while self._log_times and now - self._log_times[0] > 60.0:
            self._log_times.popleft()
        if len(self._log_times) >= LOG_EVENTS_PER_MIN:
            self._log_suppressed += 1
            return
        if self._log_suppressed:
            self.event(now, 'warn', 'health_monitor',
                       f'{self._log_suppressed} more log lines not listed (too many)')
            self._log_suppressed = 0
        self._log_times.append(now)
        self.event(now, lvl, node, text)

    # ------------------------------------------------------------- transitions

    def _on_estop(self, old, new, now):
        if old is None and not new:
            return
        if new and not old:
            self.event(now, 'bad', 'estop', 'E-stop engaged')
        elif old and not new:
            self.event(now, 'info', 'estop', 'E-stop reset')

    def _on_bringup(self, old, new, now):
        if new != old:
            self.event(now, 'bad' if new == 'failed' else 'info', 'bringup',
                       f'bringup: {new}')

    def _on_services(self, old, new, now):
        if not isinstance(new, dict):
            return
        before = {g['group']: g for g in (old or {}).get('groups', []) if isinstance(g, dict)}
        for g in new.get('groups', []):
            name = g.get('group')
            prev = before.get(name)
            if prev is None:
                continue
            was, is_ = group_state(prev), group_state(g)
            if g.get('restarts', 0) > prev.get('restarts', 0):
                self.restarts_at[name] = now
                self.event(now, 'warn', 'services',
                           f'{name} restarted ({g["restarts"]} since it was started)')
            elif was != is_:
                if is_ == 'failed':
                    self.event(now, 'bad', 'services', f'{name} failed')
                elif is_ in ('running', 'done') and was not in ('running', 'done'):
                    self.event(now, 'info', 'services', f'{name} started')
                elif is_ == 'stopped':
                    self.event(now, 'info', 'services', f'{name} stopped')

    def _on_mux(self, old, new, now):
        if not isinstance(new, dict):
            return
        before = (old or {}).get('owners') or {}
        after = new.get('owners') or {}
        for src, label in NOTABLE_SOURCES.items():
            had = [s for s in SUBSYSTEMS if before.get(s) == src]
            has = [s for s in SUBSYSTEMS if after.get(s) == src]
            if has and not had:
                self.event(now, 'info', 'mux', f'{label} took the {parts_list(has)}')
            elif had and not has and not new.get('estop'):
                self.event(now, 'info', 'mux', f'{label} let go')

    def _on_picos(self, old, new, now):
        if not isinstance(new, dict):
            return
        before = (old or {}).get('boards') or {}
        for name, b in (new.get('boards') or {}).items():
            label = BOARD_NAMES.get(name, name)
            p = before.get(name)
            if p is None:
                continue
            if b.get('present') is False and p.get('present') is not False:
                self.event(now, 'bad', 'picos', f'{label} board gone from USB')
            elif b.get('present') and p.get('present') is False:
                self.event(now, 'info', 'picos', f'{label} board back on USB')
            if b.get('silent') and not p.get('silent'):
                self.event(now, 'bad', 'picos', f'{label} board went silent')
            elif p.get('silent') and not b.get('silent'):
                self.event(now, 'info', 'picos', f'{label} board publishing again')
            if b.get('resets', 0) > p.get('resets', 0):
                self.event(now, 'warn', 'picos', f'{label} board: USB reset {b["resets"]}')
            if b.get('gave_up') and not p.get('gave_up'):
                self.event(now, 'bad', 'picos',
                           f'{label} board: USB resets did not help; power-cycle it')
        hubs_before = (old or {}).get('hubs') or {}
        for hub, h in (new.get('hubs') or {}).items():
            if h.get('resets', 0) > (hubs_before.get(hub) or {}).get('resets', 0):
                self.event(now, 'warn', 'picos', f'USB hub {hub} reset {h["resets"]}')

    def _on_agent(self, old, new, now):
        if not isinstance(new, dict):
            return
        task, before = new.get('task'), (old or {}).get('task')
        if task and (not before or before.get('what') != task.get('what')):
            why = f' (because {task["origin"]})' if task.get('origin') else ''
            self.event(now, 'info', 'agent', f'started {task["what"]}{why}')
        stamp = new.get('stamp') or now
        for r in new.get('recent') or []:
            text = r.get('text')
            if not text:
                continue
            at = stamp - (r.get('ago_s') or 0)
            seen = self._recent_seen.get(text)
            if seen is not None and abs(seen - at) < 30:
                continue
            self._recent_seen[text] = at
            if stamp - at < NEWS_S:   # what ended before we started is not news
                self.event(now, 'info', 'agent', text)
        for text, at in list(self._recent_seen.items()):
            if stamp - at > 900:
                del self._recent_seen[text]

    def _on_llm_ready(self, old, new, now):
        if old is not None and new != old:
            self.event(now, 'info' if new else 'warn', 'agent',
                       'LLM ready' if new else 'LLM not ready')

    def _on_groot(self, old, new, now):
        if not isinstance(new, dict):
            return
        was = bool((old or {}).get('active'))
        if new.get('active') and not was:
            self.event(now, 'info', 'groot', f'GR00T started: {new.get("task") or "?"}')
        elif was and not new.get('active') and old is not None:
            stop = new.get('last_stop')
            why = ''
            if isinstance(stop, dict):
                why = f' ({stop.get("reason") or stop.get("why") or ""})'.replace(' ()', '')
            elif stop:
                why = f' ({stop})'
            self.event(now, 'info', 'groot', f'GR00T stopped{why}')

    def _on_takeover(self, old, new, now):
        # Latched: a takeover replayed from long ago is not news.
        if not isinstance(new, dict) or new == old:
            return
        stamp = (new.get('stamp_ns') or 0) / 1e9
        if now - stamp > NEWS_S:
            return
        at = new.get('takeover_s')
        when = f' at {at:.0f} s' if isinstance(at, (int, float)) else ''
        self.event(now, 'warn', 'groot', f'VR takeover{when} of "{new.get("task") or "?"}"')

    def _on_localization(self, old, new, now):
        if not isinstance(new, dict):
            return
        state = new.get('state')
        if state == (old or {}).get('state'):
            return
        text = f'localization: {state}'
        if state == 'ok' and new.get('by'):
            text += f' (by {new["by"]})'
        if state in ('lost', 'moved') and new.get('why'):
            text += f' ({new["why"]})'
        self.event(now, 'warn' if state in ('lost', 'moved') else 'info', 'nav', text)

    def _on_nav_goal(self, old, new, now):
        if old is not None and bool(new) != bool(old):
            self.event(now, 'info', 'nav', 'Nav2 goal started' if new else 'Nav2 goal ended')

    def _on_gesture(self, old, new, now):
        if not isinstance(new, dict):
            return
        r, before = new.get('refused'), (old or {}).get('refused')
        if isinstance(r, dict) and r.get('at') and now - r['at'] < NEWS_S and (
                not isinstance(before, dict) or before.get('at') != r.get('at')):
            self.event(now, 'info', 'gesture',
                       f'gesture {r.get("name")} refused: {r.get("why")}')

    def _on_recording(self, old, new, now):
        if old is not None and new != old:
            self.event(now, 'info', 'recording', f'recording: {str(new).lower()}')

    # ---------------------------------------------------------------- reading

    def group(self, name: str) -> Optional[str]:
        """Return 'running', 'done', 'stopped', 'failed', 'starting' or None (unknown)."""
        for g in (self.get('services') or {}).get('groups', []):
            if g.get('group') == name:
                return group_state(g)
        return None

    def silent(self, key: str, now: float) -> bool:
        """Tell whether a periodic input stopped (or never came) while its group runs."""
        grp = INPUT_GROUP.get(key)
        state = self.group(grp) if grp else None
        if state not in (None, 'running'):
            return False
        a = self.age(key, now)
        return a is None or a > STALE_S.get(key, 10.0)

    def _hyst(self, key: str, value: Optional[float], warn: float, bad: float,
              below: bool = False, band: float = HYSTERESIS) -> str:
        """Grade a value ok, warn or bad, with a dead band (in its own units) on the way back."""
        if value is None:
            return 'ok'
        v = -value if below else value
        w, b = (-warn, -bad) if below else (warn, bad)
        prev = self.latched_levels.get(key, 'ok')
        if v >= b or (prev == 'bad' and v > b - band):
            lvl = 'bad'
        elif v >= w or (prev in ('warn', 'bad') and v > w - band):
            lvl = 'warn'
        else:
            lvl = 'ok'
        self.latched_levels[key] = lvl
        return lvl

    def snapshot(self, now: float, memory: Optional[dict] = None) -> dict:
        issues: List[dict] = []

        def issue(level, key, text):
            issues.append({'level': level, 'key': key, 'text': text,
                           'since': self.issue_since.setdefault(key, now)})

        groups = {g.get('group'): group_state(g)
                  for g in (self.get('services') or {}).get('groups', [])}

        # --- e-stop, bringup
        estop = self.get('estop')
        if estop:
            issue('bad', 'estop', 'E-stopped')
        bringup = self.get('bringup')
        if bringup is None and groups.get('init') in ('done', 'running'):
            bringup = 'ready' if groups['init'] == 'done' else 'initializing'
        elif bringup is None and groups.get('init') == 'failed':
            bringup = 'failed'
        if bringup == 'failed':
            issue('bad', 'bringup', 'Bringup failed')
        elif bringup in ('initializing', 'waiting_groot'):
            issue('warn', 'bringup', 'Starting up' + (
                ': waiting for GR00T' if bringup == 'waiting_groot' else ''))

        # --- services
        services = None
        if self.get('services') is not None:
            counts: Dict[str, int] = {}
            for st in groups.values():
                counts[st] = counts.get(st, 0) + 1
            failed = sorted(g for g, s in groups.items() if s == 'failed')
            recent = sorted(g for g, t in self.restarts_at.items()
                            if now - t < RESTART_RECENT_S)
            for g in failed:
                issue('bad', f'svc:{g}', f'{g} failed')
            for g in recent:
                if g not in failed:
                    issue('warn', f'restart:{g}',
                          f'{g} restarted {ago(now - self.restarts_at[g])} ago')
            services = {'groups': groups, 'counts': counts, 'failed': failed,
                        'restarted': recent}
        if self.silent('services', now):
            issue('warn', 'stale:services', 'No service status (is the foxglove group up?)')

        # --- mux owners
        mux = self.get('mux')
        owners = None
        if isinstance(mux, dict) and not self.silent('mux', now):
            owners = {s: (mux.get('owners') or {}).get(s) for s in SUBSYSTEMS}
        elif self.silent('mux', now):
            issue('warn', 'stale:mux', 'command_mux says nothing: who drives the body is unknown')

        # --- Picos
        picos = None
        pl = self.get('picos')
        if isinstance(pl, dict) and not self.silent('picos', now):
            picos = []
            for name, b in (pl.get('boards') or {}).items():
                label = BOARD_NAMES.get(name, name)
                age = b.get('age')
                lvl = 'ok'
                if b.get('present') is False:
                    lvl = 'bad'
                    issue('bad', f'pico:{name}', f'{label} board not on USB')
                elif b.get('gave_up'):
                    lvl = 'bad'
                    issue('bad', f'pico:{name}', f'{label} board silent; USB resets did not '
                                                 'help: power-cycle it')
                elif b.get('silent') or (age is not None and age > 2.0):
                    lvl = 'bad'
                    issue('bad', f'pico:{name}', f'{label} board silent '
                                                 f'{ago(age) if age is not None else ""}'.strip())
                elif age is None:
                    lvl = 'warn'
                    issue('warn', f'pico:{name}', f'{label} board not heard yet')
                picos.append({'name': name, 'label': label, 'age': age, 'level': lvl,
                              'present': b.get('present'), 'port': b.get('port'),
                              'resets': b.get('resets', 0), 'resetting': b.get('resetting'),
                              'gave_up': b.get('gave_up')})
        elif self.silent('picos', now) and groups.get('hw') in (None, 'running'):
            issue('warn', 'stale:picos', 'pico_link_monitor says nothing: board links unknown')

        # --- servos, back, IMU (robotlowstate)
        low = self.get('low')
        servos = back = imu = None
        if self.silent('low', now):
            if groups.get('hw') in (None, 'running'):
                issue('bad', 'stale:low', 'No robot state (master_low_status)')
        elif isinstance(low, dict):
            servos = []
            for i, s in enumerate(low.get('servos') or []):
                name = SERVO_NAMES[i] if i < len(SERVO_NAMES) else f'servo {i}'
                t_lvl = self._hyst(f'servo_t:{i}', s.get('temp'), *SERVO_TEMP)
                v = s.get('volt')
                v_lvl = self._hyst(f'servo_v:{i}', v if v else None, *SERVO_VOLT,
                                   below=True, band=SERVO_VOLT_BAND)
                flags = [b for k, b in enumerate(SERVO_STATUS_BITS)
                         if int(s.get('status') or 0) & (1 << k)]
                lvl = max((t_lvl, v_lvl, 'warn' if flags else 'ok'), key=RANK.get)
                if t_lvl != 'ok':
                    issue(t_lvl, f'servo_t:{i}', f'{name} servo at {s.get("temp")} C')
                if v_lvl != 'ok':
                    issue(v_lvl, f'servo_v:{i}', f'{name} servo at {v:.1f} V')
                if flags:
                    issue('warn', f'servo_s:{i}', f'{name} servo reports {", ".join(flags)}')
                servos.append(dict(s, name=name, level=lvl, flags=flags))
            b = low.get('back') or {}
            err = BACK_ERRORS.get(b.get('error_code', 0), f'error {b.get("error_code")}')
            if b.get('fault_latched'):
                issue('bad', 'back:fault', f'Back fault latched{": " + err if err else ""}')
            elif err:
                issue('warn', 'back:error', f'Back reports {err}')
            if b and not b.get('calibrated'):
                issue('warn', 'back:cal', 'Back not calibrated')
            bt = self._hyst('back_t', b.get('board_temp'), *BOARD_TEMP)
            if bt != 'ok':
                issue(bt, 'back_t', f'Back board at {b.get("board_temp")} C')
            back = dict(b, error=err)
            imu = low.get('imu')
            if imu and not imu.get('streaming'):
                issue('warn', 'imu', 'IMU sends all zeros (no BNO085 data)')

        base = None
        mec = self.get('mecanum')
        if isinstance(mec, dict) and not self.silent('mecanum', now):
            mt = self._hyst('drive_t', mec.get('board_temp'), *BOARD_TEMP)
            if mt != 'ok':
                issue(mt, 'drive_t', f'Drive board at {mec.get("board_temp")} C')
            base = dict(mec)
            if isinstance(low, dict):
                base['cmd'] = low.get('cmd')
                base['cur'] = low.get('cur')

        # --- Jetson
        jet = self.get('jetson')
        jetson = None
        if isinstance(jet, dict) and not self.silent('jetson', now):
            jetson = dict(jet)
            for k, label in (('cpu_temp', 'CPU'), ('gpu_temp', 'GPU')):
                lvl = self._hyst(k, jet.get(k), *JETSON_TEMP)
                if lvl != 'ok':
                    issue(lvl, k, f'{label} at {jet.get(k):.0f} C')
            if jet.get('power_mode') and jet['power_mode'] != 'MAXN':
                issue('warn', 'power_mode', f'Power mode {jet["power_mode"]}, not MAXN')
            lvl = self._hyst('disk', jet.get('disk_pct'), *DISK_PCT)
            if lvl != 'ok':
                issue(lvl, 'disk', f'Disk {jet.get("disk_pct"):.0f}% full')
            if jet.get('wifi_connected') and jet.get('wifi_dbm') is not None \
                    and jet['wifi_dbm'] < WIFI_DBM:
                issue('warn', 'wifi', f'Weak Wi-Fi ({jet["wifi_dbm"]} dBm)')
        elif self.silent('jetson', now) and groups.get('hw') in (None, 'running'):
            issue('warn', 'stale:jetson', 'No Jetson stats')

        if memory:
            avail = memory.get('available_gb')
            lvl = self._hyst('mem', avail, *MEM_AVAILABLE_GB, below=True,
                             band=MEM_BAND_GB)
            if lvl != 'ok':
                issue(lvl, 'mem', f'Only {avail:.1f} GB of memory available')
            if (memory.get('swap_used_gb') or 0) > SWAP_USED_GB:
                issue('warn', 'swap', f'{memory["swap_used_gb"]:.1f} GB swapped out')

        # --- agent and conversation
        agent = None
        ag = self.get('agent')
        agent_group = groups.get('agent')
        if agent_group not in (None, 'running'):
            agent = {'group': agent_group}
        else:
            agent = {'group': agent_group or 'unknown'}
            if isinstance(ag, dict) and not self.silent('agent', now):
                agent.update({k: ag.get(k) for k in (
                    'task', 'policy', 'plan', 'head', 'holding', 'watches', 'timers',
                    'recent', 'turn', 'speaking')})
            elif self.silent('agent', now) and agent_group == 'running':
                issue('warn', 'stale:agent', 'The agent says nothing (agent/activity)')
            llm = self.get('llm_ready')
            agent['llm_ready'] = llm
            if llm is False and agent_group == 'running':
                issue('warn', 'llm', 'LLM not ready')
            agent['conversation_open'] = self.get('conversation_open')
            agent['generating'] = self.get('generating')
            agent['speaking'] = self.get('speaking') or agent.get('speaking')
            agent['vad'] = self.get('vad')
            heard = self.get('heard')
            if isinstance(heard, dict):
                agent['heard'] = dict(heard, ago=self.age('heard', now))
            said = self.get('said')
            if said:
                agent['said'] = {'text': said, 'ago': self.age('said', now)}

        # --- GR00T
        gs = self.get('groot')
        groot = {'group': groups.get('groot'), 'server': groups.get('groot_server'),
                 'ready': self.get('groot_ready')}
        if isinstance(gs, dict) and not self.silent('groot', now):
            zmq = gs.get('zmq') or {}
            groot.update(state=gs.get('state'), active=gs.get('active'), task=gs.get('task'),
                         run_s=gs.get('run_s'), connected=zmq.get('connected'),
                         latency_ms=zmq.get('average_latency_ms'),
                         failures=zmq.get('consecutive_failures'))
            if gs.get('active') and zmq.get('consecutive_failures'):
                issue('warn', 'groot:zmq', f'GR00T server not answering '
                                           f'({zmq["consecutive_failures"]} failures)')
        elif self.silent('groot', now) and groups.get('groot') == 'running':
            issue('warn', 'stale:groot', 'groot_client says nothing')
        tk = self.get('takeover')
        if isinstance(tk, dict):
            groot['takeover'] = dict(tk, ago=self.age('takeover', now))

        # --- nav
        loc = self.get('localization')
        nav = {'group': groups.get('nav'), 'room': self.get('room'),
               'goal': self.get('nav_goal')}
        if groups.get('nav') in (None, 'running') and isinstance(loc, dict):
            nav['localization'] = loc
            if loc.get('state') in ('lost', 'moved'):
                issue('warn', 'loc', f'Lost: {loc.get("why") or loc.get("state")}'
                      if loc.get('state') == 'lost' else 'Being carried (localization: moved)')

        # --- gestures, recording, gpu mode
        gesture = None
        g = self.get('gesture')
        if isinstance(g, dict):
            gesture = {k: g.get(k) for k in ('playing', 'postures', 'limp')}
            r = g.get('refused')
            if isinstance(r, dict) and r.get('at') and now - r['at'] < REFUSAL_RECENT_S:
                gesture['refused'] = r
        rec = self.get('recording')
        gm = self.get('gpu_mode')

        # --- activity and verdict
        activity = self.activity(estop, bringup, owners, agent, groot, nav, gesture, rec)
        issues.sort(key=lambda i: (-RANK[i['level']], i['since']))
        keys = {i['key'] for i in issues}
        for k in list(self.issue_since):
            if k not in keys:
                del self.issue_since[k]
        level = issues[0]['level'] if issues else 'ok'
        headline = issues[0]['text'] if issues and level == 'bad' else activity['text']

        ages = {k: self.age(k, now) for k in self.inputs}
        return {
            'stamp': now, 'level': level, 'headline': headline, 'activity': activity,
            'issues': issues, 'events': list(self.events)[-self.events_kept:],
            'bringup': bringup, 'estop': estop, 'owners': owners,
            'agent': agent, 'groot': groot, 'nav': nav, 'gesture': gesture,
            'recording': rec, 'gpu_mode': gm if isinstance(gm, dict) else None,
            'picos': picos, 'servos': servos, 'back': back, 'imu': imu, 'base': base,
            'jetson': jetson, 'memory': memory, 'services': services, 'ages': ages,
        }

    @staticmethod
    def activity(estop, bringup, owners, agent, groot, nav, gesture, rec) -> dict:
        """Say what he is doing, the most telling first."""
        owners = owners or {}
        users = {}
        for part, src in owners.items():
            if src:
                users.setdefault(src, []).append(part)
        recording = ' (recording)' if str(rec or '').upper() not in ('', 'STOPPED', 'NONE') else ''
        if estop:
            return {'kind': 'estop', 'text': 'E-stopped'}
        if bringup in ('initializing', 'waiting_groot') or 'init' in users:
            return {'kind': 'startup', 'text': 'Starting up'}
        for src, label in (('tool', 'Servo Tool'), ('editor', 'Gesture Editor')):
            if src in users:
                return {'kind': src, 'text': f'{label} has the {parts_list(users[src])}'}
        if 'vr' in users:
            return {'kind': 'vr', 'text': 'VR teleop' + recording}
        task = (agent or {}).get('task')
        if task:
            stage = f': {task["stage"]}' if task.get('stage') else ''
            return {'kind': 'task', 'text': f'{task["what"]}{stage}'}
        if (groot or {}).get('active'):
            return {'kind': 'groot', 'text': f'GR00T: {groot.get("task") or "?"}' + recording}
        if 'joy' in users:
            return {'kind': 'drive', 'text': 'Driven by joystick'}
        loc = ((nav or {}).get('localization') or {}).get('state')
        if loc in ('checking', 'looking'):
            return {'kind': 'nav', 'text': 'Finding out where he is'}
        if owners.get('base') == 'nav' or (nav or {}).get('goal'):
            return {'kind': 'nav', 'text': 'Driving (Nav2)'}
        playing = (gesture or {}).get('playing') or []
        if playing:
            return {'kind': 'gesture', 'text': f'Gesture: {", ".join(map(str, playing))}'}
        a = agent or {}
        if a.get('speaking'):
            return {'kind': 'talk', 'text': 'Talking'}
        if a.get('generating') or a.get('turn'):
            return {'kind': 'talk', 'text': 'Thinking'}
        if a.get('conversation_open'):
            return {'kind': 'talk', 'text': 'Listening'}
        return {'kind': 'idle', 'text': 'Idle' + recording}


def group_state(g: dict) -> str:
    active, sub = g.get('active'), g.get('sub')
    if active == 'active':
        return 'done' if sub == 'exited' else 'running'
    if active == 'failed':
        return 'failed'
    if active in ('activating', 'reloading'):
        return 'starting'
    if active == 'deactivating':
        return 'stopping'
    return 'stopped'


def ago(seconds: float) -> str:
    s = max(0, int(round(seconds)))
    if s < 60:
        return f'{s} s'
    if s < 3600:
        return f'{s // 60} min'
    return f'{s // 3600} h {s % 3600 // 60} min'


def read_meminfo(path: str = '/proc/meminfo') -> Optional[dict]:
    """MemAvailable, not MemFree: page cache is memory the kernel gives back."""
    try:
        with open(path) as f:
            kb = {line.split(':')[0]: int(line.split()[1]) for line in f if ':' in line}
    except (OSError, ValueError, IndexError):
        return None
    gb = 1024.0 * 1024.0
    return {'total_gb': round(kb.get('MemTotal', 0) / gb, 1),
            'available_gb': round(kb.get('MemAvailable', 0) / gb, 1),
            'swap_total_gb': round(kb.get('SwapTotal', 0) / gb, 1),
            'swap_used_gb': round((kb.get('SwapTotal', 0) - kb.get('SwapFree', 0)) / gb, 1)}


# ---------------------------------------------------------------------- ROS

def low_summary(msg) -> dict:
    """Keep the parts of RobotLowState the panel shows."""
    b = msg.back_state
    g = b.imu
    return {
        'servos': [{'enabled': bool(s.enabled), 'temp': int(s.current_temperature),
                    'volt': round(float(s.current_voltage), 2),
                    'load': round(float(s.current_load), 1),
                    'current': round(float(s.current_current), 2),
                    'status': int(s.servo_status), 'moving': bool(s.is_moving),
                    'pos': round(float(s.current_location), 3)}
                   for s in msg.servo_state],
        'back': {'calibrated': bool(b.is_calibrated), 'fault_latched': bool(b.fault_latched),
                 'error_code': int(b.error_code), 'stall_count': int(b.stall_count),
                 'position': round(float(b.current_position), 3),
                 'board_temp': int(b.board_temp), 'limit': bool(b.limit_switch_triggered),
                 'moving': bool(b.is_moving)},
        'imu': {'streaming': any((g.linear_acceleration_x, g.linear_acceleration_y,
                                  g.linear_acceleration_z)),
                'reliable': bool(g.orientation_reliable)},
        'cmd': [round(msg.command_cmd_vel.linear.x, 3), round(msg.command_cmd_vel.linear.y, 3),
                round(msg.command_cmd_vel.angular.z, 3)],
        'cur': [round(msg.current_cmd_vel.linear.x, 3), round(msg.current_cmd_vel.linear.y, 3),
                round(msg.current_cmd_vel.angular.z, 3)],
    }


def jetson_summary(m) -> dict:
    return {
        'model': m.jetson_model, 'cpu_pct': round(m.cpu_usage_percent),
        'gpu_pct': round(m.gpu_usage_percent), 'cpu_temp': round(m.cpu_temp, 1),
        'gpu_temp': round(m.gpu_temp, 1), 'power_w': round(m.power_draw_watts, 1),
        'power_mode': m.power_mode, 'disk_pct': round(m.disk_usage_percent, 1),
        'disk_free_gb': round(m.disk_free_gb, 1), 'fan_pct': round(m.fan_speed_percent),
        'wifi_connected': bool(m.wifi_connected), 'wifi_ssid': m.wifi_ssid,
        'wifi_dbm': int(m.wifi_signal_dbm) if m.wifi_connected else None,
        'wifi_pct': int(m.wifi_signal_percent), 'uptime_s': round(m.uptime_seconds),
        'load_1m': round(m.load_avg_1min, 2),
    }


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from std_msgs.msg import Bool, String
    from rcl_interfaces.msg import Log
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from alfie_msgs.msg import ASRResult, JetsonState, MecanumState, RobotLowState, Speaking

    from alfie_bringup.spin import spin

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST)
    volatile = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    active_goal = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                   GoalStatus.STATUS_CANCELING)

    class HealthMonitor(Node):
        def __init__(self):
            super().__init__('health_monitor')
            self.declare_parameter('period_s', 1.0)
            self.declare_parameter('events_kept', 80)
            self.health = Health(int(self.get_parameter('events_kept').value))
            self.latest: Dict[str, Any] = {}     # high-rate inputs, read at the tick
            self.pub = self.create_publisher(String, 'status', latched)
            self._sent_estop = None

            def put(key, conv):
                return lambda m: self.health.put(key, conv(m), time.time())

            sub = self.create_subscription
            sub(String, 'services/status', put('services', lambda m: loads(m.data)), latched)
            sub(Bool, 'estop_state', self._on_estop, latched)
            sub(String, 'bringup/state', put('bringup', lambda m: m.data), latched)
            sub(String, 'mux/state', put('mux', lambda m: loads(m.data)), latched)
            sub(String, 'low/pico_links', put('picos', lambda m: loads(m.data)), latched)
            sub(String, 'agent/activity', put('agent', lambda m: loads(m.data)), latched)
            sub(Bool, 'conversation/open', put('conversation_open', lambda m: m.data), latched)
            sub(Bool, 'llm/ready', put('llm_ready', lambda m: m.data), latched)
            sub(Bool, 'generating', put('generating', lambda m: m.data), volatile)
            sub(Speaking, 'speaking', put('speaking', lambda m: m.is_speaking), volatile)
            sub(Bool, 'vad/speech', put('vad', lambda m: m.data), volatile)
            sub(ASRResult, 'asrresult', put('heard', lambda m: {
                'text': m.asrresult, 'speaker': m.speaker}), volatile)
            sub(String, 'tts/spoken', put('said', lambda m: m.data), reliable)
            sub(String, 'groot_client/status', put('groot', lambda m: literal(m.data)), volatile)
            sub(Bool, 'groot_client/ready', put('groot_ready', lambda m: m.data), latched)
            sub(String, 'groot/takeover', put('takeover', lambda m: loads(m.data)), latched)
            sub(String, 'nav/localization', put('localization', lambda m: loads(m.data)), latched)
            sub(String, 'room', put('room', lambda m: m.data), latched)
            sub(GoalStatusArray, 'nav/navigate_to_pose/_action/status',
                put('nav_goal', lambda m: any(s.status in active_goal for s in m.status_list)),
                latched)
            sub(String, 'gesture/status', put('gesture', lambda m: loads(m.data)), latched)
            sub(String, 'recording/status', put('recording', lambda m: m.data), volatile)
            sub(String, 'gpu/mode', put('gpu_mode', lambda m: loads(m.data)), latched)
            sub(RobotLowState, 'robotlowstate', self._keep('low'), qos_profile_sensor_data)
            sub(JetsonState, 'low/jetsonstate', self._keep('jetson'), qos_profile_sensor_data)
            sub(MecanumState, 'low/mecanumstate', self._keep('mecanum'), qos_profile_sensor_data)
            sub(Log, '/rosout', self._on_log, QoSProfile(
                depth=100, reliability=ReliabilityPolicy.RELIABLE))

            self.create_timer(float(self.get_parameter('period_s').value), self._tick)
            self.get_logger().info('health_monitor: publishing status')

        def _keep(self, key):
            def cb(msg):
                self.latest[key] = (time.time(), msg)
            return cb

        def _on_estop(self, msg):
            self.health.put('estop', bool(msg.data), time.time())
            if bool(msg.data) != self._sent_estop:
                self._tick()             # an e-stop shows at once, not next second

        def _on_log(self, msg):
            if msg.level >= Log.WARN and msg.name != self.get_fully_qualified_name().lstrip('/') \
                    and msg.name != self.get_name():
                self.health.log(time.time(), msg.level, msg.name, msg.msg)

        def _tick(self):
            now = time.time()
            for key, conv in (('low', low_summary), ('jetson', jetson_summary),
                              ('mecanum', lambda m: {'board_temp': int(m.board_temp),
                                                     'vx': round(m.vx, 3), 'vy': round(m.vy, 3),
                                                     'wz': round(m.wz, 3)})):
                got = self.latest.pop(key, None)
                if got is not None:
                    try:
                        self.health.inputs[key] = (got[0], conv(got[1]))
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().warn(f'{key}: {e}', throttle_duration_sec=60.0)
            snap = self.health.snapshot(now, read_meminfo())
            self._sent_estop = snap['estop']
            self.pub.publish(String(data=json.dumps(snap, default=str)))

    rclpy.init(args=args)
    node = HealthMonitor()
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
