"""
trajectory — turn a clip into the joint commands the robot follows, and
check them. No ROS here: the editor's preview, its play-on-robot and the
runtime gesture node all go through ``plan`` (``build`` + ``check``), so what
the editor shows is what runs.

A plan has three parts on one clock:

    lead-in  every track moves from where the robot is to the clip's first
             key
    clip     the keys, interpolated (see clip.py for the eases)
    return   arms go to their end posture, head and back back to where they
             started. Eyes don't return: the gesture node stops publishing
             them and the idle glow resumes.

In the lead-in and the return an arm's wrist travels on a straight line
(handpath.py), so a hand raised from hanging rises along the body instead of
swinging out in front. How straight, and how the move speeds up and slows
down, are the two settings in config/planner.yaml (``settings``). A move is
timed by its joint travel: it takes the clip's ``lead`` / ``return`` or, if
the joints can't do that, as long as their top speed needs (at LEAD_SPEED /
RETURN_SPEED when the clip gives no time).

Values are clamped to the joint limits; ``check`` reports every place the
clip asked for more (limits, speed, collisions, floor), as time intervals.
"""
import math
import os

import numpy as np
import yaml

from alfie_gestures import clip as C
from alfie_gestures import handpath as HP
from alfie_gestures import model as M

DT = 0.02                       # s, = command_mux forward rate (50 Hz)
LEAD_SPEED = {'left_arm': 1.5, 'right_arm': 1.5, 'head': 1.5, 'back': 0.04, 'eyes': 1e9}
RETURN_SPEED = {'left_arm': 1.2, 'right_arm': 1.2, 'head': 1.2, 'back': 0.04, 'eyes': 1e9}
MIN_LEAD_S = 0.3
MIN_RETURN_S = 0.4
MJ_PEAK = 1.875                 # peak / mean speed of a minimum-jerk move
BRISK_RAMP = 0.25               # share of a brisk move spent speeding up (and slowing down)
# How a lead-in or return speeds up and slows down, and its peak / mean speed:
# the higher the peak, the longer a move the joints' top speed limits takes
PROFILE_PEAK = {'smooth': MJ_PEAK, 'brisk': 1.0 / (1.0 - BRISK_RAMP)}
PROFILES = tuple(PROFILE_PEAK)
SETTINGS = {'hand_line': 1.0, 'profile': 'smooth'}      # without config/planner.yaml


def default_postures_path():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, '..', 'config', 'postures.yaml'),):
        if os.path.isfile(p):
            return os.path.normpath(p)
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('alfie_gestures'), 'config', 'postures.yaml')
    except Exception:
        raise FileNotFoundError('alfie_gestures config/postures.yaml not found')


def default_planner_path():
    """config/planner.yaml: the source tree's (the nodes read it again when it
    changes, like the clips), else the installed copy; None without either."""
    here = os.path.dirname(os.path.abspath(__file__))
    for d in (os.path.join(here, '..', 'config'),
              os.path.expanduser('~/alfiebot_ws/src/alfie_gestures/config')):
        p = os.path.normpath(os.path.join(d, 'planner.yaml'))
        if os.path.isfile(p):
            return p
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('alfie_gestures'), 'config', 'planner.yaml')
        return p if os.path.isfile(p) else None
    except Exception:
        return None


_settings = {'path': False, 'mtime': None, 'values': dict(SETTINGS)}


def settings():
    """{'hand_line': 0..1, 'profile': one of PROFILES} from config/planner.yaml,
    read again when the file changes. A missing file, an unknown profile or a
    value that is not a number leaves the default."""
    st = _settings
    if st['path'] is False:
        st['path'] = default_planner_path()
    if st['path'] is None:
        return st['values']
    try:
        mtime = os.path.getmtime(st['path'])
    except OSError:
        return st['values']
    if mtime != st['mtime']:
        values = dict(SETTINGS)
        try:
            with open(st['path']) as f:
                cfg = yaml.safe_load(f) or {}
            if isinstance(cfg, dict):
                if cfg.get('profile') in PROFILES:
                    values['profile'] = cfg['profile']
                if isinstance(cfg.get('hand_line'), (int, float)):
                    values['hand_line'] = float(min(1.0, max(0.0, cfg['hand_line'])))
        except (OSError, yaml.YAMLError):
            pass
        st['values'], st['mtime'] = values, mtime
    return st['values']


class Postures:
    """The rest postures (config/postures.yaml) and which one an arm is in."""

    def __init__(self, path=None, collider=None):
        with open(path or default_postures_path()) as f:
            cfg = yaml.safe_load(f) or {}
        self.poses = {name: {t: np.asarray(p[t], float) for t in M.ARMS}
                      for name, p in (cfg.get('postures') or {}).items()}
        self.tol = float(cfg.get('classify_tol', 0.35))
        # Lowest back height (m) each posture is collision-free at, from the meshes
        self.min_back = {name: 0.0 for name in self.poses}
        if collider is not None:
            for name in self.poses:
                self.min_back[name] = self._min_back(collider, name)

    def _min_back(self, collider, name, margin=0.02):
        heights = np.round(np.arange(0.0, 0.3501, 0.005), 3)
        N = len(heights)
        pose = {t: np.tile(self.poses[name][t], (N, 1)) for t in M.ARMS}
        pose['back'] = heights[:, None]
        bad = np.zeros(N, bool)
        for h in collider.hits(pose):
            bad[h['i']] = True
        if not bad.any():
            return 0.0
        if bad.all():
            return float('inf')
        return float(min(0.35, heights[np.nonzero(bad)[0].max()] + margin))

    def names(self):
        return list(self.poses)

    def classify(self, track, q):
        """The posture ``q`` (one arm) is in, or None."""
        q = np.asarray(q, float)
        best = None
        for name, p in self.poses.items():
            err = np.max(np.abs(q[:3] - p[track][:3]))
            if err <= self.tol and (best is None or err < best[0]):
                best = (err, name)
        return best[1] if best else None

    def nearest(self, track, q, back=None):
        q = np.asarray(q, float)
        ok = [n for n in self.poses if back is None or back >= self.min_back[n]]
        return min(ok or list(self.poses),
                   key=lambda n: float(np.max(np.abs(q[:3] - self.poses[n][track][:3]))))

    def allowed(self, name, back):
        return back >= self.min_back.get(name, 0.0)


def _min_jerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


def _progress(tau, profile='smooth'):
    """How far along a lead-in or return is (0..1) at ``tau`` (0..1) of its time.
    smooth: minimum-jerk. brisk: speeds up over BRISK_RAMP of the time, holds
    its top speed, slows down over the same: quicker for the same top speed."""
    tau = np.clip(tau, 0.0, 1.0)
    if profile != 'brisk':
        return _min_jerk(tau)
    r, top = BRISK_RAMP, PROFILE_PEAK['brisk']
    x, y = tau / r, (1.0 - tau) / r
    return np.where(tau < r, top * r * (x ** 3 - 0.5 * x ** 4),
                    np.where(tau > 1.0 - r, 1.0 - top * r * (y ** 3 - 0.5 * y ** 4),
                             top * (tau - 0.5 * r)))


def mj_time(delta, vmax, minimum):
    d = float(np.max(np.abs(delta))) if np.size(delta) else 0.0
    return max(minimum, MJ_PEAK * d / vmax) if vmax < 1e8 else 0.0


def _move_time(dist, vmax, minimum, profile):
    """Seconds a move of ``dist`` (the busiest joint's travel) needs to stay
    under ``vmax`` with ``profile``; ``minimum`` at least."""
    return max(minimum, PROFILE_PEAK[profile] * dist / vmax) if vmax < 1e8 else 0.0


def _strengths(hand_line, default):
    """(lead-in, return) hand-line strengths from None (the setting), one
    number or a pair."""
    if hand_line is None:
        hand_line = default
    pair = tuple(hand_line) if isinstance(hand_line, (tuple, list)) else (hand_line, hand_line)
    return tuple(float(min(1.0, max(0.0, v))) for v in pair)


def _tangents(t, V, eases):
    """PCHIP tangents (n, k); zero on 'ease' keys, the ends and every peak."""
    n = len(t)
    m = np.zeros_like(V)
    if n < 3:
        return m
    h = np.diff(t)
    h = np.where(h <= 0, 1e-6, h)
    d = np.diff(V, axis=0) / h[:, None]
    for j in range(1, n - 1):
        if eases[j] != 'smooth':
            continue
        h0, h1, d0, d1 = h[j - 1], h[j], d[j - 1], d[j]
        same = (d0 * d1) > 0
        w1, w2 = 2 * h1 + h0, h1 + 2 * h0
        with np.errstate(divide='ignore', invalid='ignore'):
            mj = (w1 + w2) / (w1 / d0 + w2 / d1)
        m[j] = np.where(same, mj, 0.0)
    return m


def interpolate(t_keys, V, eases, t):
    """Values (len(t), k) of the keyed track at times ``t``. Holds the first
    key before it and the last after it."""
    t_keys = np.asarray(t_keys, float)
    V = np.asarray(V, float)
    t = np.asarray(t, float)
    out = np.empty((len(t), V.shape[1]))
    if len(t_keys) == 1:
        out[:] = V[0]
        return out
    m = _tangents(t_keys, V, eases)
    idx = np.clip(np.searchsorted(t_keys, t, side='right') - 1, 0, len(t_keys) - 2)
    t0, t1 = t_keys[idx], t_keys[idx + 1]
    h = np.maximum(t1 - t0, 1e-6)
    s = np.clip((t - t0) / h, 0.0, 1.0)[:, None]
    v0, v1 = V[idx], V[idx + 1]
    ease = np.array([eases[i + 1] for i in idx])
    s2, s3 = s * s, s * s * s
    herm = ((2 * s3 - 3 * s2 + 1) * v0 + (s3 - 2 * s2 + s) * h[:, None] * m[idx]
            + (-2 * s3 + 3 * s2) * v1 + (s3 - s2) * h[:, None] * m[idx + 1])
    lin = v0 + s * (v1 - v0)
    step = np.where(s >= 1.0, v1, v0)
    out[:] = herm
    out[ease == 'linear'] = lin[ease == 'linear']
    out[ease == 'step'] = step[ease == 'step']
    out[t <= t_keys[0]] = V[0]
    out[t >= t_keys[-1]] = V[-1]
    return out


class Plan:
    """Sampled commands for the tracks a clip drives."""

    def __init__(self):
        self.dt = DT
        self.t = np.zeros(0)
        self.tracks = {}        # track -> (N, k), clamped: what gets published
        self.raw = {}           # track -> (N, k), before clamping
        self.start = {}         # track -> (k,) the pose it started from
        self.lead = 0.0         # s, clip keys start here
        self.clip_end = 0.0     # s, last key; the return starts here
        self.duration = 0.0
        self.key_times = {}     # track -> [s] on the plan clock
        self.end_postures = {}  # arm -> posture name
        self.issues = []
        self.name = ''
        # How straight the arms' wrists travel in each part (0: joint by joint,
        # also when no arm's path needed straightening), and the speed profile
        self.hand_line = {'lead': 0.0, 'return': 0.0}
        self.profile = 'smooth'

    def sample(self, t):
        """Commands at plan time ``t`` (s), linear between samples."""
        if not len(self.t):
            return {}
        f = min(max(t / self.dt, 0.0), len(self.t) - 1.0)
        i = int(math.floor(f))
        j = min(i + 1, len(self.t) - 1)
        a = f - i
        return {tr: v[i] * (1 - a) + v[j] * a for tr, v in self.tracks.items()}

    def to_json(self, stride=1):
        return {
            'name': self.name,
            'dt': self.dt * stride,
            't': self.t[::stride].round(4).tolist(),
            'tracks': {k: v[::stride].round(5).tolist() for k, v in self.tracks.items()},
            'start': {k: np.asarray(v).round(5).tolist() for k, v in self.start.items()},
            'lead': self.lead, 'clip_end': self.clip_end, 'duration': self.duration,
            'key_times': self.key_times, 'end_postures': self.end_postures,
            'issues': self.issues,
            'hand_line': self.hand_line, 'profile': self.profile,
        }


def _arm_end(clip, track, start_q, postures, back_end, end_override):
    end = end_override or clip['end']
    if end == 'start':
        end = postures.classify(track, start_q) or postures.nearest(track, start_q, back_end)
    if not postures.allowed(end, back_end):
        end = postures.nearest(track, postures.poses[end][track], back_end)
    return end


def build(clip, start, robot, postures, speed=1.0, amplitude=1.0, end=None, dt=DT,
          only_return=False, base=None, hand_line=None, profile=None):
    """Plan ``clip`` from the measured pose ``start`` (track -> values; must
    hold both arms and the back, and every track the clip uses).

    ``speed`` scales time (2 = twice as fast), ``amplitude`` scales the
    relative tracks' offsets. ``end`` overrides the clip's end posture.
    ``only_return``: skip the keys, just go to rest (a stop).
    ``base`` (track -> values): what the relative keys are offsets from and
    where head / back return to, instead of ``start`` (the gesture node puts
    the back's rest height here: the lead-in then takes the back there).
    ``hand_line`` (0..1, or a (lead-in, return) pair) and ``profile`` override
    config/planner.yaml (``settings``)."""
    clip = C.normalize(clip)
    speed = max(0.2, min(3.0, float(speed)))
    cfg = settings()
    profile = profile if profile in PROFILES else cfg['profile']
    line = dict(zip(('lead', 'return'), _strengths(hand_line, cfg['hand_line'])))
    p = Plan()
    p.dt = dt
    p.name = clip['name']
    p.profile = profile
    start = {k: np.asarray(v, float).reshape(-1) for k, v in start.items()}
    base = dict(start, **{k: np.asarray(v, float).reshape(-1) for k, v in (base or {}).items()})
    tracks = dict(clip['tracks'])
    if only_return:
        tracks = {}
    # Absolute key values per track
    keyed = {}
    for track, spec in tracks.items():
        V = np.array([k['q'] for k in spec['keys']], float)
        if spec['relative']:
            V = base[track] + amplitude * V
        keyed[track] = (np.array([k['t'] for k in spec['keys']]) / speed, V,
                        [k['ease'] for k in spec['keys']])

    def move(part, track, q0, q1):
        """The way from q0 to q1 and its joint travel: an arm's wrist on a
        line (handpath), anything else straight there. (path or None, travel)"""
        if track not in M.ARMS:
            return None, (float(np.max(np.abs(q1 - q0))) if np.size(q1) else 0.0)
        path, on_line = HP.arm_path(HP.plane_for(robot, track), q0, q1, line[part])
        if on_line:
            p.hand_line[part] = line[part]
        cum = HP.travel(path)
        return (path, cum), float(cum[-1])

    # Lead-in: the clip's own time if it gives one (never faster than the
    # joints' top speed), else at LEAD_SPEED
    lead = 0.0
    lead_path = {}
    for track, (tk, V, _) in keyed.items():
        lead_path[track], dist = move('lead', track, start[track], V[0])
        if clip['lead'] is not None:
            need = max(clip['lead'] / speed, _move_time(dist, M.MAX_SPEED[track], 0.0, profile))
        else:
            need = _move_time(dist, LEAD_SPEED[track], MIN_LEAD_S, profile)
        lead = max(lead, need)
    clip_len = max((tk[-1] for tk, _, _ in keyed.values()), default=0.0)
    # Return targets: arms the clip moves (or all arms for only_return /
    # an end override), head / back back to the start
    back_end = float(base['back'][0])
    ret = {}
    for track in M.ARMS:
        if track in keyed or only_return:
            name = _arm_end(clip, track, start[track], postures, back_end, end)
            p.end_postures[track] = name
            ret[track] = postures.poses[name][track].copy()
            # keep the gripper where the clip (or the start) left it closed/open
            ret[track][M.GRIPPER] = 0.0
    for track in ('head', 'back'):
        if track in keyed:
            ret[track] = base[track].copy()
    ret_len = 0.0
    ret_path = {}
    for track, target in ret.items():
        last = keyed[track][1][-1] if track in keyed else start[track]
        ret_path[track], dist = move('return', track, last, target)
        if clip['return'] is not None and not only_return:
            need = max(clip['return'] / speed, _move_time(dist, M.MAX_SPEED[track], 0.0, profile))
        else:
            need = _move_time(dist, RETURN_SPEED[track], MIN_RETURN_S, profile)
        ret_len = max(ret_len, need)
    if not keyed and not ret:
        return p
    if not keyed:
        lead = 0.0
    total = lead + clip_len + ret_len
    n = int(math.ceil(total / dt)) + 1
    t = np.arange(n) * dt
    p.t, p.lead, p.clip_end, p.duration = t, lead, lead + clip_len, t[-1]
    for track in set(keyed) | set(ret):
        k = M.TRACK_SIZE[track]
        out = np.empty((n, k))
        s0 = start[track]
        if track in keyed:
            tk, V, eases = keyed[track]
            p.key_times[track] = (tk + lead).round(4).tolist()
            body = interpolate(tk + lead, V, eases, t)
            # lead-in: from start to the first key
            a = _progress(t / lead, profile) if lead > 0 else np.ones(n)
            if lead_path[track] is not None:
                lead_part = HP.along(*lead_path[track], a)
            else:
                lead_part = s0 + a[:, None] * (V[0] - s0)
            out[:] = np.where((t < lead)[:, None], lead_part, body)
            last = V[-1]
        else:
            out[:] = s0
            last = s0
        if track in ret and ret_len > 0:
            r0 = lead + clip_len
            a = _progress((t - r0) / ret_len, profile)
            if ret_path[track] is not None:
                back_part = HP.along(*ret_path[track], a)
            else:
                back_part = last + a[:, None] * (ret[track] - last)
            out[:] = np.where((t >= r0)[:, None], back_part, out)
        p.raw[track] = out
        p.tracks[track] = robot.clamp(track, out)
        p.start[track] = base[track]     # where head / back go home to
    return p


def _intervals(idx, t):
    """Consecutive sample indices -> [(t0, t1)]."""
    idx = np.unique(np.asarray(idx, int))
    if not len(idx):
        return []
    out, s, prev = [], idx[0], idx[0]
    for i in idx[1:]:
        if i != prev + 1:
            out.append((float(t[s]), float(t[prev])))
            s = i
        prev = i
    out.append((float(t[s]), float(t[prev])))
    return out


def check(plan, robot, collider, start, stride=2):
    """Everything wrong with a plan: limits, speeds, collisions, floor.

    Returns [{'kind', 'track', 'what', 't0', 't1'}]; also stored on the plan."""
    issues = []
    t = plan.t
    for track, raw in plan.raw.items():
        lo, hi = robot.limits[track]
        over = np.nonzero(np.any((raw < lo - 1e-6) | (raw > hi + 1e-6), axis=1))[0]
        for t0, t1 in _intervals(over, t):
            joints = sorted({M.TRACK_JOINTS[track][j] for j in range(raw.shape[1])
                             if np.any((raw[:, j] < lo[j] - 1e-6) | (raw[:, j] > hi[j] + 1e-6))})
            issues.append({'kind': 'limit', 'track': track, 't0': t0, 't1': t1,
                           'what': f'{track} {", ".join(joints)} past its limit (clamped)'})
        if len(t) > 1 and np.isfinite(M.MAX_SPEED[track]):
            v = np.abs(np.diff(plan.tracks[track], axis=0)) / plan.dt
            fast = np.nonzero(np.any(v > M.MAX_SPEED[track] * 1.02, axis=1))[0]
            for t0, t1 in _intervals(fast, t):
                peak = float(v.max())
                unit = 'm/s' if track == 'back' else 'rad/s'
                issues.append({'kind': 'speed', 'track': track, 't0': t0, 't1': t1,
                               'what': f'{track} too fast ({peak:.2f} {unit}, '
                                       f'max {M.MAX_SPEED[track]:g})'})
    if collider is not None and len(t):
        sel = np.arange(0, len(t), stride)
        if sel[-1] != len(t) - 1:
            sel = np.append(sel, len(t) - 1)
        pose = {}
        for track in ('left_arm', 'right_arm', 'head', 'back'):
            if track in plan.tracks:
                pose[track] = plan.tracks[track][sel]
            else:
                pose[track] = np.tile(np.asarray(start[track], float), (len(sel), 1))
        seen = {}
        for h in collider.hits(pose):
            key = (h['kind'], h['what'])
            seen.setdefault(key, []).extend(sel[h['i']].tolist())
        for (kind, what), idx in seen.items():
            for t0, t1 in _intervals(idx, t):
                track = next((a for a in M.ARMS if what.startswith(M.SIDES[a])), None)
                issues.append({'kind': kind, 'track': track, 't0': t0, 't1': t1, 'what': what})
    issues.sort(key=lambda i: (i['t0'], i['kind']))
    plan.issues = issues
    return issues


def plan(clip, start, robot, postures, collider, stride=2, hand_line=None, **kw):
    """``build`` and ``check`` in one: what the gesture node and the editor
    play. A straightened lead-in or return that collides (a line from near
    the body to the head passes through it) is planned again at half the
    strength, then joint by joint, each part on its own, so a clip is refused
    only if it collides however the arms get there."""
    lead, ret = _strengths(hand_line, settings()['hand_line'])
    while True:
        p = build(clip, start, robot, postures, hand_line=(lead, ret), **kw)
        bad = blocking(check(p, robot, collider, start, stride=stride))
        again = False
        if p.hand_line['lead'] > 0 and any(i['t0'] < p.lead for i in bad):
            lead, again = _weaker(lead), True
        if p.hand_line['return'] > 0 and any(i['t1'] > p.clip_end for i in bad):
            ret, again = _weaker(ret), True
        if not again:
            return p


def _weaker(strength):
    return 0.5 * strength if strength > 0.5 else 0.0


def blocking(issues):
    """Issues that stop a clip from playing on the robot. A clamp or a speed
    the servos can't reach only makes it lag; a collision is refused."""
    return [i for i in issues if i['kind'] in ('body', 'arms', 'floor')]


def move_to(start, targets, robot, speeds=None, minimum=MIN_RETURN_S, dt=DT, name='move'):
    """A minimum-jerk move of each track in ``targets`` from ``start``, all
    arriving together (the slowest sets the time)."""
    speeds = speeds or RETURN_SPEED
    p = Plan()
    p.dt, p.name = dt, name
    if not targets:
        return p
    start = {k: np.asarray(v, float).reshape(-1) for k, v in start.items()}
    targets = {k: np.asarray(v, float).reshape(-1) for k, v in targets.items()}
    dur = max(mj_time(targets[k] - start[k], speeds[k], minimum) for k in targets)
    n = int(math.ceil(dur / dt)) + 1
    t = np.arange(n) * dt
    a = _min_jerk(t / dur)[:, None] if dur > 0 else np.ones((n, 1))
    p.t, p.duration, p.lead, p.clip_end = t, t[-1], 0.0, 0.0
    for k, target in targets.items():
        out = start[k] + a * (target - start[k])
        p.raw[k] = out
        p.tracks[k] = robot.clamp(k, out)
        p.start[k] = start[k]
    return p

