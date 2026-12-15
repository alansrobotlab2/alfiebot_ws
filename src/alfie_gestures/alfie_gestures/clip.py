"""
clip — the gesture clip format: load, save, check its shape, mirror. No ROS.

A clip is one YAML file in the library (``clips/<name>.yaml``):

    name: wave
    description: Wave hello or goodbye with the right hand.
    tags: [social, greeting]
    spoken: true          # the agent may put <g:wave> in a reply
    end: start            # arms finish in: start (the posture they began in),
                          # folded or hanging
    while_driving: false  # may play while the base is moving
    lead: 0.6             # optional: seconds to reach the first key (it is
                          # never faster than the joints' top speed allows)
    return: 0.8           # optional: seconds back to rest after the last key
    tracks:
      right_arm:          # absolute joint angles, ArmCmd order (rad)
        keys:
          - {t: 0.0, q: [0.0, -0.3, -1.4, 0.2, 0.0, 0.3]}
          - {t: 0.4, q: [...], ease: smooth}
      head:               # relative: offsets from the gaze when it starts
        relative: true
        keys: [{t: 0.0, q: [0.0, -0.1, 0.15]}]
      back:               # relative: offset from the height when it starts (m)
        relative: true
        keys: [{t: 0.6, q: [0.01]}]
      eyes:               # absolute PWM duty
        keys: [{t: 0.0, q: [4, 4]}]

Key times are seconds from the first key; the player adds a lead-in from
wherever the robot is to the first key and a return to rest after the last.

``ease`` says how a key is reached from the key before it:
    smooth  (default) a curve through the keys: it keeps moving through a key
            that sits between its neighbours and stops on one that is a peak
            (monotone cubic, so it never overshoots a key)
    ease    stop on this key (zero velocity)
    linear  constant speed from the previous key
    step    hold the previous value, jump at this key's time (eyes)
Arms default to absolute and head / back to relative; ``relative`` overrides.
"""
import copy
import json
import re

import yaml

from alfie_gestures import model as M

EASES = ('smooth', 'ease', 'linear', 'step')
ENDS = ('start', 'folded', 'hanging')
DEFAULT_RELATIVE = {'left_arm': False, 'right_arm': False, 'head': True,
                    'back': True, 'eyes': False}
NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_]{0,40}$')
# gesture/play commands, not clips: a clip by one of these names never plays
RESERVED = ('stop',)


class ClipError(ValueError):
    pass


def _f(v, what):
    try:
        return float(v)
    except (TypeError, ValueError):
        raise ClipError(f'{what}: not a number: {v!r}')


def normalize(raw, name=None):
    """A clip dict with every field present and checked, keys sorted by time.

    Raises ClipError on anything malformed (unknown track, wrong number of
    joints, bad ease)."""
    if not isinstance(raw, dict):
        raise ClipError('a clip is a mapping')
    c = {
        'name': str(raw.get('name') or name or '').strip(),
        'description': str(raw.get('description') or '').strip(),
        'tags': [str(t) for t in (raw.get('tags') or [])],
        'spoken': bool(raw.get('spoken', False)),
        'end': str(raw.get('end') or 'start'),
        'while_driving': bool(raw.get('while_driving', False)),
        'lead': None if raw.get('lead') is None else max(0.0, _f(raw.get('lead'), 'lead')),
        'return': None if raw.get('return') is None else max(0.0, _f(raw.get('return'), 'return')),
        'tracks': {},
    }
    if not NAME_RE.match(c['name']):
        raise ClipError(f'bad clip name {c["name"]!r}: lowercase letters, digits, _')
    if c['name'] in RESERVED:
        raise ClipError(f'{c["name"]!r} is a gesture/play command, not a clip name')
    if c['end'] not in ENDS:
        raise ClipError(f'end must be one of {ENDS}')
    tracks = raw.get('tracks') or {}
    if not isinstance(tracks, dict):
        raise ClipError('tracks is a mapping')
    for track, spec in tracks.items():
        if track not in M.TRACKS:
            raise ClipError(f'unknown track {track!r} (tracks: {", ".join(M.TRACKS)})')
        spec = spec or {}
        keys = []
        for i, k in enumerate(spec.get('keys') or []):
            q = k.get('q')
            if not isinstance(q, (list, tuple)) or len(q) != M.TRACK_SIZE[track]:
                raise ClipError(f'{track} key {i}: q needs {M.TRACK_SIZE[track]} values')
            ease = str(k.get('ease') or 'smooth')
            if ease not in EASES:
                raise ClipError(f'{track} key {i}: ease must be one of {EASES}')
            keys.append({'t': _f(k.get('t', 0.0), f'{track} key {i} t'),
                         'q': [_f(v, f'{track} key {i} q') for v in q],
                         'ease': ease})
        if not keys:
            continue
        keys.sort(key=lambda k: k['t'])
        if keys[0]['t'] < 0:
            raise ClipError(f'{track}: key times start at 0')
        for a, b in zip(keys, keys[1:]):
            if b['t'] - a['t'] < 0.02:
                raise ClipError(f'{track}: two keys at {b["t"]:.2f} s (keys must be '
                                '0.02 s apart or more)')
        c['tracks'][track] = {
            'relative': bool(spec.get('relative', DEFAULT_RELATIVE[track])),
            'keys': keys,
        }
    for track in M.ARMS:
        if c['tracks'].get(track, {}).get('relative'):
            raise ClipError(f'{track}: arm tracks are absolute')
    return c


def length(clip):
    """Seconds from the first key to the last, over all tracks."""
    return max((tr['keys'][-1]['t'] for tr in clip['tracks'].values()), default=0.0)


def uses_arms(clip):
    return any(t in clip['tracks'] for t in M.ARMS)


def mirrored(clip):
    """The clip done with the other hand: arm tracks swap and mirror, the
    head turns the other way, the eyes swap."""
    out = copy.deepcopy(clip)
    tracks = {}
    for track, spec in clip['tracks'].items():
        dest = M.other_arm(track) if track in M.ARMS else track
        spec = copy.deepcopy(spec)
        for k in spec['keys']:
            k['q'] = [float(v) for v in M.mirror_track(track, k['q'])]
        tracks[dest] = spec
    out['tracks'] = tracks
    return out


def to_yaml(clip):
    """Compact, diff-friendly YAML: one flow mapping per key."""
    c = normalize(clip)
    lines = [f'name: {c["name"]}',
             f'description: {json.dumps(c["description"])}',
             f'tags: [{", ".join(c["tags"])}]',
             f'spoken: {str(c["spoken"]).lower()}',
             f'end: {c["end"]}',
             f'while_driving: {str(c["while_driving"]).lower()}']
    for k in ('lead', 'return'):
        if c[k] is not None:
            lines.append(f'{k}: {c[k]:g}')
    lines.append('tracks:')
    for track in M.TRACKS:
        spec = c['tracks'].get(track)
        if not spec:
            continue
        lines.append(f'  {track}:')
        if spec['relative'] != DEFAULT_RELATIVE[track]:
            lines.append(f'    relative: {str(spec["relative"]).lower()}')
        lines.append('    keys:')
        digits = 0 if track == 'eyes' else 4
        for k in spec['keys']:
            q = ', '.join(f'{v:.{digits}f}' for v in k['q'])
            ease = '' if k['ease'] == 'smooth' else f', ease: {k["ease"]}'
            lines.append(f'      - {{t: {k["t"]:.3f}, q: [{q}]{ease}}}')
    return '\n'.join(lines) + '\n'


def load(path):
    with open(path) as f:
        raw = yaml.safe_load(f) or {}
    return normalize(raw)
