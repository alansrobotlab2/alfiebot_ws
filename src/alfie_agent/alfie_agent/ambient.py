"""
ambient — what is around Alfie, as one short line on each turn.

The agent runs a NanoOWL detection with `AMBIENT_PROMPT` in the background when
a conversation opens and after each turn (never on the turn's own path, never
during a GR00T run), and `line()` turns the latest snapshot, plus the room
alfie_room last identified, into e.g.

    (Around you: a laptop ahead, 2 chairs to your left; room: kitchen, identified 4 min ago.)

People are left out (faces have their own `(Seeing: ...)` line). A snapshot
older than `max_age_s` is dropped rather than described: the head moves, and a
stale "to your left" is worse than nothing.
"""
import collections
import threading
import time

# Household things worth knowing are nearby. OWL-ViT scores each query against
# the whole frame, so a short list of concrete nouns works best.
AMBIENT_PROMPT = ('a cup, a mug, a bottle, a soda can, a phone, a laptop, a book, '
                  'a chair, a couch, a table, a television, a dog, a cat, a plant, '
                  'a bag, a remote control, keys, a trash can')

_SKIP_LABELS = {'a person', 'a face', 'a hand'}


def where(cx):
    """Where in view a normalized image x is, in words."""
    if cx < 0.34:
        return 'to your left'
    if cx > 0.66:
        return 'to your right'
    return 'ahead'


def _plural(label, n):
    noun = label
    for art in ('a ', 'an '):
        if noun.startswith(art):
            noun = noun[len(art):]
            break
    if n == 1:
        return label
    if noun.endswith(('ss', 'x', 'ch', 'sh')):
        return f'{n} {noun}es'
    if noun.endswith('s'):          # already plural ('keys')
        return f'{n} {noun}'
    return f'{n} {noun}s'


def describe(detections, max_items=6):
    """'a laptop ahead, 2 chairs to your left' from snapshot detections."""
    groups = collections.OrderedDict()
    for d in sorted(detections, key=lambda d: -float(d.get('score', 0.0))):
        label = (d.get('label') or '').strip()
        if not label or label in _SKIP_LABELS:
            continue
        cx = (float(d.get('x0', 0.0)) + float(d.get('x1', 0.0))) / 2.0
        groups.setdefault((label, where(cx)), 0)
        groups[(label, where(cx))] += 1
    parts = [f'{_plural(label, n)} {where}' for (label, where), n in groups.items()]
    return ', '.join(parts[:max_items])


class Ambient:

    def __init__(self, detect, *, threshold=0.2, max_age_s=90.0, min_gap_s=20.0,
                 room_max_age_s=4 * 3600.0, allowed=lambda: True, log=None):
        self._detect = detect            # (prompt, threshold) -> snapshot dict
        self.threshold = threshold
        self.max_age_s = max_age_s
        self.min_gap_s = min_gap_s
        self.room_max_age_s = room_max_age_s
        self._allowed = allowed
        self._log = log or (lambda text: None)
        self._lock = threading.Lock()
        self._scene = None               # (monotonic time, text)
        self._room = None                # (monotonic time, name)
        self._busy = False
        self._last_try = -1e9

    def set_room(self, name, now=None):
        name = (name or '').strip()
        with self._lock:
            self._room = (time.monotonic() if now is None else now,
                          '' if name == 'unknown' else name)

    def refresh(self):
        """Start a background scan unless one is running or ran recently."""
        now = time.monotonic()
        with self._lock:
            if self._busy or now - self._last_try < self.min_gap_s:
                return False
            self._busy, self._last_try = True, now
        threading.Thread(target=self._scan, daemon=True).start()
        return True

    def _scan(self):
        try:
            if not self._allowed():
                return
            snap = self._detect(AMBIENT_PROMPT, self.threshold)
            if not isinstance(snap, dict) or snap.get('error'):
                self._log(f"ambient scan unavailable: {(snap or {}).get('error')}")
                return
            text = describe(snap.get('detections', []))
            with self._lock:
                self._scene = (time.monotonic(), text)
            self._log(f'ambient: {text or "nothing listed"}')
        except Exception as e:   # ambient context is best-effort
            self._log(f'ambient scan failed: {e}')
        finally:
            with self._lock:
                self._busy = False

    def line(self, now=None):
        """The per-turn line, or '' when nothing fresh is known."""
        now = time.monotonic() if now is None else now
        with self._lock:
            scene, room = self._scene, self._room
        parts = []
        if scene and now - scene[0] <= self.max_age_s and scene[1]:
            parts.append(f'Around you: {scene[1]}')
        if room and room[1] and now - room[0] <= self.room_max_age_s:
            mins = int((now - room[0]) // 60)
            age = 'just now' if mins < 1 else (
                f'{mins} min ago' if mins < 120 else f'{mins // 60} h ago')
            parts.append(f'room: {room[1]}, identified {age}')
        return f'({"; ".join(parts)}.)' if parts else ''
