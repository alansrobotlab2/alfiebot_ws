"""
library — the gesture clips on disk. No ROS here.

Clips live in the source tree (``src/alfie_gestures/clips``), not in the
install space: the editor saves there and the gesture node reads there, so a
saved clip plays at once and goes into git with the code. Without a source
tree (an install-only image) the installed copy is read-only.
"""
import os
import threading

from alfie_gestures import clip as C

ENV = 'ALFIE_GESTURE_CLIPS'


def default_dir():
    """$ALFIE_GESTURE_CLIPS, else the source tree's clips/, else the installed copy."""
    env = os.environ.get(ENV)
    if env:
        return os.path.expanduser(env)
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.path.join(here, '..', 'clips'),
                  os.path.expanduser('~/alfiebot_ws/src/alfie_gestures/clips')]
    for c in candidates:
        c = os.path.normpath(c)
        if os.path.isdir(c) and os.access(c, os.W_OK) and '/install/' not in c:
            return c
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('alfie_gestures'), 'clips')
    except Exception:
        return os.path.normpath(candidates[0])


class Library:
    """Clips by name, reloaded when a file changes."""

    def __init__(self, directory=None):
        self.dir = directory or default_dir()
        self._lock = threading.Lock()
        self._cache = {}     # name -> (mtime, clip or ClipError)

    def _path(self, name):
        if not C.NAME_RE.match(name or ''):
            raise C.ClipError(f'bad clip name {name!r}')
        return os.path.join(self.dir, f'{name}.yaml')

    def names(self):
        try:
            files = sorted(f for f in os.listdir(self.dir) if f.endswith('.yaml'))
        except FileNotFoundError:
            return []
        return [f[:-5] for f in files]

    def get(self, name):
        """The clip, or raises KeyError (missing) / ClipError (malformed)."""
        path = self._path(name)
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            raise KeyError(name)
        with self._lock:
            hit = self._cache.get(name)
            if hit is None or hit[0] != mtime:
                try:
                    c = C.load(path)
                    if c['name'] != name:
                        c['name'] = name
                    hit = (mtime, c)
                except (C.ClipError, Exception) as e:  # noqa: BLE001 - yaml errors too
                    hit = (mtime, C.ClipError(f'{name}: {e}'))
                self._cache[name] = hit
        if isinstance(hit[1], Exception):
            raise hit[1]
        return hit[1]

    def all(self):
        """name -> clip for every clip that loads; name -> error text for the rest."""
        good, bad = {}, {}
        for n in self.names():
            try:
                good[n] = self.get(n)
            except (KeyError, C.ClipError) as e:
                bad[n] = str(e)
        return good, bad

    def save(self, clip):
        c = C.normalize(clip)
        os.makedirs(self.dir, exist_ok=True)
        path = self._path(c['name'])
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            f.write(C.to_yaml(c))
        os.replace(tmp, path)
        return c

    def delete(self, name):
        path = self._path(name)
        if os.path.exists(path):
            os.remove(path)
        with self._lock:
            self._cache.pop(name, None)
