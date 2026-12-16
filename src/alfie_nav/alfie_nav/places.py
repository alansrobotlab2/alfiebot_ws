"""
Named places on a map, and where people and pets were last seen (no ROS here).

A place is a name ("kitchen", "family room", "the couch") with one or more
poses on the map where Alfie stood when he learned it. Rooms get a pose every
time Alfie is taught or recognizes them while localized, so a room collects
several spots; going to a room means going to its most central spot, and
searching it means trying the others too.

Sightings: the robot's map position each time a known person or pet was in
view, so "tell Dani dinner is ready" can start where Dani was last seen.

One JSON file per map, next to the RTAB-Map database:
``~/alfie_maps/<map>.places.json``

    {"places": {"family room": [{"x": .., "y": .., "yaw": .., "t": .., "src": ..}]},
     "seen":   {"dani": {"name": "Dani", "x": .., "y": .., "t": .., "place": ..}}}

Several processes may use the file (the agent, later the explorer): every
write re-reads it first, under a lock, and replaces it atomically.
"""
import difflib
import json
import math
import os
import threading
import time


MERGE_M = 0.75        # a new pose this close to one of the same place replaces it
MAX_POSES = 8         # per place; the oldest goes
NEAR_M = 4.0          # a sighting farther than this from every place has no place
SEEN_EVERY_S = 10.0   # sightings of one name are saved at most this often


def _stamp_of(path):
    """Changes whenever the file is replaced (os.replace makes a new inode),
    even within the filesystem's timestamp resolution."""
    st = os.stat(path)
    return (st.st_ino, st.st_mtime_ns, st.st_size)


def normalize(name):
    """'The Family  Room' -> 'family room'."""
    words = str(name or '').lower().replace('_', ' ').split()
    while words and words[0] in ('the', 'a', 'my', 'our'):
        words = words[1:]
    return ' '.join(words)


def map_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.places.json')


class PlaceStore:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self._lock = threading.Lock()
        self._data = {'places': {}, 'seen': {}}
        self._stamp = None
        self._seen_saved = {}       # key -> monotonic time last written
        self._load()

    # --- file ---------------------------------------------------------------------

    def _load(self):
        """Re-read the file if it changed (caller holds the lock or is __init__)."""
        try:
            stamp = _stamp_of(self.path)
        except OSError:
            return
        if stamp == self._stamp:
            return
        try:
            with open(self.path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return
        if isinstance(data, dict):
            self._data = {'places': dict(data.get('places') or {}),
                          'seen': dict(data.get('seen') or {})}
            self._stamp = stamp

    def _save(self):
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = f'{self.path}.tmp{os.getpid()}'
        with open(tmp, 'w') as f:
            json.dump(self._data, f, indent=1, sort_keys=True)
        os.replace(tmp, self.path)
        try:
            self._stamp = _stamp_of(self.path)
        except OSError:
            self._stamp = None

    # --- places -------------------------------------------------------------------

    def names(self):
        with self._lock:
            self._load()
            return sorted(self._data['places'])

    def knows(self, name):
        """Is there a place of exactly this name (normalized)?"""
        return normalize(name) in self.names()

    def resolve(self, name):
        """The stored place a spoken name means, or None. Exact after
        normalizing, then a close spelling ('family-room', 'living rooms')."""
        key = normalize(name)
        if not key:
            return None
        with self._lock:
            self._load()
            places = list(self._data['places'])
        if key in places:
            return key
        close = difflib.get_close_matches(key, places, n=1, cutoff=0.75)
        return close[0] if close else None

    def poses(self, name):
        """[(x, y, yaw)] of a place, most central first; [] if unknown."""
        key = self.resolve(name)
        return [] if key is None else self._taught(key)

    def arrive(self, name, looking=False):
        """[(x, y, yaw)] to drive to when sent to a place now, in the order to
        try them; ``looking`` for someone there. For a taught place its poses;
        a room on the map has more to say (rooms.py)."""
        return self.poses(name)

    def _taught(self, key):
        """``poses`` of the place stored as exactly ``key``."""
        with self._lock:
            self._load()
            entries = list(self._data['places'].get(key, []))
        pts = [(float(p['x']), float(p['y']), float(p.get('yaw', 0.0))) for p in entries]
        if len(pts) < 3:
            return pts
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        return sorted(pts, key=lambda p: math.hypot(p[0] - cx, p[1] - cy))

    def add(self, name, x, y, yaw, src='taught', t=None):
        """Remember a pose for ``name``. Returns the normalized name."""
        key = normalize(name)
        if not key:
            raise ValueError('a place needs a name')
        entry = {'x': round(float(x), 3), 'y': round(float(y), 3),
                 'yaw': round(float(yaw), 3), 't': float(t or time.time()), 'src': src}
        with self._lock:
            self._load()
            poses = [p for p in self._data['places'].get(key, [])
                     if math.hypot(p['x'] - entry['x'], p['y'] - entry['y']) >= MERGE_M]
            poses.append(entry)
            poses.sort(key=lambda p: p.get('t', 0.0))
            self._data['places'][key] = poses[-MAX_POSES:]
            self._save()
        return key

    def forget(self, name):
        key = self.resolve(name)
        if key is None:
            return None
        with self._lock:
            self._load()
            self._data['places'].pop(key, None)
            self._save()
        return key

    def nearest(self, x, y, max_m=NEAR_M, skip=()):
        """(place, distance) of the place with a pose nearest (x, y), or (None, inf).
        ``skip``: names left out."""
        with self._lock:
            self._load()
            places = {k: list(v) for k, v in self._data['places'].items() if k not in skip}
        best, best_d = None, math.inf
        for key, poses in places.items():
            for p in poses:
                d = math.hypot(p['x'] - x, p['y'] - y)
                if d < best_d:
                    best, best_d = key, d
        return (best, best_d) if best_d <= max_m else (None, math.inf)

    # --- sightings ----------------------------------------------------------------

    def saw(self, who, x, y, t=None, force=False):
        """Record that ``who`` was in view with the robot at (x, y). Saved at
        most every SEEN_EVERY_S per name unless ``force``. Returns True if saved."""
        key = normalize(who)
        if not key:
            return False
        now = time.monotonic()
        if not force and now - self._seen_saved.get(key, -math.inf) < SEEN_EVERY_S:
            return False
        place, _ = self.nearest(x, y)
        with self._lock:
            self._load()
            self._data['seen'][key] = {'name': str(who), 'x': round(float(x), 3),
                                       'y': round(float(y), 3),
                                       't': float(t or time.time()), 'place': place}
            self._save()
        self._seen_saved[key] = now
        return True

    def last_seen(self, who):
        """{'name', 'x', 'y', 't', 'place'} or None."""
        key = normalize(who)
        with self._lock:
            self._load()
            seen = self._data['seen']
            if key in seen:
                return dict(seen[key])
            close = difflib.get_close_matches(key, list(seen), n=1, cutoff=0.8)
            return dict(seen[close[0]]) if close else None
