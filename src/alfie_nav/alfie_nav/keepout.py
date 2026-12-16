"""
No-go zones on a map, and the Nav2 keepout mask drawn from them (no ROS here).

Zones are polygons in the map frame, kept next to the map in
``~/alfie_maps/<map>.keepout.json``:

    {"zones": {"stairs": [[x, y], [x, y], ...], "office door": [...]},
     "basis": {...}}

The guard node (guard_node.py) turns them into an OccupancyGrid mask for Nav2's
KeepoutFilter, so neither the planner nor the controller enters them. They are
drawn in the Foxglove Map Editor panel, with Publish point and the
keepout/save service, or by the agent ("don't go past here" / "you can go
there again").

``basis`` is the grid the Map Editor saved them on (mapedit.basis). A rebuilt
map gets a warning there; the zones stay in force, right or wrong, until
someone looks at them.
"""
import hashlib
import json
import math
import os
import threading

import numpy as np

from alfie_nav.places import normalize

MARGIN_M = 0.5          # mask border around the zones


def _stamp_of(path):
    """Changes whenever the file is replaced (os.replace makes a new inode),
    even within the filesystem's timestamp resolution."""
    st = os.stat(path)
    return (st.st_ino, st.st_mtime_ns, st.st_size)


def map_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.keepout.json')


def ahead_rect(x, y, yaw, width=1.2, near=0.3, far=0.9):
    """The rectangle in front of a pose: across ``width``, from ``near`` to
    ``far`` ahead ("don't go past here", said in a doorway)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for along, across in ((near, width / 2), (far, width / 2),
                          (far, -width / 2), (near, -width / 2)):
        pts.append((x + along * c - across * s, y + along * s + across * c))
    return pts


def circle(x, y, radius, n=12):
    return [(x + radius * math.cos(2 * math.pi * i / n),
             y + radius * math.sin(2 * math.pi * i / n)) for i in range(n)]


class ZoneStore:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self._lock = threading.Lock()
        self._zones = {}
        self._basis = None
        self._stamp = None
        self.reload()

    def reload(self):
        """Re-read the file if it changed; True if it did."""
        try:
            stamp = _stamp_of(self.path)
        except OSError:
            stamp = None
        with self._lock:
            if stamp == self._stamp:
                return False
            self._stamp = stamp
            zones, basis = {}, None
            if stamp is not None:
                try:
                    with open(self.path) as f:
                        doc = json.load(f)
                    zones, basis = dict(doc.get('zones') or {}), doc.get('basis')
                except (OSError, ValueError, AttributeError):
                    zones, basis = self._zones, self._basis
            self._basis = basis if isinstance(basis, dict) else None
            self._zones = {k: [tuple(map(float, p)) for p in v]
                           for k, v in zones.items() if len(v) >= 3}
            return True

    def zones(self):
        self.reload()
        with self._lock:
            return dict(self._zones)

    def basis(self):
        with self._lock:
            return self._basis

    def rev(self):
        """Changes with the zones, whoever changed them (the file has no counter)."""
        return hashlib.sha1(json.dumps(self.zones(), sort_keys=True).encode()).hexdigest()[:12]

    def replace(self, zones, basis=None, base_rev=None):
        """All zones at once, from the Map Editor: {name: points}. ValueError if
        they changed since ``base_rev``."""
        if base_rev is not None and base_rev != self.rev():
            raise ValueError('the no-go zones changed on the robot since you loaded them; '
                             'revert to see them')
        with self._lock:
            self._zones = {normalize(k): [(round(float(x), 3), round(float(y), 3))
                                          for x, y in v] for k, v in zones.items()}
            self._basis = basis
            self._save()

    def _save(self):
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = f'{self.path}.tmp{os.getpid()}'
        with open(tmp, 'w') as f:
            doc = {'zones': {k: [list(p) for p in v] for k, v in self._zones.items()}}
            if self._basis:
                doc['basis'] = self._basis
            json.dump(doc, f, sort_keys=True)
        os.replace(tmp, self.path)
        self._stamp = _stamp_of(self.path)

    def add(self, name, points):
        key = normalize(name) or 'zone'
        if len(points) < 3:
            raise ValueError('a zone needs at least 3 corners')
        self.reload()
        with self._lock:
            base, n = key, 2
            while key in self._zones:
                key, n = f'{base} {n}', n + 1
            self._zones[key] = [(round(float(x), 3), round(float(y), 3)) for x, y in points]
            self._save()
        return key

    def remove(self, name):
        """Remove a zone ('all' removes every one). The removed names."""
        self.reload()
        key = normalize(name)
        with self._lock:
            gone = list(self._zones) if key in ('all', 'everything') else \
                [k for k in self._zones if k == key or k.startswith(key + ' ')]
            for k in gone:
                del self._zones[k]
            if gone:
                self._save()
        return gone


def inside(points, xs, ys):
    """Even-odd point-in-polygon for arrays of points."""
    result = np.zeros(np.broadcast(xs, ys).shape, bool)
    n = len(points)
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        crosses = (y1 > ys) != (y2 > ys)
        with np.errstate(divide='ignore', invalid='ignore'):
            x_at = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
        result ^= crosses & (xs < x_at)
    return result


def mask_on(zones, origin, resolution, shape):
    """Bool (H, W): the cells of a grid (corner ``origin``, row-major as
    nav_msgs/OccupancyGrid) whose centres are inside any zone."""
    h, w = shape
    mask = np.zeros((h, w), bool)
    if not zones:
        return mask
    gx, gy = np.meshgrid(origin[0] + (np.arange(w) + 0.5) * resolution,
                         origin[1] + (np.arange(h) + 0.5) * resolution)
    for poly in zones.values():
        mask |= inside(poly, gx, gy)
    return mask


def render(zones, resolution=0.05, margin=MARGIN_M):
    """The keepout mask for ``zones``: (data int8 HxW, 100 = keep out, 0 =
    free; origin (x, y); width; height). A single free cell when there are none."""
    pts = [p for poly in zones.values() for p in poly]
    if not pts:
        return np.zeros((1, 1), np.int8), (0.0, 0.0), 1, 1
    x0 = math.floor((min(p[0] for p in pts) - margin) / resolution) * resolution
    y0 = math.floor((min(p[1] for p in pts) - margin) / resolution) * resolution
    w = int(math.ceil((max(p[0] for p in pts) + margin - x0) / resolution))
    h = int(math.ceil((max(p[1] for p in pts) + margin - y0) / resolution))
    xs = x0 + (np.arange(w) + 0.5) * resolution
    ys = y0 + (np.arange(h) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)
    mask = np.zeros((h, w), bool)
    for poly in zones.values():
        mask |= inside(poly, gx, gy)
    return (mask * 100).astype(np.int8), (x0, y0), w, h
