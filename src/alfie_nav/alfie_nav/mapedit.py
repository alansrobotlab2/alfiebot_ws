"""
The planning map: RTAB-Map's 2D grid, cleaned of specks and hand-edited (no ROS here).

RTAB-Map's grid (``/alfie/nav/map``) is what Nav2's global costmap plans on. It
holds stereo specks (single occupied cells, each inflated into a 0.3 m blob)
and furniture that moves. The map filter (map_filter_node.py) republishes it
for the planner with two changes, in this order:

  1. Speck filter: occupied 8-connected components of at most
     ``speck_max_cells`` cells become free (0 = off).
  2. Hand edits, which override everything, painted in order (later wins):
       free  0 (erase)
       wall  100 (lethal)
       soft  ``soft_value`` (default 70): a cost the planner avoids when there
             is room, not an obstacle. Needs the global costmap's
             ``trinary_costmap: false`` (README "Map editor").
       raw   RTAB-Map's own value, speck filter undone (keep a real chair leg;
             also un-edits a cell).

The edits are kept next to the map in ``~/alfie_maps/<map>.mapedits.json``,
drawn in the Foxglove Map Editor panel. They are shapes in map-frame metres, so
a grid that grows or moves (origin, size, even resolution) gets them where they
were drawn; a cell is edited when its centre is inside the shape:

    {"version": 1, "rev": 3, "saved": "2026-12-14 15:02:11",
     "speck_max_cells": 3,
     "edits": [{"cls": "free", "rect": [x0, y0, x1, y1]},
               {"cls": "wall", "stroke": [[x, y], ...], "r": 0.05}],
     "basis": {...}}

A stroke covers every cell centre within ``r`` of its polyline, plus the cell
under each point. ``basis`` describes the grid the edits were drawn on (its
geometry and, coarsely, where its walls were): a grid that has moved or
resized gets a warning, and one whose walls no longer match (the map was
rebuilt) gets the speck filter only, until the edits are saved again.

The panel previews the same thing in TypeScript
(alfie_foxglove_extension/src/mapEditor/mapedit.ts): keep the two in step.
"""
import json
import math
import os
import threading
import time

import numpy as np
from scipy import ndimage

FREE, WALL, SOFT, RAW = 'free', 'wall', 'soft', 'raw'
CLASSES = (FREE, WALL, SOFT, RAW)
CODES = {FREE: 1, WALL: 2, SOFT: 3, RAW: 4}     # label_map values; 0 = not edited

UNKNOWN = -1
OCCUPIED = 50       # a raw value at or above this is an obstacle for the speck filter
SOFT_VALUE = 70     # Nav2 StaticLayer (trinary off, threshold 100): cost 177 of 254
BLOCK_M = 0.2       # basis: walls are compared in blocks this size
MATCH_MIN = 0.6     # basis: share of the saved wall blocks that must still be walls
EPS = 1e-9

MAX_EDITS = 20000
MAX_POINTS = 200000
MAX_R = 2.0
MAX_SPECK = 1000


def edits_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.mapedits.json')


# --- the speck filter -----------------------------------------------------------------

def specks(data, max_cells, occupied=OCCUPIED):
    """Bool (H, W): occupied cells in 8-connected components of at most
    ``max_cells`` cells. Nothing when ``max_cells`` <= 0."""
    if max_cells <= 0:
        return np.zeros(data.shape, bool)
    labels, n = ndimage.label(data >= occupied, structure=np.ones((3, 3), int))
    if n == 0:
        return np.zeros(data.shape, bool)
    small = np.bincount(labels.ravel()) <= max_cells
    small[0] = False
    return small[labels]


# --- edits -> cells -------------------------------------------------------------------

def _index_range(lo, hi, o, res, n):
    """Cell indices (along one axis, origin ``o``) whose centres lie in [lo, hi]."""
    a = max(0, math.ceil((lo - o) / res - 0.5 - EPS))
    b = min(n - 1, math.floor((hi - o) / res - 0.5 + EPS))
    return a, b


def _rect_mask(rect, origin, res, shape, out):
    x0, y0, x1, y1 = rect
    h, w = shape
    i0, i1 = _index_range(min(x0, x1), max(x0, x1), origin[0], res, w)
    j0, j1 = _index_range(min(y0, y1), max(y0, y1), origin[1], res, h)
    if i0 <= i1 and j0 <= j1:
        out[j0:j1 + 1, i0:i1 + 1] = True


def _segment_mask(p, q, r, origin, res, shape, out):
    """Cells whose centres are within r of segment p-q."""
    h, w = shape
    ox, oy = origin
    i0, i1 = _index_range(min(p[0], q[0]) - r, max(p[0], q[0]) + r, ox, res, w)
    j0, j1 = _index_range(min(p[1], q[1]) - r, max(p[1], q[1]) + r, oy, res, h)
    if i0 > i1 or j0 > j1:
        return
    cx = ox + (np.arange(i0, i1 + 1) + 0.5) * res
    cy = oy + (np.arange(j0, j1 + 1) + 0.5) * res
    gx, gy = np.meshgrid(cx, cy)
    dx, dy = q[0] - p[0], q[1] - p[1]
    ll = dx * dx + dy * dy
    if ll > 0:
        t = np.clip(((gx - p[0]) * dx + (gy - p[1]) * dy) / ll, 0.0, 1.0)
    else:
        t = 0.0
    ex = gx - (p[0] + t * dx)
    ey = gy - (p[1] + t * dy)
    out[j0:j1 + 1, i0:i1 + 1] |= ex * ex + ey * ey <= r * r + EPS


def _stroke_mask(points, r, origin, res, shape, out):
    h, w = shape
    for k, p in enumerate(points):
        q = points[k + 1] if k + 1 < len(points) else p
        if k + 1 < len(points) or len(points) == 1:
            _segment_mask(p, q, r, origin, res, shape, out)
        i = math.floor((p[0] - origin[0]) / res)
        j = math.floor((p[1] - origin[1]) / res)
        if 0 <= i < w and 0 <= j < h:
            out[j, i] = True


def edit_mask(edit, origin, res, shape):
    """Bool (H, W): the cells one edit covers on a grid (corner ``origin``,
    row-major as nav_msgs/OccupancyGrid, row 0 at the bottom)."""
    out = np.zeros(shape, bool)
    if 'rect' in edit:
        _rect_mask(edit['rect'], origin, res, shape, out)
    else:
        _stroke_mask(edit['stroke'], edit['r'], origin, res, shape, out)
    return out


def label_map(edits, origin, res, shape):
    """Int8 (H, W): the class code (CODES) each cell ends up with, 0 = not edited."""
    labels = np.zeros(shape, np.int8)
    for e in edits:
        labels[edit_mask(e, origin, res, shape)] = CODES[e['cls']]
    return labels


def apply(raw, origin, res, edits, speck_max_cells, soft_value=SOFT_VALUE,
          occupied=OCCUPIED):
    """The planning grid for ``raw`` (int8 H x W): speck filter, then the edits.
    Returns (grid int8 H x W, {'speck_cells', 'specks', 'edited_cells'})."""
    out = raw.copy()
    sp = specks(raw, speck_max_cells, occupied)
    out[sp] = 0
    labels = label_map(edits or [], origin, res, raw.shape)
    out[labels == CODES[FREE]] = 0
    out[labels == CODES[WALL]] = 100
    out[labels == CODES[SOFT]] = soft_value
    keep = labels == CODES[RAW]
    out[keep] = raw[keep]
    n_specks = 0
    if sp.any():
        n_specks = ndimage.label(sp, structure=np.ones((3, 3), int))[1]
    return out, {'speck_cells': int(sp.sum()), 'specks': int(n_specks),
                 'edited_cells': int((labels != 0).sum())}


# --- the grid the edits were drawn on -------------------------------------------------

def _wall_blocks(raw, origin, res, occupied):
    j, i = np.nonzero(raw >= occupied)
    bx = np.floor((origin[0] + (i + 0.5) * res) / BLOCK_M).astype(np.int64)
    by = np.floor((origin[1] + (j + 0.5) * res) / BLOCK_M).astype(np.int64)
    return set(zip(bx.tolist(), by.tolist()))


def basis(raw, origin, res, occupied=OCCUPIED):
    """What the edits file remembers of the grid they were drawn on."""
    blocks = sorted(_wall_blocks(raw, origin, res, occupied))
    return {'resolution': round(float(res), 6),
            'origin': [round(float(origin[0]), 4), round(float(origin[1]), 4)],
            'width': int(raw.shape[1]), 'height': int(raw.shape[0]),
            'blocks': [v for b in blocks for v in b]}


def check_basis(saved, raw, origin, res, occupied=OCCUPIED):
    """(apply the edits?, [warnings]) for edits drawn on the grid ``saved``
    (a basis), now that the grid is ``raw``."""
    if not saved:
        return True, []
    warnings = []
    try:
        s_res = float(saved['resolution'])
        s_origin = [float(v) for v in saved['origin']]
        s_size = (int(saved['width']), int(saved['height']))
        flat = [int(v) for v in saved.get('blocks') or []]
    except (KeyError, TypeError, ValueError):
        return True, ['the edits file has no usable record of the grid it was drawn on']
    if abs(s_res - res) > 1e-6:
        warnings.append(f'the grid resolution changed from {s_res:g} to {res:g} m since the edits '
                        'were saved; they are drawn at their map coordinates, check them')
    elif max(abs(s_origin[0] - origin[0]), abs(s_origin[1] - origin[1])) > 1e-3 or \
            s_size != (raw.shape[1], raw.shape[0]):
        warnings.append(f'the grid moved or resized since the edits were saved (origin '
                        f'{s_origin[0]:.2f}, {s_origin[1]:.2f} -> '
                        f'{origin[0]:.2f}, {origin[1]:.2f}; '
                        f'{s_size[0]}x{s_size[1]} -> {raw.shape[1]}x{raw.shape[0]} cells); '
                        'they stay at their map coordinates')
    saved_blocks = set(zip(flat[0::2], flat[1::2]))
    if not saved_blocks:
        return True, warnings
    now = _wall_blocks(raw, origin, res, occupied)
    near = {(x + dx, y + dy) for x, y in now for dx in (-1, 0, 1) for dy in (-1, 0, 1)}
    match = len(saved_blocks & near) / len(saved_blocks)
    if match < MATCH_MIN:
        warnings.append(f'only {match:.0%} of the walls the edits were drawn on are still on the '
                        'map: it looks rebuilt, so the edits are not applied (speck filter only). '
                        'Check them in the Map Editor and save again')
        return False, warnings
    return True, warnings


# --- the edits file -------------------------------------------------------------------

def _point(p):
    x, y = float(p[0]), float(p[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError('a coordinate is not a number')
    return [round(x, 3), round(y, 3)]


def validate(edits):
    """The edits as stored (coordinates to the mm), or ValueError."""
    if not isinstance(edits, list):
        raise ValueError('edits must be a list')
    if len(edits) > MAX_EDITS:
        raise ValueError(f'too many edits ({len(edits)} > {MAX_EDITS})')
    out, points = [], 0
    for e in edits:
        if not isinstance(e, dict) or e.get('cls') not in CLASSES:
            raise ValueError(f'an edit needs "cls", one of {", ".join(CLASSES)}')
        if 'rect' in e:
            r = e['rect']
            if not isinstance(r, (list, tuple)) or len(r) != 4:
                raise ValueError('"rect" is [x0, y0, x1, y1]')
            out.append({'cls': e['cls'], 'rect': _point(r[:2]) + _point(r[2:])})
        elif 'stroke' in e:
            pts = e['stroke']
            if not isinstance(pts, (list, tuple)) or not pts:
                raise ValueError('"stroke" is a list of [x, y]')
            radius = float(e.get('r', 0))
            if not (0 < radius <= MAX_R):
                raise ValueError(f'a stroke needs 0 < r <= {MAX_R} m')
            points += len(pts)
            out.append({'cls': e['cls'], 'stroke': [_point(p) for p in pts],
                        'r': round(radius, 4)})
        else:
            raise ValueError('an edit is a "rect" or a "stroke"')
    if points > MAX_POINTS:
        raise ValueError(f'too many stroke points ({points} > {MAX_POINTS})')
    return out


def _stamp_of(path):
    st = os.stat(path)
    return (st.st_ino, st.st_mtime_ns, st.st_size)


class EditStore:
    """``<map>.mapedits.json``: re-read when it changes on disk, written
    atomically (tmp file + os.replace)."""

    def __init__(self, path, default_speck=0):
        self.path = os.path.expanduser(path)
        self.default_speck = int(default_speck)
        self._lock = threading.Lock()
        self._stamp = False         # never read
        self.error = None           # why the file could not be used, if it couldn't
        self.doc = self._empty()
        self.reload()

    def _empty(self):
        return {'version': 1, 'rev': 0, 'saved': None, 'speck_max_cells': self.default_speck,
                'edits': [], 'basis': None}

    @property
    def exists(self):
        return self._stamp is not None and self._stamp is not False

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
            if stamp is None:
                self.doc, self.error = self._empty(), None
                return True
            try:
                with open(self.path) as f:
                    raw = json.load(f)
                doc = self._empty()
                doc['rev'] = int(raw.get('rev', 0))
                doc['saved'] = raw.get('saved')
                doc['speck_max_cells'] = max(0, min(MAX_SPECK, int(
                    raw.get('speck_max_cells', self.default_speck))))
                doc['edits'] = validate(raw.get('edits') or [])
                doc['basis'] = raw.get('basis') if isinstance(raw.get('basis'), dict) else None
                self.doc, self.error = doc, None
            except (OSError, ValueError, TypeError, AttributeError) as e:
                # keep what we had: a half-written or hand-broken file must not
                # drop the walls someone drew
                self.error = f'{self.path}: {e}'
            return True

    def save(self, edits, speck_max_cells, grid_basis=None, base_rev=None):
        """Write new edits; the new rev. ValueError if they are invalid or the
        file changed since ``base_rev`` was read."""
        edits = validate(edits)
        speck = int(speck_max_cells)
        if not (0 <= speck <= MAX_SPECK):
            raise ValueError(f'speck_max_cells must be 0..{MAX_SPECK}')
        self.reload()
        with self._lock:
            if base_rev is not None and int(base_rev) != self.doc['rev']:
                raise ValueError(f'the edits changed on the robot since you loaded them '
                                 f'(rev {base_rev} -> {self.doc["rev"]}); revert to see them')
            doc = {'version': 1, 'rev': self.doc['rev'] + 1,
                   'saved': time.strftime('%Y-%m-%d %H:%M:%S'),
                   'speck_max_cells': speck, 'edits': edits, 'basis': grid_basis}
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            tmp = f'{self.path}.tmp{os.getpid()}'
            with open(tmp, 'w') as f:
                json.dump(doc, f, separators=(',', ':'))
                f.write('\n')
            os.replace(tmp, self.path)
            self._stamp = _stamp_of(self.path)
            self.doc, self.error = doc, None
            return doc['rev']
