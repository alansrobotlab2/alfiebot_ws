"""
Rooms: named outlines on the map, and where to drive to in one (no ROS here).

A room is a polygon in the map frame, drawn in the Foxglove Map Editor panel
and kept next to the map in ``~/alfie_maps/<map>.rooms.json``:

    {"version": 1, "rev": 3, "saved": "2026-12-15 17:02:11",
     "rooms": {"family room": {"points": [[x, y], ...], "spot": [x, y, yaw] | null,
                               "also": ["living room", "den"]}},
     "basis": {...}}

A room can have several names, typed with commas between them ("family room,
living room, den"). The first is the room's own: what Alfie calls it, and the
only one in ``names``. The others (``also``) mean the same room to anyone who
asks for it. Files from before this have no ``also``.
``spot`` is where to stand in the room if the user chose one. ``basis``
describes the grid the outlines were drawn on (mapedit.basis): on a map that
has been rebuilt they mean nothing, so they are left out until saved again.

Going to a room is going to a place inside its outline where Alfie can stand
(``pick_spots``): clear of walls and furniture on the planning map, outside
the no-go zones, connected to where he is. So a room works without him ever
having been taught it, and follows the map. Which place (``arrive``):

- the user's own ``spot``, when there is one, and nowhere else;
- else about a metre in from where his way there enters the room
  (``step_in``), as people do: the middle of a room is often a table or an
  island, and the far side of one is a long way round;
- to look for someone he steps in first even when there is a spot, and the
  spot and the open floor further in (``pick_spots``) come after that.

``MappedPlaces`` is the PlaceStore (places.py) with the rooms in it: the same
``names`` / ``resolve`` / ``poses`` / ``nearest``, so errands, patrols, object
memory and "where am I" all get rooms. A room wins over a taught place of the
same name; spots such as "the couch" stay places.
"""
import difflib
import json
import math
import os
import threading
import time

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.csgraph import dijkstra

from alfie_nav import keepout, mapedit
from alfie_nav.places import NEAR_M, PlaceStore, _stamp_of, normalize

STAND_CLEAR_M = 0.35     # a spot keeps this far from walls and furniture ...
TIGHT_CLEAR_M = 0.22     # ... or this, in a room with no better one
PASS_CLEAR_M = 0.17      # he fits through (nav2.yaml: the footprint's inscribed radius)
OPEN_ENOUGH_M = 0.8      # more open than this is no better
SPOT_APART_M = 1.2       # spots of one room are this far apart
MAX_SPOTS = 4
STEP_IN_M = 1.0          # he stops this far into a room, along his way in ...
STEP_IN_RANGE_M = (0.7, 1.6)    # ... or somewhere in this stretch, where it is more open
INSIDE_M = 0.5           # this far inside the outline he is in the room, not in its doorway
ROBOT_NEAR_M = 0.6       # the floor he stands on may be unseen: start within this
EDGE_M = 0.5             # this close outside an outline (a wall, a doorway) is still the room
MIN_AREA_M2 = 0.05
MAX_AREAS = 200
MAX_CORNERS = 500
RESERVED = ('all', 'everything', 'start', 'previous', 'pointed')   # words errands use


def map_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.rooms.json')


# --- polygons ---------------------------------------------------------------------------

def area(points):
    """Signed area (m^2, + = counter-clockwise)."""
    n = len(points)
    return 0.5 * sum(points[i][0] * points[(i + 1) % n][1]
                     - points[(i + 1) % n][0] * points[i][1] for i in range(n))


def contains(points, x, y):
    return bool(keepout.inside(points, np.array([float(x)]), np.array([float(y)]))[0])


def edge_distance(points, x, y):
    """Distance from (x, y) to the polygon's outline."""
    best = math.inf
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        dx, dy = x2 - x1, y2 - y1
        ll = dx * dx + dy * dy
        t = 0.0 if ll == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / ll))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return best


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def crosses_itself(points):
    """Do two sides of the outline that are not neighbours cross? The inside
    of such a shape has holes: in a no-go zone, floor that is not blocked."""
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or (i + 1) % n == j:
                continue
            c, d = points[j], points[(j + 1) % n]
            if _cross(a, b, c) * _cross(a, b, d) < 0 and _cross(c, d, a) * _cross(c, d, b) < 0:
                return True
    return False


def split_names(text):
    """'Family Room, the den' -> ['family room', 'den']: a room's names, its
    own first."""
    out = []
    for part in str(text or '').split(','):
        name = normalize(part)
        if name and name not in out:
            out.append(name)
    return out


def all_names(name, room):
    """Every name of the room stored as ``name``, its own first."""
    return [name, *(room.get('also') or ())]


def called(rooms):
    """{any name of a room: the room's own name}"""
    return {n: own for own, r in rooms.items() for n in all_names(own, r)}


def validate_areas(areas, what):
    """[{name, points, spot?}] as drawn -> {normalized name: {points, spot}}.
    The name of a room may be several, with commas; those after the first are
    its ``also``. ValueError with a sentence for the user."""
    if not isinstance(areas, list):
        raise ValueError(f'the {what}s must be a list')
    if len(areas) > MAX_AREAS:
        raise ValueError(f'too many {what}s ({len(areas)} > {MAX_AREAS})')
    out, taken = {}, set()
    for a in areas:
        if not isinstance(a, dict):
            raise ValueError(f'a {what} needs a name and corners')
        if what == 'room':
            also = a.get('also') or []
            also = [also] if isinstance(also, str) else also
            names = split_names(','.join(str(n) for n in (a.get('name') or '', *also)))
        else:
            names = [n for n in (normalize(a.get('name')),) if n]
        if not names:
            raise ValueError(f'a {what} has no name')
        for n in names:
            if n in RESERVED:
                raise ValueError(f'"{n}" can\'t be a name: errands use that word')
            if n in taken:
                raise ValueError(f'two {what}s are called "{n}"')
        taken.update(names)
        name = names[0]
        pts = a.get('points')
        if not isinstance(pts, (list, tuple)) or not 3 <= len(pts) <= MAX_CORNERS:
            raise ValueError(f'{what} "{name}" needs 3 to {MAX_CORNERS} corners')
        pts = [mapedit._point(p) for p in pts]
        if crosses_itself(pts):          # before the area: a figure eight can have none
            raise ValueError(f'the outline of {what} "{name}" crosses itself')
        if abs(area(pts)) < MIN_AREA_M2:
            raise ValueError(f'{what} "{name}" is too small')
        spot = a.get('spot')
        if spot is not None:
            if not isinstance(spot, (list, tuple)) or len(spot) != 3:
                raise ValueError(f'the spot of "{name}" is [x, y, yaw]')
            x, y = mapedit._point(spot[:2])
            yaw = float(spot[2])
            if not math.isfinite(yaw):
                raise ValueError(f'the spot of "{name}" has no heading')
            if not contains(pts, x, y):
                raise ValueError(f'the spot of "{name}" is outside its outline')
            spot = [x, y, round(yaw, 3)]
        out[name] = {'points': pts, 'spot': spot}
        if what == 'room':
            out[name]['also'] = names[1:]
    return out


# --- the rooms file -----------------------------------------------------------------------

class RoomStore:
    """``<map>.rooms.json``: re-read when it changes on disk, written
    atomically. Like the other stores, several processes may hold one."""

    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self._lock = threading.Lock()
        self._stamp = False          # never read
        self._doc = self._empty()
        self.error = None
        self.reload()

    @staticmethod
    def _empty():
        return {'version': 1, 'rev': 0, 'saved': None, 'rooms': {}, 'basis': None}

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
                self._doc, self.error = self._empty(), None
                return True
            try:
                with open(self.path) as f:
                    raw = json.load(f)
                doc = self._empty()
                doc['rev'], doc['saved'] = int(raw.get('rev', 0)), raw.get('saved')
                doc['rooms'] = validate_areas(
                    [{**v, 'name': k} for k, v in (raw.get('rooms') or {}).items()], 'room')
                doc['basis'] = raw.get('basis') if isinstance(raw.get('basis'), dict) else None
                self._doc, self.error = doc, None
            except (OSError, ValueError, TypeError, AttributeError) as e:
                self.error = f'{self.path}: {e}'     # keep the rooms we had
            return True

    def doc(self):
        self.reload()
        with self._lock:
            return self._doc

    def rooms(self):
        """{name: {'points': [[x, y], ...], 'spot': [x, y, yaw] | None,
        'also': [other names]}}"""
        return dict(self.doc()['rooms'])

    def save(self, areas, basis=None, base_rev=None):
        """Replace all rooms ([{name, points, spot?}]); the new rev."""
        rooms = validate_areas(areas, 'room')
        self.reload()
        with self._lock:
            if base_rev is not None and int(base_rev) != self._doc['rev']:
                raise ValueError('the rooms changed on the robot since you loaded them; '
                                 'revert to see them')
            doc = {'version': 1, 'rev': self._doc['rev'] + 1,
                   'saved': time.strftime('%Y-%m-%d %H:%M:%S'), 'rooms': rooms, 'basis': basis}
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            tmp = f'{self.path}.tmp{os.getpid()}'
            with open(tmp, 'w') as f:
                json.dump(doc, f, separators=(',', ':'))
                f.write('\n')
            os.replace(tmp, self.path)
            self._stamp, self._doc, self.error = _stamp_of(self.path), doc, None
            return doc['rev']


def room_at(rooms, x, y, edge_m=EDGE_M):
    """The room (x, y) is in, or None: the smallest outline around it (a
    pantry inside the kitchen), else the nearest one within ``edge_m``."""
    within = [(abs(area(r['points'])), n) for n, r in rooms.items()
              if contains(r['points'], x, y)]
    if within:
        return min(within)[1]
    near = [(edge_distance(r['points'], x, y), n) for n, r in rooms.items()]
    if near and min(near)[0] <= edge_m:
        return min(near)[1]
    return None


# --- where to stand -------------------------------------------------------------------------

class _Floor:
    """The planning grid as seen from one room: where he can pass and stand."""

    def __init__(self, data, origin, res, points, zones=None, robot=None):
        self.origin, self.res, self.shape = origin, res, data.shape
        self.blocked = keepout.mask_on(zones or {}, origin, res, data.shape)
        lethal = (data >= 100) | self.blocked
        self.room = keepout.mask_on({'room': points}, origin, res, data.shape)
        self.wall_m = self._far_from(lethal)
        self.passable = (data >= 0) & ~lethal & (self.wall_m >= PASS_CLEAR_M)
        self.start = None            # the passable cell he is at
        if robot is not None:
            jj, ii = np.nonzero(self.passable)
            if len(jj):
                xs, ys = self.xy(jj, ii)
                d = np.hypot(xs - robot[0], ys - robot[1])
                k = int(d.argmin())
                if d[k] <= ROBOT_NEAR_M:
                    self.start = int(jj[k]), int(ii[k])
                    labels, _ = ndimage.label(self.passable, structure=np.ones((3, 3), int))
                    self.passable &= labels == labels[self.start]
        # From furniture too: he passes it, but does not stop against it.
        self.clear = self._far_from(lethal | (data >= mapedit.OCCUPIED))
        self.stand = self.room & self.passable & (data < mapedit.OCCUPIED)

    def _far_from(self, mask):
        return ndimage.distance_transform_edt(~mask) * self.res if mask.any() else \
            np.full(mask.shape, np.inf)

    def xy(self, j, i):
        return self.origin[0] + (i + 0.5) * self.res, self.origin[1] + (j + 0.5) * self.res

    def cell(self, x, y):
        return (int(math.floor((y - self.origin[1]) / self.res)),
                int(math.floor((x - self.origin[0]) / self.res)))

    def in_a_zone(self, x, y):
        j, i = self.cell(x, y)
        return bool(0 <= j < self.shape[0] and 0 <= i < self.shape[1] and self.blocked[j, i])

    def route(self, x, y):
        """His way to (x, y) as (rows, cols), or None. Cells cost what they
        cost Nav2's planner (nav2.yaml: the inflation layer's scaling 4.0 and
        radius 0.45, NavFn's neutral cost 50 and factor 0.8), so that this is
        the way he will really come."""
        end = self.cell(x, y)
        if self.start is None or not (0 <= end[0] < self.shape[0] and 0 <= end[1] < self.shape[1]
                                      and self.passable[end]):
            return None
        ok, (h, w) = self.passable, self.shape
        number = np.full(ok.shape, -1)
        jj, ii = np.nonzero(ok)
        number[jj, ii] = np.arange(len(jj))
        cost = 1.0 + np.where(self.wall_m < 0.45,
                              4.0 * np.exp(-4.0 * (self.wall_m - PASS_CLEAR_M)), 0.0)
        a_, b_, costs = [], [], []
        for dj, di in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = slice(0, h - dj), slice(max(0, -di), w - max(0, di))
            b = slice(dj, h), slice(max(0, di), w + min(0, di))
            both = ok[a] & ok[b]
            a_.append(number[a][both])
            b_.append(number[b][both])
            costs.append(math.hypot(dj, di) * (cost[a][both] + cost[b][both]) / 2)
        graph = sparse.csr_matrix(
            (np.concatenate(costs), (np.concatenate(a_), np.concatenate(b_))), (len(jj),) * 2)
        _, before = dijkstra(graph, directed=False, indices=number[self.start],
                             return_predecessors=True)
        path, k = [], int(number[end])
        while k >= 0:                # the start has a negative predecessor
            path.append(k)
            k = int(before[k])
        path = np.array(path[::-1])
        return jj[path], ii[path]


def pick_spots(data, origin, res, points, zones=None, robot=None, spot=None, n=MAX_SPOTS,
               floor=None):
    """[(x, y, yaw)] in the room ``points`` where Alfie can stand, best first.

    ``data``   the planning grid (int8 H x W; -1 unknown, 100 lethal, between
               a cost: passable, but nowhere to stop), corner ``origin``
    ``zones``  {name: points} he must stay out of
    ``robot``  (x, y, yaw) to come from; only floor connected to it counts
    ``spot``   the user's own choice, tried first unless a zone covers it

    The first is open floor near the middle of the room, the others spread
    over the rest of it. Empty when there is nowhere to stand. Headings are the
    direction he comes from, so that he does not turn on arrival.
    """
    floor = floor or _Floor(data, origin, res, points, zones, robot)
    out = []
    if spot is not None and not floor.in_a_zone(spot[0], spot[1]):
        out.append(tuple(float(v) for v in spot))
    for need in (STAND_CLEAR_M, TIGHT_CLEAR_M):
        jj, ii = np.nonzero(floor.stand & (floor.clear >= need))
        if len(jj):
            break
    else:
        return out
    xs, ys = floor.xy(jj, ii)
    open_ = np.minimum(floor.clear[jj, ii], OPEN_ENOUGH_M)
    size = max(0.5, math.sqrt(len(jj)) * res)
    # The middle of the floor he can stand on, not of the outline: that one can
    # lie in a wall (an L-shaped room) or under the table.
    score = open_ - 0.5 * np.hypot(xs - xs.mean(), ys - ys.mean()) / size
    while len(out) < n:
        k = int(np.argmax(score))
        if not math.isfinite(score[k]):
            break
        x, y = float(xs[k]), float(ys[k])
        apart = np.hypot(xs - x, ys - y)
        if not out or min(math.hypot(x - o[0], y - o[1]) for o in out) >= SPOT_APART_M:
            yaw = math.atan2(y - robot[1], x - robot[0]) if robot is not None else 0.0
            out.append((x, y, yaw))
            # From here on: open floor, away from the spots there are.
            gap = np.min([np.hypot(xs - o[0], ys - o[1]) for o in out], axis=0)
            score = np.where(gap >= SPOT_APART_M, open_ + 0.3 * np.minimum(gap, 3.0), -np.inf)
        else:
            score = np.where(apart < SPOT_APART_M / 2, -np.inf, score)
    return out


def step_in(floor, points, robot, to):
    """(x, y, yaw) about STEP_IN_M into the room on the way to ``to`` (a place
    to stand in it), facing on into the room. His own pose when he is in the
    room already. None when the room is too shallow on that way, or there is
    no way: then ``to`` itself is the place."""
    if contains(points, robot[0], robot[1]) and \
            edge_distance(points, robot[0], robot[1]) >= INSIDE_M:
        return tuple(float(v) for v in robot)
    way = floor.route(to[0], to[1])
    if way is None:
        return None
    jj, ii = way
    xs, ys = floor.xy(jj, ii)
    # From where he enters it for good: a way can cut a corner of the outline.
    outside = np.nonzero(~floor.room[jj, ii])[0]
    first = int(outside[-1]) + 1 if len(outside) else 0
    if first >= len(jj):
        return None
    along = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(xs), np.diff(ys)))])
    deep = along - along[first]
    here = floor.stand[jj, ii] & (deep >= STEP_IN_RANGE_M[0]) & (deep <= STEP_IN_RANGE_M[1])
    here[:first] = False
    for need in (STAND_CLEAR_M, TIGHT_CLEAR_M):
        good = here & (floor.clear[jj, ii] >= need)
        if good.any():
            break
    else:
        return None
    score = np.minimum(floor.clear[jj, ii], 0.5) - 0.3 * np.abs(deep - STEP_IN_M)
    k = int(np.argmax(np.where(good, score, -np.inf)))
    # The way he would go on from here, or, at the end of it, the way he came.
    on = int(np.argmin(np.abs(deep - deep[k] - 1.0)))
    a, b = (k, on) if deep[on] - deep[k] >= 0.3 else (first, k)
    return float(xs[k]), float(ys[k]), math.atan2(ys[b] - ys[a], xs[b] - xs[a])


def arrive(data, origin, res, points, zones=None, robot=None, spot=None, looking=False):
    """[(x, y, yaw)] to go to in a room, in the order to try them (module doc).

    Sent there: the user's ``spot`` alone; without one, a step inside, and the
    open floor near the middle should that be taken. ``looking`` for someone:
    a step inside, then further in."""
    floor = _Floor(data, origin, res, points, zones, robot)
    if spot is not None and floor.in_a_zone(spot[0], spot[1]):
        spot = None
    if spot is not None and not looking:
        return [tuple(float(v) for v in spot)]
    open_floor = pick_spots(data, origin, res, points, zones, robot, floor=floor)
    first = None
    if robot is not None and (open_floor or spot is not None):
        first = step_in(floor, points, robot, (open_floor or [spot])[0])
    out = [first] if first is not None else []
    if spot is not None:
        out.append(tuple(float(v) for v in spot))
    for s in open_floor:
        if all(math.hypot(s[0] - o[0], s[1] - o[1]) >= SPOT_APART_M for o in out):
            out.append(s)
    return out[:MAX_SPOTS if looking else 2]


class MappedPlaces(PlaceStore):
    """The named places of a map with its rooms among them (module doc).

    ``grid()`` gives the planning map as (data int8 H x W, (x0, y0),
    resolution) and ``robot()`` his (x, y, yaw), both None when unknown.
    Without a grid a room still knows its name and what is in it; its spots
    are then only what was taught or chosen there.
    """

    def __init__(self, path, rooms, zones=None, grid=None, robot=None, log=None):
        super().__init__(path)
        self.room_store = rooms
        self.zone_store = zones
        self._grid, self._robot = grid or (lambda: None), robot or (lambda: None)
        self._log = log or (lambda text: None)
        self._spots = {}             # name -> (what it was picked from, spots)
        self._checked = (None, None, True)

    def rooms(self):
        """The rooms that can be used: none while the map they were drawn on
        is not the one we have."""
        doc = self.room_store.doc()
        if not doc['rooms']:
            return {}
        got = self._grid()
        if got is not None and doc['basis']:
            data, origin, res = got
            if self._checked[0] is not data or self._checked[1] is not doc:
                ok, _ = mapedit.check_basis(doc['basis'], data, origin, res)
                if not ok:
                    self._log('the map was rebuilt since the rooms were drawn: not using them. '
                              'Check them in the Map Editor and save again')
                self._checked = (data, doc, ok)
            if not self._checked[2]:
                return {}
        return dict(doc['rooms'])

    def is_room(self, name):
        return normalize(name) in called(self.rooms())

    def in_room(self, name, x, y):
        """Is (x, y) in room ``name``? None when it is not a drawn room."""
        rooms = self.rooms()
        own = called(rooms).get(normalize(name))
        return None if own is None else contains(rooms[own]['points'], x, y)

    def room_here(self, x, y):
        return room_at(self.rooms(), x, y)

    # --- the PlaceStore interface -------------------------------------------------

    def _known(self):
        """{any name of a place or room: the name it goes by}"""
        return {**{n: n for n in super().names()}, **called(self.rooms())}

    def names(self):
        """Each place and room once, by its own name: a tour that went by every
        name would visit a room with two of them twice."""
        return sorted(set(self._known().values()))

    def knows(self, name):
        return normalize(name) in self._known()

    def resolve(self, name):
        key = normalize(name)
        if not key:
            return None
        known = self._known()
        if key in known:
            return known[key]
        close = difflib.get_close_matches(key, sorted(known), n=1, cutoff=0.75)
        return known[close[0]] if close else None

    def poses(self, name):
        key = self.resolve(name)
        room = self.rooms().get(key) if key else None
        if room is None:
            return super().poses(name)
        robot, got = self._robot(), self._grid()
        # Taught under any of its names ("this is the den").
        taught = [p for n in all_names(key, room) for p in self._taught(n)
                  if contains(room['points'], p[0], p[1])]
        if got is None:
            return ([tuple(room['spot'])] if room['spot'] else []) + taught or \
                [(*_middle(room['points']), 0.0)]
        data, origin, res = got
        zones = self.zone_store.zones() if self.zone_store is not None else {}
        # Picked again only when something moved: asking costs ~10 ms a room.
        made_from = (id(data), repr(room), repr(zones),
                     robot and (round(robot[0] * 2), round(robot[1] * 2)))
        cached = self._spots.get(key)
        if cached is None or cached[0] != made_from:
            cached = (made_from, pick_spots(data, origin, res, room['points'], zones, robot,
                                            room['spot']))
            self._spots[key] = cached
        # Nowhere to stand that we know of: let Nav2 try the middle and say why not.
        return list(cached[1]) or [(*_middle(room['points']), 0.0)]

    def arrive(self, name, looking=False):
        key = self.resolve(name)
        room, robot, got = self.rooms().get(key) if key else None, self._robot(), self._grid()
        if room is None or got is None:
            return super().arrive(name, looking)
        zones = self.zone_store.zones() if self.zone_store is not None else {}
        return arrive(*got, room['points'], zones, robot, room['spot'], looking) or \
            self.poses(name)

    def nearest(self, x, y, max_m=NEAR_M):
        rooms = self.rooms()
        here = room_at(rooms, x, y)
        if here is not None:
            return here, 0.0
        # Outside every outline: a taught spot may still be near, but not the
        # spot of a room we know this point is not in.
        return super().nearest(x, y, max_m, skip=called(rooms))

    def last_seen(self, who):
        """The rooms may have been drawn, or changed, since: name it now."""
        seen = super().last_seen(who)
        if seen is not None and self.rooms():
            seen['place'] = self.nearest(seen['x'], seen['y'])[0]
        return seen


def _middle(points):
    """A point inside the outline, near its centre."""
    a = area(points)
    n = len(points)
    cx = cy = 0.0
    for i in range(n):
        (x1, y1), (x2, y2) = points[i], points[(i + 1) % n]
        c = x1 * y2 - x2 * y1
        cx, cy = cx + (x1 + x2) * c, cy + (y1 + y2) * c
    cx, cy = cx / (6 * a), cy / (6 * a)
    if contains(points, cx, cy):
        return cx, cy
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    gx, gy = np.meshgrid(np.linspace(min(xs), max(xs), 41), np.linspace(min(ys), max(ys), 41))
    ok = keepout.inside(points, gx, gy)
    d = np.where(ok, np.hypot(gx - cx, gy - cy), np.inf)
    k = np.unravel_index(int(d.argmin()), d.shape)
    return float(gx[k]), float(gy[k])
