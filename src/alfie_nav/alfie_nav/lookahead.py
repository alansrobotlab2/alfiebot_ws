"""
Look before you drive (no ROS here): is the way Alfie is about to move in view
of the camera, and does the depth image show it clear right now?

Nav2 plans on maps: RTAB-Map's saved 2D map (global costmap only) and nvblox's
memory, which is gone about 40 s after a spot was last seen (static TSDF
decay; measured 2026-12-12: a look behind put 2055 lethal cells in the local
costmap, all there after 28 s, none after 43 s). Neither says what is there
this second, and to the controller what is not in nvblox is free. So the guard
also checks the live depth frames against the velocity Nav2 asks for, and lets
a translation through only when

  * he looked that way: recent frames were taken with the camera heading
    within GAZE_HALF of the direction of travel, held steady, and
  * he looked down: enough of them with the camera pitched down, so the floor
    right ahead was in the image and not only what stands at eye level, and
  * nothing stands in the way: no obstacle-height points in the strip the base
    is about to sweep. Close to one he slows, at STOP_M he stops.

Turning in place is never held back: turning is how he gets to look.

Frames are kept in odom (obstacle cells) so they still count after the base
has moved on. Directions are headings in odom, radians.
"""
from collections import namedtuple
import math

import numpy as np

# Camera: 480x288 depth, fx 174 (108 deg across), fy 143 (90 deg up-down).
# m/s asked of the base: from this on it translates. The guard checks the way
# for it and nav_head looks along it; until 2026-12-14 nav_head counted only
# above 0.02, so for an MPPI ask of 0.01-0.02 the guard wanted the head along
# the travel and nav_head kept it on the path, 60 deg off: 12 s standing.
TRANSLATING = 0.01
GAZE_HALF = math.radians(40.0)   # of 54: the strip ahead is inside the image out to ~1 m
MAX_RATE = 1.0        # rad/s camera rotation; faster frames are blurred (depth_filter's gate)
DOWN_MIN = 0.2        # rad the camera must pitch down for a "down" frame: floor from ~0.75 m
FRESH_S = 0.8         # a frame looking along the travel direction at least this recently
DOWN_FRESH_S = 2.5    # ... and DOWN_FRAMES looking down within this (the head glances up between)
DOWN_FRAMES = 2

Z_MIN, Z_MAX = 0.10, 1.25   # m above the floor: nvblox's slice floor, just over his head
RANGE = 1.5           # m from the base: farther points are left to the costmaps
BODY = 0.20           # m: nearer than this is Alfie himself (depth_filter's body box)
CELL = 0.05           # m
MIN_POINTS = 4        # per cell at stride 2: a few stray pixels are not an obstacle
# The strip swept: the footprint's half width (0.145 + 0.02 padding) and a
# little, no wider than what the costmaps let him pass (inscribed at 0.15 m).
HALF_WIDTH = 0.18
EDGE = 0.15           # m from the centre to the footprint's front edge (0.13 + padding)
STOP_M = 0.10         # an obstacle this close to the edge stops the translation
TIME_S = 1.0          # beyond that the speed allowed is (distance - STOP_M) / TIME_S

# One depth frame, as the guard keeps it:
#   t      when it arrived (monotonic s)
#   yaw    the camera's heading in odom, None when it looks straight up or down
#   steady the camera was turning slower than MAX_RATE
#   down   it was pitched down at least DOWN_MIN
#   cells  obstacle cells (M, 2) xy in odom
Frame = namedtuple('Frame', 't yaw steady down cells')


def camera_gaze(axis):
    """(heading, pitch down) in rad of a camera whose optical axis is ``axis``
    (unit vector, z up). The heading is None within ~17 deg of straight up or
    down, where it means nothing."""
    x, y, z = (float(v) for v in axis)
    flat = math.hypot(x, y)
    return (math.atan2(y, x) if flat > 0.3 else None), math.atan2(-z, flat)


def obstacle_cells(points):
    """Cells (M, 2) xy that hold something Alfie would hit, from points
    (N, 3) in base_footprint (x forward, z up, floor z = 0)."""
    if len(points) == 0:
        return np.zeros((0, 2))
    r = np.hypot(points[:, 0], points[:, 1])
    up = points[(points[:, 2] > Z_MIN) & (points[:, 2] < Z_MAX) & (r > BODY) & (r < RANGE)]
    if len(up) < MIN_POINTS:
        return np.zeros((0, 2))
    uniq, counts = np.unique(np.floor(up[:, :2] / CELL).astype(np.int64), axis=0,
                             return_counts=True)
    return (uniq[counts >= MIN_POINTS] + 0.5) * CELL


def covers(travel, yaw):
    """Was a camera heading ``yaw`` looking along the direction ``travel``?"""
    return yaw is not None and abs(math.remainder(travel - yaw, 2 * math.pi)) <= GAZE_HALF


def clearance(cells, origin, travel):
    """Free distance (m) from the footprint's edge to the nearest obstacle
    cell in the strip ahead of ``origin`` (x, y) along ``travel``; inf if the
    strip is empty."""
    if len(cells) == 0:
        return math.inf
    rel = np.asarray(cells, float) - np.asarray(origin, float)
    ux, uy = math.cos(travel), math.sin(travel)
    along = rel[:, 0] * ux + rel[:, 1] * uy
    across = rel[:, 1] * ux - rel[:, 0] * uy
    hit = along[(np.abs(across) <= HALF_WIDTH) & (along > 0.0)]
    return max(0.0, float(hit.min()) - EDGE) if len(hit) else math.inf


def side(frames, now, origin, travel, free):
    """Which side of the way ahead the nearest obstacle is on: 'left', 'right',
    or '' (in the middle, or on both). ``free`` is what ``check`` said."""
    ux, uy = math.cos(travel), math.sin(travel)
    across = []
    for f in frames:
        if not f.steady or not 0.0 <= now - f.t <= DOWN_FRESH_S or len(f.cells) == 0:
            continue
        rel = np.asarray(f.cells, float) - np.asarray(origin, float)
        a, b = rel[:, 0] * ux + rel[:, 1] * uy, rel[:, 1] * ux - rel[:, 0] * uy
        across.extend(b[(np.abs(b) <= HALF_WIDTH) & (a > 0.0) & (a - EDGE <= free + 0.10)])
    mid = float(np.mean(across)) if across else 0.0
    return 'left' if mid > 0.05 else 'right' if mid < -0.05 else ''


def check(frames, now, origin, travel, need_gaze=True):
    """What the recent frames say about moving from ``origin`` (x, y in odom)
    along ``travel``: (free distance in m, why not). The distance is 0.0 with
    a reason ('no depth', 'not looking', 'not looked down') when the way has
    not been looked at; otherwise the reason is None and the distance is that
    to the nearest obstacle seen, inf if none.

    ``need_gaze`` False (the head is lent to the agent, which keeps the eyes
    on the person it follows): what the frames do show still counts, but
    nothing is required of where they looked."""
    recent = [f for f in frames if f.steady and 0.0 <= now - f.t <= DOWN_FRESH_S]
    if need_gaze:
        if not any(now - f.t <= FRESH_S for f in frames):
            return 0.0, 'no depth'
        looked = [f for f in recent if covers(travel, f.yaw)]
        if not any(now - f.t <= FRESH_S for f in looked):
            return 0.0, 'not looking'
        if sum(1 for f in looked if f.down) < DOWN_FRAMES:
            return 0.0, 'not looked down'
    free = min((clearance(f.cells, origin, travel) for f in recent), default=math.inf)
    return free, None


def allowed(speed, free):
    """The speed (m/s, >= 0) allowed with ``free`` m to the nearest obstacle."""
    return max(0.0, min(speed, (free - STOP_M) / TIME_S))


def scale_twist(vx, vy, wz, free):
    """The command (vx, vy, wz) slowed as ``free`` allows (see ``allowed``),
    turn and translation by the same factor, so a held arc stays the same arc
    and does not become a turn on the spot. Until 2026-12-13 only the
    translation was cut, so an MPPI arc held for 'not looking' turned Alfie
    in place at the arc's turn rate; on the first goal after the change he
    turned ~90 deg away from the path (most likely this; the turn was not
    recorded), and a camera turning with the base gives unsteady frames, which
    keep the hold on. A command that only turns (speed < TRANSLATING) is passed
    unchanged."""
    speed = math.hypot(vx, vy)
    if speed < TRANSLATING:
        return vx, vy, wz
    k = allowed(speed, free) / speed
    if k >= 1.0:
        return vx, vy, wz
    return vx * k, vy * k, wz * k