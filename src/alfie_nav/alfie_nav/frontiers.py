"""
Frontier exploration maths (no ROS here).

A frontier is free space bordering unknown space: the edge of what Alfie has
seen. Exploring = repeatedly driving to the most worthwhile frontier and
looking around there, until none is left.

The grid follows nav_msgs/OccupancyGrid: -1 unknown, 0..100 occupancy, row-major
from the origin, cell (row, col) centred at origin + ((col + .5) res, (row + .5) res)
(the origin is assumed unrotated, as RTAB-Map publishes it).
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

OCCUPIED = 50       # occupancy >= this is an obstacle
EIGHT = np.ones((3, 3), bool)


@dataclass
class Grid:
    data: np.ndarray          # (H, W) int8
    resolution: float
    origin: tuple             # (x, y) of the grid's corner

    def cell(self, x, y):
        return (int(math.floor((y - self.origin[1]) / self.resolution)),
                int(math.floor((x - self.origin[0]) / self.resolution)))

    def world(self, r, c):
        return (self.origin[0] + (c + 0.5) * self.resolution,
                self.origin[1] + (r + 0.5) * self.resolution)

    def inside(self, r, c):
        return 0 <= r < self.data.shape[0] and 0 <= c < self.data.shape[1]


@dataclass
class Frontier:
    goal: tuple               # (x, y) to drive to: a frontier cell near the middle
    yaw: float                # facing the unknown side
    size_m: float             # frontier length (cells x resolution)
    distance_m: float         # path length through known free space
    score: float


def _free(g):
    return (g >= 0) & (g < OCCUPIED)


def path_distances(free, start, clear_radius_cells=0):
    """Breadth-first distances (cells, 8-connected, diagonal = sqrt 2 rounded
    by BFS order) from ``start`` through ``free``; inf where unreachable.

    Cells within ``clear_radius_cells`` of the start count as free: the floor
    right around the robot is often unknown (the cameras cannot see it)."""
    h, w = free.shape
    passable = free.copy()
    r0, c0 = start
    if clear_radius_cells:
        rr, cc = np.ogrid[:h, :w]
        passable |= (rr - r0) ** 2 + (cc - c0) ** 2 <= clear_radius_cells ** 2
    dist = np.full(free.shape, np.inf)
    if not (0 <= r0 < h and 0 <= c0 < w) or not passable[r0, c0]:
        return dist
    dist[r0, c0] = 0.0
    q = deque([(r0, c0)])
    steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
             (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    while q:
        r, c = q.popleft()
        d = dist[r, c]
        for dr, dc, step in steps:
            rn, cn = r + dr, c + dc
            if 0 <= rn < h and 0 <= cn < w and passable[rn, cn] and dist[rn, cn] > d + step:
                dist[rn, cn] = d + step
                q.append((rn, cn))
    return dist


def find_frontiers(grid, robot_xy, clearance_m=0.25, min_size_m=0.4, min_goal_m=0.5,
                   robot_clear_m=0.5, distance_weight=0.5, avoid=(), avoid_m=0.5,
                   blocked=None):
    """Reachable frontiers, best first.

    clearance_m      goals and the paths to them stay this far from obstacles
    min_size_m       shorter frontiers (noise, gaps between chair legs) are ignored
    min_goal_m       frontiers closer than this to the robot are ignored
    robot_clear_m    the unseen floor around the robot counts as free
    distance_weight  score = size_m - distance_weight * path distance
    avoid            (x, y) points (failed or already visited goals) to skip
    blocked          bool (H, W): cells Alfie must stay out of (no-go zones,
                     keepout.mask_on). They count as walls: no goal in them or
                     within clearance_m, no path through them, and what is
                     unknown inside them is not something to go and look at.
    """
    g, res = grid.data, grid.resolution
    free = _free(g)
    unknown = g < 0
    occupied = g >= OCCUPIED
    if blocked is not None:
        free = free & ~blocked
        unknown = unknown & ~blocked
        occupied = occupied | blocked

    # Room to pass: far enough from every obstacle (unknown is not an obstacle).
    clear = ndimage.distance_transform_edt(~occupied) * res >= clearance_m
    passable = free & clear

    # Frontier cells: passable free cells with an unknown 4-neighbour.
    unk_nb = np.zeros_like(unknown)
    unk_nb[1:, :] |= unknown[:-1, :]
    unk_nb[:-1, :] |= unknown[1:, :]
    unk_nb[:, 1:] |= unknown[:, :-1]
    unk_nb[:, :-1] |= unknown[:, 1:]
    frontier = passable & unk_nb

    start = grid.cell(*robot_xy)
    dist = path_distances(passable, start, int(round(robot_clear_m / res)))

    labels, n = ndimage.label(frontier, structure=EIGHT)
    out = []
    for i in range(1, n + 1):
        rows, cols = np.nonzero(labels == i)
        size_m = len(rows) * res
        if size_m < min_size_m:
            continue
        reach = dist[rows, cols]
        if not np.isfinite(reach).any():
            continue
        # The reachable cell nearest the cluster's middle.
        mr, mc = rows.mean(), cols.mean()
        ok = np.isfinite(reach)
        k = np.argmin(np.where(ok, (rows - mr) ** 2 + (cols - mc) ** 2, np.inf))
        r, c = int(rows[k]), int(cols[k])
        x, y = grid.world(r, c)
        if math.hypot(x - robot_xy[0], y - robot_xy[1]) < min_goal_m:
            continue
        if any(math.hypot(x - ax, y - ay) < avoid_m for ax, ay in avoid):
            continue
        distance_m = float(reach[k]) * res
        out.append(Frontier(goal=(x, y), yaw=_facing_unknown(unknown, r, c, robot_xy, grid),
                            size_m=size_m, distance_m=distance_m,
                            score=size_m - distance_weight * distance_m))
    out.sort(key=lambda f: f.score, reverse=True)
    return out


def _facing_unknown(unknown, r, c, robot_xy, grid, radius=3):
    """Yaw pointing from (r, c) toward the unknown cells around it."""
    h, w = unknown.shape
    r0, r1, c0, c1 = max(0, r - radius), min(h, r + radius + 1), max(0, c - radius), min(w, c + radius + 1)
    rr, cc = np.nonzero(unknown[r0:r1, c0:c1])
    if len(rr):
        dy, dx = (rr + r0 - r).mean(), (cc + c0 - c).mean()
        if abs(dx) + abs(dy) > 1e-6:
            return math.atan2(dy, dx)
    x, y = grid.world(r, c)        # no unknown nearby: face away from the robot
    return math.atan2(y - robot_xy[1], x - robot_xy[0])


def look_around_plan(pitches=(0.0, 0.35), step_deg=45.0, max_yaw=3.1):
    """Head stops (servo yaw, servo pitch) to see all the way around from one spot.

    The neck turns +-180 deg, so the base does not need to move. The first pitch
    (level: walls, furniture, features for RTAB-Map) sweeps one way, the second
    (down: the floor near the robot, which the level view misses inside ~1 m)
    comes back, on each side in turn. Ends looking straight ahead, level.
    """
    n = int(round(180.0 / step_deg))
    side = [min(max_yaw, math.radians(step_deg * i)) for i in range(1, n + 1)]
    plan = []
    for sign in (-1.0, 1.0):
        out = [sign * y for y in side]
        back = list(reversed(out[:-1])) + [0.0]
        plan += [(y, pitches[0]) for y in ([0.0] if sign < 0 else []) + out]
        if len(pitches) > 1:
            plan += [(y, pitches[1]) for y in back]
    if plan[-1] != (0.0, pitches[0]):
        plan.append((0.0, pitches[0]))
    return plan
