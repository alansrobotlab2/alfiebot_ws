"""
Drop-off detection (no ROS here): stairs going down, a step off a landing.

The depth pipeline and nvblox mark what sticks up from the floor; a floor that
falls away looks like free space. But depth does see the lower floor through
the gap: points well below the floor plane, close enough to trust. Those cells
are drops: the guard node publishes them as obstacles for the costmaps and
refuses Nav2 velocities that head toward a near one.

All coordinates here are base_footprint (x forward, y left, z up; floor z = 0).
"""
import math

import numpy as np

# m below the floor. Two stair steps, so one step (0.15-0.18 m) is NOT caught:
# keep Alfie away from a single step with a no-go zone (keepout.py).
# Why it cannot simply be lowered (measured 2026-12-07 on the full-resolution
# calibration, dark glossy floor in evening light, base still, head level and
# pitched 0.4 rad down all round): the floor reads about 6 cm low with the head
# down, a 10 cm patch of it moves 2-4 cm from one frame to the next and 5 % of
# the points are 13-17 cm low. False drop cells confirmed on that flat floor in
# 74 s: 0 at 0.35, 14 at 0.20, 69 at 0.15. Fitting a floor plane to each frame
# and counting cells 9 cm under it still confirmed 18 false cells in 37 s (the
# plane itself swings 6 deg between frames). Retry with a recording at a real
# step in daylight before changing this.
DROP_Z = 0.35
MIN_RANGE, MAX_RANGE = 0.3, 1.6   # m, horizontal; the floor shows from 0.4 m with the head down
CELL = 0.10           # m
MIN_POINTS = 6        # per cell, so a few stray pixels don't make a drop
STOP_RANGE = 0.8      # m: a drop this close in the direction of travel stops it
STOP_CONE = math.radians(60.0)


def quat_matrix(q):
    """3x3 rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_points(depth, k, stride=4):
    """Camera-frame points (N, 3) from a depth image (H, W metres) and its
    intrinsics k = (fx, fy, cx, cy), every ``stride`` pixels."""
    fx, fy, cx, cy = k
    d = depth[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.1) & (d < 10.0)
    z = d[ok]
    return np.stack([(u[ok] - cx) / fx * z, (v[ok] - cy) / fy * z, z], axis=1)


def find_drops(points):
    """Drop cells (M, 2) xy (cell centres) from base_footprint points (N, 3)."""
    if len(points) == 0:
        return np.zeros((0, 2))
    r = np.hypot(points[:, 0], points[:, 1])
    low = points[(points[:, 2] < -DROP_Z) & (r > MIN_RANGE) & (r < MAX_RANGE)]
    if len(low) < MIN_POINTS:
        return np.zeros((0, 2))
    cells = np.floor(low[:, :2] / CELL).astype(np.int64)
    uniq, counts = np.unique(cells, axis=0, return_counts=True)
    keep = uniq[counts >= MIN_POINTS]
    return (keep + 0.5) * CELL


def gate(vx, vy, wz, drops):
    """Velocity allowed with drops (M, 2, base_footprint xy) around: moving
    toward a drop within STOP_RANGE stops the translation (turning in place is
    still allowed). Returns (vx, vy, wz, blocked)."""
    speed = math.hypot(vx, vy)
    if speed < 0.01 or len(drops) == 0:
        return vx, vy, wz, False
    d = np.hypot(drops[:, 0], drops[:, 1])
    near = drops[d < STOP_RANGE]
    if len(near) == 0:
        return vx, vy, wz, False
    heading = np.array([vx, vy]) / speed
    cos = (near @ heading) / np.maximum(np.hypot(near[:, 0], near[:, 1]), 1e-6)
    if np.any(cos > math.cos(STOP_CONE)):
        return 0.0, 0.0, wz, True
    return vx, vy, wz, False


class DropTracker:
    """Drop cells confirmed over time, in a fixed frame (odom): a cell counts
    once it was seen in ``min_frames`` frames within ``window_s``, and is
    remembered ``memory_s`` after its last sighting (the head turns away, the
    edge leaves the view as Alfie gets close)."""

    def __init__(self, min_frames=3, window_s=2.0, memory_s=10.0, cell=CELL):
        self.min_frames, self.window_s, self.memory_s, self.cell = \
            min_frames, window_s, memory_s, cell
        self._seen = {}            # (i, j) -> [times]

    def add(self, xy, t):
        for key in {tuple(k) for k in np.floor(np.asarray(xy) / self.cell).astype(int)}:
            self._seen.setdefault(key, []).append(t)

    def confirmed(self, now):
        out = []
        for key in list(self._seen):
            times = [t for t in self._seen[key] if now - t < self.memory_s]
            if not times:
                del self._seen[key]
                continue
            self._seen[key] = times
            last = max(times)
            if sum(1 for t in times if last - t < self.window_s) >= self.min_frames:
                out.append(key)
        return (np.array(out, float).reshape(-1, 2) + 0.5) * self.cell
