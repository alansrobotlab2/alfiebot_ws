"""
geometry — collision and clearance checks for gesture trajectories, built
from the URDF's visual meshes. No ROS here.

Each arm (upper arm, forearm, wrist, hand, gripper fingers) is a cloud of mesh
vertices thinned to a ~1.5 cm grid. The rest of the body (base, wheels, back,
shoulder mounts, neck, head) is one box per visual mesh, fitted in that mesh's
own link frame, so it moves with the head and back. A sample collides when
an arm point falls inside a body box (shrunk by ``BOX_MARGIN``), or when the
two arms come within ``ARM_GAP`` of each other.

Adjacency: some boxes always touch an arm at its own joints (the shoulder
servo housing around the upper arm's root). Any (arm link, box) pair that
collides in one of the known-safe poses (both rest postures, the GR00T start
pose, the zero pose) is ignored from then on.

Floor: no arm point may go below ``FLOOR_MARGIN`` (the base_footprint plane is
the floor). This is what stops a hanging arm when the back comes down.

Speed: an arm link is tested against a box only at the samples where their
bounding boxes (axis-aligned, in the root frame) overlap. A point inside the
box is inside both, so nothing is missed; most pairs are never near.
"""
import os

import numpy as np

from alfie_gestures import model as M

VOXEL = 0.015          # m, arm point-cloud thinning
BOX_MARGIN = 0.008     # m, body boxes shrink by this (mesh boxes are loose)
ARM_GAP = 0.02         # m, closest the two arms may come
FLOOR_MARGIN = 0.03    # m, lowest an arm point may go
# Upper-arm points this close to the shoulder pitch axis (the link's z axis)
# barely move as it turns: the axle and the housing around it, inside the
# shoulder mount at any angle. They are not checked against the body.
ROOT_RADIUS = 0.05     # m
BOUNDS_SLACK = 1e-6    # m, the bounding boxes' overlap test errs toward testing

ARM_LINKS = ('arm_upper_link', 'arm_lower_link', 'wrist_link', 'hand_link',
             'gripper_active_link', 'gripper_passive_link')
# Links on the arm side of the shoulder yaw joint that are not checked: the
# shoulder bracket only rotates in place about the yaw axis.
SKIP_BODY_LINKS = ('left_shoulder_link', 'right_shoulder_link')


def load_obj_vertices(path):
    pts = []
    with open(path) as f:
        for line in f:
            if line.startswith('v '):
                _, x, y, z = line.split()[:4]
                pts.append((float(x), float(y), float(z)))
    return np.asarray(pts, float).reshape(-1, 3)


def _visual_points(robot, link, mdir, cache):
    out = []
    for v in robot.links.get(link, []):
        p = cache.get(v['mesh'])
        if p is None:
            p = cache[v['mesh']] = load_obj_vertices(os.path.join(mdir, v['mesh']))
        if not len(p):
            continue
        p = p * np.asarray(v['scale'])
        out.append((p @ M.rpy_matrix(v['rpy']).T) + np.asarray(v['xyz']))
    return out


def _voxel(points, size):
    if not len(points):
        return points
    keys = np.floor(points / size).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(idx)]


class Collider:
    """Arm point clouds + body boxes, with the adjacency mask calibrated."""

    def __init__(self, robot, safe_poses=()):
        self.robot = robot
        mdir = M.mesh_dir(robot.urdf_path)
        cache = {}
        # Arm clouds: (side) -> list of (link, points (n, 3) in link frame)
        self.arm_clouds = {}
        for track, side in M.SIDES.items():
            clouds = []
            for suffix in ARM_LINKS:
                link = f'{side}_{suffix}'
                parts = _visual_points(robot, link, mdir, cache)
                if parts:
                    pts = _voxel(np.vstack(parts), VOXEL)
                    if suffix == 'arm_upper_link':
                        pts = pts[np.linalg.norm(pts[:, :2], axis=1) >= ROOT_RADIUS]
                    clouds.append((link, pts))
            self.arm_clouds[track] = clouds
        arm_links = {ln for c in self.arm_clouds.values() for ln, _ in c}
        # Body boxes: (link, lo (3,), hi (3,)) in link frame
        self.boxes = []
        for link in robot.links:
            if link in arm_links or link in SKIP_BODY_LINKS:
                continue
            for p in _visual_points(robot, link, mdir, cache):
                lo, hi = p.min(axis=0) + BOX_MARGIN, p.max(axis=0) - BOX_MARGIN
                if np.all(hi > lo):
                    self.boxes.append((link, lo, hi))
        self.box_links = sorted({b[0] for b in self.boxes})
        # Each box's 8 corners in its link frame, grouped by link: (link, box
        # indices, (k, 8, 3)), for the boxes' bounds in the root frame
        self._corners = []
        for link in self.box_links:
            idx = [i for i, b in enumerate(self.boxes) if b[0] == link]
            c = np.array([[[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                           for z in (lo[2], hi[2])]
                          for _, lo, hi in (self.boxes[i] for i in idx)])
            self._corners.append((link, idx, c))
        self.ignore = set()   # (arm link, box index)
        for pose in safe_poses:
            for hit in self.hits(pose, ignore=False):
                if hit['kind'] == 'body':
                    self.ignore.add((hit['link'], hit['box']))

    def _arm_points(self, T, track):
        """World points of one arm for N samples: list of (link, (N, n, 3))."""
        out = []
        for link, pts in self.arm_clouds[track]:
            Tl = T[link]
            out.append((link, np.einsum('nij,pj->npi', Tl[:, :3, :3], pts) + Tl[:, None, :3, 3]))
        return out

    def _box_bounds(self, T, N):
        """(B, N, 3) low and high corners of every body box's bounding box in
        the root frame, per sample."""
        lo = np.empty((len(self.boxes), N, 3))
        hi = np.empty((len(self.boxes), N, 3))
        for link, idx, corners in self._corners:
            Tb = T[link]
            w = np.einsum('nij,kcj->knci', Tb[:, :3, :3], corners) + Tb[None, :, None, :3, 3]
            lo[idx], hi[idx] = w.min(axis=2), w.max(axis=2)
        return lo, hi

    def hits(self, pose, ignore=True, arms=M.ARMS, prune=True):
        """Collisions for N sampled poses (track -> (N, k) arrays).

        Returns a list of {'i': sample index array, 'kind': body|arms|floor,
        'link', 'box', 'what'}; one entry per offending pair, with every
        sample index where it happens. ``prune=False`` tests every arm link
        against every box at every sample (the same answer, slowly: the tests
        compare the two)."""
        links = [ln for t in arms for ln, _ in self.arm_clouds[t]] + self.box_links
        T = self.robot.fk(pose, links=links)
        N = next(iter(T.values())).shape[0]
        res = []
        world = {t: self._arm_points(T, t) for t in arms}
        if prune:
            box_lo, box_hi = self._box_bounds(T, N)
            box_lo -= BOUNDS_SLACK
            box_hi += BOUNDS_SLACK
        for t in arms:
            for link, P in world[t]:
                # floor
                low = P[:, :, 2].min(axis=1) < FLOOR_MARGIN
                if low.any():
                    res.append({'i': np.nonzero(low)[0], 'kind': 'floor', 'link': link,
                                'box': None, 'what': f'{link} near the floor'})
                if prune:
                    # (B, N): the link's bounds overlap the box's at that sample
                    p_lo, p_hi = P.min(axis=1), P.max(axis=1)
                    near = np.all((p_hi[None] > box_lo) & (p_lo[None] < box_hi), axis=2)
                    near_any = near.any(axis=1)
                for bi, (blink, lo, hi) in enumerate(self.boxes):
                    if ignore and (link, bi) in self.ignore:
                        continue
                    if prune:
                        if not near_any[bi]:
                            continue
                        sel = np.nonzero(near[bi])[0]
                        Tb, Pn = T[blink][sel], P[sel]
                    else:
                        sel, Tb, Pn = None, T[blink], P
                    # world -> box link frame
                    loc = np.einsum('nji,npj->npi', Tb[:, :3, :3], Pn - Tb[:, None, :3, 3])
                    inside = np.all((loc > lo) & (loc < hi), axis=2).any(axis=1)
                    if inside.any():
                        i = np.nonzero(inside)[0]
                        res.append({'i': i if sel is None else sel[i], 'kind': 'body',
                                    'link': link, 'box': bi, 'what': f'{link} into {blink}'})
        if len(arms) == 2:
            A = np.concatenate([P for _, P in world[arms[0]]], axis=1)
            B = np.concatenate([P for _, P in world[arms[1]]], axis=1)
            # Cheap reject per sample with bounding boxes first
            close = []
            for n in range(N):
                a, b = A[n], B[n]
                if np.any(a.min(0) - ARM_GAP > b.max(0)) or np.any(b.min(0) - ARM_GAP > a.max(0)):
                    continue
                d2 = ((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)
                if d2.min() < ARM_GAP ** 2:
                    close.append(n)
            if close:
                res.append({'i': np.asarray(close), 'kind': 'arms', 'link': None,
                            'box': None, 'what': 'the arms touch'})
        return res

    def lowest_point(self, pose, track):
        """Lowest z (m) of one arm for N poses."""
        links = [ln for ln, _ in self.arm_clouds[track]]
        T = self.robot.fk(pose, links=links)
        return np.min([P[:, :, 2].min(axis=1) for _, P in self._arm_points(T, track)], axis=0)
