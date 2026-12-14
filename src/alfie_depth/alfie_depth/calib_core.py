"""
Stereo calibration maths: board detection, solve, checks, YAML (no ROS here).

The board is an 8x5 inner-corner chessboard (9x6 squares, 27 mm, see
``scripts/make_chessboard.py``). The printed size is measured, not trusted: the
pitch is given separately for the long and short side because laser printers
scale the two axes slightly differently.
"""
import cv2
import numpy as np

COLS, ROWS = 8, 5               # inner corners
NOMINAL_MM = 27.0
SQUARES_X, SQUARES_Y = COLS + 1, ROWS + 1
UPSCALE = 2                     # corners are ~7-15 px apart at 352x256
# Pixel limits below are in 352-wide pixels (the wide stream); px_scale()
# converts them for a calibration at another width (800 for the full eyes).
REF_WIDTH = 352

# A result is installed only if it meets all of these.
LIMITS = {'views': 20, 'rms_px': 0.5, 'epipolar_px': 0.4, 'scale_pct': 1.5, 'edge_pct': 6.0,
          'reach': 0.60,
          'baseline_m': (0.03, 0.15),
          # Against the URDF's (CAD) baseline: catches a board measured wrong
          # or not at all (the nominal size typed for a print that came out
          # 97%), which every other check accepts because it only rescales.
          'cad_baseline_pct': 2.5}


def object_points(pitch_x, pitch_y):
    grid = np.zeros((ROWS * COLS, 3), np.float32)
    grid[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2)
    grid[:, 0] *= pitch_x
    grid[:, 1] *= pitch_y
    return grid


def stream_name(size):
    """'wide' for the 352-wide GR00T stream, 'full' for the full-resolution eyes."""
    return 'full' if size[0] > 1.5 * REF_WIDTH else 'wide'


def yaml_name(side, size):
    """left.yaml / right.yaml for the wide stream, left_full.yaml / right_full.yaml for full."""
    stream = stream_name(size)
    return f'{side}.yaml' if stream == 'wide' else f'{side}_{stream}.yaml'


def px_scale(size):
    """Image width relative to REF_WIDTH: multiplies every pixel limit."""
    return size[0] / REF_WIDTH


def detect(gray):
    """Inner corners as (ROWS*COLS, 2) float32 pixel coordinates, or None."""
    # Small images are upscaled so the corners are far enough apart; the full
    # 800-wide eyes are already big enough.
    up = UPSCALE if gray.shape[1] < 2 * REF_WIDTH else 1
    big = gray if up == 1 else cv2.resize(gray, None, fx=up, fy=up, interpolation=cv2.INTER_CUBIC)
    ok, pts = cv2.findChessboardCornersSB(
        big, (COLS, ROWS), flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    # cv2.resize aligns pixel edges, so centres map as x = (X + 0.5) / s - 0.5
    return ((pts.reshape(-1, 2) + 0.5) / up - 0.5).astype(np.float32)


def match_order(left, right):
    """Return ``right`` in the same corner order as ``left``.

    The detector may start from either end of the board; the eyes are nearly
    parallel, so the order whose long axis points the same way is the match.
    """
    axis = left[COLS - 1] - left[0]
    return right if np.dot(axis, right[COLS - 1] - right[0]) > 0 else right[::-1].copy()


def _rms(err):
    return float(np.sqrt(np.mean(np.square(err))))


def _fit(obj, lefts, rights, size, rational):
    n = len(lefts)
    objs = [obj] * n
    flags = cv2.CALIB_RATIONAL_MODEL if rational else 0
    _, k1, d1, _, _ = cv2.calibrateCamera(objs, lefts, size, None, None, flags=flags)
    _, k2, d2, _, _ = cv2.calibrateCamera(objs, rights, size, None, None, flags=flags)
    out = cv2.stereoCalibrateExtended(
        objs, lefts, rights, k1, d1, k2, d2, size, np.eye(3), np.zeros((3, 1)),
        flags=flags | cv2.CALIB_USE_INTRINSIC_GUESS,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7))
    rms, k1, d1, k2, d2, r, t = out[:7]
    per_view = np.asarray(out[-1]).reshape(n, -1).max(axis=1)
    nd = 8 if rational else 5
    d1, d2 = d1.reshape(-1)[:nd], d2.reshape(-1)[:nd]
    r1, r2, p1, p2, _, _, _ = cv2.stereoRectify(
        k1, d1, k2, d2, size, r, t, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    return {'rms': float(rms), 'per_view': per_view, 'k1': k1, 'd1': d1, 'k2': k2,
            'd2': d2, 'r': r, 't': t, 'r1': r1, 'r2': r2, 'p1': p1, 'p2': p2,
            'model': 'rational_polynomial' if rational else 'plumb_bob'}


def check(cal, obj, lefts, rights):
    """(epipolar rms px, scale error %) of a calibration on the given views."""
    dy, ratio = [], []
    for a, b in zip(lefts, rights):
        ra = cv2.undistortPoints(a.reshape(-1, 1, 2), cal['k1'], cal['d1'], R=cal['r1'],
                                 P=cal['p1']).reshape(-1, 2)
        rb = cv2.undistortPoints(b.reshape(-1, 1, 2), cal['k2'], cal['d2'], R=cal['r2'],
                                 P=cal['p2']).reshape(-1, 2)
        dy.append(ra[:, 1] - rb[:, 1])
        h = cv2.triangulatePoints(cal['p1'], cal['p2'], ra.T.astype(float),
                                  rb.T.astype(float))
        xyz = (h[:3] / h[3]).T
        # corner to corner across the whole board, both diagonals
        for i, j in ((0, ROWS * COLS - 1), (COLS - 1, (ROWS - 1) * COLS)):
            ratio.append(np.linalg.norm(xyz[i] - xyz[j])
                         / np.linalg.norm(obj[i] - obj[j]))
    return _rms(np.concatenate(dy)), float((np.mean(ratio) - 1.0) * 100.0)


def solve(lefts, rights, size, pitch_x, pitch_y, cad_baseline=None):
    """Calibrate from matched corner lists; returns the result with its checks.

    ``cad_baseline`` (metres, from the URDF) is the expected baseline; None
    skips that check. Every fifth view is held out and the checks are measured on those, from a
    fit that never saw them. The 8-coefficient model is used only when it is
    clearly better on the held-out views.
    """
    obj = object_points(pitch_x, pitch_y)
    lefts = [np.asarray(x, np.float32) for x in lefts]
    rights = [np.asarray(x, np.float32) for x in rights]
    keep = list(range(len(lefts)))
    for _ in range(3):              # drop views that don't fit the rest
        cal = _fit(obj, [lefts[i] for i in keep], [rights[i] for i in keep], size, False)
        limit = max(0.25, 2.5 * float(np.median(cal['per_view'])))
        good = [i for i, e in zip(keep, cal['per_view']) if e <= limit]
        if len(good) == len(keep) or len(good) < 12:
            break
        keep = good
    hold = keep[::5]
    train = [i for i in keep if i not in hold]

    def held_out(rational):
        c = _fit(obj, [lefts[i] for i in train], [rights[i] for i in train], size, rational)
        return check(c, obj, [lefts[i] for i in hold], [rights[i] for i in hold])

    plumb = held_out(False)
    rational = held_out(True)
    use_rational = rational[0] < 0.85 * plumb[0] and abs(rational[1]) <= abs(plumb[1]) + 0.2
    epi, scale = rational if use_rational else plumb
    cal = _fit(obj, [lefts[i] for i in keep], [rights[i] for i in keep], size, use_rational)
    # Rectification depends on the model at the image corners. Two fits on
    # disjoint halves of the views must agree there, or it is extrapolating.
    halves = [_fit(obj, [lefts[i] for i in keep[h::2]], [rights[i] for i in keep[h::2]],
                   size, use_rational)['p1'][0, 0] for h in (0, 1)]
    cal['edge'] = float(abs(halves[0] - halves[1]) / cal['p1'][0, 0] * 100.0)
    cal['reach'] = min(reach([v[i] for i in keep], size) for v in (lefts, rights))
    cal.update(views=len(keep), dropped=len(lefts) - len(keep), epipolar=epi, scale=scale,
               size=size, baseline=float(-cal['p2'][0, 3] / cal['p2'][0, 0]),
               epipolar_plumb=plumb[0], epipolar_rational=rational[0],
               cad_baseline=cad_baseline)
    cal['problems'] = problems(cal)
    return cal


def reach(views, size):
    """Fraction of the image inside the hull of every corner seen."""
    hull = cv2.convexHull(np.concatenate(views).reshape(-1, 1, 2))
    return float(cv2.contourArea(hull) / (size[0] * size[1]))


def problems(cal):
    out = []
    if cal['views'] < LIMITS['views']:
        out.append(f"only {cal['views']} usable views (need {LIMITS['views']})")
    s = px_scale(cal['size'])
    if not cal['rms'] < LIMITS['rms_px'] * s:
        out.append(f"stereo RMS {cal['rms']:.2f} px (limit {LIMITS['rms_px'] * s:.2f})")
    if not cal['epipolar'] < LIMITS['epipolar_px'] * s:
        out.append(f"row misalignment {cal['epipolar']:.2f} px "
                   f"(limit {LIMITS['epipolar_px'] * s:.2f})")
    if not abs(cal['scale']) < LIMITS['scale_pct']:
        out.append(f"scale error {cal['scale']:+.1f}% (limit {LIMITS['scale_pct']}%)")
    if not cal['edge'] < LIMITS['edge_pct']:
        out.append(f"image edges poorly covered: rectified focal length varies "
                   f"{cal['edge']:.0f}% between halves of the views "
                   f"(limit {LIMITS['edge_pct']:.0f}%); get the board into the corners")
    if cal['reach'] < LIMITS['reach']:
        out.append(f"the boards covered only {cal['reach'] * 100:.0f}% of the image "
                   f"(need {LIMITS['reach'] * 100:.0f}%); get closer to the edges and corners")
    lo, hi = LIMITS['baseline_m']
    if cal['baseline'] < 0:
        out.append('negative baseline: the left and right eyes are swapped')
    elif not lo < cal['baseline'] < hi:
        out.append(f"baseline {cal['baseline'] * 1000:.0f} mm is implausible")
    elif cal.get('cad_baseline'):
        off = (cal['baseline'] / cal['cad_baseline'] - 1.0) * 100.0
        if not abs(off) < LIMITS['cad_baseline_pct']:
            out.append(f"baseline {cal['baseline'] * 1000:.1f} mm is {off:+.1f}% off the "
                       f"URDF's {cal['cad_baseline'] * 1000:.1f} mm (limit "
                       f"{LIMITS['cad_baseline_pct']}%): check the board measurement; "
                       "depth scales with it")
    return out


def report(cal):
    w = cal['size'][0]
    hfov = 2 * np.degrees(np.arctan(w / 2 / cal['p1'][0, 0]))
    lines = [
        f"views {cal['views']} (dropped {cal['dropped']}), model {cal['model']}",
        f"stereo RMS {cal['rms']:.3f} px; held-out row misalignment {cal['epipolar']:.3f} px "
        f"(5-coef {cal['epipolar_plumb']:.3f}, 8-coef {cal['epipolar_rational']:.3f}); "
        f"held-out scale error {cal['scale']:+.2f}%",
        f"baseline {cal['baseline'] * 1000:.2f} mm"
        + (f" (URDF {cal['cad_baseline'] * 1000:.1f} mm, "
           f"{(cal['baseline'] / cal['cad_baseline'] - 1) * 100:+.1f}%)"
           if cal.get('cad_baseline') else '')
        + f"; left fx {cal['k1'][0, 0]:.1f}, "
        f"right fx {cal['k2'][0, 0]:.1f}; rectified fx {cal['p1'][0, 0]:.1f} "
        f"(hfov {hfov:.0f} deg, varies {cal['edge']:.1f}% between halves); boards reached "
        f"{cal['reach'] * 100:.0f}% of the image"]
    lines += [f'PROBLEM: {p}' for p in cal['problems']] or ['all checks passed']
    return '\n'.join(lines)


def to_yaml(cal, side):
    """camera_calibration-style YAML dict for one eye."""
    i = '1' if side == 'left' else '2'

    def mat(m, rows, cols):
        return {'rows': rows, 'cols': cols,
                'data': [float(x) for x in np.asarray(m).reshape(-1)]}
    d = cal[f'd{i}']
    return {'image_width': int(cal['size'][0]), 'image_height': int(cal['size'][1]),
            'camera_name': f'{side}_{stream_name(cal["size"])}',
            'camera_matrix': mat(cal[f'k{i}'], 3, 3),
            'distortion_model': cal['model'],
            'distortion_coefficients': mat(d, 1, len(d)),
            'rectification_matrix': mat(cal[f'r{i}'], 3, 3),
            'projection_matrix': mat(cal[f'p{i}'], 3, 4)}


def scale_yaml(d, width, height):
    """A calibration YAML dict rescaled to width x height.

    Only valid when both images are the same crop of the sensor scaled
    differently (the wide stream is the full eye's crop shrunk to 352x256).
    Pixel centres map as x' = (x + 0.5) / s - 0.5; distortion and
    rectification are in normalised coordinates and do not change.
    """
    sx, sy = width / d['image_width'], height / d['image_height']
    k = list(d['camera_matrix']['data'])
    k[0], k[2] = k[0] * sx, (k[2] + 0.5) * sx - 0.5
    k[4], k[5] = k[4] * sy, (k[5] + 0.5) * sy - 0.5
    p = list(d['projection_matrix']['data'])
    p[0], p[2], p[3] = p[0] * sx, (p[2] + 0.5) * sx - 0.5, p[3] * sx
    p[5], p[6] = p[5] * sy, (p[6] + 0.5) * sy - 0.5
    out = dict(d, image_width=int(width), image_height=int(height))
    out['camera_name'] = d['camera_name'].replace('_wide', '_full')
    out['camera_matrix'] = dict(d['camera_matrix'], data=k)
    out['projection_matrix'] = dict(d['projection_matrix'], data=p)
    return out


class Coverage:
    """Which parts of the view the accepted boards have covered, and what to
    ask for next (directions are from the robot's point of view)."""

    GX, GY = 5, 4
    CELL_MIN = 4
    TILT_DEG, TILT_MIN = 18.0, 3
    # Distances are from the eyes to the middle of the board, in metres.
    # Closer than NEAR_M is a close-up, farther than FAR_M a far view, DIST_MIN
    # of each are wanted. In between is where the board is held for the rest:
    # at WORK_M a 27 mm square is 20 px in the full eyes (9 px in the wide
    # stream), at FAR_M 13 px, at MAX_M 9 px. The session of 2026-12-06 was
    # held at 0.85-1.5 m because nothing asked for less: squares of 5-8 px, a
    # board 50-80 px wide in an 800 px image.
    NEAR_M, FAR_M, DIST_MIN = 0.30, 0.60, 3
    WORK_M = 0.40                   # asked for in the cell and tilt phases
    NEAR_ASK_M, FAR_ASK_M = 0.25, 0.75
    MAX_M = 0.90                    # farther is never taken
    # The eyes' horizontal field of view, for guidance only (the solve does not
    # use it): fx 293 px at 800 wide, 131.5 px at 352 (calibrations of
    # 2026-12-05/06). With the 104 degrees guessed before them, and measured to
    # the board's first corner, distances read 7% long on average, 24% close up.
    HFOV_DEG = 107.0

    def __init__(self, size, pitch_x, pitch_y, min_views=35):
        self.size, self.min_views = size, min_views
        self.obj = object_points(pitch_x, pitch_y)
        f = size[0] / 2 / np.tan(np.radians(self.HFOV_DEG / 2))
        self.k = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1]])
        self.cells = np.zeros((2, self.GY, self.GX), int)
        self.tilt = {'left': 0, 'right': 0, 'up': 0, 'down': 0}
        self.near = self.far = 0
        self.views = []             # (centre px, distance, normal)

    def pose(self, pts):
        """(centre px, distance from the eye to the middle of the board in m,
        the board's normal towards the camera)."""
        ok, rv, tv = cv2.solvePnP(self.obj, pts.astype(np.float64), self.k, None)
        rot = cv2.Rodrigues(rv)[0]
        n = rot[:, 2]
        n = n if n[2] < 0 else -n    # facing the camera
        middle = rot @ self.obj.mean(axis=0) + tv.ravel()
        return pts.mean(0), float(np.linalg.norm(middle)), n

    def band(self):
        """(distance asked for, farthest taken) in the current phase. Far
        views are taken only once they are asked for or anything goes; until
        then the board stays within FAR_M, where its squares are big enough
        to place the corners well."""
        kind = (self.goal() or ('any', None))[0]
        ask = {'near': self.NEAR_ASK_M, 'far': self.FAR_ASK_M}.get(kind, self.WORK_M)
        return ask, self.MAX_M if kind in ('far', 'any') else self.FAR_M

    def too_far(self, pts):
        """How much closer (m) the board has to come to be at the distance
        asked for, if it is beyond the farthest taken now; else None."""
        ask, farthest = self.band()
        dist = self.pose(pts)[1]
        return dist - ask if dist > farthest else None

    def similar(self, pts):
        """(view index, centre shift px, distance change, angle deg) of the first
        accepted view this board pose is too close to, or None if it is new."""
        c, dist, n = self.pose(pts)
        for i, (c0, d0, n0) in enumerate(self.views):
            angle = np.degrees(np.arccos(np.clip(np.dot(n, n0), -1, 1)))
            shift, change = float(np.linalg.norm(c - c0)), dist / d0 - 1
            if shift < 25 * px_scale(self.size) and abs(change) < 0.15 and angle < 10:
                return i, shift, float(change), float(angle)
        return None

    def is_new(self, pts):
        return self.similar(pts) is None

    def describe(self, pts):
        """Where the board is, for the log: centre px, distance m, tilt deg."""
        c, dist, n = self.pose(pts)
        tilt_lr = np.degrees(np.arcsin(np.clip(n[0], -1, 1)))
        tilt_ud = np.degrees(np.arcsin(np.clip(n[1], -1, 1)))
        return (f'centre ({c[0]:.0f},{c[1]:.0f}) px, {dist:.2f} m, '
                f'tilt {tilt_lr:+.0f} deg right / {tilt_ud:+.0f} deg down')

    def add(self, left, right):
        c, dist, n = self.pose(left)
        self.views.append((c, dist, n))
        for e, pts in enumerate((left, right)):
            gx = np.clip((pts[:, 0] / self.size[0] * self.GX).astype(int), 0, self.GX - 1)
            gy = np.clip((pts[:, 1] / self.size[1] * self.GY).astype(int), 0, self.GY - 1)
            np.add.at(self.cells[e], (gy, gx), 1)
        s = np.sin(np.radians(self.TILT_DEG))
        self.tilt['right'] += n[0] > s
        self.tilt['left'] += n[0] < -s
        self.tilt['down'] += n[1] > s
        self.tilt['up'] += n[1] < -s
        self.near += dist < self.NEAR_M
        self.far += dist > self.FAR_M

    def goal(self):
        """What is still missing, first things first, or None when done:
        ('cell', (x, y)), ('tilt', side), ('near', None), ('far', None) or
        ('any', None). calib_guide puts it into words."""
        cells = self.cells.min(axis=0)
        if (cells < self.CELL_MIN).any():
            # corners of the image last: they need the board close
            order = sorted(((int(cells[y, x]), x, y) for y in range(self.GY)
                            for x in range(self.GX) if cells[y, x] < self.CELL_MIN),
                           key=lambda c: (abs(c[1] - 2) + abs(c[2] - 1.5), c[0]))
            _, x, y = order[0]
            return 'cell', (x, y)
        for side, count in self.tilt.items():
            if count < self.TILT_MIN:
                return 'tilt', side
        if self.near < self.DIST_MIN:
            return 'near', None
        if self.far < self.DIST_MIN:
            return 'far', None
        if len(self.views) < self.min_views:
            return 'any', None
        return None

    def remaining(self, goal):
        """How much of ``goal`` is still missing (corner points for a cell,
        views for the rest)."""
        kind, key = goal
        if kind == 'cell':
            return max(0, self.CELL_MIN - int(self.cells.min(axis=0)[key[1], key[0]]))
        if kind == 'tilt':
            return max(0, self.TILT_MIN - int(self.tilt[key]))
        if kind in ('near', 'far'):
            return max(0, self.DIST_MIN - int(getattr(self, kind)))
        return max(0, self.min_views - len(self.views))

    def cell_of(self, x, y):
        """Pixel bounds (x0, y0, x1, y1) of a coverage cell."""
        w, h = self.size[0] / self.GX, self.size[1] / self.GY
        return x * w, y * h, (x + 1) * w, (y + 1) * h

    def hits(self, left, right, x, y):
        """Corners of this board inside a cell, in the eye that has fewer."""
        x0, y0, x1, y1 = self.cell_of(x, y)
        return min(int(((p[:, 0] >= x0) & (p[:, 0] < x1) & (p[:, 1] >= y0) & (p[:, 1] < y1)).sum())
                   for p in (left, right))

    def summary(self):
        done = int((self.cells.min(axis=0) >= self.CELL_MIN).sum())
        return (f'{len(self.views)} views, coverage {done}/{self.GX * self.GY}, tilts '
                f'{self.tilt}, near {self.near}, far {self.far}')
