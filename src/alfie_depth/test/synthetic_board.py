"""Render the printed chessboard through a known distorted stereo pair."""
import cv2
import numpy as np

from alfie_depth import calib_core as cc

SIZE = (352, 256)
PITCH = 0.027
BASELINE = 0.0615
# A monotonic wide-angle lens (close to equidistant, ~104 deg across the frame)
K1 = np.array([[193.0, 0, 178.5], [0, 192.6, 126.0], [0, 0, 1]])
K2 = np.array([[192.2, 0, 173.0], [0, 192.0, 130.5], [0, 0, 1]])
D1 = np.array([0.100, 0, 0.0004, -0.0006, 0, 0.383, 0, 0])
D2 = np.array([0.102, 0, -0.0005, 0.0004, 0, 0.386, 0, 0])
R = cv2.Rodrigues(np.array([0.006, -0.011, 0.008]))[0]
T = R @ np.array([-BASELINE, 0.0012, -0.0008])
SS = 4                          # supersampling, so edges are antialiased


def _rays(k, d):
    w, h = SIZE
    u, v = np.meshgrid((np.arange(w * SS) + .5) / SS - .5, (np.arange(h * SS) + .5) / SS - .5)
    p = cv2.undistortPointsIter(np.stack([u, v], -1).reshape(-1, 1, 2), k, d, None, None,
                                (cv2.TERM_CRITERIA_COUNT, 60, 0))
    return np.concatenate([p.reshape(-1, 2), np.ones((w * h * SS * SS, 1))], 1)


_CACHE = {}


def eye(rot, trans, which, rng, quality=70):
    """One eye's JPEG-decoded grey image of a board at pose (rot, trans)."""
    if which not in _CACHE:
        _CACHE[which] = _rays(*((K1, D1) if which == 0 else (K2, D2)))
    rays = _CACHE[which]
    if which:
        rot, trans = R @ rot, R @ trans + T
    n = rot[:, 2]
    s = (n @ trans) / (rays @ n)
    local = (rays * s[:, None] - trans) @ rot
    i, j = np.floor(local[:, 0] / PITCH), np.floor(local[:, 1] / PITCH)
    inside = (i >= -1) & (i < cc.COLS) & (j >= -1) & (j < cc.ROWS) & (s > 0)
    paper = (abs(local[:, 0] - 3.5 * PITCH) < .1397) & (abs(local[:, 1] - 2 * PITCH) < .108)
    val = np.where(paper & (s > 0), 205.0, 95.0)
    val = np.where(inside & ((i + j) % 2 == 0), 40.0, val)
    img = val.reshape(SIZE[1] * SS, SIZE[0] * SS)
    img = cv2.resize(img, SIZE, interpolation=cv2.INTER_AREA)
    img = cv2.GaussianBlur(img, (0, 0), 0.6)
    img *= np.linspace(0.8, 1.1, SIZE[0])[None, :]
    img = np.clip(img + rng.normal(0, 2.5, img.shape), 0, 255).astype(np.uint8)
    return cv2.imdecode(cv2.imencode('.jpg', img, [1, quality])[1], 0)


def random_pose(rng, spread=1.0):
    tilt = rng.uniform(-40, 40, 2)
    rot = cv2.Rodrigues(np.radians([tilt[0], tilt[1], 0.0]))[0] @ cv2.Rodrigues(
        np.radians([0.0, 0.0, rng.uniform(-30, 30)]))[0]
    z = rng.uniform(0.22, 0.6)
    centre = np.array([rng.uniform(-.85, .85) * z, rng.uniform(-.6, .6) * z, z])
    centre[:2] *= spread
    return rot, centre - rot @ np.array([3.5 * PITCH, 2 * PITCH, 0])


def true_points(rot, trans, which):
    k, d = (K1, D1) if which == 0 else (K2, D2)
    if which:
        rot, trans = R @ rot, R @ trans + T
    return cv2.projectPoints(cc.object_points(PITCH, PITCH), cv2.Rodrigues(rot)[0], trans,
                             k, d)[0].reshape(-1, 2)
