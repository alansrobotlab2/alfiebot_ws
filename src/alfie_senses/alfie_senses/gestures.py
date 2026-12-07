"""
Gestures from body keypoints (no ROS here).

Keypoints are the 17 COCO points as an array (17, 3) of (x, y, confidence)
in image pixels (y down). Single-frame tests return booleans; GestureState
smooths them over a track's recent frames, since body_node sees each person
~3 times a second and one bad pose shouldn't count.

  pointing  an arm held straight (elbow > 150 deg), out from the body (the
            wrist at least 0.7 torso lengths from the shoulder) and not hanging
            down (> 35 deg from straight down).
  waving    a wrist clearly above its shoulder (by a quarter of the torso, or
            0.4 shoulder widths when the hips are out of view), both seen with
            confidence, in 3 of the last 4 frames (~1.5 s). At ~3 Hz the
            side-to-side motion itself aliases, so a raised hand counts.
  lying     the torso (mid-shoulder to mid-hip) more than 55 deg from
            vertical, and either the box wider than tall or the hips under
            LYING_HIP_M above the floor when depth knows.
"""
import math
from collections import deque

import numpy as np

NOSE, L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST, L_HIP, R_HIP = \
    0, 5, 6, 7, 8, 9, 10, 11, 12
ARMS = ((L_SHOULDER, L_ELBOW, L_WRIST), (R_SHOULDER, R_ELBOW, R_WRIST))
MIN_CONF = 0.3
STRAIGHT_DEG = 150.0
REACH = 0.7          # wrist-shoulder distance, in torso lengths
DOWN_DEG = 35.0      # an arm within this of straight down is just hanging
RAISED_CONF = 0.5    # shoulder and wrist, for a raised hand
RAISED_TORSO = 0.25  # the wrist this far above the shoulder, in torso lengths
RAISED_SHOULDERS = 0.4   # ... or in shoulder widths, with the hips out of view
PERSON_CONF = 0.5    # a keypoint this confident is really there
# A real person shows a shoulder and at least this many confident points
# (measured live: 15 of 17 on a person, 7-8 on clutter).
PERSON_POINTS = 9
SAME_PERSON = 0.12   # two poses this close (of the box height) are one person
LYING_DEG = 55.0
LYING_HIP_M = 0.45


def _ok(kp, *idx):
    return all(kp[i, 2] >= MIN_CONF for i in idx)


def _mid(kp, a, b):
    return (kp[a, :2] + kp[b, :2]) / 2.0


def torso_length(kp):
    """Pixels from mid-shoulder to mid-hip, or None."""
    if not _ok(kp, L_SHOULDER, R_SHOULDER, L_HIP, R_HIP):
        return None
    return float(np.linalg.norm(_mid(kp, L_SHOULDER, R_SHOULDER) - _mid(kp, L_HIP, R_HIP)))


def _angle(a, b, c):
    """Angle at b (degrees) of a-b-c."""
    v1, v2 = a - b, c - b
    n = np.linalg.norm(v1) * np.linalg.norm(v2)
    if n < 1e-6:
        return 0.0
    return math.degrees(math.acos(float(np.clip(v1 @ v2 / n, -1.0, 1.0))))


def pointing_arm(kp):
    """(shoulder, wrist) pixel points of an arm pointing, or None (the
    straighter, longer one if both)."""
    torso = torso_length(kp)
    if torso is None or torso < 5:
        return None
    best = None
    for s, e, w in ARMS:
        if not _ok(kp, s, e, w):
            continue
        S, E, W = kp[s, :2], kp[e, :2], kp[w, :2]
        if _angle(S, E, W) < STRAIGHT_DEG:
            continue
        reach = float(np.linalg.norm(W - S))
        if reach < REACH * torso:
            continue
        d = W - S                      # image y is down: hanging is (0, +1)
        down = math.degrees(math.acos(float(np.clip(d[1] / max(reach, 1e-6), -1, 1))))
        if down < DOWN_DEG:
            continue
        if best is None or reach > best[0]:
            best = (reach, S.copy(), W.copy())
    return None if best is None else (best[1], best[2])


def hand_raised(kp):
    torso = torso_length(kp)
    if torso:
        margin = RAISED_TORSO * torso
    elif _ok(kp, L_SHOULDER, R_SHOULDER):
        margin = RAISED_SHOULDERS * float(np.linalg.norm(kp[L_SHOULDER, :2] - kp[R_SHOULDER, :2]))
    else:
        return False
    for s, _, w in ARMS:
        if (kp[s, 2] >= RAISED_CONF and kp[w, 2] >= RAISED_CONF
                and kp[w, 1] < kp[s, 1] - max(margin, 4.0)):
            return True
    return False


def plausible(kp):
    """Is this pose a person? The detector's "a person" boxes at a low
    threshold include furniture and clutter, where ViTPose finds no confident
    points. A real one, from any side, shows a shoulder and several more."""
    sure = kp[:, 2] >= PERSON_CONF
    return bool(sure[[L_SHOULDER, R_SHOULDER]].any() and int(sure.sum()) >= PERSON_POINTS)


def same_person(a, b, box_height):
    """Two poses from overlapping boxes that put the same joints in the same
    places are one person detected twice."""
    both = (a[:, 2] >= PERSON_CONF) & (b[:, 2] >= PERSON_CONF)
    if int(both.sum()) < 4:
        return False
    d = np.linalg.norm(a[both, :2] - b[both, :2], axis=1)
    return float(d.mean()) < SAME_PERSON * box_height


def lying(kp, box_wh=None, hip_height_m=None):
    if not _ok(kp, L_SHOULDER, R_SHOULDER, L_HIP, R_HIP):
        return False
    v = _mid(kp, L_SHOULDER, R_SHOULDER) - _mid(kp, L_HIP, R_HIP)
    n = float(np.linalg.norm(v))
    if n < 5:
        return False
    from_vertical = math.degrees(math.acos(min(1.0, abs(float(v[1])) / n)))
    if from_vertical < LYING_DEG:
        return False
    if hip_height_m is not None:
        return hip_height_m < LYING_HIP_M
    return box_wh is not None and box_wh[0] > box_wh[1]


class GestureState:
    """Per-track smoothing: pointing counts when seen in ``need`` of the last
    ``window`` frames, a raised hand in ``raised_need`` of them (lying:
    ``lying_need`` frames in a row)."""

    def __init__(self, window=4, need=2, lying_need=3, raised_need=3):
        self.window, self.need, self.lying_need = window, need, lying_need
        self.raised_need = raised_need
        self.point = deque(maxlen=window)
        self.raised = deque(maxlen=window)
        self.lie = deque(maxlen=lying_need)

    def update(self, pointing, raised, lie):
        self.point.append(bool(pointing))
        self.raised.append(bool(raised))
        self.lie.append(bool(lie))
        return (sum(self.point) >= self.need,
                sum(self.raised) >= self.raised_need,
                len(self.lie) == self.lying_need and all(self.lie))


def ray_to_floor(origin, through, floor_z=0.0, max_m=6.0):
    """Where the line from ``origin`` through ``through`` (3D, z up) meets the
    floor, or (when it doesn't go down) the point ``max_m`` along it,
    flattened. None if the two points coincide."""
    o, t = np.asarray(origin, float), np.asarray(through, float)
    d = t - o
    n = float(np.linalg.norm(d))
    if n < 1e-3:
        return None
    d /= n
    if d[2] < -0.05:
        s = (floor_z - o[2]) / d[2]
        if 0 < s <= max_m:
            p = o + s * d
            return float(p[0]), float(p[1])
    flat = math.hypot(d[0], d[1])
    if flat < 1e-3:
        return None
    reach = min(max_m, 3.0)
    return float(o[0] + d[0] / flat * reach), float(o[1] + d[1] / flat * reach)
