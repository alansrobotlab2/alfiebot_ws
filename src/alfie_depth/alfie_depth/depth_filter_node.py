#!/usr/bin/env python3
r"""
Depth clean-up between DisparityToDepth and everything that reads the depth.

    depth_raw --dark, edge, self filter, floor band--> depth    (guard, senses, RTAB-Map)
                                           |      \--motion gate--> depth_mapped   (nvblox only)
                                           \--one point per cube--> points         (Foxglove)

Dark filter. Where the image is nearly black the stereo net has nothing to
match and invents a smooth surface, and C-Fast-FoundationStereo has no
confidence output to say so. Measured 2026-12-12 (evening, the room lit by
monitors, floor and the space under the desk at 14-18 of 255 against 90-140
for the lit parts): the net put the dark floor at about half its distance,
0.4-0.7 m above the ground, so nvblox mapped a solid obstacle over the free
floor; in the lit parts it agreed with triangulated features within 1 %. So a
pixel in a dark part of the image (window mean below ``dark_below``) is kept
only if the two eyes confirm its depth: the left window and the right window
the depth points to must correlate (ZNCC >= ``dark_min_match``). On 6 frames
of that scene, against SGBM on the contrast-stretched pair: 93 % of the
wrong obstacle-height pixels dropped, 18 % of the right ones. A brightness
limit alone dropped as many wrong ones but 39 % of the right ones (a black
chair in front of Alfie is dark too, but it does match). Lit pixels are left
alone: there the net is right on plain walls, where the windows hold only
noise and do not correlate.
Without the image pair of a depth frame the check cannot run: the frame still
goes out on ``depth``, but not to nvblox. Off with the ESS gate, where it only
cost coverage: 16 % of all pixels were ones ESS had confirmed and the dark
filter still dropped, and Fast-FS at 960x576 agreed with 95 % of those.

ESS gate (``ess_gate``, launched with model:=fast_foundationstereo_gated).
C-Fast-FoundationStereo has no confidence output and in the dark it invents
whole surfaces; ESS is noisier but leaves a pixel empty when it cannot match
it. Both run on the same rectified pair, and a Fast-FS pixel is kept only
where ESS has a depth too and the two agree within ``ess_gate_rel`` of the
ESS depth. Measured offline 2026-12-16 (6 head poses at dusk, 30 pairs each;
the numbers are in the README, "Models"): in the darkest view Fast-FS put 21 %
of the open floor into nvblox's obstacle slice in every frame even after the
dark filter, gated 0 %. An agreement of 5 % cut coverage by a quarter; at 20 %
phantoms came back in a dim view. Only dropping what ESS contradicts does not
work: in the dark ESS is empty, not contradicting.
The ESS depth arrives on ``depth_raw_ess`` with the same stamp, in either
order (``StampPairer``). A Fast-FS frame that never gets one is dropped, from
``depth`` too: the guard holds the base for what it sees there. If ESS dies,
``depth`` stops and the supervisor restarts the pipeline.

Edge filter. A learned stereo net (ESS, FoundationStereo) smooths depth across an
object's silhouette, so the pixels at a depth jump land in the air between the
object and what is behind it ("flying pixels"). A valid pixel whose depth differs
from a 4-neighbour by more than ``edge_rel`` of its own depth is dropped, and the
drop is grown by ``edge_dilate_px``. Surfaces seen at a slant change far less than
that per pixel: the floor from 1.1 m high changes < 1% per pixel out to 3 m at
960x576, a wall seen at 80 degrees ~2%. ``edge_rel`` is per pixel, so the same
setting removes about twice the slope on the half-resolution (wide) stream.

Self filter. Depth points inside Alfie's own body column (a box around
base_footprint, ``body_box``) are Alfie himself: his shoulders or arms when the
head turns and looks down, or noise right under the cameras. So are points
within ``arm_radius`` of his arms, wherever they are: capsules along each arm
chain (``arm_chains``: shoulder, upper arm, elbow, wrist, hand, gripper, from
TF at the frame's stamp). The box alone missed the "folded" rest posture
(forearms forward from the elbow, grippers ~0.38 m out at 0.5 m up): with the
head down the guard saw them as an obstacle at his front edge and held him
for tens of seconds at a time, in open corridors (2026-12-14). Nothing else can
be where he stands, so they are dropped. Mapped, one such cell put Alfie's own
spot inside an obstacle in nvblox; Nav2 then refused every goal from there and
every recovery said "Collision Ahead" (2026-12-11, come here / follow me). If
TF has no answer for a frame it is not filtered.

Floor band. Over open floor the depth does not lie flat: measured 2026-12-13
(dark wood floor, dim room, head level and 23 deg down) the floor's median
height rose with range, +3 cm at 0.6 m, +9 at 1.6 m, +13 at 2.1 m, +17 at
3.4 m, with only 3-4 cm of scatter around that. That is a camera pitched ~3
deg lower than TF says, or a stereo depth error growing with range (floor fits
at several head angles gave 2-10 deg; too cluttered to tell which). Beyond
~1.8 m the floor cleared nvblox's 0.10 m obstacle slice: lethal cells over
free floor, which closed doorways to the planner and boxed MPPI in. So a
point above the floor but lower than ``floor_band_m + floor_band_per_m *
ground range`` (4 cm + 6.5 cm per m: 7 cm at 0.5 m, 14 at 1.5 m, 24 at 3 m)
is put on the floor: its depth becomes the distance at which its ray meets
the floor. nvblox then sees floor there and clears what it had marked above
it, instead of only not marking it. What is lower than the band is seen once
Alfie is near enough (a 15 cm box from 1.7 m). Points below the floor are
left alone (the guard's drop-off check reads them). Needs the same TF as
the self filter; without it the frame is not changed.

Motion gate. While the head pans or the base turns, the frame is motion-blurred
(stereo matching gets worse) and any error in the stamp puts it in the map at the
wrong angle. The camera's rotation rate in ``odom`` over the last ``gate_window_s``
is read from TF (head and base together); above ``max_map_rate`` the frame is
not passed to nvblox. The live consumers still get every frame on ``depth``. If
TF has no answer the frame is passed (nvblox then decides).

Points. The coloured cloud to look at (``points``) is made from the filtered
depth, so it shows what the map is given: one point per ``points_leaf_m`` cube
out to ``points_max_range``.

Invalid pixels are 0 (as RTAB-Map and nvblox expect; the Python consumers drop
both 0 and NaN).
"""

import math

import numpy as np
import cv2
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_bringup.spin import spin


def edge_mask(z, edge_rel, dilate_px):
    """True where a valid pixel sits on a depth jump (see module docstring)."""
    valid = np.isfinite(z) & (z > 0)
    zz = np.where(valid, z, 0.0).astype(np.float32)
    bad = np.zeros(z.shape, bool)
    # horizontal and vertical neighbour pairs, both valid
    for a, b, va, vb in ((zz[:, 1:], zz[:, :-1], valid[:, 1:], valid[:, :-1]),
                         (zz[1:, :], zz[:-1, :], valid[1:, :], valid[:-1, :])):
        both = va & vb
        jump = np.abs(a - b)
        # compare with the nearer of the two depths: both pixels are marked
        lim = edge_rel * np.minimum(a, b)
        hit = both & (jump > lim)
        if a.shape[1] != z.shape[1]:          # horizontal pairs
            bad[:, 1:] |= hit
            bad[:, :-1] |= hit
        else:                                 # vertical pairs
            bad[1:, :] |= hit
            bad[:-1, :] |= hit
    if dilate_px > 0 and bad.any():
        k = np.ones((2 * dilate_px + 1, 2 * dilate_px + 1), np.uint8)
        bad = cv2.dilate(bad.astype(np.uint8), k).astype(bool)
    return bad & valid


class StampPairer:
    """Two streams paired by stamp: ``add`` returns ``(a, b)`` when both sides
    of a stamp are there, in either order of arrival, else None.

    Pairs only come out forward in time. Once one is out, whatever is older is
    dropped, so a partner that arrives late cannot put an old frame after a
    newer one. ``dropped`` counts the ``a`` frames that went without a pair."""

    def __init__(self, keep=4):
        self._waiting = ({}, {})
        self._keep = keep
        self._last = None
        self.dropped = 0

    def add(self, side, key, value):
        """``side``: 0 for an ``a``, 1 for a ``b``. ``key`` orders in time."""
        if self._last is not None and key <= self._last:
            self.dropped += side == 0
            return None
        mine, other = self._waiting[side], self._waiting[1 - side]
        mine[key] = value
        if key in other:
            pair = self._waiting[0].pop(key), self._waiting[1].pop(key)
            self._last = key
            self._forget(key)
            return pair
        if len(mine) > self._keep:
            self._forget(sorted(mine)[-self._keep])
        return None

    def _forget(self, before):
        for side, waiting in enumerate(self._waiting):
            for key in [k for k in waiting if k < before]:
                del waiting[key]
                self.dropped += side == 0


def match_size(z, shape):
    """Depth ``z`` (0 or NaN = invalid) brought down to ``shape``: the mean of
    the valid pixels that fall on each one, 0 where there are none."""
    ok = np.isfinite(z) & (z > 0)
    z = np.where(ok, z, 0.0).astype(np.float32)
    if z.shape == tuple(shape):
        return z
    size = (shape[1], shape[0])
    share = cv2.resize(ok.astype(np.float32), size, interpolation=cv2.INTER_AREA)
    total = cv2.resize(z, size, interpolation=cv2.INTER_AREA)
    return np.where(share > 0, total / np.maximum(share, 1e-6), 0.0).astype(np.float32)


def ess_gate_mask(z, ess, rel):
    """True where ESS does not back a valid pixel of ``z``: it has no depth
    there, or one that differs by more than ``rel`` of the ESS depth."""
    e = match_size(ess, z.shape)
    valid = np.isfinite(z) & (z > 0)
    with np.errstate(invalid='ignore'):
        agree = (e > 0) & (np.abs(z - e) <= rel * e)
    return valid & ~agree


def dark_mask(z, left, right, fb, dark_below, min_match, win):
    """True where a valid depth pixel lies in a dark part of the image and the
    two eyes do not confirm it (see module docstring). ``left``/``right``:
    grey float32 images of the rectified pair at the depth's size; ``fb`` =
    focal length x baseline (px m), so the disparity is fb / depth."""
    h, w = z.shape
    valid = np.isfinite(z) & (z > 0)
    disp = np.where(valid, fb / np.maximum(z, 1e-3), 0.0).astype(np.float32)
    # the right image as the depth says the left eye should see it
    xs = np.arange(w, dtype=np.float32)[None, :] - disp
    ys = np.repeat(np.arange(h, dtype=np.float32)[:, None], w, axis=1)
    seen = cv2.remap(right, xs, ys, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    k = (win, win)
    ml, mr = cv2.blur(left, k), cv2.blur(seen, k)
    vl = cv2.blur(left * left, k) - ml * ml
    vr = cv2.blur(seen * seen, k) - mr * mr
    cov = cv2.blur(left * seen, k) - ml * mr
    match = cov / np.sqrt(np.maximum(vl, 1e-6) * np.maximum(vr, 1e-6))
    return valid & (ml < dark_below) & (match < min_match)


def voxel_points(z, rgb, k, leaf, z_min, z_max):
    """One coloured point per ``leaf`` cube from a depth image: (xyz float32
    (N, 3) in the camera frame, rgb uint8 (N, 3)). The point is the mean of
    the cube's pixels, the colour that of one of them. Pixels are skipped so
    that those left are still closer together than ``leaf`` at ``z_max``."""
    fx, fy, cx, cy = k
    step = max(1, int(leaf * min(fx, fy) / z_max))
    d = z[::step, ::step]
    ok = np.isfinite(d) & (d > z_min) & (d < z_max)
    if not ok.any():
        return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
    v, u = np.nonzero(ok)
    d = d[ok].astype(np.float64)
    pts = np.stack([(u * step - cx) / fx * d, (v * step - cy) / fy * d, d], axis=1)
    cell = np.floor(pts / leaf).astype(np.int64)
    key = (cell[:, 0] + (1 << 20)) | ((cell[:, 1] + (1 << 20)) << 21) | (cell[:, 2] << 42)
    _, first, inv, count = np.unique(key, return_index=True, return_inverse=True,
                                     return_counts=True)
    xyz = np.stack([np.bincount(inv, pts[:, i], len(first)) / count for i in range(3)],
                   axis=1).astype(np.float32)
    return xyz, rgb[::step, ::step][ok][first]


def grey(msg):
    """(grey float32, rgb uint8) of an rgb8 / bgr8 / mono8 Image, or None."""
    if msg.encoding == 'mono8':
        g = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        return g.astype(np.float32), np.repeat(g[:, :, None], 3, axis=2)
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        a = a[:, :, ::-1]
    return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY).astype(np.float32), a


def body_mask(z, k, rot, trans, box):
    """True where a valid depth pixel's point lies inside ``box`` =
    (x_lo, x_hi, y_lo, y_hi, z_lo, z_hi), all in the body frame. ``k`` =
    (fx, fy, cx, cy) of the depth image; ``rot``/``trans`` take camera
    (optical) coordinates into the body frame."""
    h, w = z.shape
    fx, fy, cx, cy = k
    rx = (np.arange(w, dtype=np.float32) - cx) / fx
    ry = (np.arange(h, dtype=np.float32) - cy) / fy
    valid = np.isfinite(z) & (z > 0)
    zz = np.where(valid, z, 0.0).astype(np.float32)
    inside = valid
    for axis, lo, hi in ((0, box[0], box[1]), (1, box[2], box[3]), (2, box[4], box[5])):
        r = rot[axis]
        # body coordinate = z * (r0 * rx + r1 * ry + r2) + t
        coef = r[0] * rx[None, :] + r[1] * ry[:, None] + r[2]
        c = zz * coef + trans[axis]
        inside = inside & (c > lo) & (c < hi)
    return inside


def segment_distance(p, a, b):
    """Distance from each point of ``p`` (N, 3) to the segment a-b."""
    ab = b - a
    den = float(ab @ ab)
    t = np.zeros(len(p), np.float32) if den < 1e-12 else np.clip((p - a) @ ab / den, 0.0, 1.0)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


def arm_mask(z, k, rot, trans, chains, radius):
    """True where a valid depth pixel's point lies within ``radius`` of an
    arm: ``chains`` is a list of point lists (each (3,) in the body frame,
    shoulder to fingertip), consecutive points joined by capsules. ``k``,
    ``rot``, ``trans`` as for body_mask."""
    h, w = z.shape
    out = np.zeros((h, w), bool)
    pts = [np.asarray(c, np.float32) for c in chains if len(c) >= 2]
    if not pts:
        return out
    allp = np.vstack(pts)
    lo, hi = allp.min(0) - radius, allp.max(0) + radius
    fx, fy, cx, cy = k
    # No arm point is farther from the camera than this, and a pixel's depth
    # is at most its distance: everything beyond is skipped before any maths.
    reach = float(np.max(np.linalg.norm(allp - np.asarray(trans, np.float32), axis=1))) + radius
    valid = np.isfinite(z) & (z > 0) & (z < reach)
    vv, uu = np.nonzero(valid)
    zz = z[vv, uu].astype(np.float32)
    cam = np.stack([(uu - cx) / fx * zz, (vv - cy) / fy * zz, zz], axis=1)
    body = cam @ np.asarray(rot, np.float32).T + np.asarray(trans, np.float32)
    near = np.all((body > lo) & (body < hi), axis=1)
    if not near.any():
        return out
    q = body[near]
    hit = np.zeros(len(q), bool)
    for c in pts:
        for a, b in zip(c[:-1], c[1:]):
            hit |= segment_distance(q, a, b) < radius
    idx = np.nonzero(near)[0][hit]
    out[vv[idx], uu[idx]] = True
    return out


def floor_band(z, k, rot, trans, band_m, band_per_m):
    """Depth with the points just above the floor put on it, and how many
    were. A valid pixel whose point (body frame, floor at z = 0) is above the
    floor and lower than ``band_m + band_per_m * ground range`` gets the depth
    at which its ray meets the floor; one whose ray does not go down is
    dropped (0). ``k`` = (fx, fy, cx, cy); ``rot``/``trans`` take camera
    (optical) coordinates into the body frame."""
    h, w = z.shape
    fx, fy, cx, cy = k
    rx = (np.arange(w, dtype=np.float32) - cx) / fx
    ry = (np.arange(h, dtype=np.float32) - cy) / fy
    valid = np.isfinite(z) & (z > 0)
    zz = np.where(valid, z, 0.0).astype(np.float32)
    coef = [rot[a][0] * rx[None, :] + rot[a][1] * ry[:, None] + rot[a][2] for a in range(3)]
    bx, by, bz = (zz * coef[a] + trans[a] for a in range(3))
    band = valid & (bz > 0.0) & (bz < band_m + band_per_m * np.hypot(bx, by))
    n = int(band.sum())
    if not n:
        return z, 0
    down = coef[2] < -1e-6
    snapped = np.where(down, -trans[2] / np.where(down, coef[2], -1.0), 0.0)
    out = z.copy()
    out[band] = snapped[band]
    return out, n


def quat_matrix(q):
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rotation_angle(q1, q2):
    """Angle (rad) of the rotation between two unit quaternions (x, y, z, w)."""
    d = abs(sum(a * b for a, b in zip(q1, q2)))
    return 2.0 * math.acos(min(1.0, d))


class DepthFilterNode(Node):
    def __init__(self):
        super().__init__('depth_filter')
        self.declare_parameter('dark_filter', True)
        self.declare_parameter('dark_below', 40.0)        # window mean, of 255
        self.declare_parameter('dark_min_match', 0.6)     # ZNCC
        self.declare_parameter('dark_window_px', 9)       # tuned at 480x288
        self.declare_parameter('ess_gate', False)
        self.declare_parameter('shared_images', [''])     # see the launch file
        self.declare_parameter('ess_gate_rel', 0.10)
        self.declare_parameter('edge_filter', True)
        self.declare_parameter('edge_rel', 0.05)
        self.declare_parameter('edge_dilate_px', 1)
        self.declare_parameter('self_filter', True)
        self.declare_parameter('body_frame', 'base_footprint')
        # Chassis and wheels +-0.124 x +-0.116 m, tucked shoulders +-0.138 m
        # (nav2.yaml footprint), with ~5 cm to spare; floor to above the
        # shoulders. Arms reaching forward stick out of it.
        self.declare_parameter('body_box', [-0.18, 0.18, -0.20, 0.20, 0.03, 1.3])
        # ... so the arms get capsules of their own, from TF (URDF links).
        self.declare_parameter('arm_filter', True)
        self.declare_parameter('arm_chains', [
            'left_shoulder_link,left_arm_upper_link,left_arm_lower_link,left_wrist_link,'
            'left_hand_link,left_gripper_active_link',
            'right_shoulder_link,right_arm_upper_link,right_arm_lower_link,right_wrist_link,'
            'right_hand_link,right_gripper_active_link'])
        # Servo housings and the gripper's fingers: ~5 cm round the link axes,
        # and stereo puts surfaces a few cm off.
        self.declare_parameter('arm_radius', 0.09)
        self.declare_parameter('floor_band', True)
        self.declare_parameter('floor_band_m', 0.04)
        self.declare_parameter('floor_band_per_m', 0.065)
        self.declare_parameter('motion_gate', True)
        self.declare_parameter('max_map_rate', 1.0)       # rad/s
        self.declare_parameter('gate_window_s', 0.1)
        self.declare_parameter('fixed_frame', 'odom')
        self.declare_parameter('points', True)
        self.declare_parameter('points_leaf_m', 0.05)
        self.declare_parameter('points_max_range', 3.0)   # m along the view; the trusted range
        self.declare_parameter('stats_period_s', 30.0)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self._dark = gp('dark_filter')
        self._dark_below = float(gp('dark_below'))
        self._dark_match = float(gp('dark_min_match'))
        self._dark_win = int(gp('dark_window_px'))
        self._ess_gate = gp('ess_gate')
        self._ess_rel = float(gp('ess_gate_rel'))
        self._edge = gp('edge_filter')
        self._edge_rel = gp('edge_rel')
        self._dilate = int(gp('edge_dilate_px'))
        self._self = gp('self_filter')
        self._body = gp('body_frame')
        self._box = [float(v) for v in gp('body_box')]
        self._arms = gp('arm_filter')
        self._chains = [[f.strip() for f in c.split(',') if f.strip()] for c in gp('arm_chains')]
        self._arm_r = float(gp('arm_radius'))
        self._floor = gp('floor_band')
        self._band = (float(gp('floor_band_m')), float(gp('floor_band_per_m')))
        self._k = None
        self._fb = None
        self._motion_gate = gp('motion_gate')
        self._max_rate = gp('max_map_rate')
        self._window = Duration(seconds=gp('gate_window_s'))
        self._fixed = gp('fixed_frame')
        self._points = gp('points')
        self._leaf = float(gp('points_leaf_m'))
        self._points_range = float(gp('points_max_range'))

        self._tf = Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = TransformListener(self._tf, self)

        # Reliable, like DisparityToDepth: RTAB-Map subscribes reliable, and the
        # best-effort subscribers (nvblox, guard, senses) take a reliable publisher.
        out_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self._pub = self.create_publisher(Image, 'depth', out_qos)
        self._pub_map = self.create_publisher(Image, 'depth_mapped', out_qos)
        self._pub_points = (self.create_publisher(PointCloud2, 'points', out_qos)
                            if self._points else None)
        # The rectified pair the network was given (its size, the depth's
        # stamp): the last few of each eye, by stamp. Subscribed before the
        # depth, so a pair that is ready with its depth is taken first.
        self._eyes = {'left': {}, 'right': {}}
        if self._dark or self._points:
            self.create_subscription(Image, 'left/image_resize',
                                     lambda m: self._on_eye('left', m), out_qos)
        # Images that two nodes of the depth container share. Subscribing from
        # here keeps those two from crashing it (shared_images in
        # depth.launch.py); the images themselves are not used, so they are not
        # even deserialized.
        read = {f'{side}/image_resize' for side, on in (
            ('left', self._dark or self._points), ('right', self._dark)) if on}
        for topic in self.get_parameter('shared_images').value:
            if topic and topic not in read:
                self.create_subscription(
                    Image, topic, lambda _: None,
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
        # The intrinsics of the depth image (the network's size), and for the
        # dark filter the baseline: the right eye's P[0, 3] is -fx * baseline.
        self.create_subscription(CameraInfo, 'left/camera_info_resize', self._on_info, out_qos)
        if self._dark:
            self.create_subscription(Image, 'right/image_resize',
                                     lambda m: self._on_eye('right', m), out_qos)
            self.create_subscription(CameraInfo, 'right/camera_info_resize',
                                     self._on_right_info, out_qos)
        # Reliable in: a 960x576 float depth is 2.2 MB, and best-effort lost
        # 60% of them between processes (measured 2026-12-11: 2.9 of 7.2 Hz).
        if self._ess_gate:
            self._pairs = StampPairer()
            self.create_subscription(Image, 'depth_raw', lambda m: self._on_pair(0, m), out_qos)
            self.create_subscription(Image, 'depth_raw_ess', lambda m: self._on_pair(1, m),
                                     out_qos)
        else:
            self.create_subscription(Image, 'depth_raw', self._process, out_qos)

        self._n = self._gated = self._no_tf = self._self_frames = self._self_px = 0
        self._no_pair = 0
        self._removed = self._dark_removed = self._floored = self._ess_removed = 0.0
        self.create_timer(gp('stats_period_s'), self._stats)
        self.get_logger().info(
            f'depth_filter: ESS gate {"on" if self._ess_gate else "off"} '
            f'(within {self._ess_rel:.0%}), dark filter {"on" if self._dark else "off"} (below '
            f'{self._dark_below:.0f}, match {self._dark_match}), '
            f'edges {"on" if self._edge else "off"} (rel {self._edge_rel}, '
            f'dilate {self._dilate}), self filter {"on" if self._self else "off"} '
            f'({self._body} box {self._box}, arms {"on" if self._arms else "off"} '
            f'r {self._arm_r}), floor band '
            f'{"on" if self._floor else "off"} ({self._band[0]} m + {self._band[1]} per m), map gate {"on" if self._motion_gate else "off"} '
            f'(> {self._max_rate} rad/s), points {"on" if self._points else "off"}')

    def _on_info(self, msg):
        self._k = (msg.p[0], msg.p[5], msg.p[2], msg.p[6])

    def _on_right_info(self, msg):
        self._fb = -msg.p[3]

    def _on_eye(self, side, msg):
        img = grey(msg)
        if img is None:
            return
        eyes = self._eyes[side]
        eyes[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = img
        for old in sorted(eyes)[:-6]:
            del eyes[old]

    def _body_tf(self, msg):
        """(rotation, translation) from the depth's optical frame into the
        body frame at the frame's stamp, or None (no intrinsics or TF yet)."""
        if self._k is None:
            return None
        try:
            tf = self._tf.lookup_transform(self._body, msg.header.frame_id,
                                           Time.from_msg(msg.header.stamp))
        except TransformException:
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return quat_matrix((q.x, q.y, q.z, q.w)), (t.x, t.y, t.z)

    def _arm_points(self, stamp):
        """Each arm chain's link origins in the body frame at ``stamp`` (the
        latest TF if that is not there yet); a chain with a missing link is
        left out."""
        chains = []
        for chain in self._chains:
            pts = []
            for frame in chain:
                try:
                    try:
                        tf = self._tf.lookup_transform(self._body, frame, Time.from_msg(stamp))
                    except TransformException:
                        tf = self._tf.lookup_transform(self._body, frame, Time())
                except TransformException:
                    pts = []
                    break
                t = tf.transform.translation
                pts.append((t.x, t.y, t.z))
            if len(pts) >= 2:
                chains.append(pts)
        return chains

    def _rate(self, frame, stamp):
        """Camera rotation rate (rad/s) in the fixed frame, or None without TF."""
        t = Time.from_msg(stamp)
        try:
            a = self._tf.lookup_transform(self._fixed, frame, t)
            b = self._tf.lookup_transform(self._fixed, frame, t - self._window)
        except TransformException:
            return None
        qa, qb = a.transform.rotation, b.transform.rotation
        ang = rotation_angle((qa.x, qa.y, qa.z, qa.w), (qb.x, qb.y, qb.z, qb.w))
        return ang / (self._window.nanoseconds * 1e-9)

    @staticmethod
    def _key(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def _on_pair(self, side, msg):
        pair = self._pairs.add(side, self._key(msg), msg)
        if pair is not None:
            self._process(*pair)

    def _process(self, msg, ess=None):
        self._n += 1
        out = msg
        stamp = self._key(msg)
        left = self._eyes['left'].get(stamp)
        right = self._eyes['right'].get(stamp)
        checked = not self._dark        # the dark filter ran (or is off)
        z = None
        if msg.encoding == '32FC1':
            z = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
            bad = np.zeros(z.shape, bool)
            if ess is not None:
                unbacked = ess_gate_mask(
                    z, np.frombuffer(ess.data, np.float32).reshape(ess.height, ess.width),
                    self._ess_rel)
                self._ess_removed += unbacked.mean()
                bad |= unbacked
            if (self._dark and self._fb and left is not None and right is not None
                    and left[0].shape == z.shape == right[0].shape):
                dark = dark_mask(z, left[0], right[0], self._fb, self._dark_below,
                                 self._dark_match, self._dark_win)
                self._dark_removed += dark.mean()
                bad |= dark
                checked = True
            if self._edge:
                bad |= edge_mask(z, self._edge_rel, self._dilate)
            body = self._body_tf(msg) if (self._self or self._floor) else None
            if self._self and body is not None:
                me = body_mask(z, self._k, body[0], body[1], self._box)
                if self._arms:
                    chains = self._arm_points(msg.header.stamp)
                    if chains:
                        me |= arm_mask(z, self._k, body[0], body[1], chains, self._arm_r)
                if me.any():
                    self._self_frames += 1
                    self._self_px += int(me.sum())
                    bad |= me
            snapped = 0
            if bad.any():
                z = z.copy()
                z[bad] = 0.0
                self._removed += bad.mean()
            if self._floor and body is not None:
                z, snapped = floor_band(z, self._k, body[0], body[1], *self._band)
                self._floored += snapped / z.size
            if bad.any() or snapped:
                out = Image(header=msg.header, height=msg.height, width=msg.width,
                            encoding=msg.encoding, is_bigendian=msg.is_bigendian,
                            step=msg.step, data=z.tobytes())
        self._pub.publish(out)
        if (self._pub_points is not None and z is not None and self._k is not None
                and left is not None and left[1].shape[:2] == z.shape):
            self._publish_points(z, left[1], msg.header)

        if not checked:
            self._no_pair += 1
            return
        if self._motion_gate:
            rate = self._rate(msg.header.frame_id, msg.header.stamp)
            if rate is None:
                self._no_tf += 1
            elif rate > self._max_rate:
                self._gated += 1
                return
        self._pub_map.publish(out)

    def _publish_points(self, z, rgb, header):
        xyz, colour = voxel_points(z, rgb, self._k, self._leaf, 0.1, self._points_range)
        cloud = np.zeros(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                          ('rgb', '<u4')])
        cloud['x'], cloud['y'], cloud['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        c = colour.astype(np.uint32)
        cloud['rgb'] = (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]
        # rgb packed into a float32 field, as PCL (and the cloud before) has it
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
        self._pub_points.publish(PointCloud2(
            header=header, height=1, width=len(xyz), fields=fields, is_bigendian=False,
            point_step=16, row_step=16 * len(xyz), data=cloud.tobytes(), is_dense=True))

    def _stats(self):
        no_ess = 0
        if self._ess_gate:
            no_ess, self._pairs.dropped = self._pairs.dropped, 0
        if not self._n:
            if no_ess:
                self.get_logger().warn(f'no depth out: {no_ess} frames dropped, none had an '
                                       f'ESS depth')
            return
        self.get_logger().info(
            f'{self._n} frames: filters removed {100 * self._removed / self._n:.1f}% '
            f'of pixels (ESS gate {100 * self._ess_removed / self._n:.1f}%, '
            f'dark filter {100 * self._dark_removed / self._n:.1f}%), '
            f'put {100 * self._floored / self._n:.1f}% on the floor; '
            f'{self._self_frames} saw Alfie himself ({self._self_px} px removed); '
            f'{self._gated} held back from the map (turning), {self._no_pair} (no image '
            f'pair to check the dark parts), {self._no_tf} without TF'
            + (f'; {no_ess} dropped (no ESS depth)' if self._ess_gate else ''))
        self._n = self._gated = self._no_tf = self._self_frames = self._self_px = 0
        self._no_pair = 0
        self._removed = self._dark_removed = self._floored = self._ess_removed = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = DepthFilterNode()
    try:
        spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
