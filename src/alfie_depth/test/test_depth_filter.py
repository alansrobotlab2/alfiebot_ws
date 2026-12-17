import math

import numpy as np

from alfie_depth.depth_filter_node import (StampPairer, arm_mask, body_mask, dark_mask, edge_mask,
                                           ess_gate_mask, floor_band, match_size, quat_matrix,
                                           rotation_angle, voxel_points)


def floor_depth(h=576, w=960, f=300.0, cam_h=1.1, horizon=100):
    """Depth of a flat floor seen from cam_h, rows below the horizon."""
    v = np.arange(h, dtype=np.float32)[:, None] - horizon
    z = np.where(v > 0, f * cam_h / np.maximum(v, 1e-6), 0.0)
    z = np.where(z < 10.0, z, 0.0)
    return np.repeat(z, w, axis=1).astype(np.float32)


def test_floor_is_kept():
    z = floor_depth()
    bad = edge_mask(z, 0.05, 1)
    far_ok = (z > 0) & (z < 3.0)
    assert not bad[far_ok].any()


def test_object_edge_is_removed_with_its_ramp():
    z = np.full((100, 200), 3.0, np.float32)
    z[:, :100] = 1.0
    # ESS-like smearing: a 4-pixel ramp from 1 m to 3 m
    z[:, 100:104] = np.linspace(1.4, 2.6, 4)
    bad = edge_mask(z, 0.05, 1)
    assert bad[50, 99:105].all()
    assert not bad[50, :97].any() and not bad[50, 107:].any()


def test_invalid_pixels_do_not_count_as_edges():
    z = np.full((50, 50), 2.0, np.float32)
    z[20:30, 20:30] = 0.0
    z[0, :] = np.nan
    assert not edge_mask(z, 0.05, 1).any()


def test_rotation_angle():
    q0 = (0.0, 0.0, 0.0, 1.0)
    a = 0.3
    q1 = (0.0, 0.0, math.sin(a / 2), math.cos(a / 2))
    assert abs(rotation_angle(q0, q1) - a) < 1e-9
    # q and -q are the same rotation
    assert abs(rotation_angle(q0, tuple(-c for c in q1)) - a) < 1e-9


def test_body_mask_drops_only_points_inside_the_body():
    # Camera 1.1 m up, looking straight down (optical z = body -z, optical x =
    # body -y, optical y = body -x): the floor under the robot is 1.1 m away.
    rot = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    trans = (0.0, 0.0, 1.1)
    k = (100.0, 100.0, 50.0, 50.0)
    box = (-0.18, 0.18, -0.20, 0.20, 0.03, 1.3)
    z = np.full((101, 101), 1.1, np.float32)        # the floor: kept
    z[45:56, 45:56] = 0.5                           # a shoulder 0.6 m up, right below: dropped
    z[0:5, :] = 0.5                                 # 0.6 m up but 0.25-0.27 m out: kept
    z[60, 60] = 0.0                                 # invalid: not touched
    m = body_mask(z, k, rot, trans, box)
    assert m[45:56, 45:56].all()
    assert not m[0:5].any() and not m[60, 60]
    assert m.sum() == 121


def test_quat_matrix_matches_a_yaw():
    a = 0.7
    r = quat_matrix((0.0, 0.0, math.sin(a / 2), math.cos(a / 2)))
    c, s = math.cos(a), math.sin(a)
    assert np.allclose(r, [[c, -s, 0], [s, c, 0], [0, 0, 1]])


FB = 10.4       # px m: the 480x288 network size (fx 174 px, baseline 59.7 mm)


def stereo_pair(level, contrast, true_z, h=120, w=240, seed=0):
    """A textured wall ``true_z`` m away as the two eyes see it: grey float32
    images around ``level`` (of 255) with ``contrast`` of texture and a little
    sensor noise of their own."""
    rng = np.random.default_rng(seed)
    disp = int(round(FB / true_z))
    wide = rng.normal(0.0, 1.0, (h, w + disp))
    wide = np.cumsum(np.cumsum(wide, axis=0), axis=1)          # smooth-ish texture
    wide = wide - np.round(wide / 40.0) * 40.0                  # ... with fine detail
    wide = level + contrast * wide / np.abs(wide).max()
    # a point at column x of the left image is at x - disp in the right one
    left = wide[:, :w] + rng.normal(0.0, 0.3, (h, w))
    right = wide[:, disp:] + rng.normal(0.0, 0.3, (h, w))
    return left.astype(np.float32), right.astype(np.float32), FB / disp


def test_dark_filter_keeps_a_dark_surface_the_eyes_confirm():
    left, right, z_true = stereo_pair(level=18.0, contrast=6.0, true_z=1.3)
    z = np.full(left.shape, z_true, np.float32)
    bad = dark_mask(z, left, right, FB, 40.0, 0.6, 9)
    assert bad[:, 20:].mean() < 0.02        # (the left margin is not in the right eye's view)


def test_dark_filter_drops_a_dark_surface_at_the_wrong_depth():
    # The failure of 2026-12-12: the dark floor reported at half its distance.
    left, right, z_true = stereo_pair(level=18.0, contrast=6.0, true_z=1.3)
    z = np.full(left.shape, z_true / 2, np.float32)
    bad = dark_mask(z, left, right, FB, 40.0, 0.6, 9)
    assert bad.mean() > 0.9


def test_dark_filter_drops_dark_pixels_with_nothing_to_match():
    rng = np.random.default_rng(1)
    left = (12.0 + rng.normal(0.0, 1.0, (120, 240))).astype(np.float32)
    right = (12.0 + rng.normal(0.0, 1.0, (120, 240))).astype(np.float32)
    z = np.full(left.shape, 0.6, np.float32)
    assert dark_mask(z, left, right, FB, 40.0, 0.6, 9).mean() > 0.95


def test_dark_filter_leaves_lit_pixels_and_invalid_ones_alone():
    # A lit plain wall: only noise in the windows, nothing correlates, and the
    # network is trusted there. Invalid pixels are never marked.
    rng = np.random.default_rng(2)
    left = (130.0 + rng.normal(0.0, 1.0, (120, 240))).astype(np.float32)
    right = (130.0 + rng.normal(0.0, 1.0, (120, 240))).astype(np.float32)
    z = np.full(left.shape, 2.0, np.float32)
    assert not dark_mask(z, left, right, FB, 40.0, 0.6, 9).any()
    left[:] = 12.0
    z[:60] = 0.0
    z[60:, :120] = np.nan
    bad = dark_mask(z, left, right, FB, 40.0, 0.6, 9)
    assert not bad[:60].any() and not bad[60:, :120].any()
    assert bad[60:, 120:].all()


def test_voxel_points_one_point_per_cube():
    # A wall 1 m away filling a 480x288 image (fx 174, fy 143.5): 2.76 x 2.0 m.
    k = (174.0, 143.5, 240.0, 144.0)
    z = np.full((288, 480), 1.0, np.float32)
    z[:, 400:] = 5.0                         # past the range: left out
    z[0, 0] = np.nan
    rgb = np.zeros((288, 480, 3), np.uint8)
    rgb[:, :240] = (200, 10, 10)
    rgb[:, 240:] = (10, 10, 200)
    xyz, colour = voxel_points(z, rgb, k, 0.05, 0.1, 3.0)
    wall = (400 / 174.0) * (288 / 143.5)     # m^2 of wall in range
    assert 0.8 * wall / 0.05 ** 2 < len(xyz) <= 1.05 * wall / 0.05 ** 2
    assert np.allclose(xyz[:, 2], 1.0, atol=1e-5)
    left_half = xyz[:, 0] < -0.05
    assert (colour[left_half] == (200, 10, 10)).all()
    assert (colour[xyz[:, 0] > 0.05] == (10, 10, 200)).all()
    assert xyz[:, 0].max() < (400 - 240) / 174.0 + 0.01


def test_voxel_points_of_an_empty_depth():
    xyz, colour = voxel_points(np.zeros((288, 480), np.float32),
                               np.zeros((288, 480, 3), np.uint8),
                               (174.0, 143.5, 240.0, 144.0), 0.05, 0.1, 3.0)
    assert xyz.shape == (0, 3) and colour.shape == (0, 3)


def test_floor_band_puts_low_points_on_the_floor():
    # Camera 1.0 m up looking level along body +x (optical z = body x,
    # optical x = body -y, optical y = body -z). Pixel row v looks down at
    # atan((v - cy) / fy); the floor along row v is at depth 1.0 * fy / (v - cy).
    rot = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    trans = (0.0, 0.0, 1.0)
    k = (100.0, 100.0, 50.0, 50.0)
    z = np.zeros((101, 101), np.float32)
    v = 90                                          # 0.4 rad down
    floor = 100.0 / (v - 50)                        # 2.5 m to the floor
    z[v, 50] = floor * 0.95                         # floor seen 5 % short: ~12 cm up at 2.4 m
    z[v, 51] = floor * 0.80                         # 50 cm up: a real thing, kept
    z[v, 52] = floor * 1.05                         # below the floor: kept (drop-offs)
    z[30, 50] = 3.0                                 # above the horizon: kept
    out, n = floor_band(z, k, rot, trans, 0.04, 0.065)
    assert n == 1
    assert abs(out[v, 50] - floor) < 1e-4
    assert out[v, 51] == z[v, 51] and out[v, 52] == z[v, 52] and out[30, 50] == 3.0
    assert (out == 0).sum() == (z == 0).sum()
    # The band widens with range: 12 cm up is kept at 1 m.
    z2 = np.zeros((201, 101), np.float32)
    v2 = 150                                        # 1.0 m to the floor
    z2[v2, 50] = 0.88                               # ~12 cm up at 0.88 m: above 0.04 + 0.057
    out2, n2 = floor_band(z2, k, rot, trans, 0.04, 0.065)
    assert n2 == 0 and out2[v2, 50] == np.float32(0.88)


def test_arm_mask_drops_a_forearm_held_forward_and_keeps_the_rest():
    # Camera 1.0 m up looking straight ahead (optical z = body x, optical x =
    # body -y, optical y = body -z). A forearm from the elbow (0.06, 0.08, 0.54)
    # out to the gripper (0.38, 0.08, 0.50), as in the "folded" posture.
    rot = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    trans = (0.0, 0.0, 1.0)
    k = (30.0, 30.0, 50.0, 50.0)
    chains = [[(0.06, 0.08, 0.54), (0.30, 0.08, 0.52), (0.38, 0.08, 0.50)]]

    def pix(x, y, zb):          # body point -> (row, col, depth)
        return int(round(50 + 30 * (1.0 - zb) / x)), int(round(50 - 30 * y / x)), x

    z = np.zeros((101, 101), np.float32)
    r, c, d = pix(0.30, 0.08, 0.52)                 # on the forearm: dropped
    z[r, c] = d
    r2, c2, d2 = pix(1.20, 0.08, 0.52)              # same direction, 1.2 m out: kept
    z[r2, c2] = d2
    r3, c3, d3 = pix(0.30, -0.25, 0.52)             # beside him, not on an arm: kept
    z[r3, c3] = d3
    m = arm_mask(z, k, rot, trans, chains, 0.09)
    assert m[r, c]
    assert not m[r2, c2] and not m[r3, c3]
    assert m.sum() == 1


def test_arm_mask_without_arms_is_empty():
    z = np.ones((10, 10), np.float32)
    assert not arm_mask(z, (10.0, 10.0, 5.0, 5.0), np.eye(3), (0, 0, 0), [], 0.09).any()


def test_match_size_averages_the_valid_pixels_under_each_one():
    e = np.array([[1.0, 3.0, 0.0, 0.0],
                  [np.nan, 2.0, 0.0, 0.0]], np.float32)
    m = match_size(e, (1, 2))
    assert m.shape == (1, 2)
    assert abs(m[0, 0] - 2.0) < 1e-5           # mean of 1, 3, 2; the NaN ignored
    assert m[0, 1] == 0.0                      # nothing valid there


def test_match_size_leaves_the_same_size_alone_but_for_nan():
    e = np.array([[np.nan, 2.0], [0.0, 3.0]], np.float32)
    assert match_size(e, (2, 2)).tolist() == [[0.0, 2.0], [0.0, 3.0]]


def test_ess_gate_keeps_agreement_and_drops_the_rest():
    z = np.full((2, 3), 2.0, np.float32)
    z[1, 2] = 0.0                              # invalid in Fast-FS: never "removed"
    light = np.array([[2.1, 3.0, 2.1],         # 5 % off: agrees; 50 % off: does not
                      [0.0, 2.1, 2.1]], np.float32)     # not confident: nothing backs it
    want = [[False, True, False], [True, False, False]]
    assert ess_gate_mask(z, light, 0.10).tolist() == want
    full = np.repeat(np.repeat(light, 2, 0), 2, 1)      # the 960x576 ESS
    assert ess_gate_mask(z, full, 0.10).tolist() == want


def test_ess_gate_drops_an_invented_surface_in_the_dark():
    # Fast-FS puts a dark floor 75 cm up (half the distance); ESS has nothing there.
    z = floor_depth(288, 480, 150.0) * 0.5
    bad = ess_gate_mask(z, np.zeros((288, 480), np.float32), 0.10)
    assert bad[z > 0].all()


DEPTH, ESS = 0, 1


def test_pairer_takes_either_order_of_arrival():
    p = StampPairer()
    assert p.add(ESS, 1, 'e1') is None
    assert p.add(DEPTH, 1, 'd1') == ('d1', 'e1')
    assert p.add(DEPTH, 2, 'd2') is None
    assert p.add(ESS, 2, 'e2') == ('d2', 'e2')
    assert p.dropped == 0


def test_pairer_never_goes_back_in_time():
    # ESS of frame 1 comes after frame 2 is out: depth went 2, then 1 (2026-12-16)
    p = StampPairer()
    p.add(DEPTH, 1, 'd1')
    p.add(ESS, 2, 'e2')
    assert p.add(DEPTH, 2, 'd2') == ('d2', 'e2')
    assert p.add(ESS, 1, 'e1') is None
    assert p.add(DEPTH, 1, 'd1 again') is None
    assert p.add(DEPTH, 3, 'd3') is None and p.add(ESS, 3, 'e3') == ('d3', 'e3')


def test_pairer_lets_nothing_through_without_ess_and_does_not_grow():
    p = StampPairer(keep=4)
    assert all(p.add(DEPTH, k, k) is None for k in range(100))
    assert p.dropped == 96 and len(p._waiting[DEPTH]) == 4
    assert p.add(ESS, 99, 'e') == (99, 'e')     # ESS is back
    assert p.dropped == 99 and not p._waiting[DEPTH]


def test_pairer_counts_depth_frames_only():
    p = StampPairer(keep=2)
    for k in range(10):
        p.add(ESS, k, k)
    assert p.dropped == 0
