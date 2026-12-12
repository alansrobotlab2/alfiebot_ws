import math

import numpy as np

from alfie_depth.depth_filter_node import body_mask, edge_mask, quat_matrix, rotation_angle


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
