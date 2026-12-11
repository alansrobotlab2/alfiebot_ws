import math

import numpy as np

from alfie_depth.depth_filter_node import edge_mask, rotation_angle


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
