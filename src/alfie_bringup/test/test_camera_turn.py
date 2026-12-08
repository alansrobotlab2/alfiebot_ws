"""camera_turn: the base's turn from 3-D points seen again, head motion taken out."""
import numpy as np
import pytest

from alfie_bringup import camera_turn as ct

K = np.array([[200.0, 0.0, 176.0], [0.0, 200.0, 128.0], [0.0, 0.0, 1.0]])


def yaw_pose(yaw_deg, x=0.0, y=0.0, z=0.0):
    a = np.radians(yaw_deg)
    m = np.eye(4)
    m[:3, :3] = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    m[:3, 3] = (x, y, z)
    return m


def camera_on_base(head_yaw_deg):
    """base <- camera optical frame (z forward, x right, y down), 5 cm ahead of
    the turn axis and 1 m up, on a head turned by head_yaw_deg."""
    optical = np.eye(4)
    optical[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    return yaw_pose(head_yaw_deg, 0.0, 0.0, 1.0) @ yaw_pose(0.0, 0.05) @ optical


def scene(base_turn_deg, shift, head0_deg, head1_deg, n=300, seed=0):
    """Points seen from camera 0, their pixels in camera 1 after the base moved."""
    rng = np.random.default_rng(seed)
    obj = np.c_[rng.uniform(-1.2, 1.2, n), rng.uniform(-0.8, 0.8, n), rng.uniform(1.0, 3.5, n)]
    base_cam0, base_cam1 = camera_on_base(head0_deg), camera_on_base(head1_deg)
    base0_base1 = yaw_pose(base_turn_deg, *shift)
    cam1_cam0 = np.linalg.inv(base_cam1) @ np.linalg.inv(base0_base1) @ base_cam0
    p = (cam1_cam0 @ np.c_[obj, np.ones(n)].T).T[:, :3]
    pix = (K @ (p / p[:, 2:3]).T).T[:, :2]
    u, v = pix[:, 0], pix[:, 1]
    seen = (p[:, 2] > 0.2) & (u > 0) & (u < 352) & (v > 0) & (v < 256)
    return obj[seen], pix[seen], base_cam0, base_cam1


@pytest.mark.parametrize('turn, shift, head0, head1', [
    (0.0, (0.0, 0.0), 0.0, 0.0),
    (4.0, (0.03, 0.06), 0.0, 0.0),
    (-6.5, (-0.02, 0.07), 0.0, 0.0),
    (3.0, (0.02, 0.05), 0.0, 8.0),          # the head turned between the views
    (-2.0, (0.0, 0.06), -5.0, 12.0),
])
def test_base_turn_recovered(turn, shift, head0, head1):
    obj, pix, base_cam0, base_cam1 = scene(turn, shift, head0, head1)
    motion, inliers = ct.camera_motion(obj, pix, K)
    got_turn, got_shift = ct.base_motion(base_cam0, motion, base_cam1)
    assert inliers > 50
    assert got_turn == pytest.approx(turn, abs=0.02)
    assert got_shift == pytest.approx(shift, abs=0.003)


def test_outliers_rejected():
    obj, pix, base_cam0, base_cam1 = scene(5.0, (0.03, 0.06), 0.0, 0.0)
    rng = np.random.default_rng(1)
    bad = rng.choice(len(pix), len(pix) // 4, replace=False)
    pix[bad] += rng.uniform(15, 60, (len(bad), 2))
    motion, _ = ct.camera_motion(obj, pix, K)
    assert ct.base_motion(base_cam0, motion, base_cam1)[0] == pytest.approx(5.0, abs=0.05)


def test_too_few_points_is_no_answer():
    obj, pix, _, _ = scene(5.0, (0.0, 0.0), 0.0, 0.0)
    assert ct.camera_motion(obj[:5], pix[:5], K) is None


def test_pose_matrix():
    m = ct.pose_matrix((1.0, 2.0, 3.0), (0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)))
    assert m[:3, 3] == pytest.approx([1.0, 2.0, 3.0])
    assert m[:3, :3] @ [1.0, 0.0, 0.0] == pytest.approx([0.0, 1.0, 0.0])
