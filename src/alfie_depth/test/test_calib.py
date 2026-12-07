"""Calibration against a rendered board with known camera parameters."""
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.dirname(__file__))
import synthetic_board as sb  # noqa: E402

from alfie_bringup.stereo_camera_info_pub import load_camera_info  # noqa: E402
from alfie_depth import calib_core as cc  # noqa: E402


def make_views(n, spread=1.0, seed=4):
    rng = np.random.default_rng(seed)
    lefts, rights, errs, tried = [], [], [], 0
    while len(lefts) < n and tried < 300:
        tried += 1
        pose = sb.random_pose(rng, spread)
        a, b = (cc.detect(sb.eye(*pose, w, rng)) for w in (0, 1))
        if a is None or b is None:
            continue
        b = cc.match_order(a, b)
        for w, p in ((0, a), (1, b)):
            t = sb.true_points(*pose, w)
            errs.append(min(np.linalg.norm(p - t, axis=1).mean(),
                            np.linalg.norm(p - t[::-1], axis=1).mean()))
        lefts.append(a)
        rights.append(b)
    print(f'{len(lefts)} detected of {tried}; corner error {np.mean(errs):.3f} px')
    assert len(lefts) == n
    return lefts, rights, errs


@pytest.fixture(scope='module')
def views():
    return make_views(50)


def test_boards_only_in_the_middle_are_refused():
    lefts, rights, _ = make_views(24, spread=0.15, seed=6)
    cal = cc.solve(lefts, rights, sb.SIZE, sb.PITCH, sb.PITCH)
    print(cc.report(cal))
    assert any('covered only' in p for p in cal['problems'])


def test_corners_are_subpixel(views):
    # A board cut close to the frame edge can be a little off; those views are dropped
    assert np.median(views[2]) < 0.1 and np.percentile(views[2], 80) < 0.25


def test_solve_recovers_the_cameras(views):
    cal = cc.solve(views[0], views[1], sb.SIZE, sb.PITCH, sb.PITCH,
                   cad_baseline=sb.BASELINE * 1.01)   # CAD within tolerance
    print(cc.report(cal))
    assert cal['problems'] == []
    assert cal['baseline'] == pytest.approx(sb.BASELINE, rel=0.015)
    assert cal['k1'][0, 0] == pytest.approx(sb.K1[0, 0], rel=0.015)


def test_scale_is_set_by_the_measured_board(views):
    # The nominal size typed for a print that came out 3% small: every other
    # check passes (it only rescales), the URDF baseline does not.
    cal = cc.solve(views[0], views[1], sb.SIZE, sb.PITCH * 1.03, sb.PITCH * 1.03,
                   cad_baseline=sb.BASELINE)
    print(cc.report(cal))
    assert cal['baseline'] == pytest.approx(sb.BASELINE * 1.03, rel=0.015)
    assert [p for p in cal['problems'] if 'URDF' in p] and len(cal['problems']) == 1


def test_swapped_eyes_are_refused(views):
    cal = cc.solve(views[1], views[0], sb.SIZE, sb.PITCH, sb.PITCH)
    assert any('swapped' in p or 'implausible' in p for p in cal['problems'])


def test_a_bad_view_is_dropped(views):
    rights = list(views[1])
    rights[7] = rights[7] + np.float32([6, 9])
    cal = cc.solve(views[0], rights, sb.SIZE, sb.PITCH, sb.PITCH)
    assert cal['dropped'] >= 1
    assert cal['baseline'] == pytest.approx(sb.BASELINE, rel=0.02)


def test_match_order_undoes_a_reversed_detection(views):
    a, b = views[0][0], views[1][0]
    assert np.array_equal(cc.match_order(a, b[::-1].copy()), b)


def test_yaml_loads_as_camera_info(views, tmp_path):
    cal = cc.solve(views[0], views[1], sb.SIZE, sb.PITCH, sb.PITCH)
    path = tmp_path / 'right.yaml'
    path.write_text(yaml.safe_dump(cc.to_yaml(cal, 'right')))
    info = load_camera_info(str(path), 'right_camera_optical_frame')
    assert (info.width, info.height) == sb.SIZE
    assert -info.p[3] / info.p[0] == pytest.approx(cal['baseline'])
    assert len(info.d) in (5, 8)


def test_coverage_finishes_and_asks_for_what_is_missing(views):
    cov = cc.Coverage(sb.SIZE, sb.PITCH, sb.PITCH, min_views=10)
    assert cov.goal() == ('cell', (2, 1))
    cov.add(views[0][0], views[1][0])
    assert not cov.is_new(views[0][0])
    cov.cells[:] = 99
    assert cov.goal() == ('tilt', 'left') and cov.remaining(cov.goal()) == cov.TILT_MIN
    cov.tilt = dict.fromkeys(cov.tilt, 9)
    assert cov.goal() == ('near', None)
    cov.near = cov.far = 9
    assert cov.goal() == ('any', None) and cov.remaining(cov.goal()) == 9
    cov.views = cov.views * 10
    assert cov.goal() is None


def test_scale_yaml_round_trip_and_baseline():
    d = {'image_width': 352, 'image_height': 256, 'camera_name': 'right_wide',
         'camera_matrix': {'rows': 3, 'cols': 3, 'data': [131.5, 0, 174.4, 0, 131.4, 120.0, 0, 0, 1]},
         'distortion_model': 'plumb_bob',
         'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': [0.01, -0.03, 0, 0, 0.005]},
         'rectification_matrix': {'rows': 3, 'cols': 3, 'data': [1, 0, 0, 0, 1, 0, 0, 0, 1]},
         'projection_matrix': {'rows': 3, 'cols': 4,
                               'data': [132.8, 0, 173.8, -7.9, 0, 132.8, 116.9, 0, 0, 0, 1, 0]}}
    big = cc.scale_yaml(d, 800, 582)
    assert big['camera_name'] == 'right_full'
    p = big['projection_matrix']['data']
    # Baseline (-P[3] / P[0]) is metric and must not change.
    assert abs(-p[3] / p[0] - 7.9 / 132.8) < 1e-12
    assert big['distortion_coefficients'] == d['distortion_coefficients']
    back = cc.scale_yaml(big, 352, 256)
    for a, b in zip(back['camera_matrix']['data'], d['camera_matrix']['data']):
        assert abs(a - b) < 1e-9
    assert cc.yaml_name('left', (800, 582)) == 'left_full.yaml'
    assert cc.yaml_name('left', (352, 256)) == 'left.yaml'
