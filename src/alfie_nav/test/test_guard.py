import math

import numpy as np

from alfie_nav import drops as dr
from alfie_nav import keepout as ko


def test_zone_store_add_remove_and_reload(tmp_path):
    path = tmp_path / 'home.keepout.json'
    store = ko.ZoneStore(path)
    assert store.add('Stairs', [(0, 0), (1, 0), (1, 1)]) == 'stairs'
    assert store.add('stairs', [(2, 0), (3, 0), (3, 1)]) == 'stairs 2'
    other = ko.ZoneStore(path)
    assert sorted(other.zones()) == ['stairs', 'stairs 2']
    assert sorted(store.remove('stairs')) == ['stairs', 'stairs 2']
    assert other.reload() and other.zones() == {}
    store.add('hall', ko.circle(0, 0, 0.5))
    store.add('porch', ko.circle(5, 5, 0.5))
    assert sorted(store.remove('all')) == ['hall', 'porch']


def test_ahead_rect_is_in_front():
    pts = ko.ahead_rect(1.0, 2.0, math.pi / 2)        # facing +y
    ys = [p[1] for p in pts]
    xs = [p[0] for p in pts]
    assert min(ys) == pytest_approx(2.3) and max(ys) == pytest_approx(2.9)
    assert min(xs) == pytest_approx(0.4) and max(xs) == pytest_approx(1.6)


def pytest_approx(v):
    import pytest
    return pytest.approx(v, abs=1e-6)


def test_render_mask():
    data, (x0, y0), w, h = ko.render({'box': [(1, 1), (2, 1), (2, 2), (1, 2)]})
    assert data.shape == (h, w) and set(np.unique(data)) == {0, 100}

    def at(x, y):
        return data[int((y - y0) / 0.05), int((x - x0) / 0.05)]
    assert at(1.5, 1.5) == 100 and at(0.8, 1.5) == 0 and at(2.2, 2.2) == 0
    assert (data == 100).sum() == 400                 # 1 m^2 at 5 cm
    empty, _, w, h = ko.render({})
    assert (w, h) == (1, 1) and empty[0, 0] == 0


def _floor_with_stairs(drop_from=1.2):
    """Floor points every 2 cm out to 2 m; beyond drop_from (x) the floor is
    0.6 m lower (a stairwell going down)."""
    xs, ys = np.meshgrid(np.arange(0.3, 2.0, 0.02), np.arange(-0.6, 0.6, 0.02))
    z = np.where(xs > drop_from, -0.6, 0.0) + np.random.default_rng(1).normal(0, 0.02, xs.shape)
    return np.stack([xs.ravel(), ys.ravel(), z.ravel()], axis=1)


def test_find_drops_sees_stairs_not_flat_floor():
    flat = _floor_with_stairs(drop_from=9.0)
    assert len(dr.find_drops(flat)) == 0
    cells = dr.find_drops(_floor_with_stairs(1.2))
    assert len(cells) > 20 and cells[:, 0].min() > 1.2


def test_gate_stops_toward_drop_only():
    drops = np.array([[0.6, 0.0], [0.7, 0.1]])
    assert dr.gate(0.2, 0.0, 0.3, drops) == (0.0, 0.0, 0.3, True)    # forward: stop, keep turning
    assert dr.gate(-0.1, 0.0, 0.0, drops)[3] is False                # backing away
    assert dr.gate(0.0, 0.1, 0.0, drops)[3] is False                 # sideways
    assert dr.gate(0.2, 0.0, 0.0, np.array([[1.5, 0.0]]))[3] is False  # still far
    assert dr.gate(0.0, 0.0, 0.5, drops)[3] is False                 # turning in place


def test_depth_points_and_quat():
    depth = np.full((8, 8), 2.0, np.float32)
    pts = dr.depth_points(depth, (4.0, 4.0, 4.0, 4.0), stride=1)
    assert len(pts) == 64 and np.allclose(pts[:, 2], 2.0)
    assert np.allclose(dr.quat_matrix((0, 0, 0, 1)), np.eye(3))
    r = dr.quat_matrix((0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0])


def test_floor_reading_low_is_not_a_drop():
    """The interim calibration's floor: 0.25 m low at 1.5 m."""
    pts = _floor_with_stairs(drop_from=9.0)
    pts[:, 2] -= 0.17 * np.clip(pts[:, 0] - 0.5, 0, None)
    assert len(dr.find_drops(pts)) == 0


def test_tracker_needs_repeat_sightings_and_forgets():
    tr = dr.DropTracker(min_frames=3, window_s=2.0, memory_s=10.0)
    cell = np.array([[1.05, 0.05]])
    tr.add(cell, 0.0)
    tr.add(cell, 0.5)
    assert len(tr.confirmed(0.6)) == 0
    tr.add(cell, 1.0)
    assert np.allclose(tr.confirmed(1.1), cell)
    assert len(tr.confirmed(9.0)) == 1          # remembered after it leaves the view
    assert len(tr.confirmed(11.5)) == 0
    tr.add(cell, 20.0)
    tr.add(cell, 25.0)
    tr.add(cell, 28.0)                         # spread out: not confirmed
    assert len(tr.confirmed(28.1)) == 0


def test_map_shift_is_measured_where_the_robot_stands():
    from alfie_nav.guard_node import map_shift, on_map
    here = (2.5, 5.2, -0.2)                           # odom pose
    assert map_shift((0.5, 0.3, 0.07), (0.5, 0.3, 0.07), here) == (0.0, 0.0)
    # a loop closure's nudge
    dist, turn = map_shift((0.5, 0.3, 0.07), (0.52, 0.28, 0.08), here)
    assert dist < 0.1 and turn < 0.02
    # the relocalization of 2026-12-12: 5.8 m at once
    old, new = (0.5, 0.28, 0.068), (-1.29, -5.43, 0.145)
    dist, _ = map_shift(old, new, here)
    assert 5.0 < dist < 6.5
    x, y, _ = on_map(new, here)
    assert abs(x - 0.44) < 0.2 and abs(y - 0.08) < 0.2
    # the same small turn of the correction moves him more the farther he is from odom's origin
    near, _ = map_shift((0, 0, 0), (0, 0, 0.1), (0.5, 0.0, 0.0))
    far, turn = map_shift((0, 0, 0), (0, 0, 0.1), (6.0, 0.0, 0.0))
    assert near < 0.1 < far and abs(turn - 0.1) < 1e-9
