"""The planning map's speck filter and hand edits: mapedit.py, no ROS needed."""
import json
import math
import os

import numpy as np
import pytest

from alfie_nav import mapedit as me

RES = 0.05


def _grid(h=40, w=60, fill=0):
    return np.full((h, w), fill, np.int8)


def _room(h=40, w=60):
    """Unknown outside, free inside, a wall all round."""
    g = _grid(h, w, -1)
    g[2:-2, 2:-2] = 0
    g[2, 2:-2] = g[-3, 2:-2] = 100
    g[2:-2, 2] = g[2:-2, -3] = 100
    return g


def _cell(origin, i, j):
    """The centre of cell (column i, row j)."""
    return origin[0] + (i + 0.5) * RES, origin[1] + (j + 0.5) * RES


# --- speck filter ---------------------------------------------------------------------

def test_specks_are_small_8_connected_components():
    g = _room()
    g[10, 10] = 100                         # a single speck
    g[20, 20] = g[21, 21] = 100             # two cells touching at a corner: one speck of 2
    g[30, 30:34] = 100                      # a 4-cell table edge
    s1 = me.specks(g, 1)
    assert s1[10, 10] and not s1[20, 20] and not s1[30, 30]
    s2 = me.specks(g, 2)
    assert s2[10, 10] and s2[20, 20] and s2[21, 21] and not s2[30, 31]
    assert not me.specks(g, 3)[2].any()                 # the walls stay
    assert me.specks(g, 4)[30, 30:34].all()
    assert not me.specks(g, 0).any()                    # 0 = off


def test_specks_ignore_unknown_and_count_values_from_the_threshold():
    g = _grid(10, 10, -1)
    g[5, 5] = 49
    assert not me.specks(g, 5).any()
    g[5, 5] = 50
    assert me.specks(g, 5)[5, 5]
    assert not me.specks(g, 5, occupied=60).any()


def test_apply_removes_specks_to_free_and_reports_them():
    g = _room()
    g[10, 10] = g[11, 30] = 100
    out, stats = me.apply(g, (0.0, 0.0), RES, [], 1)
    assert out[10, 10] == 0 and out[11, 30] == 0
    assert (out[2, 2:-2] == 100).all() and (out[0] == -1).all()
    assert stats == {'speck_cells': 2, 'specks': 2, 'edited_cells': 0}
    same, _ = me.apply(g, (0.0, 0.0), RES, [], 0)
    assert (same == g).all()


# --- edits ----------------------------------------------------------------------------

def test_rect_covers_the_cells_whose_centres_are_inside():
    origin = (-1.0, -2.0)
    x0, y0 = origin[0] + 10 * RES, origin[1] + 5 * RES          # cell edges
    x1, y1 = origin[0] + 13 * RES, origin[1] + 7 * RES
    m = me.edit_mask({'cls': 'wall', 'rect': [x1, y1, x0, y0]}, origin, RES, (40, 60))
    assert m.sum() == 3 * 2
    assert m[5:7, 10:13].all()
    # off the grid on one side: clipped, not wrapped
    m = me.edit_mask({'cls': 'wall', 'rect': [-50, -50, origin[0] + RES, 50]},
                     origin, RES, (40, 60))
    assert m[:, 0].all() and not m[:, 1:].any()
    assert not me.edit_mask({'cls': 'wall', 'rect': [50, 50, 60, 60]}, origin, RES, (40, 60)).any()


def test_a_one_cell_brush_dab_covers_the_cell_under_it():
    origin = (0.013, -0.007)
    for x, y in [(0.3, 0.4), (0.3 + 0.024, 0.4 - 0.024), (0.013 + 6 * RES, -0.007 + 9 * RES)]:
        m = me.edit_mask({'cls': 'free', 'stroke': [[x, y]], 'r': RES / 2}, origin, RES, (40, 60))
        i, j = math.floor((x - origin[0]) / RES), math.floor((y - origin[1]) / RES)
        assert m[j, i]
        assert m.sum() <= 5


def test_a_stroke_leaves_no_gaps_between_its_points():
    origin = (0.0, 0.0)
    # a fast drag: two points 1 m apart, brush 3 cells wide
    m = me.edit_mask({'cls': 'wall', 'stroke': [[0.2, 0.5], [1.2, 0.5]], 'r': 0.075},
                     origin, RES, (40, 60))
    row = int(0.5 / RES)
    assert m[row, int(0.2 / RES):int(1.2 / RES)].all()
    assert m[row - 1, 10:24].all() and m[row + 1, 10:24].all()
    assert not m[row + 3].any() and not m[row - 3].any()
    # a polyline turns corners
    m = me.edit_mask({'cls': 'wall', 'stroke': [[0.2, 0.2], [1.0, 0.2], [1.0, 1.0]], 'r': 0.03},
                     origin, RES, (40, 60))
    assert m[4, 4:20].all() and m[4:20, 20].all()


def test_edits_stay_at_their_map_coordinates_when_the_grid_moves():
    edit = {'cls': 'wall', 'stroke': [[0.52, 0.31], [0.9, 0.7]], 'r': 0.07}
    a = me.edit_mask(edit, (0.0, 0.0), RES, (40, 60))
    # the same place on a grid that grew by 7 columns left and 3 rows down
    b = me.edit_mask(edit, (-7 * RES, -3 * RES), RES, (50, 80))
    assert a.sum() == b.sum() > 0
    assert (b[3:43, 7:67] == a).all()


def test_later_edits_win_and_raw_restores_the_speck_filter():
    g = _room()
    g[10, 10] = 100                                         # speck
    g[20, 10:14] = 100                                      # a real chair leg row, kept by size
    c = _cell((0.0, 0.0), 10, 10)
    edits = [
        {'cls': 'wall', 'rect': [0.0, 0.0, 3.0, 2.0]},                  # everything a wall
        {'cls': 'free', 'rect': [0.25, 0.25, 2.75, 1.75]},              # ... but the room
        {'cls': 'raw', 'stroke': [list(c)], 'r': 0.01},                 # keep the speck
        {'cls': 'soft', 'rect': [0.5, 0.95, 0.7, 1.05]},                # the chair: soft
    ]
    out, stats = me.apply(g, (0.0, 0.0), RES, edits, 1, soft_value=70)
    assert out[0, 0] == 100 and out[39, 59] == 100                      # unknown edge -> wall
    assert out[10, 10] == 100                                           # speck kept (raw)
    assert (out[20, 10:14] == 70).all()                                 # chair soft
    assert out[30, 30] == 0
    assert stats['speck_cells'] == 1 and stats['edited_cells'] == 40 * 60


def test_label_map_codes():
    labels = me.label_map([{'cls': 'soft', 'rect': [0, 0, 0.1, 0.1]}], (0.0, 0.0), RES, (4, 4))
    assert (labels[:2, :2] == me.CODES['soft']).all() and labels.sum() == 4 * me.CODES['soft']


# --- basis ----------------------------------------------------------------------------

def test_basis_of_the_same_grid_applies_quietly():
    g = _room()
    b = me.basis(g, (0.0, 0.0), RES)
    assert me.check_basis(b, g, (0.0, 0.0), RES) == (True, [])
    assert me.check_basis(None, g, (0.0, 0.0), RES) == (True, [])
    json.dumps(b)                                           # it goes in the file


def test_a_grown_grid_applies_with_a_warning():
    g = _room()
    b = me.basis(g, (0.0, 0.0), RES)
    big = np.full((50, 80), -1, np.int8)
    big[3:43, 7:67] = g
    ok, warnings = me.check_basis(b, big, (-7 * RES, -3 * RES), RES)
    assert ok and len(warnings) == 1 and 'moved or resized' in warnings[0]
    ok, warnings = me.check_basis(b, g, (0.0, 0.0), 0.1)
    assert ok and 'resolution' in warnings[0]


def test_a_rebuilt_map_suspends_the_edits():
    g = _room()
    b = me.basis(g, (0.0, 0.0), RES)
    other = np.full((40, 60), 0, np.int8)
    other[20:22, 40:58] = 100                               # walls somewhere else
    ok, warnings = me.check_basis(b, other, (5.0, 5.0), RES)
    assert not ok and 'rebuilt' in warnings[-1]
    # a loop closure that nudged the walls by a cell still matches
    nudged = np.roll(g, 1, axis=1)
    assert me.check_basis(b, nudged, (0.0, 0.0), RES)[0]


# --- the file -------------------------------------------------------------------------

def test_validate_rounds_and_refuses_junk():
    v = me.validate([{'cls': 'wall', 'rect': [0.12345, 1, 2, 3.00049]},
                     {'cls': 'free', 'stroke': [[1.00001, 2]], 'r': 0.025, 'extra': 1}])
    assert v == [{'cls': 'wall', 'rect': [0.123, 1.0, 2.0, 3.0]},
                 {'cls': 'free', 'stroke': [[1.0, 2.0]], 'r': 0.025}]
    for bad in ([{'cls': 'lava', 'rect': [0, 0, 1, 1]}], [{'cls': 'wall'}],
                [{'cls': 'wall', 'rect': [0, 0, 1]}], [{'cls': 'wall', 'stroke': []}],
                [{'cls': 'wall', 'stroke': [[0, 0]], 'r': 0}],
                [{'cls': 'wall', 'stroke': [[0, float('nan')]], 'r': 0.1}], {'cls': 'wall'}):
        with pytest.raises(ValueError):
            me.validate(bad)


def test_store_saves_atomically_and_counts_revisions(tmp_path):
    path = me.edits_path('home', str(tmp_path))
    assert path == str(tmp_path / 'home.mapedits.json')
    store = me.EditStore(path, default_speck=2)
    assert not store.exists and store.doc['speck_max_cells'] == 2 and store.doc['rev'] == 0
    rev = store.save([{'cls': 'free', 'rect': [0, 0, 1, 1]}], 3, {'resolution': RES}, base_rev=0)
    assert rev == 1 and store.exists
    assert os.listdir(tmp_path) == ['home.mapedits.json']             # no tmp file left
    doc = json.load(open(path))
    assert doc['rev'] == 1 and doc['speck_max_cells'] == 3 and doc['saved']
    other = me.EditStore(path)
    assert other.doc['edits'] == [{'cls': 'free', 'rect': [0.0, 0.0, 1.0, 1.0]}]
    with pytest.raises(ValueError, match='changed on the robot'):
        store.save([], 3, None, base_rev=0)
    assert store.save([], 0, None, base_rev=1) == 2
    with pytest.raises(ValueError):
        store.save([], -1)


def test_store_picks_up_hand_edits_and_survives_a_broken_file(tmp_path):
    path = str(tmp_path / 'home.mapedits.json')
    store = me.EditStore(path)
    store.save([{'cls': 'wall', 'rect': [0, 0, 1, 1]}], 1)
    assert not store.reload()
    with open(path + '.new', 'w') as f:
        json.dump({'rev': 7, 'speck_max_cells': 4,
                   'edits': [{'cls': 'soft', 'rect': [0, 0, 2, 2]}]}, f)
    os.replace(path + '.new', path)
    assert store.reload()
    assert store.doc['rev'] == 7 and store.doc['edits'][0]['cls'] == 'soft'
    with open(path + '.new', 'w') as f:
        f.write('{"edits": [')
    os.replace(path + '.new', path)
    assert store.reload() and store.error
    assert store.doc['edits'][0]['cls'] == 'soft'                      # kept
    os.remove(path)
    assert store.reload() and not store.exists and store.doc['edits'] == []
