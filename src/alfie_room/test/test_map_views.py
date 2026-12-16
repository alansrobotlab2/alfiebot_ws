"""map_views: which place on the map a view was taken at. Views here are made-up
vectors that look alike when their poses are close."""
import math
import sqlite3
import struct
import zlib

import numpy as np
import pytest

from alfie_room.map_views import MapViews, read_map

META = {'encoder': 'test', 'input': '1x1'}


def look(x, y, yaw, dim=256, seed=3):
    """A unit vector that varies smoothly with the pose (random Fourier features)."""
    r = np.random.RandomState(seed)
    f = r.normal(size=(dim, 2)) / 1.2
    g, p = r.normal(size=dim) / 0.6, r.uniform(0, 2 * np.pi, dim)
    v = np.cos(f[:, 0] * x + f[:, 1] * y + g * math.cos(yaw) + g[::-1] * math.sin(yaw) + p)
    return (v / np.linalg.norm(v)).astype(np.float32)


def comp(a):
    a = np.atleast_2d(a)
    typ = {np.dtype(np.int32): 4, np.dtype(np.float32): 5}[a.dtype]
    return zlib.compress(a.tobytes()) + struct.pack('<3i', *a.shape, typ)


def mat(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0]], np.float32)


def write_map(path, poses, optimized=True, shift=0.0):
    con = sqlite3.connect(path)
    con.execute('CREATE TABLE IF NOT EXISTS Node (id INTEGER, stamp FLOAT, pose BLOB)')
    con.execute('CREATE TABLE IF NOT EXISTS Data (id INTEGER, image BLOB)')
    con.execute('CREATE TABLE IF NOT EXISTS Admin (opt_ids BLOB, opt_poses BLOB)')
    for t in ('Node', 'Data', 'Admin'):
        con.execute(f'DELETE FROM {t}')
    for i, p in enumerate(poses, 1):
        con.execute('INSERT INTO Node VALUES (?, ?, ?)',
                    (i, 100.0 + i, mat(p[0] + shift, p[1], p[2]).tobytes()))
        con.execute('INSERT INTO Data VALUES (?, ?)', (i, repr(tuple(p)).encode()))
    ids = np.arange(1, len(poses) + 1, dtype=np.int32)
    con.execute('INSERT INTO Admin VALUES (?, ?)', (
        comp(ids), comp(np.vstack([mat(*p) for p in poses]))) if optimized else (None, None))
    con.commit()
    con.close()


def grid():
    return [(x, y, yaw) for x in np.arange(0, 6, 1.0) for y in np.arange(0, 4, 1.0)
            for yaw in np.arange(-np.pi, np.pi - .01, np.pi / 4)]


class Embed:
    def __init__(self):
        self.n = 0

    def __call__(self, jpeg):
        self.n += 1
        return look(*eval(jpeg.decode().replace('np.float64', '')))


@pytest.fixture
def views(tmp_path):
    write_map(tmp_path / 'm.db', grid())
    mv = MapViews(str(tmp_path / 'm.db'), META)
    mv.embed = Embed()
    mv.load(mv.embed)
    return mv


def test_optimized_poses_are_used_and_odometry_without_them(tmp_path):
    poses = [(1.0, 2.0, 0.5), (3.0, -1.0, -2.0)]
    write_map(tmp_path / 'a.db', poses, shift=9.0)
    assert np.allclose([p for _, p in read_map(tmp_path / 'a.db').values()], poses)
    write_map(tmp_path / 'b.db', poses, optimized=False)
    assert np.allclose([p for _, p in read_map(tmp_path / 'b.db').values()], poses)


def test_a_map_is_embedded_once_and_only_what_is_new(tmp_path, views):
    n = len(grid())
    assert len(views) == n and views.embed.n == n
    again, e = MapViews(views.db, META), Embed()
    assert again.load(e) == 0 and e.n == 0 and len(again) == n
    write_map(views.db, grid() + [(9.0, 9.0, 0.0)])          # the map was extended
    assert again.load(e) == 1 and e.n == 1 and len(again) == n + 1
    other, e = MapViews(views.db, {'encoder': 'another'}), Embed()
    other.load(e)
    assert e.n == n + 1                                      # its vectors don't compare


def test_a_fresh_map_of_the_same_name_is_not_read_from_the_old_cache(tmp_path, views):
    con = sqlite3.connect(views.db)
    con.execute('UPDATE Node SET stamp = stamp + 5000')      # same ids, another recording
    con.commit()
    con.close()
    again, e = MapViews(views.db, META), Embed()
    again.load(e)
    assert e.n == len(grid())


def test_check_agrees_here_and_not_elsewhere(views):
    v = look(2.2, 1.1, 0.1)
    assert views.check(v, (2.2, 1.1, 0.1))['agrees']
    assert not views.check(v, (5.0, 3.0, 0.1))['agrees']
    assert not views.check(v, (2.2, 1.1, 0.1 + math.pi))['agrees']


def test_check_where_the_map_has_no_view_is_not_an_answer(views):
    got = views.check(look(2, 1, 0), (20.0, 20.0, 0.0))
    assert got['known'] is False and got['agrees'] is False


def test_locate_finds_the_base_from_a_head_sweep(views):
    base, cam = (3.3, 1.6, 2.0), 0.15       # the camera sits ahead of the base's centre
    sweep = []
    for k in range(8):
        a = -math.pi + k * math.pi / 4
        rel = (cam * math.cos(a), cam * math.sin(a), a)
        x = base[0] + rel[0] * math.cos(base[2]) - rel[1] * math.sin(base[2])
        y = base[1] + rel[0] * math.sin(base[2]) + rel[1] * math.cos(base[2])
        sweep.append((look(x, y, base[2] + a), rel))
    got = views.locate(sweep)
    assert math.hypot(got['pose'][0] - base[0], got['pose'][1] - base[1]) < 0.5
    assert abs(math.remainder(got['pose'][2] - base[2], 2 * math.pi)) < 0.4   # views every 45 deg
    assert got['views'] == 8 and got['lead'] > 0.1
    assert views.locate([]) is None
