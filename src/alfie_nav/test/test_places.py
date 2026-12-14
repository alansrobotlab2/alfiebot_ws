import math
import time

from alfie_nav import places as pl


def test_normalize():
    assert pl.normalize('The Family  Room') == 'family room'
    assert pl.normalize('my_office') == 'office'
    assert pl.normalize('  ') == ''


def test_add_merge_resolve_and_central_pose(tmp_path):
    store = pl.PlaceStore(tmp_path / 'home.places.json')
    assert store.add('The Kitchen', 1.0, 1.0, 0.0) == 'kitchen'
    store.add('kitchen', 1.3, 1.2, 0.5)          # within MERGE_M: replaces
    assert len(store.poses('kitchen')) == 1
    assert store.poses('kitchen')[0][:2] == (1.3, 1.2)
    store.add('kitchen', 3.0, 1.0, 0.0)
    store.add('kitchen', 2.0, 2.5, 0.0)
    store.add('kitchen', 2.1, 1.4, 0.0)          # the middle one
    assert store.poses('kitchen')[0][:2] == (2.1, 1.4)
    assert store.resolve('the kitchens') == 'kitchen'
    assert store.resolve('garage') is None
    # Another process (a new store on the same file) sees it.
    other = pl.PlaceStore(tmp_path / 'home.places.json')
    assert other.names() == ['kitchen']


def test_max_poses_keeps_newest(tmp_path):
    store = pl.PlaceStore(tmp_path / 'p.json')
    for i in range(pl.MAX_POSES + 3):
        store.add('hall', i * 2.0, 0.0, 0.0, t=1000 + i)
    xs = sorted(p[0] for p in store.poses('hall'))
    assert len(xs) == pl.MAX_POSES and xs[0] == 6.0


def test_nearest_and_sightings(tmp_path):
    store = pl.PlaceStore(tmp_path / 'p.json')
    store.add('kitchen', 0.0, 0.0, 0.0)
    store.add('family room', 6.0, 0.0, 0.0)
    assert store.nearest(5.0, 0.5)[0] == 'family room'
    assert store.nearest(30.0, 0.0) == (None, math.inf)
    assert store.saw('Danny', 5.5, 0.0)
    assert not store.saw('Danny', 0.0, 0.0)      # throttled
    seen = store.last_seen('danny')
    assert seen['place'] == 'family room' and seen['name'] == 'Danny'
    assert store.saw('Danny', 0.2, 0.0, force=True)
    assert store.last_seen('Dannny')['place'] == 'kitchen'
    assert store.last_seen('Gracie') is None
    assert abs(seen['t'] - time.time()) < 5
