from alfie_nav import objects as ob


def test_canonical_names():
    assert ob.canonical('my car keys') == 'keys'
    assert ob.canonical('The TV remote') == 'remote'
    assert ob.canonical('phones') == 'phones'          # unknown plural stays
    assert ob.canonical('cans') == 'soda can'


def test_store_merges_keeps_newest_and_forgets(tmp_path):
    path = tmp_path / 'home.objects.json'
    s = ob.ObjectStore(path)
    assert s.add('car keys', 1.0, 2.0, 0.8, 0.3, place='kitchen', t=100) == 'keys'
    s.add('keys', 1.2, 2.1, 0.8, 0.4, place='kitchen', t=200)      # same spot: replaces
    s.add('keys', 5.0, 0.0, 0.4, 0.2, place='hall', t=150)
    spots = ob.ObjectStore(path).where('my keys')
    assert [sp['place'] for sp in spots] == ['kitchen', 'hall'] and spots[0]['x'] == 1.2
    assert s.forget('keys', near=(1.2, 2.1))
    assert [sp['place'] for sp in s.where('keys')] == ['hall']
    assert s.forget('keys') and s.where('keys') == [] and s.resolve('keys') is None
    for i in range(6):
        s.add('cup', i * 2.0, 0, 0.9, 0.3, t=i)
    assert len(s.where('mug')) == ob.MAX_SPOTS
