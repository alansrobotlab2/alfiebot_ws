"""Unit tests for the face store, tracker and voice auto-link (no ROS, no model)."""
import json

import numpy as np

from alfie_face.face_store import FaceStore, normalize
from alfie_face.tracker import AutoLinker, Det, Tracker, face_bearing, facing_from_landmarks

RNG = np.random.default_rng(0)
ALAN, SAM, STRANGER = (normalize(RNG.normal(size=128)) for _ in range(3))


def view(base, noise=0.35):
    """One noisy view of a person (similarity to the base ~0.9)."""
    return normalize(base + noise * normalize(RNG.normal(size=128)))


def box(cx, w=0.1):
    return (cx - w / 2, 0.4, cx + w / 2, 0.4 + w)


def test_store_identifies_and_persists(tmp_path):
    path = tmp_path / 'faces.json'
    store = FaceStore(path)
    assert store.identify(view(ALAN)) == ('', 0.0)
    assert store.add('Alan', [view(ALAN) for _ in range(4)]) >= 1
    store.add('Sam', [view(SAM) for _ in range(4)])
    assert store.identify(view(ALAN))[0] == 'Alan'
    assert store.identify(view(SAM))[0] == 'Sam'
    assert store.identify(view(STRANGER))[0] == ''
    assert oct(path.stat().st_mode & 0o777) == '0o600'
    again = FaceStore(path)
    assert again.names() == ['Alan', 'Sam']
    assert again.identify(view(ALAN))[0] == 'Alan'


def test_store_skips_duplicates_and_caps_auto_first(tmp_path):
    store = FaceStore(tmp_path / 'f.json', max_samples=5)
    e = view(ALAN)
    assert store.add('Alan', [e, e, e]) == 1
    store.add('Alan', [view(ALAN, 1.0) for _ in range(3)], src='manual')
    store.add('Alan', [view(ALAN, 1.0) for _ in range(3)], src='auto')
    data = json.loads((tmp_path / 'f.json').read_text())['Alan']
    assert len(data) == 5
    assert sum(s['src'] == 'manual' for s in data) == 4


def test_store_forget_is_case_insensitive(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('Alan', [view(ALAN)])
    assert store.canonical('alan') == 'Alan'
    ok, _ = store.forget('ALAN')
    assert ok and store.names() == []
    assert not store.forget('Alan')[0]


def test_tracker_names_by_vote_and_keeps_name_without_views(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('Alan', [view(ALAN) for _ in range(4)])
    tr = Tracker(store)
    seen, renamed = tr.update([Det(box(0.5), 0.9, view(ALAN))], 0.0)
    assert seen[0].name == ''          # one vote isn't enough
    seen, renamed = tr.update([Det(box(0.51), 0.9, view(ALAN))], 0.25)
    assert seen[0].name == 'Alan' and renamed
    tid = seen[0].id
    # Walks away: too small to embed, still the same track, still Alan.
    for i in range(5):
        seen, _ = tr.update([Det(box(0.52 + 0.01 * i, 0.04), 0.8)], 0.5 + 0.25 * i)
    assert seen[0].id == tid and seen[0].name == 'Alan'
    # One bad frame doesn't rename; a stranger's face over and over does.
    seen, _ = tr.update([Det(box(0.57, 0.04), 0.9, view(STRANGER))], 2.0)
    assert seen[0].name == 'Alan'


def test_tracker_separates_two_people_and_drops_lost_tracks(tmp_path):
    tr = Tracker(FaceStore(tmp_path / 'f.json'), lost_s=1.0)
    seen, _ = tr.update([Det(box(0.2), 0.9), Det(box(0.8), 0.9)], 0.0)
    a, b = (t.id for t in seen)
    seen, _ = tr.update([Det(box(0.81), 0.9), Det(box(0.21), 0.9)], 0.25)
    assert {t.id for t in seen} == {a, b}
    assert next(t for t in seen if t.center[0] < 0.5).id == a
    tr.update([], 2.0)
    assert tr.tracks == []


def test_enroll_candidate_is_most_central_with_views(tmp_path):
    tr = Tracker(FaceStore(tmp_path / 'f.json'))
    for i in range(3):
        tr.update([Det(box(0.15), 0.9, view(SAM)), Det(box(0.55), 0.9, view(ALAN))],
                  0.25 * i)
    t = tr.enroll_candidate(0.5)
    assert t is not None and abs(t.center[0] - 0.55) < 1e-6
    assert tr.enroll_candidate(0.5, min_embs=4) is None


def _one_face(tr, base, t0, n=3, cx=0.5):
    for i in range(n):
        tr.update([Det(box(cx), 0.9, view(base))], t0 + 0.25 * i)
    return t0 + 0.25 * (n - 1)


def test_autolink_bootstraps_after_two_agreeing_utterances(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    now = _one_face(tr, ALAN, 0.0)
    assert 'noted' in link.on_speaker('Alan', now)
    assert not store.has('Alan')
    now = _one_face(tr, ALAN, 20.0)
    assert 'learned' in link.on_speaker('Alan', now)
    assert store.identify(view(ALAN))[0] == 'Alan'


def test_autolink_bootstrap_rejects_a_different_face(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    link.on_speaker('Alan', _one_face(tr, SAM, 0.0))
    tr.tracks = []
    link.on_speaker('Alan', _one_face(tr, ALAN, 20.0))
    assert not store.has('Alan')


def test_autolink_needs_exactly_one_central_face(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    assert link.on_speaker('Alan', _one_face(tr, ALAN, 0.0, cx=0.9)) is None
    tr.tracks = []
    for i in range(3):
        tr.update([Det(box(0.5), 0.9, view(ALAN)), Det(box(0.2), 0.9, view(SAM))],
                  10 + 0.25 * i)
    assert link.on_speaker('Alan', 10.5) is None


def test_autolink_never_relabels_a_known_face(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('Sam', [view(SAM) for _ in range(4)])
    store.add('Alan', [view(ALAN) for _ in range(4)])
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    note = link.on_speaker('Alan', _one_face(tr, SAM, 0.0))
    assert 'not linked' in note
    assert store.identify(view(SAM))[0] == 'Sam'
    tr.tracks = []
    n_before = store.counts()['Alan']
    note = link.on_speaker('Alan', _one_face(tr, STRANGER, 100.0))
    assert note is None or 'not linked' in note
    assert store.counts()['Alan'] == n_before


def test_check_learn_refuses_a_face_unlike_the_taught_one(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    assert store.check_learn('Sam', [view(SAM)])[0] == 'new'
    store.add('Sam', [view(SAM) for _ in range(4)])
    assert store.check_learn('Sam', [view(SAM)])[0] == 'same'
    verdict, best = store.check_learn('Sam', [view(ALAN), view(ALAN)])
    assert verdict == 'differs' and best < 0.3
    # Only voice-guessed samples: being told outright replaces them.
    store.add('Alan', [view(STRANGER) for _ in range(3)], src='auto')
    assert store.check_learn('Alan', [view(ALAN)])[0] == 'replace'


def test_resemblance_ignores_voice_links_when_taught_samples_exist(tmp_path):
    # 2026-12-15: a wrong voice link put another face under Danny, and that
    # sample then vouched for more views of it.
    store = FaceStore(tmp_path / 'f.json')
    store.add('Sam', [view(SAM) for _ in range(3)])
    store.add('Sam', [view(STRANGER)], src='auto')
    assert store.resemblance('Sam', [view(STRANGER)]) < 0.3
    assert store.check_learn('Sam', [view(STRANGER)])[0] == 'differs'
    assert store.resemblance('Nobody', [view(SAM)]) == -1.0


def test_enroll_candidate_by_track_id(tmp_path):
    tr = Tracker(FaceStore(tmp_path / 'f.json'))
    for i in range(3):
        tr.update([Det(box(0.15), 0.9, view(SAM)), Det(box(0.55), 0.9, view(ALAN))],
                  0.25 * i)
    side = next(t for t in tr.tracks if t.center[0] < 0.3)
    assert tr.enroll_candidate(0.5, track_id=side.id) is side
    assert tr.enroll_candidate(0.5, track_id=999) is None


def test_autolink_needs_the_voice_from_the_face_direction(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('Alan', [view(ALAN) for _ in range(4)])
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    now = _one_face(tr, ALAN, 0.0, cx=0.6)
    n = store.counts()['Alan']
    note = link.on_speaker('Alan', now, bearing=face_bearing(0.6) + 0.7)   # 40 deg off
    assert 'not linked' in note and store.counts()['Alan'] == n
    note = link.on_speaker('Alan', now, bearing=face_bearing(0.6) + 0.1)
    assert note is None or 'not linked' not in note


def test_autolink_skips_a_face_named_only_by_voice_links(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('Sam', [view(SAM) for _ in range(4)])
    store.add('Sam', [view(STRANGER) for _ in range(3)], src='auto')
    tr = Tracker(store)
    link = AutoLinker(store, tr)
    n = store.counts()['Sam']
    note = link.on_speaker('Sam', _one_face(tr, STRANGER, 0.0, n=4))
    assert "doesn't resemble" in note and store.counts()['Sam'] == n


def test_rename_and_only_auto(tmp_path):
    store = FaceStore(tmp_path / 'f.json')
    store.add('new voice', [view(ALAN) for _ in range(3)], src='auto')
    assert store.only_auto('new voice')
    assert store.rename('new voice', 'Alan')
    assert store.names() == ['Alan']
    assert store.identify(view(ALAN))[0] == 'Alan'
    store.add('Alan', [view(ALAN, 1.0)], src='manual')
    assert not store.only_auto('Alan')
    assert not store.rename('nobody', 'Sam')


def _row(nose_x, eye_y=10.0):
    # x, y, w, h, right eye, left eye, nose, mouth r, mouth l, score
    return [0, 0, 20, 20, 5.0, eye_y, 15.0, eye_y, nose_x, 14.0, 6, 17, 14, 17, 0.9]


def test_facing_from_landmarks():
    assert facing_from_landmarks(_row(10.0)) == 1.0          # nose between the eyes
    assert facing_from_landmarks(_row(13.5)) == 0.0          # nose under one eye
    assert 0.3 < facing_from_landmarks(_row(11.5)) < 0.8
    assert facing_from_landmarks(_row(11.5)) == facing_from_landmarks(_row(8.5))


def test_tracker_smooths_facing(tmp_path):
    tr = Tracker(FaceStore(tmp_path / 'f.json'), facing_alpha=0.5)
    box = (0.4, 0.4, 0.5, 0.5)
    (t,), _ = tr.update([Det(box, 0.9, facing=1.0)], 0.0)
    assert t.facing == 1.0
    tr.update([Det(box, 0.9, facing=0.0)], 0.25)
    assert t.facing == 0.5
    tr.update([Det(box, 0.9)], 0.5)          # not measured: unchanged
    assert t.facing == 0.5


def test_pet_helpers():
    from alfie_face.pet_node import species_of, square_crop, suppress
    assert species_of('a dog') == 'dog' and species_of('an otter') == 'otter'
    assert species_of('') == 'animal'
    a, b, c = (0.1, 0.1, 0.4, 0.4), (0.12, 0.1, 0.42, 0.4), (0.6, 0.6, 0.9, 0.9)
    kept = suppress([(a, 0.3, 'a dog'), (b, 0.5, 'a dog'), (c, 0.2, 'a dog')])
    assert [k[0] for k in kept] == [b, c]
    img = np.zeros((256, 352, 3), np.uint8)
    crop = square_crop(img, (0.4, 0.4, 0.6, 0.5))      # 70x26 px box -> square
    assert crop.shape[0] == crop.shape[1] and crop.shape[0] > 70
    edge = square_crop(img, (0.0, 0.0, 0.1, 0.1))       # clipped at the corner
    assert edge.shape[0] > 0 and edge.shape[1] > 0


def test_scale_face_maps_detections_back_to_full_pixels():
    import numpy as np
    from alfie_face.face_node import scale_face
    f = np.arange(15, dtype=np.float32)
    f[14] = 0.9
    big = scale_face(f, 1.25)
    assert np.allclose(big[:14], np.arange(14) * 1.25) and big[14] == np.float32(0.9)
    assert f[1] == 1.0                      # the original row is untouched
