"""attention.py (who said it, was it said to Alfie) and ambient.py (scene line)."""
import math

from alfie_agent.ambient import Ambient, describe
from alfie_agent.attention import Attention, FaceObs


def face(tid, cx, name='', width=0.08, facing=0.9):
    return FaceObs(tid, name, cx, width, facing)


def feed(att, faces, bearings=(), t0=100.0, t1=102.0, hz=4.0):
    t = t0
    while t <= t1:
        att.add_faces(t, faces)
        t += 1.0 / hz
    for i, b in enumerate(bearings):
        att.add_bearing(t0 + 0.5 + 0.1 * i, b)


def test_face_bearing_is_ccw_positive():
    att = Attention()
    assert att.face_bearing(0.5) == 0.0
    assert att.face_bearing(0.2) > 0.0     # image left = CCW
    assert math.isclose(att.face_bearing(0.0), math.radians(52.0), abs_tol=1e-6)


def test_doa_picks_the_face_it_points_at():
    att = Attention()
    left, right = face(1, 0.2, 'Alan'), face(2, 0.8, 'Sam')
    feed(att, [left, right], bearings=[att.face_bearing(0.78)] * 3)
    utt = att.utterance(100.0, 102.0)
    assert utt.how == 'doa' and utt.speaker.name == 'Sam'


def test_ambiguous_bearing_picks_nobody():
    att = Attention()
    a, b = face(1, 0.48, 'Alan'), face(2, 0.52, 'Sam')
    feed(att, [a, b], bearings=[0.0] * 3)
    utt = att.utterance(100.0, 102.0)
    assert utt.speaker is None and not utt.off_camera


def test_bearing_away_from_every_face_is_off_camera():
    att = Attention()
    feed(att, [face(1, 0.5, 'Alan')], bearings=[math.radians(150)] * 3)
    utt = att.utterance(100.0, 102.0)
    assert utt.speaker is None and utt.off_camera
    assert att.engagement(utt, '')[0] is False


def test_single_face_without_bearing():
    att = Attention()
    feed(att, [face(1, 0.5, 'Alan')])
    utt = att.utterance(100.0, 102.0)
    assert utt.how == 'only' and utt.speaker.name == 'Alan'
    assert att.engagement(utt, '')[0] is True


def test_face_to_learn_is_the_speakers():
    att = Attention()
    left, right = face(1, 0.2, 'Danny'), face(2, 0.8)
    feed(att, [left, right], bearings=[att.face_bearing(0.78)] * 3)
    assert att.utterance(100.0, 102.0).face_to_learn() == (2, '')
    # Asked from off camera: the face in view is someone else's.
    att = Attention()
    feed(att, [face(1, 0.5, 'Danny')], bearings=[math.radians(150)] * 3)
    track, why = att.utterance(100.0, 102.0).face_to_learn()
    assert track is None and "can't see a face" in why
    # No direction heard and two faces: alfie_face picks the middle one.
    att = Attention()
    feed(att, [face(1, 0.3), face(2, 0.6)])
    assert att.utterance(100.0, 102.0).face_to_learn() == (-1, '')


def test_engagement_rules():
    att = Attention()
    feed(att, [face(1, 0.5, 'Alan', facing=0.2)])
    assert att.engagement(att.utterance(100, 102), '') == (False, 'speaker not facing me (0.20)')

    att = Attention()
    feed(att, [face(1, 0.5, 'Alan', width=0.02)])
    assert 'too far' in att.engagement(att.utterance(100, 102), '')[1]

    att = Attention()
    feed(att, [face(1, 0.5, '')])
    utt = att.utterance(100, 102)
    assert att.engagement(utt, '', mode='known')[0] is False
    assert att.engagement(utt, 'Alan', mode='known')[0] is True   # voice knows them
    assert att.engagement(utt, '', mode='any')[0] is True

    att = Attention()
    feed(att, [face(1, 0.5, 'Alan')])
    assert 'voice is Sam' in att.engagement(att.utterance(100, 102), 'Sam')[1]


def test_two_people_facing_alfie_is_not_engagement():
    att = Attention()
    a, b = face(1, 0.2, 'Alan'), face(2, 0.8, 'Sam')
    feed(att, [a, b], bearings=[att.face_bearing(0.2)] * 3)
    utt = att.utterance(100, 102)
    assert utt.speaker.name == 'Alan'
    assert att.engagement(utt, '')[1] == 'someone else is facing me too'
    # ...but fine when the other one is looking elsewhere.
    att = Attention()
    feed(att, [a, face(2, 0.8, 'Sam', facing=0.1)], bearings=[att.face_bearing(0.2)] * 3)
    assert att.engagement(att.utterance(100, 102), '')[0] is True


def test_face_that_just_walked_in_is_not_engaged():
    att = Attention()
    feed(att, [], t0=100.0, t1=101.5)
    feed(att, [face(1, 0.5, 'Alan')], t0=101.75, t1=102.0)
    utt = att.utterance(100.0, 102.0)
    assert utt.speaker is not None
    assert 'in view only' in att.engagement(utt, '')[1]


def test_describe_groups_and_skips_people():
    dets = [
        {'label': 'a chair', 'score': 0.4, 'x0': 0.0, 'x1': 0.2},
        {'label': 'a chair', 'score': 0.3, 'x0': 0.1, 'x1': 0.3},
        {'label': 'a person', 'score': 0.9, 'x0': 0.4, 'x1': 0.6},
        {'label': 'a laptop', 'score': 0.5, 'x0': 0.4, 'x1': 0.6},
        {'label': 'keys', 'score': 0.25, 'x0': 0.8, 'x1': 0.9},
        {'label': 'a couch', 'score': 0.22, 'x0': 0.7, 'x1': 0.9},
    ]
    assert describe(dets) == ('a laptop ahead, 2 chairs to your left, '
                              'keys to your right, a couch to your right')
    assert describe([{'label': 'a glass', 'score': 0.5, 'x0': 0.4, 'x1': 0.5}] * 2) \
        == '2 glasses ahead'


def test_ambient_line_ages_out():
    amb = Ambient(lambda p, t: {'detections': []}, max_age_s=90.0)
    assert amb.line() == ''
    amb._scene = (1000.0, 'a laptop ahead')
    amb.set_room('kitchen', now=1000.0 - 300)
    assert amb.line(now=1000.0) == \
        '(Around you: a laptop ahead; room: kitchen, identified 5 min ago.)'
    assert amb.line(now=1100.0) == '(room: kitchen, identified 6 min ago.)'
    amb.set_room('unknown', now=1100.0)
    assert amb.line(now=1100.0) == ''


def test_ambient_refresh_is_rate_limited_and_respects_allowed():
    calls = []

    def detect(prompt, thr):
        calls.append(prompt)
        return {'detections': [{'label': 'a cup', 'score': 0.5, 'x0': 0.4, 'x1': 0.5}]}

    amb = Ambient(detect, min_gap_s=20.0)
    assert amb.refresh() is True
    for _ in range(100):
        if not amb._busy:
            break
        import time
        time.sleep(0.01)
    assert len(calls) == 1 and 'a cup ahead' in amb.line()
    assert amb.refresh() is False            # within min_gap_s

    blocked = Ambient(detect, min_gap_s=0.0, allowed=lambda: False)
    blocked.refresh()
    import time
    time.sleep(0.05)
    assert len(calls) == 1


def test_bearing_in_the_body_frame_survives_the_head_turning():
    """Heard 60 deg left of a head looking ahead, then (the head has turned to
    the speaker) dead ahead of it: 60 deg left of the body both times."""
    att = Attention()
    left = math.radians(60)
    att.add_bearing(100.5, left, 0.0)
    att.add_bearing(101.5, 0.0, left)
    utt = att.utterance(100.0, 102.0)
    assert math.isclose(utt.body_bearing, left, abs_tol=1e-6)
    att = Attention()
    att.add_bearing(100.5, left)               # the head wasn't reporting
    assert att.utterance(100.0, 102.0).body_bearing is None
