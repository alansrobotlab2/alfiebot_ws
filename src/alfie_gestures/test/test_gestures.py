"""alfie_gestures core: clip format, interpolation, planning, checks, library.
No ROS needed (run with pytest from the package directory)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from alfie_gestures import clip as C            # noqa: E402
from alfie_gestures import model as M           # noqa: E402
from alfie_gestures import trajectory as T      # noqa: E402
from alfie_gestures.geometry import Collider    # noqa: E402
from alfie_gestures.library import Library      # noqa: E402

CLIPS = os.path.join(os.path.dirname(__file__), '..', 'clips')


@pytest.fixture(scope='module')
def kit():
    robot = M.Robot()
    base = T.Postures()
    safe = [dict({a: base.poses[n][a][None] for a in M.ARMS}, back=np.array([[0.34]]))
            for n in base.names()]
    collider = Collider(robot, safe_poses=safe)
    return robot, collider, T.Postures(collider=collider)


def start_pose(postures, name='folded', back=0.34):
    p = {a: postures.poses[name][a].copy() for a in M.ARMS}
    p.update(head=np.zeros(3), back=np.array([back]), eyes=np.array([1.0, 1.0]))
    return p


def test_normalize_rejects_bad_clips():
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'x', 'tracks': {'tail': {'keys': [{'t': 0, 'q': [0]}]}}})
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'x', 'tracks': {'head': {'keys': [{'t': 0, 'q': [0, 0]}]}}})
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'Bad Name', 'tracks': {}})
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'stop', 'tracks': {}})   # a gesture/play command
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'stop', 'tracks': {}})   # a gesture/play command
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'x', 'tracks': {'head': {'keys': [{'t': 0.5, 'q': [0, 0, 0]},
                                                                {'t': 0.5, 'q': [0, 0.1, 0]}]}}})
    with pytest.raises(C.ClipError):
        C.normalize({'name': 'x', 'tracks': {'right_arm': {'relative': True,
                                                           'keys': [{'t': 0, 'q': [0] * 6}]}}})


def test_yaml_round_trip(tmp_path):
    c = C.normalize({'name': 'demo', 'description': 'say "hi": now', 'lead': 0.5,
                     'tracks': {'head': {'keys': [{'t': 0.5, 'q': [0, 0.1, 0]},
                                                  {'t': 0, 'q': [0, 0, 0], 'ease': 'ease'}]},
                                'eyes': {'keys': [{'t': 0, 'q': [4, 4], 'ease': 'step'}]}}})
    assert [k['t'] for k in c['tracks']['head']['keys']] == [0, 0.5]   # sorted
    lib = Library(str(tmp_path))
    lib.save(c)
    back = lib.get('demo')
    assert back == c
    lib.delete('demo')
    assert lib.names() == []


def test_mirror_swaps_arms():
    c = C.normalize({'name': 'm', 'tracks': {'right_arm': {'keys': [
        {'t': 0, 'q': [-0.4, -1.2, -0.3, 0.1, 0.2, 0.5]}]}}})
    m = C.mirrored(c)
    assert list(m['tracks']) == ['left_arm']
    assert m['tracks']['left_arm']['keys'][0]['q'] == pytest.approx([0.4, -1.2, -0.3, 0.1, -0.2, 0.5])


def test_interpolation_hits_keys_without_overshoot():
    t = np.array([0.0, 0.4, 0.8, 1.2])
    V = np.array([[0.0], [1.0], [1.5], [0.0]])
    ts = np.linspace(0, 1.2, 241)
    out = T.interpolate(t, V, ['smooth'] * 4, ts)
    for tk, v in zip(t, V):
        assert out[np.argmin(abs(ts - tk))][0] == pytest.approx(v[0], abs=1e-6)
    assert out.max() <= 1.5 + 1e-9 and out.min() >= -1e-9          # monotone cubic
    step = T.interpolate([0, 1], [[0], [1]], ['smooth', 'step'], np.array([0.5, 0.999, 1.0]))
    assert step[:, 0].tolist() == [0, 0, 1]


def test_plan_lead_clip_return(kit):
    robot, collider, postures = kit
    c = C.normalize({'name': 'p', 'end': 'start', 'tracks': {
        'right_arm': {'keys': [{'t': 0, 'q': [-0.45, -1.2, -0.35, 0, 0, 0.5]},
                               {'t': 1.0, 'q': [-0.45, -1.2, -0.35, 0, 0, 0.5]}]},
        'head': {'keys': [{'t': 0, 'q': [0, 0, 0.1]}]}}})
    s = start_pose(postures, 'folded')
    p = T.build(c, s, robot, postures)
    assert p.lead > 0.3 and p.duration > p.clip_end > p.lead
    # starts where the robot is, ends back at rest; the head returns too
    assert p.tracks['right_arm'][0] == pytest.approx(s['right_arm'], abs=1e-6)
    assert p.tracks['right_arm'][-1][:5] == pytest.approx(postures.poses['folded']['right_arm'][:5])
    assert p.tracks['head'][-1] == pytest.approx(s['head'])
    assert p.end_postures == {'right_arm': 'folded'}
    assert 'left_arm' not in p.tracks
    assert T.check(p, robot, collider, s) == []


def test_base_takes_the_back_to_rest(kit):
    """With a base, relative keys are offsets from it and head / back return
    there: the gesture node's lead-in takes a low back to its rest height."""
    robot, collider, postures = kit
    c = C.normalize({'name': 'b', 'tracks': {'back': {'keys': [{'t': 0, 'q': [0.0]},
                                                              {'t': 0.5, 'q': [-0.01]}]}}})
    s = start_pose(postures, 'folded', back=0.30)
    p = T.build(c, s, robot, postures, base={'back': [0.34]})
    assert p.tracks['back'][0] == pytest.approx([0.30])
    assert p.tracks['back'][-1] == pytest.approx([0.34])
    assert p.tracks['back'].min() == pytest.approx(0.30)
    assert p.lead > 0.04 / 0.048           # no faster than the back can go
    assert p.start['back'] == pytest.approx([0.34])    # where a preempted back goes home
    assert T.check(p, robot, collider, s) == []
    # without a base: offsets from where it is, and back there
    q = T.build(c, s, robot, postures)
    assert q.tracks['back'][-1] == pytest.approx([0.30]) and q.tracks['back'].min() < 0.295


def test_every_posture_has_a_rest_clip(kit):
    """The gesture node plays rest_<posture> for idle posture changes."""
    _, _, postures = kit
    good, _ = Library(CLIPS).all()
    for name in postures.names():
        c = good[f'rest_{name}']
        assert c['end'] == name and not c['spoken']
        assert set(M.ARMS) <= set(c['tracks'])


def test_hanging_needs_the_back_up(kit):
    robot, collider, postures = kit
    assert 0.15 < postures.min_back['hanging'] < 0.34
    assert postures.min_back['folded'] == 0.0
    c = C.normalize({'name': 'p', 'end': 'hanging', 'tracks': {
        'right_arm': {'keys': [{'t': 0, 'q': [0, -0.6, 0, 0, 0, 0]}]}}})
    low = start_pose(postures, 'folded', back=0.1)
    assert T.build(c, low, robot, postures).end_postures['right_arm'] == 'folded'
    high = start_pose(postures, 'folded', back=0.34)
    assert T.build(c, high, robot, postures).end_postures['right_arm'] == 'hanging'


def test_check_finds_collisions_and_limits(kit):
    robot, collider, postures = kit
    s = start_pose(postures, 'hanging', back=0.34)
    s['back'] = np.array([0.34])
    # forearms crossed into each other in front of the chest
    c = C.normalize({'name': 'x', 'tracks': {
        'left_arm': {'keys': [{'t': 0, 'q': [-0.785, -1.2, -0.9, 0, 0, 0]}]},
        'right_arm': {'keys': [{'t': 0, 'q': [0.785, -1.2, -0.9, 0, 0, 0]}]}}})
    issues = T.check(T.build(c, s, robot, postures), robot, collider, s)
    kinds = {i['kind'] for i in issues}
    assert kinds & {'arms', 'body'}
    # the back sinking with the arms hanging: the floor / wheels
    sink = T.move_to(s, {'back': np.array([0.0])}, robot)
    issues = T.check(sink, robot, collider, s)
    assert {i['kind'] for i in issues} & {'floor', 'body'}
    # past a joint limit: clamped and reported
    c = C.normalize({'name': 'y', 'tracks': {'head': {'keys': [{'t': 0, 'q': [0, 2.0, 0]}]}}})
    p = T.build(c, s, robot, postures)
    assert p.tracks['head'][:, 1].max() <= 0.4 + 1e-9
    assert any(i['kind'] == 'limit' for i in T.check(p, robot, collider, s))


def test_shipped_clips_are_clean(kit):
    robot, collider, postures = kit
    good, bad = Library(CLIPS).all()
    assert not bad
    assert {'wave', 'shrug'} <= set(good)
    for start in ('folded', 'hanging'):
        s = start_pose(postures, start)
        for name, c in good.items():
            p = T.build(c, s, robot, postures)
            issues = T.check(p, robot, collider, s)
            assert not T.blocking(issues), (name, start, issues)
            for mirrored in (C.mirrored(c),):
                p = T.build(mirrored, s, robot, postures)
                assert not T.blocking(T.check(p, robot, collider, s)), (name, 'mirrored', start)


def test_posture_classify(kit):
    _, _, postures = kit
    assert postures.classify('left_arm', postures.poses['hanging']['left_arm']) == 'hanging'
    assert postures.classify('right_arm', [0, 0.05, 1.49, -0.15, 0, 0]) == 'hanging'
    assert postures.classify('right_arm', [-0.07, 0.05, -1.5, 0.04, 0, 0]) == 'folded'
    assert postures.classify('right_arm', [0, -1.2, -0.3, 0, 0, 0]) is None


def test_a_nav_goal_counts_while_it_runs_or_is_being_cancelled():
    from types import SimpleNamespace as NS
    from action_msgs.msg import GoalStatus as G
    from alfie_gestures.gesture_node import goal_active
    assert not goal_active([])
    assert not goal_active([NS(status=G.STATUS_SUCCEEDED), NS(status=G.STATUS_ABORTED)])
    for st in (G.STATUS_ACCEPTED, G.STATUS_EXECUTING, G.STATUS_CANCELING):
        assert goal_active([NS(status=G.STATUS_SUCCEEDED), NS(status=st)])
