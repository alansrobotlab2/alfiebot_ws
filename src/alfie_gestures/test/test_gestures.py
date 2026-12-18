"""alfie_gestures core: clip format, interpolation, planning, checks, library.
No ROS needed (run with pytest from the package directory)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from alfie_gestures import clip as C            # noqa: E402
from alfie_gestures import handpath as HP       # noqa: E402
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
    assert p.hand_line == {'lead': 0.0, 'return': 0.0}     # nothing swings from folded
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


@pytest.mark.parametrize('hand_line,profile', [(1.0, 'smooth'), (1.0, 'brisk'),
                                               (0.5, 'smooth'), (0.0, 'smooth')])
def test_shipped_clips_are_clean(kit, hand_line, profile):
    """Every clip and its mirror plays from both rest postures, whatever
    config/planner.yaml is set to."""
    robot, collider, postures = kit
    good, bad = Library(CLIPS).all()
    assert not bad
    assert {'wave', 'shrug'} <= set(good)
    for start in ('folded', 'hanging'):
        s = start_pose(postures, start)
        for name, c in good.items():
            for tag, clip in (('', c), ('mirrored', C.mirrored(c))):
                p = T.plan(clip, s, robot, postures, collider, hand_line=hand_line,
                           profile=profile)
                assert not T.blocking(p.issues), (name, tag, start, T.blocking(p.issues))
                # the lead-in and the return never ask a joint for more than it has
                late = [i for i in p.issues if i['kind'] == 'speed'
                        and (i['t0'] < p.lead - 0.05 or i['t1'] > p.clip_end + 0.05)]
                assert not late, (name, tag, start, late)


def hand_forward(robot, plan, start, arm):
    """(n,) how far forward the arm's hand is at each sample of a plan."""
    n = len(plan.t)
    pose = {t: plan.tracks[t] if t in plan.tracks else np.tile(start[t], (n, 1))
            for t in M.ARMS + ('back',)}
    link = f'{M.SIDES[arm]}_hand_link'
    return robot.fk(pose, links=[link])[link][:, 0, 3]


def swing_of(robot, plan, start, arm):
    """How far the hand goes forward of both ends of the lead-in."""
    x = hand_forward(robot, plan, start, arm)[:int(round(plan.lead / plan.dt)) + 1]
    return x.max() - max(x[0], x[-1])


@pytest.mark.parametrize('name', ['salute', 'facepalm', 'wave', 'flex', 'scratch_head'])
def test_hand_rises_along_the_body(kit, name):
    """From hanging, a hand raised to the head swings 0.2-0.4 m out in front
    joint by joint; on the hand line it stays within a few cm."""
    robot, collider, postures = kit
    c = Library(CLIPS).get(name)
    s = start_pose(postures, 'hanging')
    old = T.plan(c, s, robot, postures, collider, hand_line=0.0, profile='smooth')
    half = T.plan(c, s, robot, postures, collider, hand_line=0.5, profile='smooth')
    new = T.plan(c, s, robot, postures, collider, hand_line=1.0, profile='smooth')
    assert old.hand_line == {'lead': 0.0, 'return': 0.0}
    assert new.hand_line == {'lead': 1.0, 'return': 1.0}
    assert swing_of(robot, old, s, 'right_arm') > 0.15
    assert swing_of(robot, new, s, 'right_arm') < 0.07
    assert swing_of(robot, new, s, 'right_arm') < swing_of(robot, half, s, 'right_arm') \
        < swing_of(robot, old, s, 'right_arm')
    # more joint travel at the same top speed: it takes longer
    assert old.lead < half.lead < new.lead < 2.5 * old.lead
    # the same clip in between: only the way in and out changed
    assert new.clip_end - new.lead == pytest.approx(old.clip_end - old.lead)
    for tau in np.linspace(0.0, old.clip_end - old.lead, 40):
        assert new.sample(new.lead + tau)['right_arm'] == pytest.approx(
            old.sample(old.lead + tau)['right_arm'], abs=0.005)      # sampled between steps
    assert new.tracks['right_arm'][0] == pytest.approx(s['right_arm'], abs=1e-6)
    assert new.tracks['right_arm'][-1][:5] == pytest.approx(postures.poses['hanging']['right_arm'][:5])


def test_hand_line_zero_is_the_plain_joint_move(kit):
    """Strength 0 with the smooth profile is what the planner did before the
    hand line: each joint minimum-jerk from where it is to the first key."""
    robot, _, postures = kit
    c = Library(CLIPS).get('salute')
    s = start_pose(postures, 'hanging')
    p = T.build(c, s, robot, postures, hand_line=0.0, profile='smooth')
    first = np.array(c['tracks']['right_arm']['keys'][0]['q'])
    assert p.lead == pytest.approx(
        max(c['lead'], T.mj_time(first - s['right_arm'], M.MAX_SPEED['right_arm'], 0.0)))
    n = int(p.lead / p.dt)
    a = T._min_jerk(p.t[:n] / p.lead)[:, None]
    assert p.tracks['right_arm'][:n] == pytest.approx(s['right_arm'] + a * (first - s['right_arm']),
                                                      abs=1e-9)


def test_moves_that_reach_out_anyway_are_left_alone(kit):
    """A point or a handshake from hanging doesn't swing past where it ends,
    and from folded a hand to the head is already close in: no hand line, no
    extra time."""
    robot, collider, postures = kit
    lib = Library(CLIPS)
    for name, start in (('point_forward', 'hanging'), ('offer_handshake', 'hanging'),
                        ('beckon', 'hanging'), ('salute', 'folded'), ('wave', 'folded')):
        s = start_pose(postures, start)
        new = T.plan(lib.get(name), s, robot, postures, collider, hand_line=1.0, profile='smooth')
        old = T.plan(lib.get(name), s, robot, postures, collider, hand_line=0.0, profile='smooth')
        assert new.hand_line == {'lead': 0.0, 'return': 0.0}, (name, start)
        assert new.duration == pytest.approx(old.duration)
        assert new.tracks['right_arm'] == pytest.approx(old.tracks['right_arm'], abs=1e-9)


@pytest.mark.parametrize('profile', T.PROFILES)
def test_lead_in_and_return_keep_the_top_speed(kit, profile):
    """A straightened move is timed by its joint travel: no joint passes its
    top speed, and the busiest one reaches it (the move is as quick as the
    profile allows)."""
    robot, _, postures = kit
    s = start_pose(postures, 'hanging')
    p = T.build(Library(CLIPS).get('salute'), s, robot, postures, hand_line=1.0, profile=profile)
    v = np.abs(np.diff(p.tracks['right_arm'], axis=0)) / p.dt
    i0, i1 = (int(round(x / p.dt)) for x in (p.lead, p.clip_end))
    top = M.MAX_SPEED['right_arm']
    for part in (v[:i0], v[i1:]):
        assert 0.97 * top < part.max() <= top * 1.001
    assert p.profile == profile


def test_brisk_is_quicker_at_the_same_top_speed(kit):
    robot, _, postures = kit
    s = start_pose(postures, 'hanging')
    c = Library(CLIPS).get('salute')
    smooth = T.build(c, s, robot, postures, hand_line=1.0, profile='smooth')
    brisk = T.build(c, s, robot, postures, hand_line=1.0, profile='brisk')
    assert brisk.lead / smooth.lead == pytest.approx(T.PROFILE_PEAK['brisk'] / T.MJ_PEAK, abs=0.02)
    tau = np.linspace(0.0, 1.0, 4001)
    for name in T.PROFILES:
        a = T._progress(tau, name)
        speed = np.diff(a) / np.diff(tau)
        assert a[0] == 0.0 and a[-1] == pytest.approx(1.0)
        assert speed.min() >= -1e-12                                   # never backwards
        assert speed.max() == pytest.approx(T.PROFILE_PEAK[name], rel=1e-3)
        assert speed[0] < 0.01 and speed[-1] < 0.01                    # starts and ends at rest


def test_a_hand_line_that_collides_falls_back(kit, monkeypatch):
    """From folded, a straight line to the head passes through the head and
    the back's column (which is why moves that don't swing are left alone).
    Forced on, ``plan`` weakens it until the move is clear."""
    robot, collider, postures = kit
    monkeypatch.setattr(HP, 'SWING_ALLOWED', -1.0)       # straighten every move
    c = Library(CLIPS).get('facepalm')
    s = start_pose(postures, 'folded')
    strict = T.build(c, s, robot, postures, hand_line=1.0, profile='smooth')
    assert strict.hand_line == {'lead': 1.0, 'return': 1.0}
    assert T.blocking(T.check(strict, robot, collider, s))
    p = T.plan(c, s, robot, postures, collider, hand_line=1.0, profile='smooth')
    assert not T.blocking(p.issues)
    assert p.hand_line['lead'] < 1.0 and p.hand_line['return'] < 1.0
    # a clip that collides however the arm gets there is still reported
    crossed = C.normalize({'name': 'x', 'tracks': {
        'left_arm': {'keys': [{'t': 0, 'q': [-0.785, -1.2, -0.9, 0, 0, 0]}]},
        'right_arm': {'keys': [{'t': 0, 'q': [0.785, -1.2, -0.9, 0, 0, 0]}]}}})
    assert T.blocking(T.plan(crossed, start_pose(postures, 'hanging'), robot, postures,
                             collider, hand_line=1.0).issues)


def test_arm_plane_matches_the_urdf(kit):
    """The two-link model behind the hand line: the solver undoes the model,
    and a path it makes keeps the URDF's wrist on a straight line."""
    robot, _, postures = kit
    rng = np.random.default_rng(5)
    for arm in M.ARMS:
        plane = HP.plane_for(robot, arm)
        assert plane is not None and plane is HP.plane_for(robot, arm)
        q = rng.uniform(plane.lo, plane.hi, (500, 2))
        q = q[q[:, 1] < 1.35]                 # past straight the elbow has a twin
        sp, e = plane.solve(plane.wrist(q[:, 0], q[:, 1]))
        assert sp == pytest.approx(q[:, 0], abs=1e-6) and e == pytest.approx(q[:, 1], abs=1e-6)
        # out of reach: the arm straight at it, not an error
        far = plane.wrist(np.array([-1.0]), np.array([1.42])) * 3.0
        sp, e = plane.solve(far)
        assert np.isfinite(sp).all() and e[0] == pytest.approx(1.42, abs=0.03)
        # hanging -> hand at the head, with the arm turned out: the wrist link
        # of the URDF travels a straight line in space
        q0 = postures.poses['hanging'][arm].copy()
        q1 = np.array([q0[0], -1.25, -0.9, 0.2, 0.0, 0.0])
        q0[0] = q1[0] = 0.3 * M.ARM_MIRROR_SIGN[0] if arm == 'left_arm' else 0.3
        path, on_line = HP.arm_path(plane, q0, q1)
        assert on_line and path[0] == pytest.approx(q0) and path[-1] == pytest.approx(q1)
        link = f'{M.SIDES[arm]}_wrist_link'
        w = robot.fk({arm: path, 'back': np.full((len(path), 1), 0.34)}, links=[link])[link][:, :3, 3]
        chord = (w[-1] - w[0]) / np.linalg.norm(w[-1] - w[0])
        off = np.linalg.norm(np.cross(w - w[0], chord), axis=1)
        assert off.max() < 0.002
        assert HP.swing(plane, path) < 1e-6
        plain, on_line = HP.arm_path(plane, q0, q1, strength=0.0)
        assert not on_line and HP.swing(plane, plain) > 0.15
        # timed by the busiest joint's travel: about twice the plain move's
        assert 1.5 < HP.travel(path)[-1] / HP.travel(plain)[-1] < 2.6
        assert HP.along(path, HP.travel(path), [0.0, 1.0]) == pytest.approx(np.array([q0, q1]))


def test_collision_pruning_changes_nothing(kit):
    """The bounding-box shortcut in Collider.hits finds exactly what testing
    every arm link against every box at every sample finds."""
    robot, collider, postures = kit
    rng = np.random.default_rng(3)
    n = 250
    pose = {a: rng.uniform(*robot.limits[a], (n, 6)) for a in M.ARMS}
    pose['head'] = rng.uniform(*robot.limits['head'], (n, 3))
    pose['back'] = rng.uniform(0.0, 0.35, (n, 1))
    for ignore in (True, False):
        slow = collider.hits(pose, ignore=ignore, prune=False)
        fast = collider.hits(pose, ignore=ignore)
        assert len(slow) > 20 and len(slow) == len(fast)
        for a, b in zip(slow, fast):
            assert (a['kind'], a['link'], a['box'], a['what']) == (b['kind'], b['link'], b['box'], b['what'])
            assert np.array_equal(a['i'], b['i'])


def test_planner_settings_file(tmp_path, monkeypatch):
    path = tmp_path / 'planner.yaml'
    monkeypatch.setattr(T, '_settings', {'path': str(path), 'mtime': None,
                                         'values': dict(T.SETTINGS)})
    assert T.settings() == T.SETTINGS                       # no file yet
    path.write_text('hand_line: 0.5\nprofile: brisk\n')
    assert T.settings() == {'hand_line': 0.5, 'profile': 'brisk'}
    # read again when it changes; what it can't use stays at the default
    path.write_text('hand_line: 7\nprofile: fastest\n')
    os.utime(path, (1, 1))
    assert T.settings() == {'hand_line': 1.0, 'profile': T.SETTINGS['profile']}
    path.write_text('hand_line: [1\n')
    os.utime(path, (2, 2))
    assert T.settings() == T.SETTINGS


def test_shipped_planner_settings():
    import yaml
    path = T.default_planner_path()
    assert path and os.path.samefile(path, os.path.join(os.path.dirname(__file__), '..',
                                                        'config', 'planner.yaml'))
    with open(path) as f:
        cfg = yaml.safe_load(f)
    assert cfg['profile'] in T.PROFILES and 0.0 <= cfg['hand_line'] <= 1.0
    assert set(cfg) == set(T.SETTINGS)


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
