"""When Alfie doubts where he is, and what it takes to believe it again."""
import math
import threading
import time
from types import SimpleNamespace

import pytest

from alfie_nav import localizer as lo
from alfie_nav.guard_node import on_map, relative
from alfie_nav.localizer_node import Interrupted, Localizer


# --- carried or not ---------------------------------------------------------------------

def run(det, seconds, gyro, wheels=0.0, t=0.0, hz=50):
    said = []
    for _ in range(int(seconds * hz)):
        t += 1 / hz
        det.imu(t, gyro, 0.0, 0.0)
        det.wheels(t, wheels, 0.0, 0.0)
        got = det.update(t)
        if got:
            said.append(got)
    return t, said


def test_carried_then_set_down():
    det = lo.MovedDetector()
    t, said = run(det, 5, 0.007)
    assert said == []
    t, said = run(det, 4, 0.4, t=t)
    assert said == ['moved'] and det.moving
    t, said = run(det, 1.5, 0.007, t=t)          # held still for a moment: not down yet
    t, more = run(det, 1, 0.4, t=t)
    assert said + more == []
    t, said = run(det, 5, 0.007, t=t)
    assert said == ['settled'] and not det.moving


def test_his_own_arms_and_turns_are_not_being_carried():
    det = lo.MovedDetector()
    t, said = run(det, 10, 0.026)                # arms at work, the most ever recorded
    t, more = run(det, 4, 0.8, wheels=0.6, t=t)  # turning on the spot
    t, after = run(det, 4, 0.007, t=t)           # ... and stopping
    assert said + more + after == []


def test_a_dead_imu_or_no_wheels_says_nothing():
    det = lo.MovedDetector()
    _, said = run(det, 5, 0.0)
    assert said == []
    det = lo.MovedDetector()
    for k in range(200):
        det.imu(k / 50, 1.0, 0, 0)
        assert det.update(k / 50) is None


def test_the_correction_holds_while_he_turns_and_drives():
    odom, there = (2.0, -1.0, 0.7), (5.0, 3.0, -2.0)
    fix = lo.correction(there, odom)
    assert on_map(fix, odom) == pytest.approx(there)
    step = (0.5, 0.2, 1.0)
    assert on_map(fix, on_map(odom, step)) == pytest.approx(on_map(there, step))


def test_belief_needs_views_and_a_lead():
    assert not lo.believe({'lead': 0.9}, lo.MIN_VIEWS - 1, True)
    assert not lo.believe({'lead': 0.15}, 8, False) and lo.believe({'lead': 0.15}, 8, True)
    assert not lo.believe({'lead': 0.05}, 10, True) and not lo.believe(None, 10, True)


def test_the_put_is_accepted_only_within_what_counts_as_elsewhere():
    """Put somewhere, RTAB-Map must land nearer to it than where he was before,
    or the guard would call it done without telling RTAB-Map anything."""
    assert lo.PUT_OK_M < lo.SAME_M < lo.CONFIRM_M
    assert lo.PUT_OK_RAD < lo.SAME_RAD < lo.CONFIRM_RAD


# --- the procedure, against a pretend robot ------------------------------------------------

class FakeGuard:
    def __init__(self, robot):
        self.robot, self.puts, self.cancelled = robot, [], []

    def put_at(self, pose, m, rad):
        self.puts.append(pose)
        self.robot.map_pose = tuple(pose)
        self.robot.matched_after_put()

    def restoring(self):
        return False

    def _cancel_goals(self, why):
        self.cancelled.append(why)


class Pretend(Localizer):
    """The Localizer's procedure without ROS: he stands at ``true``, RTAB-Map
    has him at ``map_pose``, and alfie_room answers with an error of 0.4 m."""

    def __init__(self, true, map_pose, glance=True, lead=0.3, rtabmap=True):
        self.true, self.map_pose = true, map_pose
        self.glance_ok, self.lead, self.rtabmap = glance, lead, rtabmap
        self.odom_pose, self.head = (7.0, 7.0, 1.0), (0.0, 0.0)
        self.enabled, self.look_round, self.passes = True, True, 2
        self.state, self.why, self.proposal, self.said = 'starting', '', None, []
        self.groot = self.estop = False
        self.goals, self.matched, self.updates, self.rechecked = {}, 0.0, 0, 0.0
        self.detector = lo.MovedDetector()
        self._stop, self._wake, self._asked = threading.Event(), threading.Condition(), None
        self.guard, self.stops, self.views = FakeGuard(self), [], 0
        self.base, self.view, self.odom = 'base', 'view', 'odom'

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None,
                               error=lambda *a, **k: None)

    def _set(self, state, by=None, why=''):
        self.state, self.why = state, why
        self.said.append((state, by))

    def _pose(self, parent, child, stamp_ns=None):
        look = (0.0, 0.0, -self.head[0])
        return {('map', 'base'): self.map_pose, ('map', 'view'): on_map(self.map_pose, look),
                ('odom', 'base'): self.odom_pose,
                ('odom', 'view'): on_map(self.odom_pose, look)}[parent, child]

    def _room(self, path, body):
        if path == '/view':
            self.views += 1
            return {'view': self.views, 'stamp_ns': 1}
        fits = lo.same_place(on_map(self.true, (0, 0, -self.head[0])), body['pose']) \
            if path == '/check' else None
        if path == '/check':
            return {'agrees': fits and self.glance_ok, 'here': .8, 'similarity': .8,
                    'best': [0, 0, 0]}
        assert all(abs(v['from_base'][0]) < 1e-6 for v in body['views'])
        return {'pose': [self.true[0] + 0.4, self.true[1], self.true[2]], 'lead': self.lead}

    def _turn_head(self, yaw):
        self.head = (yaw, 0.0)
        self.stops.append(yaw)
        return True

    def _sleep(self, seconds):
        self.updates += 1
        if self._busy():
            raise Interrupted()

    def matched_after_put(self):
        if self.rtabmap:
            self.map_pose = self.true            # RTAB-Map takes it from there
            threading.Timer(0.02, lambda: setattr(self, 'matched', time.monotonic())).start()


HOME, KITCHEN = (0.3, 0.4, -0.1), (5.0, 6.0, 2.0)


def test_still_where_he_was_takes_one_look_and_moves_nothing():
    r = Pretend(HOME, HOME)
    r._find_out('nav started')
    assert r.state == 'ok' and r.said[-1] == ('ok', 'glance') and r.stops == []


def test_an_unsure_look_leads_to_a_look_round_not_to_a_new_pose():
    r = Pretend(HOME, HOME, glance=False)
    r._find_out('nav started')
    assert r.said[-1] == ('ok', 'look-around') and r.guard.puts == []
    assert len(r.stops) == lo.MIN_VIEWS          # sure enough to stop there


def test_carried_to_another_room_is_found_by_the_camera_and_settled_by_rtabmap():
    r = Pretend(KITCHEN, HOME)
    r._find_out('he was moved')
    time.sleep(0.05)
    assert r.guard.puts and math.hypot(r.guard.puts[0][0] - 5.4, r.guard.puts[0][1] - 6) < 1e-6
    if r.state != 'ok':                          # the fake's match came a moment late
        r._find_out('RTAB-Map matched a view')
    assert r.state == 'ok' and r.said[-1] == ('ok', 'rtabmap') and r.map_pose == KITCHEN


def test_without_rtabmap_agreeing_he_stays_lost():
    r = Pretend(KITCHEN, HOME, rtabmap=False)
    r._find_out('he was moved')
    assert r.state == 'lost' and "can't confirm" in r.why and r.why_not_go()
    assert r.proposal is not None                # a later match near it still can


def test_views_that_do_not_agree_change_nothing():
    r = Pretend(KITCHEN, HOME, lead=0.02)
    r._find_out('he was moved')
    assert r.state == 'lost' and r.guard.puts == []


def test_a_match_that_does_not_look_right_does_not_settle_it():
    r = Pretend(KITCHEN, HOME)
    r.state = 'lost'
    r._find_out('RTAB-Map matched a view')
    assert r.state == 'lost' and r.stops == []


def test_only_news_is_looked_into_while_lost():
    r = Pretend(KITCHEN, HOME)
    r.state = 'lost'
    near = SimpleNamespace(loop_closure_id=0, proximity_detection_id=5)
    r._on_info(near)
    assert r._asked is None                      # found near the pose he has: no news
    r._on_info(SimpleNamespace(loop_closure_id=9, proximity_detection_id=0))
    assert r._asked and r.rechecked
    r._asked = None
    r._on_info(SimpleNamespace(loop_closure_id=9, proximity_detection_id=0))
    assert r._asked is None                      # not once a second


def test_a_goal_takes_the_head_back():
    r = Pretend(KITCHEN, HOME)
    r._turn_head = lambda yaw: r._sleep(0) or True
    r.goals['navigate_to_pose'] = False
    original = r._room

    def room(path, body):
        if r.views > 2:
            r.goals['navigate_to_pose'] = True
        return original(path, body)
    r._room = room
    with pytest.raises(Interrupted):
        r._look_round()


def test_picked_up_on_a_goal_cancels_it():
    r = Pretend(HOME, HOME)
    r.goals['navigate_to_pose'] = True
    r.detector = SimpleNamespace(update=lambda t: 'moved', moving=True)
    r._check_moved()
    assert r.state == 'moved' and r.guard.cancelled == ['picked up']


def test_relative_of_a_head_turn_is_the_head_turn():
    a = relative((1, 2, 0.5), on_map((1, 2, 0.5), (0.0, 0.0, 1.0)))
    assert a == pytest.approx((0, 0, 1.0))
