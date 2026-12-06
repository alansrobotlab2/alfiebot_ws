"""errand.py against a fake robot: a map with places, people and dogs standing
at map positions, a head that turns instantly, Nav2 that always arrives."""
import math
import threading

import pytest

from alfie_agent import errand
from alfie_agent import head_motion as hm
from alfie_agent.skills import SkillRegistry
from alfie_nav.places import PlaceStore

errand.DWELL_S = {k: 0.05 for k in errand.DWELL_S}
errand.RECOGNIZE_S = {k: 0.05 for k in errand.RECOGNIZE_S}
errand.LOCALIZE_DWELL_S = 0.02


class FakeWorld:
    """Robot pose, head yaw and who stands where. A person is recognized only
    within ``recognize_m`` (faces are small far off); further away they show up
    unnamed."""

    def __init__(self, places, beings=(), recognize_m=1.5, localized=True):
        self.places = places
        self.robot = (0.0, 0.0, 0.0)
        self.head_yaw = 0.0
        self.beings = list(beings)        # (name, kind, x, y)
        self.recognize_m = recognize_m
        self._localized = localized
        self.goals, self.said, self.looks = [], [], []
        self.cancel = threading.Event()
        self.blocked = set()              # goal xy (rounded) that fail
        self.localize_after_looks = None
        self.started = False

    # nav
    def ready(self):
        return None

    def localized(self):
        if not self._localized and self.localize_after_looks is not None \
                and len(self.looks) >= self.localize_after_looks:
            self._localized = True
        return self._localized

    def pose(self):
        return self.robot

    def go(self, x, y, yaw, cancelled, timeout_s):
        self.goals.append((round(x, 2), round(y, 2)))
        if cancelled():
            return 'cancelled'
        if (round(x, 1), round(y, 1)) in self.blocked:
            return 'the way was blocked'
        self.robot = (x, y, yaw)
        return 'arrived'

    # eyes
    def known(self, name):
        enrolled = {'Danny': ('Danny', 'person'), 'Gracie': ('Gracie', 'pet')}
        enrolled.update({n: (n, kind) for n, kind, _, _ in self.beings})
        return errand.match_name(name, enrolled)

    def start(self):
        self.started = True

    def stop(self):
        self.started = False

    def now(self):
        return 0.0

    def _visible(self):
        x, y, yaw = self.robot
        heading = yaw + hm.YAW_SIGN * self.head_yaw
        out = []
        for i, (name, kind, bx, by) in enumerate(self.beings):
            d = math.hypot(bx - x, by - y)
            off = math.remainder(math.atan2(by - y, bx - x) - heading, 2 * math.pi)
            if abs(off) > math.radians(40):
                continue
            cx = 0.5 - math.tan(off) / (2 * math.tan(math.radians(52)))
            out.append(errand.Sighting(
                name=name if d <= self.recognize_m else '', kind=kind,
                box=(cx - 0.02, 0.4, cx + 0.02, 0.45), stamp=1.0,
                head_yaw=self.head_yaw, extra={'track': i, 'xy': (bx, by)}))
        return out

    def detections(self, since):
        return self._visible()

    def locate(self, s):
        return s.extra['xy']

    # act
    def cancelled(self):
        return self.cancel.is_set()

    def stage(self, text):
        pass

    def log(self, text):
        pass

    def head(self):
        return [self.head_yaw, 0.0, 0.0]

    def look(self, yaw, pitch, timeout_s):
        if self.cancel.is_set():
            return None
        self.head_yaw = yaw
        self.looks.append(yaw)
        return True

    def say(self, text):
        self.said.append(text)
        return True


@pytest.fixture
def store(tmp_path):
    s = PlaceStore(tmp_path / 'home.places.json')
    s.add('family room', 6.0, 0.0, 0.0)
    s.add('kitchen', 0.0, 6.0, 0.0)
    return s


@pytest.fixture
def skills():
    return SkillRegistry()


def plan_for(skills, name, **args):
    res = skills.resolve(name, args)
    assert 'plan' in res, res
    return res['plan']


def run(world, plan):
    ctx = errand.prepare(plan, world, world)
    return errand.ErrandRunner(world, world, world).run(plan, ctx)


def test_skill_files_load(skills):
    for name in ('deliver_message', 'look_for', 'go_to_place', 'go_back', 'remember_place'):
        s = skills.get(name)
        assert s is not None and s['kind'] == 'errand', name
    hits = [s['name'] for s in skills.search({'tell', 'danni', 'dinner', 'readi'})]
    assert hits[0] == 'deliver_message'


def test_deliver_message_walks_up_and_tells_danny(store, skills):
    world = FakeWorld(store, [('Danny', 'person', 8.5, 1.0)])
    plan = plan_for(skills, 'deliver_message', who='Dani', message='dinner is ready',
                    place='the family room')
    msg = run(world, plan)
    assert world.goals[0] == (6.0, 0.0)                 # the family room
    assert world.said == ['Danny, dinner is ready']
    assert world.goals[-1] == (0.0, 0.0)                # came back
    assert msg == 'I told Danny.'
    assert not world.started                            # depth released


def test_deliver_message_far_unrecognized_candidate(store, skills):
    """Danny is 3.5 m away: unnamed from the spot, recognized after walking up."""
    world = FakeWorld(store, [('Danny', 'person', 9.5, 0.0)], recognize_m=1.5)
    plan = plan_for(skills, 'deliver_message', who='Danny', message='dinner is ready',
                    place='family room')
    assert run(world, plan) == 'I told Danny.'
    approach = world.goals[1]
    assert math.hypot(approach[0] - 9.5, approach[1]) == pytest.approx(errand.STANDOFF_M, abs=0.05)


def test_look_for_missing_reports_and_returns(store, skills):
    world = FakeWorld(store, [('Alan', 'person', 6.5, 0.2)])
    plan = plan_for(skills, 'look_for', who='Gracie', place='kitchen')
    msg = run(world, plan)
    assert msg == "I looked all around the kitchen and didn't see Gracie."
    assert world.goals[0] == (0.0, 6.0) and world.goals[-1] == (0.0, 0.0)
    assert world.said == []


def test_look_for_dog_ignores_people(store, skills):
    world = FakeWorld(store, [('Alan', 'person', 0.5, 7.0), ('Gracie', 'pet', -0.8, 6.3)])
    plan = plan_for(skills, 'look_for', who='gracie', place='kitchen')
    assert run(world, plan) == 'Gracie is in the kitchen.'


def test_last_seen_place_when_no_place_given(store, skills):
    store.saw('Danny', 6.2, 0.3, force=True)
    world = FakeWorld(store, [('Danny', 'person', 6.5, 1.0)])
    plan = plan_for(skills, 'deliver_message', who='danny', message='dinner is ready')
    assert run(world, plan) == 'I told Danny.'
    assert world.goals[0] == (6.0, 0.0)


def test_prepare_errors_say_what_is_missing(store, skills):
    world = FakeWorld(store)
    with pytest.raises(errand.ErrandError, match="don't know where the garage is.*kitchen"):
        errand.prepare(plan_for(skills, 'go_to_place', place='garage'), world, world)
    with pytest.raises(errand.ErrandError, match="what Bob looks like"):
        errand.prepare(plan_for(skills, 'look_for', who='Bob', place='kitchen'), world, world)
    with pytest.raises(errand.ErrandError, match="don't know where Danny is"):
        errand.prepare(plan_for(skills, 'look_for', who='Danny'), world, world)


def test_blocked_central_spot_tries_another(store, skills):
    store.add('family room', 8.0, 2.0, 0.0)
    world = FakeWorld(store)
    world.blocked = {(store.poses('family room')[0][0], store.poses('family room')[0][1])}
    msg = run(world, plan_for(skills, 'go_to_place', place='family room'))
    assert msg == "I'm in the family room."
    assert len(world.goals) == 2


def test_cancel_stops_without_report(store, skills):
    world = FakeWorld(store, [('Danny', 'person', 20.0, 20.0)])
    plan = plan_for(skills, 'look_for', who='Danny', place='family room')
    ctx = errand.prepare(plan, world, world)
    world.cancel.set()
    assert errand.ErrandRunner(world, world, world).run(plan, ctx) is None


def test_relocalizes_by_looking_around(store, skills):
    world = FakeWorld(store, localized=False)
    world.localize_after_looks = 3
    assert run(world, plan_for(skills, 'go_to_place', place='kitchen')) == "I'm in the kitchen."
    never = FakeWorld(store, localized=False)
    msg = run(never, plan_for(skills, 'go_to_place', place='kitchen'))
    assert "where I am on my map" in msg and never.goals == []


def test_remember_place_and_go_back(store, skills):
    world = FakeWorld(store)
    world.robot = (2.0, 3.0, 1.0)
    assert run(world, plan_for(skills, 'remember_place', place='the couch')) == \
        "I'll remember this spot as the couch."
    assert store.poses('couch')[0][:2] == (2.0, 3.0)
    plan = plan_for(skills, 'go_back')
    ctx = errand.prepare(plan, world, world)
    ctx['previous_origin'] = (0.5, 0.5, 0.0)
    assert errand.ErrandRunner(world, world, world).run(plan, ctx) == "I'm back."
    assert world.goals[-1] == (0.5, 0.5)
    ctx['previous_origin'] = None
    assert "don't remember where I came from" in \
        errand.ErrandRunner(world, world, world).run(plan, ctx)
