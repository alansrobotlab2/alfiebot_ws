"""Unit tests for the room tools (faked room_node HTTP, faked Body) and for
Body.sweep_head (fake node, simulated head)."""
import math
import threading
import time

import pytest

from alfie_agent import head_motion as hm
from alfie_agent.tools import room


class FakeService:
    """Stands in for room_node's HTTP API."""

    def __init__(self, classify_seq=None):
        self.interim = None      # what an early-stop check sees (default: unsure)
        self.calls = []
        self.next_id = 0
        self.classify_seq = list(classify_seq or [])
        self.fail_capture_at = None

    def __call__(self, method, path, payload=None):
        self.calls.append((path, payload))
        if path == "/capture":
            self.next_id += 1
            if self.next_id == self.fail_capture_at:
                return None, {"error": "embedding failed: boom"}
            return {"capture": self.next_id}, None
        if path == "/classify":
            if payload.get("interim"):
                return (self.interim or dict(UNSURE, views=len(payload["captures"]))), None
            return self.classify_seq.pop(0), None
        if path == "/teach":
            n = len(payload.get("captures") or [0])
            return {"taught": payload["name"], "views_added": n, "exemplars": n,
                    "replaced": bool(payload.get("replace")),
                    "known_rooms": [payload["name"]]}, None
        if path == "/forget":
            ok = payload["name"] == "garage"
            return {"forgotten": "garage" if ok else None,
                    "known_rooms": ["kitchen"]}, None
        if path == "/rooms":
            return {"rooms": {"kitchen": 9, "den": 18}}, None
        raise AssertionError(path)

    def paths(self):
        return [p for p, _ in self.calls]


class FakeBody:
    def __init__(self, error=None, stop_after=None):
        self.error, self.stop_after, self.yaws = error, stop_after, []

    def sweep_head(self, yaws, at_stop):
        if self.error:
            return {"error": self.error}
        for i, y in enumerate(yaws):
            if self.stop_after is not None and i == self.stop_after:
                return {"ok": False, "stops": i, "of": len(yaws), "unsettled": 0,
                        "error": "the sweep was stopped"}
            self.yaws.append(y)
            got = at_stop(y)
            if got is False:
                return {"ok": False, "stops": i, "of": len(yaws), "unsettled": 0,
                        "error": "the sweep was cut short"}
            if got == "done":
                return {"ok": True, "stops": i + 1, "of": len(yaws), "unsettled": 0}
        return {"ok": True, "stops": len(yaws), "of": len(yaws), "unsettled": 0}


UNSURE = {"room": None, "unknown": True, "best_guess": "kitchen", "score": 0.4,
          "known_rooms": ["den", "kitchen"], "views": 1}
SURE = {"room": "kitchen", "unknown": False, "score": 0.8, "runner_up": "den",
        "runner_up_score": 0.5, "known_rooms": ["den", "kitchen"], "views": 9}


@pytest.fixture
def svc(monkeypatch):
    s = FakeService()
    monkeypatch.setattr(room, "_request", s)
    yield s
    room.configure(None)


N_STOPS = len(hm.room_sweep_yaws())


def test_sweep_order_is_0_to_minus_180_then_0_to_180():
    deg = [round(math.degrees(y)) for y in hm.room_sweep_yaws()]
    assert deg == [0, -45, -90, -135, -180, 45, 90, 135, 180]


def test_learn_room_sweeps_and_teaches_every_view(svc):
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("learn_room", {"name": " Kitchen "})
    assert len(body.yaws) == N_STOPS
    teach = svc.calls[-1]
    assert teach[0] == "/teach" and teach[1]["captures"] == list(range(1, N_STOPS + 1))
    assert teach[1]["name"] == "Kitchen" and teach[1]["replace"] is False
    assert res["views_added"] == N_STOPS and "note" not in res
    assert res["say"] == "I've learned the Kitchen."


def test_learn_room_without_head_learns_one_view_and_says_so(svc):
    room.configure("http://x", body=FakeBody(error="can't move my head: a task is running"))
    res = room.call_tool("learn_room", {"name": "den", "replace": True})
    assert svc.paths() == ["/teach"]
    assert svc.calls[0][1] == {"name": "den", "fresh": True, "replace": True}
    assert "only learned the view in front of me" in res["note"]


def test_learn_room_stopped_before_any_view_learns_nothing(svc):
    room.configure("http://x", body=FakeBody(stop_after=0))
    res = room.call_tool("learn_room", {"name": "den"})
    assert "nothing was learned" in res["error"] and "/teach" not in svc.paths()


def test_learn_room_stopped_midway_keeps_what_it_saw(svc):
    room.configure("http://x", body=FakeBody(stop_after=3))
    res = room.call_tool("learn_room", {"name": "den"})
    assert svc.calls[-1][1]["captures"] == [1, 2, 3]
    assert "3 of 9" in res["note"]


def test_learn_room_capture_failure_stops_the_sweep(svc):
    svc.fail_capture_at = 4
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("learn_room", {"name": "den"})
    assert len(body.yaws) == 4
    assert svc.calls[-1][1]["captures"] == [1, 2, 3]
    assert "boom" in res["note"]


def test_identify_confident_glance_does_not_move(svc):
    svc.classify_seq = [dict(SURE, views=1)]
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("identify_room", {})
    assert res["room"] == "kitchen" and res["looked_around"] is False
    assert body.yaws == []


def test_identify_uses_the_room_drawn_on_the_map(svc):
    body = FakeBody()
    body.room_here = lambda: "kitchen"
    room.configure("http://x", body=body)
    res = room.call_tool("identify_room", {})
    assert res["say"] == "We're in the kitchen." and svc.calls == [] and body.yaws == []
    body.room_here = lambda: None            # not sure where he is: look
    svc.classify_seq = [dict(SURE, views=1)]
    assert room.call_tool("identify_room", {})["room"] and svc.calls


def test_identify_unsure_glance_looks_around(svc):
    svc.classify_seq = [UNSURE, SURE]
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("identify_room", {})
    assert len(body.yaws) == N_STOPS
    assert svc.calls[-1] == ("/classify", {"captures": list(range(1, N_STOPS + 1))})
    assert res["room"] == "kitchen" and res["looked_around"] is True
    assert res["say"] == "We're in the kitchen."
    # The interim checks are flagged so the node neither logs nor publishes them.
    interim = [p for path, p in svc.calls if path == "/classify" and p.get("interim")]
    assert len(interim) == N_STOPS - room.EARLY_MIN_VIEWS + 1


def test_identify_sweep_stops_once_the_views_agree(svc):
    svc.classify_seq = [UNSURE, SURE]
    svc.interim = dict(SURE, views=3)
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("identify_room", {})
    assert len(body.yaws) == room.EARLY_MIN_VIEWS
    assert svc.calls[-1] == ("/classify", {"captures": [1, 2, 3]})
    assert res["room"] == "kitchen" and "note" not in res


def test_identify_sweep_needs_a_clear_lead_to_stop_early(svc):
    svc.classify_seq = [UNSURE, SURE]
    svc.interim = dict(SURE, score=0.70, runner_up_score=0.65)   # lead 0.05
    body = FakeBody()
    room.configure("http://x", body=body)
    room.call_tool("identify_room", {})
    assert len(body.yaws) == N_STOPS


def test_identify_with_nothing_learned_does_not_move(svc):
    svc.classify_seq = [dict(UNSURE, known_rooms=[], best_guess=None)]
    body = FakeBody()
    room.configure("http://x", body=body)
    res = room.call_tool("identify_room", {})
    assert res["room"] is None and "haven't learned any" in res["say"]
    assert body.yaws == []


def test_identify_look_around_skips_the_glance(svc):
    svc.classify_seq = [SURE]
    room.configure("http://x", body=FakeBody())
    room.call_tool("identify_room", {"look_around": True})
    assert svc.paths()[0] == "/capture"


def test_identify_head_busy_answers_from_the_glance(svc):
    svc.classify_seq = [UNSURE]
    room.configure("http://x", body=FakeBody(error="can't move my head: e-stop"))
    res = room.call_tool("identify_room", {})
    assert res["room"] is None and res["say"] == "I don't recognize this room."
    assert "e-stop" in res["note"]


def test_forget_and_list(svc):
    room.configure("http://x")
    assert room.call_tool("forget_room", {"name": "garage"})["forgotten"] == "garage"
    assert "don't know a room" in room.call_tool("forget_room", {"name": "attic"})["error"]
    assert room.call_tool("list_rooms", {})["rooms"] == [
        {"name": "den", "views": 18}, {"name": "kitchen", "views": 9}]


def test_room_tools_that_move_or_destroy_are_guarded():
    from alfie_agent import tools
    assert {"learn_room", "identify_room", "forget_room"} <= tools.MOTION_TOOLS
    assert "list_rooms" not in tools.MOTION_TOOLS


# --- Body.sweep_head -------------------------------------------------------------

class FakeNode:
    def __init__(self):
        self.subs = {}

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_publisher(self, typ, topic, qos):
        pub = type("P", (), {})()
        pub.publish = lambda m: None
        return pub

    def create_timer(self, period, cb):
        pass

    def get_logger(self):
        import logging
        return logging.getLogger("fake")


def _sim_body(follow=True):
    """A Body whose head state follows the active plan's target (a servo that
    gets there at once), fed from a background thread."""
    from alfie_msgs.msg import HeadState
    from alfie_agent.body import Body
    node = FakeNode()
    b = Body(node, announce=lambda t: None, estopped=lambda: False)
    stop = threading.Event()

    def feed():
        while not stop.is_set():
            with b._lock:
                plan = b._plan
            m = HeadState()
            if plan is not None and follow:
                m.servos[0].current_location = plan[1][0][1]
                m.servos[1].current_location = plan[1][0][2]
            node.subs["low/headstate"](m)
            time.sleep(0.005)
    threading.Thread(target=feed, daemon=True).start()
    time.sleep(0.02)
    return b, stop


def test_body_sweep_visits_every_stop_then_centres():
    b, stop = _sim_body()
    seen = []
    try:
        res = b.sweep_head(hm.room_sweep_yaws(), seen.append, settle_s=0.0)
    finally:
        stop.set()
    assert res == {"ok": True, "stops": N_STOPS, "of": N_STOPS, "unsettled": 0}
    assert seen == pytest.approx(hm.room_sweep_yaws())
    assert b._plan[3] == "room sweep: centre" and b._plan[1][0][1] == 0.0


def test_body_sweep_stop_word_cancels_and_leaves_head_be():
    b, stop = _sim_body()
    seen = []

    def at_stop(yaw):
        seen.append(yaw)
        if len(seen) == 3:
            b.stop_head()      # what the motion-stop path does
    try:
        res = b.sweep_head(hm.room_sweep_yaws(), at_stop, settle_s=0.0)
    finally:
        stop.set()
    assert res["error"] == "the sweep was stopped" and res["stops"] == 3
    assert b._plan is None


def test_body_sweep_done_ends_early_and_centres():
    b, stop = _sim_body()
    seen = []

    def at_stop(yaw):
        seen.append(yaw)
        return "done" if len(seen) == 3 else True
    try:
        res = b.sweep_head(hm.room_sweep_yaws(), at_stop, settle_s=0.0)
    finally:
        stop.set()
    assert res["ok"] and res["stops"] == 3 and "error" not in res
    assert b._plan[3] == "room sweep: centre"


def test_body_sweep_counts_a_stop_the_head_never_reaches():
    b, stop = _sim_body(follow=False)   # head stuck at 0
    seen = []
    try:
        res = b.sweep_head([0.0, -0.8], seen.append, settle_s=0.0, stop_timeout_s=0.5)
    finally:
        stop.set()
    assert res["ok"] and res["unsettled"] == 1 and len(seen) == 2


def test_body_sweep_refuses_without_head_state():
    from alfie_agent.body import Body
    b = Body(FakeNode(), announce=lambda t: None, estopped=lambda: False)
    assert "isn't reporting" in b.sweep_head([0.0], lambda y: None)["error"]
