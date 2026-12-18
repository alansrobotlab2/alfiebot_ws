"""Unit tests for the robot tools (fake Body) and Body itself (fake node)."""
import json
import threading
import time
from types import SimpleNamespace

import pytest
from std_msgs.msg import String

from alfie_agent.tools import robot


class FakeBody:
    def __init__(self):
        self.calls = []

    def look(self, bearing, elev, relative=True, hold_s=None):
        self.calls.append(("look", bearing, elev, relative, hold_s))
        return {"ok": True}

    def knows_person(self, name):
        return {"alan": "Alan"}.get(name)

    def look_at_person(self, name="", hold_s=None):
        self.calls.append(("look_at_person", name, hold_s))
        return {"ok": True}

    def gesture(self, name):
        self.calls.append(("gesture", name))
        return {"ok": True}

    def status(self):
        return {"estop": "clear"}

    def timer_set(self, secs, label, **kw):
        self.calls.append(("timer", secs, label))
        if kw.get("skill"):
            self.calls.append(("timer_job", kw["skill"], kw.get("args"), kw.get("every_s")))
        return {"ok": True}

    def run_skill(self, plan, origin=None):
        self.calls.append(("skill", plan["name"], plan["rounds"],
                           [s["id"] for s in plan["steps"]]))
        if origin:
            self.calls.append(("origin", origin))
        return {"ok": True}

    def task_status(self):
        return {"state": "idle"}

    def stop_all(self, why="stopped by voice"):
        self.calls.append(("stop", why))
        return ["task"]

    def stop_watching(self, who=None):
        self.calls.append(("stop_watching", who))
        return {"ok": True}


@pytest.fixture
def body():
    b = FakeBody()
    robot.configure(body=b, detect=None)
    yield b
    robot.configure()


def test_no_body_is_a_clean_error():
    robot.configure()
    assert "isn't connected" in robot.call_tool("robot_status", {})["error"]


def test_turn_head_direction(body):
    robot.call_tool("turn_head", {"target": "Left"})
    assert body.calls[-1][:4] == ("look", 60.0, None, True)
    robot.call_tool("turn_head", {"target": "forward", "seconds": 99})
    assert body.calls[-1] == ("look", 0.0, 0.0, False, 30.0)


def test_turn_head_object_uses_detection_geometry(body):
    robot.configure(body=body, detect=lambda p: {
        "source_topic": "stereo_camera/left_center/image_raw/compressed",
        "detections": [{"label": "can", "score": 0.4, "x0": 0.0, "x1": 0.2,
                        "y0": 0.4, "y1": 0.6}]})
    r = robot.call_tool("turn_head", {"target": "the soda can"})
    _, bearing, elev, rel, _ = body.calls[-1]
    assert rel and bearing > 15 and abs(elev) < 1
    assert r["found"] and "left" in r["bearing"]
    robot.configure(body=body, detect=lambda p: {"detections": []})
    assert robot.call_tool("turn_head", {"target": "a cat"})["found"] is False


def test_gesture_validation(body):
    assert "gestures are" in robot.call_tool("gesture", {"name": "backflip"})["error"]
    robot.call_tool("gesture", {"name": "Look Around"})
    assert body.calls[-1] == ("gesture", "look_around")


def test_timer_minutes_and_seconds(body):
    robot.call_tool("timer", {"action": "set", "minutes": 2, "seconds": 5,
                              "label": "tea"})
    assert body.calls[-1] == ("timer", 125.0, "tea")
    assert "bad arguments" in robot.call_tool(
        "timer", {"action": "set", "minutes": "soon"})["error"]


def test_task_actions(body):
    assert "action must be" in robot.call_tool(
        "task", {"action": "start", "description": "pick up the can"})["error"]
    assert body.calls == []
    assert "action must be" in robot.call_tool("task", {"action": "dance"})["error"]


# --- Body with a fake node --------------------------------------------------------

alfie_msgs = pytest.importorskip("alfie_msgs.msg")


class FakeNode:
    def __init__(self):
        self.pubs, self.subs, self.timers = {}, {}, []

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_publisher(self, typ, topic, qos):
        pub = type("P", (), {"msgs": []})()
        pub.publish = pub.msgs.append
        self.pubs[topic] = pub
        return pub

    def create_timer(self, period, cb):
        self.timers.append(cb)

    def count_subscribers(self, topic):
        return 0                      # (no gesture player)

    def get_logger(self):
        import logging
        return logging.getLogger("fake")


def _head_state(yaw=0.0):
    from alfie_msgs.msg import HeadState
    m = HeadState()
    m.servos[0].current_location = yaw
    return m


def _make(estop=False, **kw):
    from alfie_agent.body import Body
    said = []
    node = FakeNode()
    b = Body(node, announce=said.append, estopped=lambda: estop, **kw)
    return b, node, said


def test_body_head_refuses_without_state_or_with_estop():
    b, node, _ = _make()
    assert "isn't reporting" in b.look(30, None)["error"]
    b, node, _ = _make(estop=True)
    node.subs["low/headstate"](_head_state())
    assert "e-stop" in b.gesture("nod")["error"]


def test_body_plays_plan_then_goes_quiet():
    b, node, _ = _make()
    node.subs["low/headstate"](_head_state(0.1))
    assert b.look(30, None, hold_s=0.0)["ok"]
    head_tick = node.timers[0]
    head_tick()
    msgs = node.pubs["cmd/head/agent"].msgs
    assert len(msgs) == 1 and msgs[0].servos[0].target_location < 0.1
    b._plan = (time.monotonic() - 100, b._plan[1], b._plan[2], "look")
    head_tick()
    assert len(msgs) == 1 and not b.head_moving()


def _plan(name="clean_room", **args):
    from alfie_agent.skills import SkillRegistry
    return SkillRegistry().resolve(name, args)["plan"]


def _robot(b, node, off=None):
    """Servos and a back that go where the start pose (cmd/*/groot) tells them,
    less ``off`` ({servo index 0..14 or "back": how far short}). Returns the
    RobotLowState they report and ``off``, both live."""
    from alfie_msgs.msg import RobotLowState
    low, off = RobotLowState(), dict(off or {})

    def wire(topic, first, field):
        pub = node.pubs[topic]

        def publish(msg):
            pub.msgs.append(msg)
            for i, servo in enumerate(getattr(msg, field)):
                low.servo_state[first + i].current_location = \
                    servo.target_location + off.get(first + i, 0.0)
            b._low_state = (time.monotonic(), low)       # (Body holds its lock here)
        pub.publish = publish
    wire("cmd/left_arm/groot", 0, "joint_cmd")
    wire("cmd/right_arm/groot", 6, "joint_cmd")
    wire("cmd/head/groot", 12, "servos")
    back = node.pubs["cmd/back/groot"]

    def publish(msg):
        back.msgs.append(msg)
        low.back_state.current_position = msg.position + off.get("back", 0.0)
        b._low_state = (time.monotonic(), low)
    back.publish = publish
    return low, off


def test_body_task_lifecycle_and_stop_all():
    b, node, said = _make(pose_timeout_s=0.1)
    assert "isn't running" in b.run_skill(_plan("pick_up_soda_can"))["error"]
    _idle(node)
    started = b.run_skill(_plan("pick_up_soda_can"))
    assert started["ok"] and started["started"] == "pick up soda can"
    assert "already doing" in b.run_skill(_plan("pick_up_soda_can"))["error"]
    assert b.task_status()["task"] == "pick up soda can"
    assert b.stop_all() == ["task"]
    assert node.pubs["groot_client/activate"].msgs[-1].data is False
    assert b.task_status()["last"]["result"] == "stopped by voice"
    # The run cap stops it and announces why.
    b.run_skill(_plan("pick_up_soda_can"))
    b._task["limit_s"] = 0.0
    time.sleep(0.01)
    node.timers[1]()
    assert not b.task_running() and "stopped" in said[-1]


def test_body_timers_fire_and_cancel():
    b, node, said = _make()
    assert b.timer_set(0.01, "tea timer")["ok"]
    b.timer_set(100, "pasta")
    assert [t["label"] for t in b.timer_list()["timers"]] == ["tea timer", "pasta"]
    time.sleep(0.02)
    node.timers[2]()
    assert said == ["Your tea timer is done."]
    assert b.timer_cancel()["cancelled"] == "pasta"
    assert "no timers" in b.timer_cancel()["error"]


def _people(**over):
    from alfie_agent.tools import people
    calls = []

    def rec(key, reply):
        return lambda *a: calls.append((key,) + a) or reply

    backend = {
        "enroll_voice": rec("enroll_voice", {"ok": True, "result": "voice ok"}),
        "enroll_face": rec("enroll_face", {"ok": True, "result": "face ok"}),
        "rename_voice": rec("rename_voice", {"ok": True, "result": "renamed"}),
        "rename_face": rec("rename_face", {"ok": False, "result": "no face"}),
        "list_voices": rec("list_voices", {"Alan": 7, "Sam": 3}),
        "list_faces": rec("list_faces", {"alan": 24, "Lena": 12}),
    }
    backend.update(over)
    people.configure(backend)
    return people, calls


def test_learn_person_tool():
    from alfie_agent.tools import people
    people.configure({})
    res = people.call_tool("learn_person", {"name": "Alan"})
    assert "error" in res["voice"] and "error" in res["face"]
    people, calls = _people()
    res = people.call_tool("learn_person", {"name": " Sam  Lee "})
    assert res == {"voice": {"ok": True, "result": "voice ok"},
                   "face": {"ok": True, "result": "face ok"}}
    assert calls == [("enroll_voice", "Sam Lee", False), ("enroll_face", "Sam Lee", False)]
    calls.clear()
    res = people.call_tool("learn_person", {"name": "Sam", "what": "face", "forget": True})
    assert list(res) == ["face"] and calls == [("enroll_face", "Sam", True)]
    assert "name" in people.call_tool("learn_person", {})["error"]


def test_who_do_you_know_merges_voice_and_face():
    people, _ = _people()
    res = people.call_tool("who_do_you_know", {})
    assert res["people"] == [
        {"name": "Alan", "voice": True, "face": True},
        {"name": "Lena", "voice": False, "face": True},
        {"name": "Sam", "voice": True, "face": False},
    ]
    people, _ = _people(list_faces=lambda: {"error": "face recognition isn't running."})
    res = people.call_tool("who_do_you_know", {})
    assert "face" in res["note"] and len(res["people"]) == 2


def test_rename_person_renames_both():
    people, calls = _people()
    res = people.call_tool("rename_person", {"old_name": "new voice", "new_name": "Alan"})
    assert res["voice"]["ok"] and "error" not in res
    assert calls == [("rename_voice", "new voice", "Alan"), ("rename_face", "new voice", "Alan")]
    people, _ = _people(rename_voice=lambda o, n: {"ok": False, "result": "unknown"})
    assert "error" in people.call_tool("rename_person", {"old_name": "x", "new_name": "y"})
    assert "error" in people.call_tool("rename_person", {"old_name": "x"})


# --- clean the room ----------------------------------------------------------------

class FakeClient:
    """Plays groot_client: ACTIVE once activated, task_done ``done_after`` s
    after each task text, status at 5 Hz."""

    def __init__(self, node, body, done_after=2.6):
        import threading
        self.node, self.body, self.done_after = node, body, done_after
        self.texts = []
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def _run(self):
        from std_msgs.msg import String
        seen, since = 0, time.monotonic()
        while not self.stop.wait(0.2):
            tasks = self.node.pubs["groot_client/task_description"].msgs
            acts = self.node.pubs["groot_client/activate"].msgs
            if len(tasks) != seen:
                seen, since = len(tasks), time.monotonic()
                self.texts.append(tasks[-1].data)
            active = bool(acts) and acts[-1].data
            done = active and time.monotonic() - since > self.done_after
            self.node.subs["groot_client/status"](String(data=str({
                "state": "ACTIVE" if active else "IDLE", "active": active,
                "task": tasks[-1].data if tasks else "", "task_done": done})))


def _idle(node):
    from std_msgs.msg import String
    node.subs["groot_client/status"](String(data=str({"state": "IDLE", "active": False})))


def _wait(pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.05)
    return False


PICK_TASK, TRASH_TASK = "find the can and pick it up", "put the can in the trash can"


def test_clean_room_runs_pick_then_trash_without_deactivating():
    b, node, said = _make(pose_timeout_s=1.0)
    _idle(node)
    _robot(b, node)
    assert b.run_skill(_plan(rounds=1))["ok"]
    assert "already doing" in b.run_skill(_plan(rounds=1))["error"]
    client = FakeClient(node, b)
    try:
        assert _wait(lambda: not b.task_running(), 15.0)
    finally:
        client.stop.set()
    assert client.texts == [PICK_TASK, TRASH_TASK]
    acts = [m.data for m in node.pubs["groot_client/activate"].msgs]
    # pose reset deactivates, one activation for the whole chain, off at the end
    assert acts == [False, True, False]
    assert node.pubs["cmd/head/groot"].msgs, "start pose was not held"
    assert node.pubs["cmd/back/groot"].msgs[-1].position == pytest.approx(0.34)
    assert "1 cans in the trash" in said[-1]
    assert "1 cans in the trash" in b.task_status()["last"]["result"]


def test_stop_cancels_clean_room_at_once():
    b, node, said = _make(pose_timeout_s=1.0)
    _idle(node)
    _robot(b, node)
    assert b.run_skill(_plan(rounds=3))["ok"]
    client = FakeClient(node, b, done_after=100)
    try:
        assert _wait(lambda: node.pubs["groot_client/task_description"].msgs, 3.0)
        assert b.stop_all() == ["task"]
        assert not b.task_running()
        n_task = len(node.pubs["groot_client/task_description"].msgs)
        n_act = len(node.pubs["groot_client/activate"].msgs)
        n_pose = len(node.pubs["cmd/head/groot"].msgs)
        time.sleep(0.5)
        # nothing published after the stop but its own deactivate
        assert node.pubs["groot_client/activate"].msgs[n_act - 1].data is False
        assert len(node.pubs["groot_client/activate"].msgs) == n_act
        assert len(node.pubs["groot_client/task_description"].msgs) == n_task
        assert len(node.pubs["cmd/head/groot"].msgs) == n_pose
        assert said == []
    finally:
        client.stop.set()


def test_stop_deactivates_a_run_the_agent_did_not_start():
    from std_msgs.msg import String
    b, node, _ = _make()
    node.subs["groot_client/status"](String(data=str({"state": "ACTIVE", "active": True})))
    assert b.stop_all() == ["policy"]
    assert node.pubs["groot_client/activate"].msgs[-1].data is False


def _short(plan, max_s=0.5):
    for step in plan["steps"]:
        step["max_s"] = max_s
    return plan


def test_clean_room_gives_up_after_pick_timeouts():
    b, node, said = _make(pose_timeout_s=1.0)
    _idle(node)
    _robot(b, node)
    assert b.run_skill(_short(_plan(rounds=2)))["ok"]
    client = FakeClient(node, b, done_after=100)
    try:
        assert _wait(lambda: not b.task_running(), 10.0)
    finally:
        client.stop.set()
    assert client.texts == [PICK_TASK, PICK_TASK]      # two attempts, then gave up
    assert said[-1] == ("I couldn't find and pick up can 1, so I stopped. "
                        "I put 0 in the trash.")
    assert node.pubs["groot_client/activate"].msgs[-1].data is False


def _low_state(right_gripper):
    from alfie_msgs.msg import RobotLowState
    m = RobotLowState()
    m.servo_state[11].current_location = right_gripper
    return m


def test_timeout_counts_when_the_gripper_already_holds_the_can():
    b, node, said = _make(pose_timeout_s=1.0)
    _idle(node)
    node.subs["robotlowstate"](_low_state(0.40))
    assert b._accepts_timeout(_plan()["steps"][0])       # pick: holding
    assert not b._accepts_timeout(_plan()["steps"][1])   # trash: not released
    # The start pose opens the hand; the policy then closes it on the can.
    low, off = _robot(b, node)
    activate = node.pubs["groot_client/activate"]

    def policy(msg):
        activate.msgs.append(msg)
        if msg.data:
            off[11] = 0.40
            low.servo_state[11].current_location = 0.40
    activate.publish = policy
    assert b.run_skill(_short(_plan(rounds=1)))["ok"]
    client = FakeClient(node, b, done_after=100)
    try:
        assert _wait(lambda: not b.task_running(), 10.0)
    finally:
        client.stop.set()
    # The pick timeout was accepted (one attempt, client left active), then
    # the trash step timed out with the can still in the gripper.
    assert client.texts == [PICK_TASK, TRASH_TASK]
    assert [m.data for m in node.pubs["groot_client/activate"].msgs] == [False, True, False]
    assert "couldn't get can 1 into the trash" in said[-1]


@pytest.fixture
def skill_tools(body):
    from alfie_agent.skills import SkillRegistry
    robot.configure(body=body, detect=None, skills=SkillRegistry())
    return body


def test_skill_tool_runs_registered_skills_only(skill_tools):
    assert robot.call_tool("skill", {"name": "clean_room"})["ok"]
    assert robot.call_tool("skill", {"name": "clean_room", "args": {"rounds": 2}})["ok"]
    assert robot.call_tool("skill", {"name": "clean_room", "rounds": 4})["ok"]
    assert robot.call_tool("skill", {"name": "pick_up_soda_can"})["ok"]
    assert skill_tools.calls == [
        ("skill", "clean_room", 3, ["pick_up_soda_can", "put_soda_can_in_trash"]),
        ("skill", "clean_room", 2, ["pick_up_soda_can", "put_soda_can_in_trash"]),
        ("skill", "clean_room", 4, ["pick_up_soda_can", "put_soda_can_in_trash"]),
        ("skill", "pick_up_soda_can", 1, ["pick_up_soda_can"])]
    res = robot.call_tool("skill", {"name": "do a backflip"})
    assert "no skill named" in res["error"]
    assert robot.call_tool("skill", {"name": "clean_rooms"})["did_you_mean"] == ["clean_room"]
    assert "1 to 10" in robot.call_tool("skill", {"name": "clean_room",
                                                  "args": {"rounds": 99}})["error"]
    assert len(skill_tools.calls) == 4


def test_task_tool_no_longer_starts_anything(skill_tools):
    assert "status or stop" in robot.call_tool(
        "task", {"action": "start", "description": "wave"})["error"]
    assert "status or stop" in robot.call_tool("task", {"action": "clean_room"})["error"]
    assert robot.call_tool("task", {"action": "status"}) == {"state": "idle"}
    assert robot.call_tool("task", {"action": "stop"})["result"] == "stopped the task"
    assert robot.call_tool("task", {"action": "stop_watching", "who": "Gracie"})["ok"]
    assert skill_tools.calls == [("stop", "stopped when asked"), ("stop_watching", "Gracie")]


def test_task_is_not_a_motion_tool_so_stop_survives_web_content():
    assert "task" not in robot.MOTION_TOOLS


def test_timer_run_skill_carries_its_origin(skill_tools):
    skill_tools.skill_runner("pick_up_soda_can", {}, "the dinner timer went off")
    assert skill_tools.calls[-1] == ("origin", "the dinner timer went off")


def test_skill_list_tool(skill_tools):
    listed = robot.call_tool("skill_list", {})
    assert listed["total"] == 28 and len(listed["skills"]) == 28
    found = robot.call_tool("skill_list", {"query": "tidy up"})["skills"]
    assert len(found) == 1 and found[0].startswith("clean_room(rounds?:int)")
    robot.configure()
    assert "aren't loaded" in robot.call_tool("skill", {"name": "clean_room"})["error"]


def test_skill_is_a_motion_tool_and_stop_phrases():
    from alfie_agent import conversation as convo
    assert "skill" in robot.MOTION_TOOLS
    assert not hasattr(convo, "is_clean_room")
    assert convo.is_motion_stop("cancel that")
    assert convo.is_motion_stop("Alfie stop")


def test_learn_pet_and_pets_in_who_and_rename():
    people, calls = _people(
        enroll_pet=lambda n, f: calls.append(("enroll_pet", n, f)) or {"ok": True},
        list_pets=lambda: {"Max": 9, "biscuit": 12},
        rename_pet=lambda o, n: {"ok": True, "result": f"renamed the pet called {o} to {n}"})
    assert people.call_tool("learn_pet", {"name": " Biscuit "}) == {"ok": True}
    assert calls[-1] == ("enroll_pet", "Biscuit", False)
    people.call_tool("learn_pet", {"name": "Max", "forget": True})
    assert calls[-1] == ("enroll_pet", "Max", True)
    assert "name" in people.call_tool("learn_pet", {})["error"]
    assert people.call_tool("who_do_you_know", {})["pets"] == ["biscuit", "Max"]
    # Voice and face don't know "Bisket": the pet store does.
    people, _ = _people(rename_voice=lambda o, n: {"ok": False},
                        rename_pet=lambda o, n: {"ok": True, "result": "renamed"})
    assert people.call_tool("rename_person", {"old_name": "Bisket", "new_name": "Biscuit"}) \
        == {"pet": {"ok": True, "result": "renamed"}}


def test_seeing_line_with_pets():
    from alfie_agent.agent_node import AgentNode
    line = AgentNode._seeing_line
    assert line([], 0) == ''
    assert line(['Alan'], 1) == "(Seeing: Alan, and 1 face you haven't recognized.)"
    assert line(['Alan'], 0, [('Biscuit', 'dog')]) == '(Seeing: Alan, and Biscuit (the dog).)'
    assert line([], 0, [], {'dog': 2}) == "(Seeing: 2 dogs you don't know.)"
    assert line([], 0, [('Max', 'dog')], {'dog': 1}) == \
        "(Seeing: Max (the dog), and a dog you don't know.)"


def test_pet_greeting():
    from alfie_agent import conversation as convo
    assert convo.pet_greeting('Max', pick=lambda xs: xs[0]) == 'Hi Max!'


def test_timer_runs_a_skill_at_a_time_or_on_repeat(body):
    from alfie_agent.skills import SkillRegistry
    robot.configure(body=body, skills=SkillRegistry())
    robot.call_tool("timer", {"action": "set", "at": "6:30 pm", "skill": "tell_everyone",
                              "args": {"message": "Dinner is ready!"}})
    assert body.calls[-2][0] == "timer" and 0 < body.calls[-2][1] <= 24 * 3600
    assert body.calls[-1] == ("timer_job", "tell_everyone", {"message": "Dinner is ready!"}, None)
    robot.call_tool("timer", {"action": "set", "skill": "look_for",
                              "args": {"who": "Gracie"}, "every_minutes": 60})
    assert body.calls[-2][1] == 3600 and body.calls[-1][3] == 3600
    assert "no skill named" in robot.call_tool(
        "timer", {"action": "set", "minutes": 1, "skill": "juggle"})["error"]
    assert "clock time" in robot.call_tool("timer", {"action": "set", "at": "25:99"})["error"]


def test_hfov_full_eye_is_the_wide_view():
    assert robot._hfov("stereo_camera/left_full/image_raw/compressed") == 104.0
    assert robot._hfov("stereo_camera/left_wide/image_raw/compressed") == 104.0
    assert robot._hfov("stereo_camera/left_center/image_raw/compressed") == 58.9


# --- activity: what the body is doing, whoever started it ----------------------------

def test_activity_line_wording():
    from alfie_agent import activity
    assert activity.describe({}) == ""
    line = activity.describe({"task": {"what": "come over", "origin": "Danny waved at you",
                                       "elapsed_s": 41, "stage": "driving to Danny"}})
    assert line.startswith("(Doing now: come over, started 41 s ago because Danny waved "
                           "at you; now driving to Danny.")
    assert "action stop" in line
    line = activity.describe({
        "policy": {"task": "pick up the can"}, "holding": True, "head": "nod",
        "watches": [{"who": "Gracie", "place": "kitchen", "left_s": 7200}],
        "timers": [{"label": "dinner", "remaining_s": 240, "runs": "tell_everyone"}],
        "recent": [{"ago_s": 900, "text": "too old"}] + [
            {"ago_s": 10 * i, "text": f"e{i}"} for i in (4, 3, 2, 1)]})
    assert '"pick up the can"' in line and "not by a skill of yours" in line
    assert "(Moving your head: nod.)" in line
    assert "let_go" in line and "Gracie in the kitchen (2 h left)" in line
    assert "dinner (runs tell everyone) in 4 min" in line
    assert "(Lately: 30 s ago e3; 20 s ago e2; 10 s ago e1.)" in line
    assert "too old" not in line and "e4" not in line


def _status(node, active, task=""):
    from std_msgs.msg import String
    node.subs["groot_client/status"](String(data=str({
        "state": "ACTIVE" if active else "IDLE", "active": active, "task": task})))


def test_body_task_knows_who_started_it_and_reports_the_end():
    b, node, said = _make(pose_timeout_s=0.1)
    events = []
    b.on_event = events.append
    b._caller = lambda: {"name": "Danny", "bearing": None}
    _idle(node)
    assert b.run_skill(_plan("pick_up_soda_can"))["ok"]
    snap = b.activity()
    assert snap["task"]["what"] == "pick up soda can"
    assert snap["task"]["origin"] == "Danny asked you"
    assert b.task_status()["started_because"] == "Danny asked you"
    assert b.stop_all("stopped when asked") == ["task"]
    assert events == ["pick up soda can (started because Danny asked you) "
                      "was stopped: stopped when asked"]
    assert "task" not in b.activity()
    assert b.activity()["recent"][-1]["text"] == events[-1]
    # A timer's run says so.
    _idle(node)
    assert b.run_skill(_plan("pick_up_soda_can"), origin="the dinner timer went off")["ok"]
    assert b.activity()["task"]["origin"] == "the dinner timer went off"
    b.stop_all()


def test_body_sees_a_policy_run_it_did_not_start_and_can_stop_it():
    b, node, _ = _make()
    events = []
    b.on_event = events.append
    _idle(node)
    _status(node, True, "pick up the can")          # ab_trial / an operator
    assert b.activity()["policy"] == {"task": "pick up the can"}
    assert "started from outside" in events[-1]
    assert b.task_status()["outside_policy_run"] == "pick up the can"
    assert b.stop_all("stopped when asked") == ["policy"]
    assert node.pubs["groot_client/activate"].msgs[-1].data is False
    _status(node, False)
    assert "policy" not in b.activity() and events[-1].endswith("ended")


def test_body_own_task_winding_down_is_not_an_outside_run():
    b, node, _ = _make(pose_timeout_s=0.1)
    events = []
    b.on_event = events.append
    _idle(node)
    assert b.run_skill(_plan("pick_up_soda_can"))["ok"]
    _status(node, True, "find the can and pick it up")   # ours
    b.stop_all()
    _status(node, True, "find the can and pick it up")   # still active a moment
    _status(node, False)
    assert "policy" not in b.activity()
    assert not any("outside" in e for e in events)


def test_body_watches_are_shown_and_can_be_cancelled():
    b, node, _ = _make()
    assert "not watching" in b.stop_watching()["error"]
    b._add_watch({"who": "Gracie", "place": "kitchen"})
    b._add_watch({"who": "Danny", "place": ""})
    assert [w["who"] for w in b.activity()["watches"]] == ["Gracie", "Danny"]
    assert "more than one" in b.stop_watching()["error"]
    assert b.stop_watching("gracie")["stopped_watching"] == ["Gracie"]
    assert b.stop_watching()["stopped_watching"] == ["Danny"]
    assert "watches" not in b.activity()


def test_body_timer_firing_is_an_event_and_timers_are_listed():
    b, node, said = _make()
    events = []
    b.on_event = events.append
    b.timer_set(100, "pasta")
    assert b.activity()["timers"][0]["label"] == "pasta"
    b.timer_set(0.01, "tea timer")
    time.sleep(0.02)
    node.timers[2]()
    assert events == ["the tea timer went off"]


def test_estop_ends_the_hold():
    """The arms go limp on an e-stop: a reset must not swing them back up."""
    from alfie_msgs.msg import RobotLowState
    from alfie_agent.body import Body
    node, stop = FakeNode(), [False]
    b = Body(node, announce=lambda t: None, estopped=lambda: stop[0])
    b._low_state = (time.monotonic(), RobotLowState())
    assert b.start_hold() == "ok" and b.holding()
    sent = b.hold_pubs[0].msgs
    assert sent
    stop[0] = True
    time.sleep(0.2)
    assert not b.holding()
    n = len(sent)
    stop[0] = False                     # the reset
    time.sleep(0.2)
    assert len(sent) == n


# --- looking at whoever is talking -------------------------------------------------

def test_turn_head_to_the_speaker_or_a_person(body):
    robot.call_tool("turn_head", {"target": "me"})
    assert body.calls[-1] == ("look_at_person", "", None)
    robot.call_tool("turn_head", {"target": "Alan", "seconds": 5})
    assert body.calls[-1] == ("look_at_person", "Alan", 5.0)


class FakeEyes:
    def __init__(self, seen=()):
        self.seen = list(seen)

    def now(self):
        return 100.0

    def detections(self, since):
        return [s for s in self.seen if s.stamp >= since]

    def known(self, name):
        return ("Alan", "person") if name.lower() in ("alan", "allan") else None


def _face(name, cx, head_yaw, stamp=99.5):
    from alfie_agent.errand import Sighting
    return Sighting(name=name, kind="person", box=(cx - 0.02, 0.4, cx + 0.02, 0.5),
                    stamp=stamp, head_yaw=head_yaw)


def _looked(b):
    """Servo yaw of the running head plan."""
    return b._plan[1][0][1]


def test_body_looks_at_the_asker():
    b, node, _ = _make()
    node.subs["low/headstate"](_head_state(-0.5))
    b.attach_navigation(None, FakeEyes(), caller=lambda: {"name": "", "bearing": 1.0})
    assert b.look_at_person()["found"]
    assert _looked(b) == pytest.approx(-1.0)          # absolute: not from -0.5
    # Their face in view beats the voice's direction.
    b.attach_navigation(None, FakeEyes([_face("Alan", 0.5, -0.8)]),
                        caller=lambda: {"name": "Alan", "bearing": 1.4})
    b.look_at_person()
    assert _looked(b) == pytest.approx(-0.8)
    # Someone else by name: only if in view.
    assert b.look_at_person("Sam") == {"found": False, "result": "I don't see Sam right now."}
    assert b.knows_person("alan") == "Alan" and b.knows_person("allan") is None
    b.attach_navigation(None, FakeEyes(), caller=lambda: {"name": "", "bearing": None})
    assert b.look_at_person()["found"] is False


def test_status_without_the_groot_client_is_not_a_fault():
    b, node, _ = _make()
    st = b.status()
    assert st["doing"] == "nothing right now" and "Normal" in st["learned_pick_up_tasks"]
    assert b.task_status()["state"] == "idle"
    _idle(node)
    assert b.status()["learned_pick_up_tasks"] == "ready"


# --- timers that outlive a restart ---------------------------------------------------

def _tick(node):
    node.timers[2]()


def test_timers_survive_a_restart(tmp_path):
    path = str(tmp_path / "timers.json")
    b, node, _ = _make(timers_path=path)
    b.timer_set(3 * 86400, "", remind="take the bins out")
    b.timer_set(600, "dinner", skill="tell_everyone", args={"message": "dinner"})
    b.timer_set(100, "tea timer")
    b.timer_cancel("tea")
    b, node, said = _make(timers_path=path)
    got = {t["label"]: t["remaining_s"] for t in b.timer_list()["timers"]}
    assert got == {"take the bins out": pytest.approx(3 * 86400, abs=3),
                   "dinner": pytest.approx(600, abs=3)}
    assert b._timer_jobs["dinner"]["args"] == {"message": "dinner"}
    b._timers["take the bins out"] = 0.0
    _tick(node)
    assert said == ["Reminder: take the bins out."]


def test_timers_missed_while_off_are_said_and_skills_not_run_late(tmp_path, monkeypatch):
    import json
    from alfie_agent import body as body_mod
    path = tmp_path / "timers.json"
    now = time.time()
    path.write_text(json.dumps({"saved": now - 9000, "timers": [
        {"label": "bins", "at": now - 3600, "remind": "take the bins out"},
        {"label": "dinner", "at": now - 3600, "skill": "tell_everyone", "args": {}},
        {"label": "dog check", "at": now - 5400, "skill": "look_for", "args": {},
         "every_s": 3600.0}]}))
    monkeypatch.setattr(body_mod, "MISSED_AFTER_S", 0.0)
    b, node, said = _make(timers_path=str(path))
    ran = []
    b.skill_runner = lambda *a: ran.append(a) or {"ok": True}
    _tick(node)
    time.sleep(0.05)
    assert ran == [] and len(said) == 3
    assert "remind you: take the bins out" in said[0] and "didn't do the dinner" in said[1]
    left = b.timer_list()["timers"]
    assert [t["label"] for t in left] == ["dog check"]
    assert left[0]["remaining_s"] == pytest.approx(1800, abs=3)


def test_timers_wait_for_a_clock_that_is_not_set(tmp_path, monkeypatch):
    import json
    from alfie_agent import body as body_mod
    path = tmp_path / "timers.json"
    now = time.time()
    path.write_text(json.dumps({"saved": now, "timers": [
        {"label": "bins", "at": now + 600, "remind": "bins"}]}))
    real = time.time
    monkeypatch.setattr(body_mod.time, "time", lambda: real() - 1e6)
    b, node, _ = _make(timers_path=str(path))
    b.timer_set(60, "tea")
    assert len(json.loads(path.read_text())["timers"]) == 1        # not overwritten
    monkeypatch.setattr(body_mod.time, "time", real)
    _tick(node)
    assert {t["label"] for t in b.timer_list()["timers"]} == {"tea", "bins"}
    assert len(json.loads(path.read_text())["timers"]) == 2


def test_clock_times_on_another_day():
    import datetime as dt
    now = dt.datetime.now()
    s = robot._seconds_until
    at = now + dt.timedelta(seconds=s("18:00", "tomorrow"))
    assert at.date() == now.date() + dt.timedelta(days=1) and at.hour in (17, 18)
    for i, day in enumerate(robot._DAYS):
        at = now + dt.timedelta(seconds=s("9am", "on " + day) + 1)
        assert at.weekday() == i and at > now
    far = (now + dt.timedelta(days=20)).date()
    assert 18 * 86400 < s("noon", far.isoformat()) < 22 * 86400
    assert s("9am", "someday") is None and s("9am", "2020-01-01") is None


# --- being handed something ------------------------------------------------------------

def _low(right, calibrated=True):
    from alfie_msgs.msg import RobotLowState
    m = RobotLowState()
    for i, v in enumerate(right):
        m.servo_state[6 + i].current_location = float(v)
    m.back_state.is_calibrated = calibrated
    return m


def test_reach_out_and_close_on_something():
    b, node, _ = _make()
    no = lambda: False                                             # noqa: E731
    low = node.subs["robotlowstate"]
    low(_low([0.0, 0.12, -1.48, -0.14, 0.0, 0.0], calibrated=False))
    assert "calibrated" in b.reach_out(no)
    thing = [0.4]                                  # what stops the gripper, rad

    def arm(msg):                                  # the arm goes where it is told
        j = [s.target_location for s in msg.joint_cmd]
        low(_low(j[:5] + [min(j[5], thing[0])]))
    node.pubs["cmd/right_arm/hold"].publish = arm
    low(_low([0.0, 0.12, -1.48, -0.14, 0.0, 0.0]))
    assert b.reach_out(no) == "ok"
    assert not b.activity().get("holding")         # nothing in it yet
    assert b.close_hand(no) == "ok"
    assert b._hold["grip"][1] == pytest.approx(0.55, abs=0.02) and b.activity()["holding"]
    assert "already holding" in b.run_errand(_plan("hold_this"))["error"] if b.nav else True
    b.put_away()
    thing[0] = 2.0                                 # nothing there: closes all the way
    assert b.reach_out(no) == "ok" and b.close_hand(no) == "empty"
    b.put_away()
    assert not b.holding()
    assert b.reach_out(no) == "ok" and b.close_hand(lambda: True) is None
    b.put_away()


def test_notify_request():
    from alfie_agent.agent_node import notify_request
    body, headers, method = notify_request("hi", "json")
    assert b'"message": "hi"' in body and method == "POST"
    assert notify_request("hi", "ntfy")[0] == b"hi"
    body, headers, method = notify_request("caf\u00e9\nx", "ntfy", b"jpg")
    assert (body, method, headers["Message"]) == (b"jpg", "PUT", "caf? x")


def test_look_merges_and_uses_the_broad_list():
    from alfie_agent.tools import see
    asked = []

    def detect(prompt, threshold=None):
        asked.append((prompt, threshold))
        box = {"x0": 0.4, "x1": 0.6, "y0": 0.4, "y1": 0.5}
        return {"prompt": prompt, "detections": [
            {"label": "a box", "score": 0.4, **box}, {"label": "a box", "score": 0.3, **box}]}
    see.configure(detect)
    try:
        got = see.call_tool("look", {})
        assert asked[-1] == (see.GENERAL_PROMPT, see.GENERAL_SCORE)
        assert got["summary"].startswith("2 x a box (ahead")
        see.call_tool("look", {"look_for": "keys"})
        assert asked[-1] == ("keys", None)
    finally:
        see.configure()


# --- stops that do not wait for a status ------------------------------------------------

def test_stop_always_stands_the_policy_client_down():
    b, node, _ = _make()
    acts = node.pubs["groot_client/activate"].msgs
    assert b.stop_all() == [] and [m.data for m in acts] == [False]    # never heard from it
    _status(node, True, "pick up the can")
    assert b.groot_active() and b.groot_maybe_active()
    # Its status stops coming (it hangs, the link drops): no proof that it stopped.
    b._groot = (time.monotonic() - 5.0, b._groot[1])
    assert not b.groot_active() and b.groot_maybe_active()
    assert b.stop_all() == ["policy"] and [m.data for m in acts] == [False, False]
    b._groot = (time.monotonic() - 25.0, b._groot[1])
    assert not b.groot_maybe_active()
    assert b.stop_all() == [] and len(acts) == 3                       # told to stop all the same
    _idle(node)
    assert not b.groot_maybe_active() and b.stop_all() == []


def _errand_body(tmp_path, monkeypatch=None, **kw):
    """The real Body on test_errand's fake house; with ``monkeypatch`` the head
    turns at once (FakeNode has no head to report)."""
    from alfie_agent import body as body_mod
    from alfie_nav.keepout import ZoneStore
    from alfie_nav.places import PlaceStore
    from test_errand import FakeWorld
    store = PlaceStore(tmp_path / "home.places.json")
    store.add("family room", 6.0, 0.0, 0.0)
    store.add("kitchen", 0.0, 6.0, 0.0)
    b, node, said = _make(**kw)
    world = FakeWorld(store, zones=ZoneStore(tmp_path / "home.keepout.json"))
    b.attach_navigation(world, world, detect=lambda prompt, threshold: {"detections": []})
    if monkeypatch is not None:
        monkeypatch.setattr(body_mod._ErrandAct, "look",
                            lambda self, yaw, pitch, timeout_s: not self.cancelled() or None)
    return b, node, said, world


def _do(b, said, skill, **args):
    """Run an errand skill to its end (its last sentence is in ``said``)."""
    from alfie_agent.skills import SkillRegistry
    n = len(said)
    res = b.run_errand(SkillRegistry().resolve(skill, args)["plan"])
    assert res.get("ok"), res
    assert _wait(lambda: not b.task_running() and len(said) > n, 10.0)


def test_an_errand_with_a_task_step_stands_the_client_down_when_its_status_is_gone(tmp_path):
    b, node, said, world = _errand_body(tmp_path)
    _idle(node)

    def lost(task, task_id):
        b._groot = None                       # activated, then nothing more from the client
        return "the policy client stopped reporting"
    b._errand_task = lost
    _do(b, said, "bring_soda")
    assert said[-1] == "I couldn't bring the soda: the policy client stopped reporting."
    assert [m.data for m in node.pubs["groot_client/activate"].msgs] == [False]
    # an errand with no task step, and no policy running, leaves the client alone
    _do(b, said, "go_to_place", place="family room")
    assert len(node.pubs["groot_client/activate"].msgs) == 1


# --- a start pose that was not reached -----------------------------------------------------

def test_a_start_pose_a_little_off_starts_and_says_so():
    b, node, said = _make(pose_timeout_s=0.3)
    events = []
    b.on_event = events.append
    _idle(node)
    _robot(b, node, off={8: 0.08})                    # right elbow: tolerance 0.05, limit 0.15
    assert b.run_skill(_plan("pick_up_soda_can"))["ok"]
    assert _wait(lambda: node.pubs["groot_client/task_description"].msgs, 3.0)
    assert events == ["started pick up soda can off its start pose "
                      "(right elbow pitch 0.08 rad off)"]
    assert _wait(lambda: any(m.data for m in node.pubs["groot_client/activate"].msgs), 1.0)
    b.stop_all()


@pytest.mark.parametrize("off, why", [
    ({8: 0.4}, "right elbow pitch is 0.40 rad off"),
    ({5: 0.2, 11: 0.35}, "right gripper is 0.35 rad off"),     # 0.2 would do, 0.35 does not
    ({"back": -0.1, 8: 0.1}, "back is 0.10 m off"),
    (None, "the arms aren't reporting their position")])
def test_a_start_pose_not_reached_does_not_start_the_policy(off, why):
    b, node, said = _make(pose_timeout_s=0.2)
    _idle(node)
    if off is not None:
        _robot(b, node, off=off)
    assert b.run_skill(_plan("clean_room", rounds=2))["ok"]
    assert _wait(lambda: not b.task_running(), 3.0)
    assert said == [f"I stopped clean the room: I couldn't get into the start pose ({why})."]
    assert not any(m.data for m in node.pubs["groot_client/activate"].msgs)
    assert node.pubs["groot_client/task_description"].msgs == []
    assert b.task_status()["last"]["result"] == said[0]


def test_a_stop_on_the_way_to_the_start_pose_is_still_silent():
    b, node, said = _make(pose_timeout_s=0.5)
    _idle(node)
    _robot(b, node, off={8: 0.4})
    assert b.run_skill(_plan("pick_up_soda_can"))["ok"]
    time.sleep(0.45)                                  # holding the pose, not there
    assert b.stop_all() == ["task"]
    time.sleep(0.6)
    assert said == [] and b.task_status()["last"]["result"] == "stopped by voice"


def test_an_errand_task_step_fails_when_the_start_pose_is_not_reached():
    import threading
    b, node, _ = _make(pose_timeout_s=0.2)
    _idle(node)
    _robot(b, node, off={2: -0.3})
    task = {"description": "bring a soda", "cancel": threading.Event(), "stage": ""}
    b._task = task
    assert b._errand_task(task, "pick_up_soda_can") == \
        "I couldn't get into the start pose (left elbow pitch is 0.30 rad off)"
    assert not any(m.data for m in node.pubs["groot_client/activate"].msgs)
    assert node.pubs["groot_client/task_description"].msgs == []


# --- the hand held out, and the hold ------------------------------------------------------

def test_a_stop_while_reaching_out_freezes_the_arm():
    b, node, _ = _make()
    low = node.subs["robotlowstate"]
    at, sent = [0.0, 0.12, -1.48, -0.14, 0.0, 0.0], []

    def arm(msg):                                  # a slow arm: a tenth of the way each time
        want = [s.target_location for s in msg.joint_cmd]
        sent.append(want)
        at[:] = [a + 0.1 * (w - a) for a, w in zip(at, want)]
        low(_low(at))
    node.pubs["cmd/right_arm/hold"].publish = arm
    low(_low(at))
    t0 = time.monotonic()
    assert b.reach_out(lambda: time.monotonic() - t0 > 0.15) is None     # "stop", half way out
    time.sleep(0.3)
    assert 0.2 < at[1] < 0.75                      # between tucked (0.12) and held out (0.86)
    assert sent[-1][:5] == pytest.approx(at[:5], abs=0.01)   # told to stay where it is
    backs = [m.position for m in node.pubs["cmd/back/hold"].msgs]
    assert backs[0] == pytest.approx(0.34) and backs[-1] == 0.0    # the back too (it reads 0)
    stopped_at = list(at)
    b.put_away()                                   # what the take step does next
    assert not b.holding() and sent[-1][5] == 0.0
    assert at[:5] == pytest.approx(stopped_at[:5], abs=0.01)


def _owners(node, **owners):
    import json
    from std_msgs.msg import String
    node.subs["mux/state"](String(data=json.dumps({
        "stamp": time.time(), "estop": False,
        "owners": {"left_arm": "hold", "right_arm": "hold", "back": "hold", **owners}})))


def test_the_hold_follows_an_operator_and_stays_where_they_leave_it():
    from alfie_msgs.msg import RobotLowState
    b, node, _ = _make()
    low = RobotLowState()

    def measured(right, back, left=(0.1, 0.2, -1.0, 0.0, 0.0, 0.0)):
        for i, v in enumerate(list(left) + list(right)):
            low.servo_state[i].current_location = float(v)
        low.back_state.current_position = back
        b._low_state = (time.monotonic(), low)

    def held():
        time.sleep(0.1)
        arms = [[s.target_location for s in pub.msgs[-1].joint_cmd] for pub in b.hold_pubs[:2]]
        return arms[0], arms[1], b.hold_pubs[2].msgs[-1].position
    start = [0.3, 0.8, -1.2, 0.3, 0.0, 0.4]
    measured(start, 0.30)
    assert b.start_hold() == "ok"
    left0, right0, back0 = held()
    assert right0 == pytest.approx(start[:5] + [0.55]) and back0 == pytest.approx(0.30)
    # Nothing heard from the mux: an arm that is moved is driven back, as before.
    moved = [0.6, 0.5, -0.9, 0.1, 0.2, 0.2]
    measured(moved, 0.25)
    assert held() == (left0, right0, back0)
    # Sources below the hold never take the arm from it: they change nothing.
    _owners(node, right_arm="gesture", back="idle", left_arm="groot")
    assert held() == (left0, right0, back0)
    # VR takes the right arm and the back: the hold goes where they go.
    _owners(node, right_arm="vr", back="tool")
    left1, right1, back1 = held()
    assert right1 == pytest.approx(moved[:5] + [0.35]) and back1 == pytest.approx(0.25)
    assert left1 == left0                                       # nobody took the left arm
    # They let go. He is bumped a little: the hold keeps what the operator left.
    _owners(node)
    measured([0.62, 0.48, -0.9, 0.1, 0.2, 0.2], 0.24)
    assert held() == (left1, right1, back1)
    # A hand they opened stays open (no squeeze on nothing).
    _owners(node, right_arm="editor")
    measured(moved[:5] + [0.05], 0.24)
    assert held()[1][5] == pytest.approx(0.05)
    # Old news from the mux says nothing.
    measured(start, 0.30)
    b._mux = (time.monotonic() - 10.0, b._mux[1])
    assert held()[1] == pytest.approx(moved[:5] + [0.05])
    b._hold["stop"].set()


# --- "come back" -----------------------------------------------------------------------------

def test_come_back_is_from_the_last_errand_that_drove(tmp_path):
    b, node, said, world = _errand_body(tmp_path)
    _do(b, said, "go_to_place", place="kitchen")
    assert b._last_origin[:2] == (0.0, 0.0) and world.robot[:2] == (0.0, 6.0)
    _do(b, said, "remember_place", place="the stove")          # in the kitchen: no drive
    _do(b, said, "keep_out", name="the oven")
    assert said[-2:] == ["I'll remember this spot as the stove.", "OK, I won't go past here."]
    assert b._last_origin[:2] == (0.0, 0.0)              # still where he came from
    _do(b, said, "go_back")
    assert world.goals[-1] == (0.0, 0.0) and said[-1] == "I'm back."


# --- timers that run skills -------------------------------------------------------------------

def test_busy_refusals_are_marked(tmp_path):
    b, node, _, world = _errand_body(tmp_path, pose_timeout_s=0.1)
    _idle(node)
    assert b.run_skill(_plan("pick_up_soda_can"))["ok"]
    assert b.run_skill(_plan("pick_up_soda_can"))["busy"] is True
    assert b.run_errand(_plan("go_to_place", place="kitchen"))["busy"] is True
    b.stop_all()
    _status(node, True, "someone else's run")
    assert b.run_errand(_plan("go_to_place", place="kitchen")) == {
        "error": "the GR00T policy is running; stop it first", "busy": True}
    assert b.run_skill(_plan("pick_up_soda_can"))["busy"] is True
    # what does not pass by itself is not "busy"
    b, node, _ = _make(estop=True)
    _idle(node)
    assert "busy" not in b.run_skill(_plan("pick_up_soda_can"))
    b, node, _ = _make()
    assert "busy" not in b.run_skill(_plan("pick_up_soda_can"))         # no policy client


def _fire(b, node, label, late_s=1.0):
    """Make ``label`` due ``late_s`` ago and tick; returns when it was due."""
    due = time.monotonic() - late_s
    b._timers[label] = due
    _tick(node)
    return due


def test_a_timer_skill_waits_while_he_is_busy(tmp_path):
    b, node, said = _make(timers_path=str(tmp_path / "timers.json"))
    answers = [{"error": "the GR00T policy is running; stop it first", "busy": True},
               {"ok": True, "say": "On it."}]
    ran = []
    b.skill_runner = lambda name, args, origin: ran.append(name) or answers[len(ran) - 1]
    b.timer_set(600, "dinner", skill="tell_everyone", args={"message": "dinner"})
    _fire(b, node, "dinner")
    assert _wait(lambda: "dinner" in b._timers, 2.0) and ran == ["tell_everyone"]
    assert b._timers["dinner"] - time.monotonic() == pytest.approx(60, abs=2) and said == []
    _fire(b, node, "dinner")
    assert _wait(lambda: said == ["On it."], 2.0) and b.timer_list()["timers"] == []


def test_a_repeating_timer_keeps_its_schedule(tmp_path):
    import json
    path = tmp_path / "timers.json"
    b, node, said = _make(timers_path=str(path))
    answers, ran = [], []
    b.skill_runner = lambda name, args, origin: ran.append(name) or answers.pop(0)
    b.timer_set(600, "dog check", skill="look_for", args={"who": "Gracie"}, every_s=3600)
    # noticed 20 s late: the next one is an hour after it was due, not after it ran
    answers.append({"ok": True})
    due = _fire(b, node, "dog check", late_s=20.0)
    assert _wait(lambda: len(ran) == 1, 2.0)
    assert b._timers["dog check"] == pytest.approx(due + 3600)
    # busy: tried again in a minute, and that retry does not move the schedule
    answers += [{"error": "already doing a task: clean the room", "busy": True}, {"ok": True}]
    due = _fire(b, node, "dog check")
    assert _wait(lambda: b._timer_jobs["dog check"].get("due") is not None, 2.0)
    assert b._timers["dog check"] - time.monotonic() == pytest.approx(60, abs=2)
    saved = {t["label"]: t for t in json.loads(path.read_text())["timers"]}["dog check"]
    assert saved["base"] - time.time() == pytest.approx(-1.0, abs=2)     # kept over a restart
    again, node2, _ = _make(timers_path=str(path))
    assert again._timer_jobs["dog check"]["due"] - time.monotonic() == pytest.approx(-1.0, abs=2)
    _fire(b, node, "dog check")                          # the retry, a minute on
    assert _wait(lambda: len(ran) == 3, 2.0)
    assert b._timers["dog check"] == pytest.approx(due + 3600)
    # off the air for two and a half periods: the next slot of the same schedule
    answers.append({"ok": True})
    due = _fire(b, node, "dog check", late_s=2.5 * 3600)
    assert b._timers["dog check"] == pytest.approx(due + 3 * 3600)
    # a reminder that repeats does the same
    b.timer_set(600, "stretch", every_s=600, remind="stretch")
    due = _fire(b, node, "stretch", late_s=30.0)
    assert said[-1] == "Reminder: stretch." and b._timers["stretch"] == pytest.approx(due + 600)


def test_a_skill_that_crashes_does_not_lose_a_repeating_timer():
    b, node, said = _make()

    def crash(name, args, origin):
        raise RuntimeError("boom")
    b.skill_runner = crash
    b.timer_set(600, "dog check", skill="look_for", every_s=3600)
    b.timer_set(600, "dinner", skill="tell_everyone")
    due = _fire(b, node, "dog check")
    assert _wait(lambda: said, 2.0)
    assert said == ["I couldn't do the dog check: something went wrong when I started it"]
    assert b._timers["dog check"] == pytest.approx(due + 3600)
    assert b._timer_jobs["dog check"]["skill"] == "look_for"
    _fire(b, node, "dinner")                             # a one-off: said, and gone
    assert _wait(lambda: len(said) == 2, 2.0) and list(b._timers) == ["dog check"]


def test_a_repeating_timer_cancelled_while_it_waits_stays_cancelled():
    import threading
    b, node, said = _make()
    go = threading.Event()
    b.skill_runner = lambda *a: go.wait(2.0) and {"error": "already doing a task: x", "busy": True}
    b.timer_set(600, "dog check", skill="look_for", every_s=3600)
    _fire(b, node, "dog check")
    assert b.timer_cancel("dog check")["cancelled"] == "dog check"
    go.set()
    time.sleep(0.2)
    assert b.timer_list()["timers"] == [] and b._timer_jobs == {}


def test_timer_labels_never_collide_and_cancel_prefers_the_exact_one():
    b, node, _ = _make()
    assert [b.timer_set(100, "tea")["label"] for _ in range(3)] == ["tea", "tea 2", "tea 3"]
    assert b.timer_cancel("Tea 2")["cancelled"] == "tea 2"
    b.timer_set(900, "tea 3", skill="look_for")          # (cancelled below: its job goes too)
    assert b.timer_cancel("tea 3 2")["cancelled"] == "tea 3 2"
    # two left ("tea", "tea 3"): a new one takes the free name, not "tea 3"
    assert b.timer_set(500, "tea")["label"] == "tea 2"
    assert sorted(t["label"] for t in b.timer_list()["timers"]) == ["tea", "tea 2", "tea 3"]
    assert {t["label"]: t["remaining_s"] for t in b.timer_list()["timers"]}["tea 3"] <= 100
    # "tea" is the one called tea, though three have it in their name
    assert b.timer_cancel(" TEA ")["cancelled"] == "tea"
    assert "2 timers match" in b.timer_cancel("te")["error"]
    assert b.timer_cancel("ea 3")["cancelled"] == "tea 3"
    assert b.timer_cancel("nothing like it")["error"].startswith("0 timers match")
    assert b._timer_jobs == {}


# --- errands that look ------------------------------------------------------------------------

def test_go_and_look_needs_the_eyes_connected_before_he_drives(tmp_path, monkeypatch):
    b, node, said, world = _errand_body(tmp_path, monkeypatch)
    plan = _plan("go_and_look", place="kitchen", question="Is the stove on?")
    assert "eyes aren't connected" in b.run_errand(plan)["error"]
    b.picture = lambda: b"jpeg"
    assert "eyes aren't connected" in b.run_errand(plan)["error"]       # no model to ask
    assert world.goals == [] and not b.task_running()
    # after a spot the detector's report stands in, so that errand runs without them
    b.picture = None
    world.places.add("front door", 2.0, 0.0, 0.0)
    _do(b, said, "check_door")
    assert said[-1] == "I'm at the front door. I don't see anyone."


def test_go_and_look_through_the_body(tmp_path, monkeypatch):
    b, node, said, world = _errand_body(tmp_path, monkeypatch)
    asked = []

    def vision(question, jpegs, cancelled):
        asked.append((question, jpegs, cancelled()))
        return "The stove is off, and the kettle is on the counter."
    b.picture, b.vision = (lambda: b"jpeg"), vision
    _do(b, said, "go_and_look", place="kitchen", question="Is the stove on?")
    assert said[-1] == "The stove is off, and the kettle is on the counter."
    (question, jpegs, cancelled), = asked
    assert question.startswith("Is the stove on?") and jpegs == [b"jpeg"] * 3
    assert cancelled is False                               # the errand's own stop check
    assert world.goals == [(0.0, 6.0), (0.0, 0.0)]
    assert b._last_origin[:2] == (0.0, 0.0)
    # eyes that fail are no picture, not a crash
    b.picture = lambda: 1 / 0
    _do(b, said, "go_and_look", place="kitchen", question="Is the stove on?")
    assert said[-1] == ("I couldn't check the kitchen: I couldn't get a look: "
                        "there was no picture from my eyes.")
    b.picture, b.vision = (lambda: b"jpeg"), (lambda q, j, c: 1 / 0)
    _do(b, said, "go_and_look", place="kitchen", question="Is the stove on?")
    assert "what I saw made no sense to me in time" in said[-1]


# --- "calibrate your back": the startup sequence again, arms folded first ------------------------

class FakeInit:
    """systemd's init unit for home_back: records the calls, and says what
    robot_init would on bringup/state."""

    def __init__(self, monkeypatch, node, ends="ready", restart_code=0, journal=""):
        from alfie_agent import body as body_mod
        self.calls, self.node, self.ends = [], node, ends
        self.restart_code, self.unit = restart_code, ("active", "exited")
        monkeypatch.setattr(body_mod, "_systemctl", self.systemctl)
        monkeypatch.setattr(body_mod.Body, "_init_failure", staticmethod(lambda: journal))

    def systemctl(self, *args, timeout=30.0):
        self.calls.append(args)
        out = SimpleNamespace(returncode=0, stdout="", stderr="")
        if args[0] == "restart":
            out.returncode = self.restart_code
            out.stderr = "Failed to restart: no such unit" if self.restart_code else ""
            if not self.restart_code and self.ends:
                self.unit = ("active", "running")
                threading.Timer(0.05, self.say, ("initializing",)).start()
                threading.Timer(0.15, self.say, (self.ends,)).start()
        elif args[0] == "show":
            out.stdout = f"ActiveState={self.unit[0]}\nSubState={self.unit[1]}\n"
        return out

    def say(self, state):
        self.node.subs["bringup/state"](String(data=state))


def test_calibrate_back_runs_the_startup_sequence_and_says_when_it_is_done(tmp_path, monkeypatch):
    b, node, said, _ = _errand_body(tmp_path)
    init = FakeInit(monkeypatch, node)
    res = b.run_errand(_plan("calibrate_back"))
    # "started" alone read as done to the model ("All done! My back is calibrated")
    assert res["started"] == "calibrate my back" and "only started" in res["note"]
    assert _wait(lambda: not b.task_running() and said, 10.0)
    assert init.calls[0] == ("restart", "alfie@init.service")
    assert said[-1] == "My back is calibrated."
    assert not b.task_running()


def test_calibrate_back_says_what_stuck_and_that_the_estop_is_on(tmp_path, monkeypatch):
    b, node, said, _ = _errand_body(tmp_path)
    FakeInit(monkeypatch, node, ends="failed",
             journal="left_arm elbow_pitch stuck at -0.900 rad (setpoint -1.400)")
    b._estopped = lambda: said and False        # clear to start with ...
    res = b.run_errand(_plan("calibrate_back"))
    assert res.get("ok"), res
    b._estopped = lambda: True                  # ... and latched by the sequence
    assert _wait(lambda: not b.task_running() and said, 10.0)
    assert said[-1] == ("I couldn't calibrate my back: left_arm elbow_pitch stuck at -0.900 "
                        "rad (setpoint -1.400); the e-stop is on now, so someone has to "
                        "look at me and clear it.")


def test_calibrate_back_is_not_started_with_something_in_hand_or_under_an_operator(
        tmp_path, monkeypatch):
    b, node, said, _ = _errand_body(tmp_path)
    init = FakeInit(monkeypatch, node)
    node.subs["mux/state"](String(data=json.dumps({
        "stamp": 0, "estop": False, "owners": {"left_arm": "vr", "right_arm": None,
                                               "back": None}})))
    res = b.run_errand(_plan("calibrate_back"))
    assert "someone is driving my left arm" in res["error"] and init.calls == []
    node.subs["mux/state"](String(data=json.dumps({
        "stamp": 0, "estop": False, "owners": {"left_arm": "idle", "right_arm": None}})))
    b.holding = lambda: True
    res = b.run_errand(_plan("calibrate_back"))
    assert "holding something" in res["error"] and init.calls == []


def test_stop_during_the_calibration_stops_the_sequence(tmp_path, monkeypatch):
    b, node, said, _ = _errand_body(tmp_path)
    init = FakeInit(monkeypatch, node, ends=None)        # it never finishes by itself
    init.unit = ("active", "running")
    assert b.run_errand(_plan("calibrate_back")).get("ok")
    assert _wait(lambda: ("restart", "alfie@init.service") in init.calls, 2.0)
    b.stop_all()
    assert _wait(lambda: ("stop", "alfie@init.service") in init.calls, 3.0)
    assert not b.task_running()


def test_calibrate_back_goes_by_the_unit_when_no_state_arrives(tmp_path, monkeypatch):
    """The latched bringup/state from a process that has already exited may
    never reach him: the service's own state says how it went."""
    from alfie_agent import body as body_mod
    b, node, said, _ = _errand_body(tmp_path)
    init = FakeInit(monkeypatch, node, ends=None)
    init.unit = ("failed", "failed")
    monkeypatch.setattr(body_mod.Body, "_init_failure",
                        staticmethod(lambda: "back calibration timed out after 30s"))
    res = b.run_errand(_plan("calibrate_back"))
    assert res.get("ok"), res
    assert _wait(lambda: not b.task_running() and said, 10.0)
    assert said[-1] == "I couldn't calibrate my back: back calibration timed out after 30s."


def test_a_start_that_systemd_refuses_is_said(tmp_path, monkeypatch):
    b, node, said, _ = _errand_body(tmp_path)
    FakeInit(monkeypatch, node, restart_code=1)
    _do(b, said, "calibrate_back")
    assert said[-1] == ("I couldn't calibrate my back: I couldn't start the calibration "
                        "(Failed to restart: no such unit).")
