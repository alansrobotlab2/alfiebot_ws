"""Unit tests for the robot tools (fake Body) and Body itself (fake node)."""
import time

import pytest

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
    b, node, said = _make(pose_timeout_s=0.1)
    _idle(node)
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
    b, node, said = _make(pose_timeout_s=0.1)
    _idle(node)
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
    b, node, said = _make(pose_timeout_s=0.1)
    _idle(node)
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
    b, node, said = _make(pose_timeout_s=0.1)
    _idle(node)
    node.subs["robotlowstate"](_low_state(0.40))
    assert b._accepts_timeout(_plan()["steps"][0])       # pick: holding
    assert not b._accepts_timeout(_plan()["steps"][1])   # trash: not released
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
    assert listed["total"] == 24 and len(listed["skills"]) == 24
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
        "recent": [{"ago_s": 900, "text": "too old"}] +
                  [{"ago_s": 10 * i, "text": f"e{i}"} for i in (4, 3, 2, 1)]})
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
