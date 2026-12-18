"""The night jobs wired into agent_node: the job list, when Alfie is free, the
runner's model request, NightControl (idle clock, stop, watch, tick, the two
services), the earlier-days section and the summarizer's names. No ROS, no
model: NightControl is tested on its own with a settable flags snapshot; where
the node's own flags matter it is built with AgentNode.__new__ (as
test_hearing.py does) and the LLM client is a fake."""
import json
import threading
import time
from datetime import datetime, timedelta
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from alfie_agent import entities, harness, memory, night, night_wiring, prompt_builder
from alfie_agent.agent_node import AgentNode
from alfie_agent.llm_client import BACKGROUND
from alfie_agent.night_jobs import digest
from alfie_agent.participants import Roster
from alfie_agent.tools import facts, qmd_search, vault


@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path / "vault")
    (tmp_path / "vault").mkdir()
    qmd_search.configure(None)
    entities.configure(roster=None)
    yield tmp_path / "vault"
    entities.configure(roster=None)


class FakeLLM:
    """llm_client.LLMClient's surface: records each request; ``reply`` is the
    text, None (cut), an exception, or a callable of the request."""

    def __init__(self, reply="ok"):
        self.reply = reply
        self.calls = []
        self.was_preempted = False
        self.running = False

    def stream_completion(self, messages, *, is_current, max_tokens=None, priority=0,
                          preemptible=False, **kw):
        self.calls.append(dict(messages=messages, max_tokens=max_tokens, priority=priority,
                               preemptible=preemptible, is_current=is_current, **kw))
        reply = self.reply(messages, is_current) if callable(self.reply) else self.reply
        if isinstance(reply, Exception):
            raise reply
        return reply

    def preempted(self):
        return self.was_preempted

    def busy(self):
        return self.running


class Body:
    """What the node asks of Body about being busy, and nothing that moves."""

    def __init__(self):
        self.flags = {"busy": False, "task": False, "plan": False, "head": False,
                      "holding": False, "groot": False, "groot_maybe": False}

    def busy(self):
        return self.flags["busy"] or self.flags["task"] or self.flags["plan"]

    def task_running(self):
        return self.flags["task"]

    def plan_running(self):
        return self.flags["plan"]

    def head_moving(self):
        return self.flags["head"]

    def holding(self):
        return self.flags["holding"]

    def groot_active(self):
        return self.flags["groot"]

    def groot_maybe_active(self):
        return self.flags["groot_maybe"]

    def play_gesture_later(self, name, delay_s=0.0, origin=""):
        self.gestured = name


class FakeRunner:
    def __init__(self):
        self.ticks, self.stops, self.passes = [], 0, []
        self.busy = False
        self.line = ""
        self.stopped_at = float("-inf")

    def tick(self, idle_for_s):
        self.ticks.append(idle_for_s)
        return False

    def running(self):
        return self.busy

    def stop(self):
        self.stopped_at = time.monotonic()
        self.stops += 1

    def start_pass(self, force=False):
        self.passes.append(force)
        return True

    def join(self, timeout=None):
        pass

    def status(self):
        return {"night": "2026-12-18", "running": self.busy, "jobs": {}}

    def overnight_line(self, now=None):
        return self.line


def logger():
    log = SimpleNamespace(lines=[])
    log.info = log.warn = log.error = lambda text, **kw: log.lines.append(text)
    return log


def control(runner, **flags):
    """A NightControl on ``runner`` with a settable snapshot (``ctl.flags``),
    free unless a flag says otherwise; ``ctl.lines`` is its log."""
    snap = dict({"llm_ready": True}, **flags)
    log = logger()
    ctl = night_wiring.NightControl(
        runner, logger=log,
        flags=lambda llm=True: {k: v for k, v in snap.items() if llm or k != "llm_busy"})
    ctl.flags, ctl.lines = snap, log.lines
    return ctl


def node(runner=None):
    """An AgentNode that never saw __init__: the state the night wiring reads."""
    n = AgentNode.__new__(AgentNode)
    log = logger()
    n.get_logger = lambda: log
    n.log = log
    n.body = Body()
    n.llm = FakeLLM()
    n._lock = threading.Lock()
    n._llm_ready = True
    n._closed, n._listen_until, n._turn_running, n._speaking = False, 0.0, False, False
    n._held, n._generating, n._step_turn, n._announcements = None, False, 0, []
    n._signoff, n._audio_due, n._compacting = None, 0.0, False
    n._episode_turns, n.compaction_enabled = [], True
    n._gesture_until = 0.0
    n._night_cfg = dict(night_wiring.NIGHT_PARAMS)
    n.digest_days, n.digest_max_chars = 2, 900
    n.night_ctl = night_wiring.NightControl(
        runner, flags=lambda llm=True: AgentNode._night_flags(n, llm), logger=log)
    n.night_ctl.idle_since = time.monotonic() - 5000.0
    return n


def busy(n, llm=True):
    return night_wiring.busy_reason(AgentNode._night_flags(n, llm))


# --- the job list ------------------------------------------------------------

def test_jobs_in_pass_order_with_their_caps():
    from alfie_agent.night_jobs import jobs
    got = [(j.name, j.needs_llm, j.cap_s) for j in jobs.build()]
    assert got == [("housekeeping", False, 120.0), ("measure", False, 120.0),
                   ("consolidate", True, 900.0), ("verify", True, 900.0),
                   ("apply", False, 120.0), ("digest", True, 600.0)]
    assert all(callable(j.run) for j in jobs.build())


def test_every_night_param_reaches_the_jobs(tmp_path):
    ctl = night_wiring.NightControl.build(
        {"night_state_dir": str(tmp_path / "state"), "night_max_requests": 7},
        llm=FakeLLM(), ready=lambda: True, flags=lambda llm=True: {}, logger=logger(),
        vault=tmp_path / "vault", qmd_url="http://127.0.0.1:9/query")
    cfg = ctl.runner.config
    assert set(night_wiring.NIGHT_PARAMS) <= set(cfg)
    assert cfg["night_max_requests"] == 7 and cfg["night_runs_keep_days"] == 90
    assert cfg["qmd_url"] == "http://127.0.0.1:9/query"


# --- free or busy ------------------------------------------------------------

def test_free_only_with_the_model_ready_and_nothing_going_on():
    assert night_wiring.busy_reason({"llm_ready": True}) == ""
    assert night_wiring.busy_reason({}) == "the model is not ready"
    assert night_wiring.busy_reason({"llm_ready": False}) == "the model is not ready"
    for key, _, why, _ in night_wiring._BUSY[1:]:
        assert night_wiring.busy_reason({"llm_ready": True, key: True}) == why


def test_only_the_body_rows_are_activity():
    acts = {key for key, _, _, act in night_wiring._BUSY if act}
    assert acts == {"groot", "task", "plan", "head", "gesture", "holding"}
    for key, bad, _, act in night_wiring._BUSY:
        assert night_wiring.activity({"llm_ready": True, key: bad}) is act
    assert not night_wiring.activity({"llm_ready": True})


@pytest.mark.parametrize("change, why", [
    (lambda n: setattr(n, "_llm_ready", False), "model is not ready"),
    (lambda n: setattr(n, "_listen_until", time.monotonic() + 5), "conversation is open"),
    (lambda n: setattr(n, "_turn_running", True), "conversation is open"),
    (lambda n: setattr(n, "_generating", True), "being generated"),
    (lambda n: setattr(n, "_step_turn", 7), "being generated"),
    (lambda n: setattr(n, "_announcements", ["Timer done."]), "speaking"),
    (lambda n: setattr(n, "_signoff", ("Bye!", 0.0)), "speaking"),
    (lambda n: setattr(n, "_compacting", True), "being summarized"),
    (lambda n: setattr(n, "_episode_turns", [{"role": "user"}]), "waiting to be summarized"),
    (lambda n: n.body.flags.update(groot=True), "GR00T"),
    (lambda n: n.body.flags.update(groot_maybe=True), "GR00T"),
    (lambda n: n.body.flags.update(task=True), "skill or errand"),
    (lambda n: n.body.flags.update(plan=True), "plan"),
    (lambda n: n.body.flags.update(head=True), "head"),
    (lambda n: n.body.flags.update(holding=True), "holding"),
    (lambda n: setattr(n, "_gesture_until", time.monotonic() + 5), "gesture"),
    (lambda n: setattr(n.llm, "running", True), "model is busy"),
])
def test_the_node_is_busy_for_each_of_its_own_flags(change, why):
    n = node()
    assert busy(n) == "" and n.night_ctl.free()
    change(n)
    assert why in busy(n)
    assert not n.night_ctl.free()


def test_turns_left_unsummarized_do_not_block_when_compaction_is_off():
    n = node()
    n._episode_turns, n.compaction_enabled = [{"role": "user"}], False
    assert busy(n) == ""


def test_the_pass_own_request_does_not_count_against_it_while_it_runs():
    n = node()
    n.llm.running = True
    assert busy(n, llm=False) == "" and n.night_ctl.busy(llm=False) == ""


def test_may_run_reads_trouble_as_not_free():
    n = node()
    n.body = None
    assert n.night_ctl.free() is False


# --- the model request -------------------------------------------------------

def test_ask_is_background_preemptible_and_sends_only_the_job_messages():
    llm = FakeLLM("a reply")
    ask = night_wiring.make_ask(llm, ready=lambda: True, cut_at=lambda: float("-inf"))
    msgs = [{"role": "system", "content": "You tidy notes."},
            {"role": "user", "content": "facts..."}]
    assert ask(msgs, max_tokens=300) == "a reply"
    call = llm.calls[0]
    assert call["messages"] == msgs and call["max_tokens"] == 300
    assert call["priority"] == BACKGROUND and call["preemptible"] is True
    assert "debug_config" not in call and "tools" not in call
    assert call["temperature"] == 0.0      # judged at 0, not the conversation's 0.7
    assert call["is_current"]()


def test_ask_cut_by_a_turn_or_a_stop_is_a_pause():
    llm = FakeLLM(None)
    llm.was_preempted = True
    ask = night_wiring.make_ask(llm, ready=lambda: True, cut_at=lambda: float("-inf"))
    with pytest.raises(night.Paused):
        ask([{"role": "user", "content": "x"}])


def test_a_stop_after_the_request_began_cuts_it():
    stopped = [float("-inf")]

    def reply(messages, is_current):
        assert is_current()
        stopped[0] = time.monotonic()           # a conversation opens meanwhile
        return None if not is_current() else "kept"
    ask = night_wiring.make_ask(FakeLLM(reply), ready=lambda: True, cut_at=lambda: stopped[0])
    with pytest.raises(night.Paused):
        ask([{"role": "user", "content": "x"}])


def test_nothing_is_sent_while_the_model_is_not_ready():
    llm = FakeLLM("x")
    ask = night_wiring.make_ask(llm, ready=lambda: False, cut_at=lambda: float("-inf"))
    with pytest.raises(night.Unavailable):
        ask([{"role": "user", "content": "x"}])
    assert llm.calls == []


def test_the_model_going_away_mid_request_is_unavailable_not_a_pause():
    up = [True]

    def reply(messages, is_current):
        up[0] = False
        return None
    ask = night_wiring.make_ask(FakeLLM(reply), ready=lambda: up[0], cut_at=lambda: float("-inf"))
    with pytest.raises(night.Unavailable):
        ask([{"role": "user", "content": "x"}])


def test_transport_errors_propagate_and_the_runner_calls_them_unavailable(tmp_path):
    ask = night_wiring.make_ask(FakeLLM(ConnectionError("refused")), ready=lambda: True,
                                cut_at=lambda: float("-inf"))
    with pytest.raises(ConnectionError):
        ask([{"role": "user", "content": "x"}])

    def job(ctx):
        ctx.ask([{"role": "user", "content": "x"}])
        return night.Result(summary="asked")
    r = night.Runner(tmp_path / "night", [night.Job("j", job, needs_llm=True)],
                     vault=tmp_path, ask=ask)
    rows = r.run_pass(force=True)
    assert [row["status"] for row in rows] == ["unavailable"]
    assert r.status()["jobs"]["j"]["failures"] == 0


def test_a_turn_taking_the_model_pauses_the_pass_where_it_was(tmp_path):
    llm = FakeLLM(None)
    llm.was_preempted = True
    ask = night_wiring.make_ask(llm, ready=lambda: True, cut_at=lambda: float("-inf"))
    done = []

    def first(ctx):
        done.append("first")
        return night.Result()

    def second(ctx):
        ctx.ask([{"role": "user", "content": "x"}])
        done.append("second")
        return night.Result()
    r = night.Runner(tmp_path / "night", [night.Job("a", first), night.Job("b", second,
                                                                           needs_llm=True)],
                     vault=tmp_path, ask=ask)
    rows = r.run_pass(force=True)
    assert [row["status"] for row in rows] == ["ok", "paused"]
    assert r.status()["paused_at"] == "b" and done == ["first"]


# --- the cache of known names -----------------------------------------------

def test_a_learn_or_rename_refreshes_the_roster():
    n = node()
    n._names_cache = MagicMock()
    n._call_service = lambda cli, req, what, timeout=5.0: SimpleNamespace(ok=True, message="ok")
    n._heard_utt = None
    for cli in ("enroll_cli", "face_enroll_cli", "pet_enroll_cli", "voice_rename_cli",
                "face_rename_cli", "pet_rename_cli", "voice_list_cli", "face_list_cli",
                "pet_list_cli"):
        setattr(n, cli, MagicMock())
    backend = AgentNode._people_backend(n)
    backend["enroll_voice"]("Sam")
    backend["rename_voice"]("Sam", "Samuel")
    assert n._names_cache.refresh_soon.call_count == 2
    n._call_service = lambda cli, req, what, timeout=5.0: {"error": "down"}
    backend["enroll_voice"]("Sam")
    assert n._names_cache.refresh_soon.call_count == 2


# --- idle time, tick, stop ---------------------------------------------------

def test_tick_hands_the_runner_the_idle_time():
    r = FakeRunner()
    ctl = control(r)
    ctl.idle_since = 100.0
    ctl.tick(400.0)
    assert r.ticks == [300.0]


@pytest.mark.parametrize("flag", ["head", "task", "plan", "holding", "groot", "gesture"])
def test_the_body_doing_something_is_activity(flag):
    r = FakeRunner()
    ctl = control(r, **{flag: True})
    ctl.idle_since = 100.0
    ctl.tick(400.0)
    assert r.ticks == [0.0] and ctl.idle_since == 400.0


def test_the_night_own_request_and_a_busy_model_are_not_activity():
    r = FakeRunner()
    ctl = control(r, llm_busy=True, window_open=True)
    ctl.idle_since = 100.0
    ctl.tick(400.0)
    assert r.ticks == [300.0] and ctl.idle_since == 100.0


def test_the_node_body_is_activity():
    r = FakeRunner()
    n = node(r)
    n.night_ctl.idle_since = 100.0
    n.body.flags["head"] = True
    n.night_ctl.tick(400.0)
    assert r.ticks == [0.0] and n.night_ctl.idle_since == 400.0


def test_tick_never_raises():
    r = FakeRunner()
    r.tick = MagicMock(side_effect=RuntimeError("boom"))
    ctl = control(r)
    ctl.tick(1.0)
    assert any("tick failed" in line for line in ctl.lines)


def test_a_wake_with_no_turn_is_activity():
    n = node(FakeRunner())
    n.quiet_during_groot = True
    n._open_conversation = MagicMock()
    t0 = time.monotonic()
    AgentNode.on_wake(n, SimpleNamespace(data="hey alfie"))
    assert n.night_ctl.idle_since >= t0


def test_talk_he_was_not_woken_for_is_not_activity():
    from test_hearing import hear, listening, node as hearing_node
    n = hearing_node()
    n.night_ctl = night_wiring.NightControl(FakeRunner())
    n.night_ctl.idle_since = 0.0
    hear(n, "what time is it")               # no wake word: a TV, people talking
    assert n.night_ctl.idle_since == 0.0 and n.started == []
    n = listening(hearing_node())
    n.night_ctl = night_wiring.NightControl(FakeRunner())
    n.night_ctl.idle_since = 0.0
    hear(n, "what time is it")               # in his conversation
    assert n.night_ctl.idle_since > 0.0 and n.started


def test_the_idle_timer_ticks_the_runner_even_during_a_gr00t_run():
    n = MagicMock()
    n.quiet_during_groot = True
    n.body.groot_active.return_value = True
    n._groot_quiet = lambda: AgentNode._groot_quiet(n)
    n._names_cache.stale.return_value = False
    AgentNode._on_idle_tick(n)
    n.night_ctl.tick.assert_called_once()
    n._compact.assert_not_called()
    n._names_cache.refresh_soon.assert_not_called()
    n._names_cache.stale.return_value = True
    AgentNode._on_idle_tick(n)
    n._names_cache.refresh_soon.assert_called_once()


def test_speaking_is_activity():
    n = node(FakeRunner())
    n._timeline = None
    n._episode_turns, n._unprompted_notes = [], []
    t0 = time.monotonic()
    AgentNode.on_speaking(n, SimpleNamespace(is_speaking=True))
    assert n.night_ctl.idle_since >= t0


def test_stop_cuts_the_request_in_flight_and_stops_the_runner():
    r = FakeRunner()
    r.busy = True
    ctl = control(r)
    t0 = time.monotonic()
    ctl.stop("a conversation opened")
    assert r.stops == 1 and r.stopped_at >= t0
    assert any("pass stopped (a conversation opened)" in x for x in ctl.lines)


def test_a_stop_cuts_the_built_runner_request_in_flight(tmp_path):
    """The ask NightControl.build hands the runner reads the runner's own
    stop time: a stop after the request began cuts it (a pause)."""
    holder = []

    def reply(messages, is_current):
        assert is_current()
        holder[0].stop("a conversation opened")     # meanwhile
        return None if not is_current() else "kept"
    ctl = night_wiring.NightControl.build(
        {"night_state_dir": str(tmp_path / "state")}, llm=FakeLLM(reply), ready=lambda: True,
        flags=lambda llm=True: {"llm_ready": True}, logger=logger(), vault=tmp_path / "vault")
    holder.append(ctl)
    with pytest.raises(night.Paused):
        ctl.runner._ask([{"role": "user", "content": "x"}])
    assert ctl.runner.stopped_at > float("-inf")


def test_without_night_jobs_nothing_happens_and_nothing_raises():
    ctl = night_wiring.NightControl()
    since = ctl.idle_since
    ctl.stop("x")
    ctl.active()
    ctl.tick(time.monotonic() + 9999)
    ctl.watch()
    ctl.shutdown()
    assert ctl.idle_since == since and ctl._watch_cut is False
    assert ctl.on_run(None, SimpleNamespace()).success is False
    res = ctl.on_status(None, SimpleNamespace())
    assert res.success is False and "night_enabled is false" in res.message
    bare = AgentNode.__new__(AgentNode)      # the class default: no guard needed
    assert bare.night_ctl.runner is None and bare._names_cache is None
    bare.night_ctl.stop("x")
    bare.night_ctl.active()
    bare.night_ctl.watch()
    assert AgentNode._earlier_days(node(None)) is None


def test_watch_stops_a_running_pass_on_every_tick_alfie_is_busy():
    r = FakeRunner()
    ctl = control(r)
    ctl.watch()
    assert r.stops == 0                      # not running
    r.busy = True
    ctl.watch()
    assert r.stops == 0                      # running, Alfie free
    ctl.flags["task"] = True                 # a timer started a skill
    t0 = time.monotonic()
    ctl.watch()
    ctl.watch()
    assert r.stops == 2 and r.stopped_at >= t0     # level, not one-shot
    stopped = [x for x in ctl.lines if "pass stopped" in x]
    assert len(stopped) == 1                 # logged once per reason
    r.busy = False
    ctl.watch()
    assert ctl._watch_cut is False


def test_watch_catches_a_lost_stop_and_busy_again_later_in_the_same_pass():
    r = FakeRunner()
    r.busy = True
    ctl = control(r, task=True)
    ctl.watch()                              # this stop is lost (a race at the pass start)
    ctl.flags["task"] = False
    ctl.watch()                              # free again; the pass goes on
    assert ctl._watch_cut is False
    ctl.flags["groot"] = True                # ab_trial starts a GR00T run mid-request
    cut_before = r.stopped_at
    ctl.watch()
    assert r.stops == 2 and r.stopped_at > cut_before
    assert sum("GR00T" in x for x in ctl.lines) == 1


def test_watch_does_not_count_the_pass_own_request():
    r = FakeRunner()
    r.busy = True
    ctl = control(r, llm_busy=True)
    ctl.watch()
    assert r.stops == 0


def test_watch_costs_one_check_when_no_pass_runs():
    r = FakeRunner()
    ctl = control(r)
    ctl._flags = MagicMock(side_effect=AssertionError("asked"))
    ctl.watch()
    assert r.stops == 0


def test_the_node_watch_stops_the_pass_for_its_own_flags():
    r = FakeRunner()
    r.busy = True
    n = node(r)
    n.body.flags["task"] = True
    n.night_ctl.watch()
    assert r.stops == 1


def test_a_plan_start_stops_the_pass():
    r = FakeRunner()
    n = node(r)
    n._estopped = False
    n._active_who, n._active_text = None, "go and look"
    n.body.plan_running = lambda: False
    n.body.here = lambda: None
    n._work_through = lambda plan: None
    AgentNode._start_plan(n, ["go to the kitchen", "come back"])
    assert r.stops == 1


def test_a_reflex_gesture_is_under_way_for_a_while():
    r = FakeRunner()
    n = node(r)
    AgentNode._reflex_gesture(n, "wave")
    assert n.body.gestured == "wave" and r.stops == 1
    assert "gesture" in busy(n)


# --- the services ------------------------------------------------------------

def test_run_refuses_when_busy_or_running_and_starts_when_free():
    r = FakeRunner()
    n = node(r)
    n._listen_until = time.monotonic() + 5
    res = n.night_ctl.on_run(None, SimpleNamespace())
    assert res.success is False and "conversation is open" in res.message
    n._listen_until = 0.0
    n._llm_ready = False
    res = n.night_ctl.on_run(None, SimpleNamespace())
    assert res.success is False and "model is not ready" in res.message
    n._llm_ready = True
    r.busy = True
    res = n.night_ctl.on_run(None, SimpleNamespace())
    assert res.success is False and "already running" in res.message
    r.busy = False
    res = n.night_ctl.on_run(None, SimpleNamespace())
    assert res.success is True and res.message == "started"
    assert r.passes == [True]


def test_run_answers_at_once_and_the_pass_runs_on_its_thread(tmp_path):
    gate, started = threading.Event(), threading.Event()

    def waits(ctx):
        started.set()
        gate.wait(5)
        return night.Result()
    r = night.Runner(tmp_path / "night", [night.Job("waits", waits)], vault=tmp_path)
    ctl = control(r)
    r._may_run, r._log = ctl.free, ctl.log
    res = ctl.on_run(None, SimpleNamespace())
    assert res.success is True and started.wait(5) and r.running()
    res = ctl.on_run(None, SimpleNamespace())
    assert res.success is False and "already running" in res.message
    gate.set()
    r.join(5)
    assert not r.running()
    assert any("pass by hand ended, 1 run row(s)" in x for x in ctl.lines)


def test_run_never_raises_into_the_executor():
    r = FakeRunner()
    r.running = MagicMock(side_effect=RuntimeError("boom"))
    ctl = control(r)
    res = ctl.on_run(None, SimpleNamespace())
    assert res.success is False and "boom" in res.message


def test_status_is_the_runner_status_as_json():
    r = FakeRunner()
    n = node(r)
    res = n.night_ctl.on_status(None, SimpleNamespace())
    data = json.loads(res.message)
    assert res.success and data["night"] == "2026-12-18" and data["busy"] is None
    assert data["idle_s"] >= 5000 and data["mode"] == "plan"


def test_status_keeps_its_keys(tmp_path):
    r = night.Runner(tmp_path / "night", [], vault=tmp_path)
    data = json.loads(control(r).on_status(None, SimpleNamespace()).message)
    assert set(data) == {"night", "running", "finished", "paused_at", "done", "notes", "jobs",
                         "disabled", "idle_s", "busy", "mode"}


def test_shutdown_stops_and_joins():
    r = FakeRunner()
    r.join = MagicMock()
    n = node(r)
    import rclpy.node
    orig = rclpy.node.Node.destroy_node
    rclpy.node.Node.destroy_node = lambda self: None
    try:
        AgentNode.destroy_node(n)
    finally:
        rclpy.node.Node.destroy_node = orig
    assert r.stops == 1 and r.join.call_args.args == (2.0,)


def test_a_runner_that_cannot_be_built_leaves_the_node_without_night_jobs(tmp_path):
    n = node()
    n.vault_root = str(tmp_path / "vault")
    n._night_cfg = dict(night_wiring.NIGHT_PARAMS, night_state_dir=str(tmp_path / "state"),
                        night_window_start_hour=22, night_window_end_hour=4)
    n.convlog = SimpleNamespace(root=None)
    n.create_service = MagicMock()
    AgentNode._setup_night(n, None)
    assert n.night_ctl.runner is None and not n.create_service.called
    line = n.log.lines[-1]
    assert line.startswith("night jobs not started") and "22:00-4:00 would never open" in line


# --- the earlier-days section ------------------------------------------------

def _digest(vault_root, day, body):
    path = vault_root / memory.DIGESTS_DIR / f"{day.isoformat()}.md"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(digest.format_digest_note(day, body, 3, datetime.now().astimezone()))


def test_earlier_days_with_the_overnight_line(v):
    today = datetime.now().astimezone().date()
    _digest(v, today - timedelta(days=1), "Alan and Alfie tested the gripper.")
    r = FakeRunner()
    r.line = "retired 3 facts"
    text = AgentNode._earlier_days(node(r))
    assert "Alan and Alfie tested the gripper." in text
    assert "retired 3 facts" in text
    assert AgentNode._earlier_days(node(None)) is None


def _open_node(v, runner):
    n = node(runner)
    n._soul, n._tool_specs, n._gestures, n.side_talk_pass = "SOUL", [], set(), True
    n.system_prompt = prompt_builder.build_system_prompt("SOUL", [], gestures=[],
                                                         passing=True)
    n.recent_window_min, n.recent_max_items = 30, 5
    n.followup_window_s, n._wake_time, n._wake_fresh = 6.0, 0.0, False
    n._quiet_until, n._unprompted_notes, n._episode_model_groups = 0.0, [], []
    n._episode_untrusted, n._lost = False, 0
    n.llm_vision = n.warm_episode = n.ambient_enabled = False
    n.detection_pub = MagicMock()
    n.roster, n.prefetcher, n.convlog = Roster(carry_s=45.0), MagicMock(), MagicMock()
    return n


def test_a_conversation_opens_with_earlier_days_and_stops_the_pass(v):
    today = datetime.now().astimezone().date()
    _digest(v, today - timedelta(days=1), "Danny asked Alfie about the weather.")
    r = FakeRunner()
    r.busy = True
    n = _open_node(v, r)
    assert AgentNode._open_conversation(n, "wake 'alfie'") is True
    prompt = n._episode_system_prompt
    assert "# Earlier days" in prompt and "Danny asked Alfie about the weather." in prompt
    assert prompt.startswith(n.system_prompt)
    assert r.stops == 1
    loaded = n.convlog.open.call_args.kwargs["loaded"]
    assert "earlier days" in loaded


def test_without_night_jobs_the_conversation_prompt_is_as_before(v):
    today = datetime.now().astimezone().date()
    _digest(v, today - timedelta(days=1), "Danny asked Alfie about the weather.")
    n = _open_node(v, None)
    AgentNode._open_conversation(n, "wake 'alfie'")
    assert "# Earlier days" not in n._episode_system_prompt


def test_the_pinned_prompt_is_the_same_bytes_with_earlier_days():
    tools = [{"name": "t", "description": "d", "parameters": {"type": "object"}}]
    base = prompt_builder.build_system_prompt("SOUL", tools, gestures=["wave"], passing=True)
    plain = prompt_builder.build_system_prompt("SOUL", tools, gestures=["wave"], passing=True,
                                               profile="- likes tea",
                                               recent_memory="- 5 min ago: hi")
    full = prompt_builder.build_system_prompt("SOUL", tools, gestures=["wave"], passing=True,
                                              profile="- likes tea",
                                              recent_memory="- 5 min ago: hi",
                                              earlier_days="- Tuesday: a day")
    assert full.startswith(base + "\n\n# Memory")
    assert plain.startswith(base) and full.startswith(base)
    assert prompt_builder.build_system_prompt("SOUL", tools, gestures=["wave"], passing=True,
                                              earlier_days=None) == base
    assert prompt_builder.build_system_prompt("SOUL", tools, gestures=["wave"], passing=True,
                                              earlier_days="  ") == base
    i, j, k = (full.index("# Memory"), full.index("# Earlier days"),
               full.index("# Recent context"))
    assert i < j < k and full.endswith("- 5 min ago: hi")


# --- the summarizer's names --------------------------------------------------

def test_summarizer_is_told_the_names_on_file():
    llm = FakeLLM('{"summary": "x", "facts": []}')
    turns = [{"role": "user", "content": "hi"}, {"role": "assistant", "content": "hello"}]
    harness.summarize(turns, llm, names=["Alan", "Danny", "Lisa"])
    text = llm.calls[0]["messages"][1]["content"]
    assert ("People and things Alfie already knows by name: Alan, Danny, Lisa. When the "
            "conversation is about one of them, spell the name exactly like this. Someone "
            "else keeps the name as it was said.") in text
    assert "sounds like" not in text
    llm2 = FakeLLM('{"summary": "x", "facts": []}')
    harness.summarize(turns, llm2)
    harness.summarize(turns, llm2, names=[])
    assert llm2.calls[0]["messages"] == llm2.calls[1]["messages"]
    assert "knows by name" not in llm2.calls[0]["messages"][1]["content"]


def test_the_node_summary_carries_the_known_names(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    n = node()
    n.llm = FakeLLM('{"summary": "x", "facts": []}')
    AgentNode._summarize(n, [{"role": "user", "content": "hi"}], ["Alan"])
    assert "knows by name: Alan." in n.llm.calls[0]["messages"][1]["content"]


# --- aliases on the read side ------------------------------------------------

def test_fact_get_and_prefetch_find_facts_through_an_alias(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    assert facts.resolve_entity("Allen") is None
    assert entities.add_alias("Allen", "Alan", kind="person")
    assert facts.resolve_entity("allen") == "Alan"
    got = facts.call_tool("fact_get", {"entity": "Allen"})
    assert got["entity"] == "Alan" and got["facts"][0]["fact"] == "Alan likes Diet Coke."
    assert facts.resolve_entity("he") is None


def test_the_prefetch_finds_facts_through_an_alias(v):
    from alfie_agent import prefetch
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    entities.add_alias("Allen", "Alan", kind="person")
    block, _ = prefetch.Prefetcher().build("what soda does Allen like best")
    assert "Alan (preference): Alan likes Diet Coke." in block


def test_resolve_entity_parses_the_table_only_when_it_changes(v, monkeypatch):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    entities.add_alias("Allen", "Alan")
    calls = []
    real = entities.yaml.safe_load
    monkeypatch.setattr(entities.yaml, "safe_load", lambda t: calls.append(1) or real(t))
    for _ in range(50):
        assert facts.resolve_entity("Allen") == "Alan"
    assert len(calls) <= 1


def test_an_unreadable_table_is_no_error_on_the_read_side(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    (v / entities.ENTITIES_PATH).write_text("entities: [unclosed\n")
    assert facts.resolve_entity("Allen") is None
    assert facts.resolve_entity("alan") == "Alan"


# --- nothing at night speaks, publishes or moves -----------------------------

def test_a_whole_pass_through_the_node_touches_no_speech_and_no_motion(v, tmp_path):
    """The real job list, the real runner, built by the node's own
    _setup_night, on a tmp vault with facts and an episode note; the model is
    a fake. Every publisher and the body are mocks that record any use."""
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke.", "Alan likes tea."])
    yday = datetime.now().astimezone() - timedelta(days=1)
    ep = v / "memory" / "episodes" / f"{yday.strftime('%Y-%m-%d-%H%M%S')}.md"
    ep.parent.mkdir(parents=True, exist_ok=True)
    ep.write_text(memory.format_episode_note(yday, "Alan asked Alfie to water the plants.", []))
    n = node()
    n.vault_root = str(v)
    n._night_cfg = dict(night_wiring.NIGHT_PARAMS, night_state_dir=str(tmp_path / "state"))
    n.convlog = SimpleNamespace(root=None)
    n.create_service = MagicMock()
    n.llm = FakeLLM("Alan asked Alfie to water the plants.")
    body = MagicMock()
    for q in ("groot_active", "groot_maybe_active", "task_running", "plan_running",
              "head_moving", "holding", "busy"):
        getattr(body, q).return_value = False
    n.body = body
    pubs = {name: MagicMock() for name in ("speech_pub", "tts_stop_pub", "tts_pause_pub",
                                           "detection_pub", "generating_pub", "open_pub",
                                           "activity_pub")}
    for name, pub in pubs.items():
        setattr(n, name, pub)
    AgentNode._setup_night(n, "http://127.0.0.1:9/query")
    assert n.night_ctl.runner is not None
    assert [c.args[1] for c in n.create_service.call_args_list] == ["night/run", "night/status"]
    rows = n.night_ctl.runner.run_pass(force=True)
    assert [r["job"] for r in rows] == ["housekeeping", "measure", "consolidate", "verify",
                                        "apply", "digest"]
    assert n.llm.calls                       # the model jobs did ask
    for pub in pubs.values():
        assert pub.method_calls == []
    asked = {c[0] for c in body.method_calls}
    assert asked <= {"groot_active", "groot_maybe_active", "task_running", "plan_running",
                     "head_moving", "holding", "busy"}
    for call in n.llm.calls:
        assert call["priority"] == BACKGROUND and call["preemptible"] is True
        assert all(m["role"] in ("system", "user", "assistant") for m in call["messages"])
        assert not any("<tools>" in str(m.get("content")) for m in call["messages"])
