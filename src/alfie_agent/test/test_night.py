"""night.Runner: when a pass is due, the order it runs the jobs in, pausing
and going on, failure counting, the output check and its files. Fake jobs and
a fake clock on tmp_path; no model, no ROS."""
import fcntl
import json
import os
import threading
import time
from datetime import datetime, timedelta, timezone

import pytest

from alfie_agent import night
from alfie_agent.night import FAILED, Job, OutOfTime, Paused, Result, Runner, Unavailable

ZONE = timezone(timedelta(hours=-8))


class Clock:
    """A settable, aware local clock."""

    def __init__(self, *args):
        self.t = datetime(*args, tzinfo=ZONE)

    def __call__(self):
        return self.t

    def advance(self, **kw):
        self.t += timedelta(**kw)


def job(name, calls, result=None, **kw):
    """A job that notes it ran and returns ``result`` (ok by default)."""
    def run(ctx):
        calls.append(name)
        return result if result is not None else Result(summary=f"{name} done")
    return Job(name, run, **kw)


def make(tmp_path, jobs, clock=None, **kw):
    logs = []
    kw.setdefault("log", logs.append)
    r = Runner(tmp_path / "night", jobs, vault=tmp_path / "vault",
               clock=clock or Clock(2026, 12, 18, 2, 0), **kw)
    r.logs = logs
    return r


def rows(tmp_path):
    path = tmp_path / "night" / "runs.jsonl"
    return [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []


def state(tmp_path):
    return json.loads((tmp_path / "night" / "state.json").read_text())


# -- when a pass is due ------------------------------------------------------

@pytest.mark.parametrize("hour,idle,free,want", [
    (2, 1300, True, True),          # inside the window, idle 20 min
    (2, 600, True, False),          # inside the window, not idle long enough
    (2, 1300, False, False),        # Alfie busy
    (4, 1300, True, True),
    (5, 1300, True, False),         # after the window: catch-up needs 30 min
    (14, 1900, True, True),
    (23, 1900, False, False),
    (0, 99999, True, False),        # before the window: wait for it
])
def test_due_table(tmp_path, hour, idle, free, want):
    r = make(tmp_path, [], clock=Clock(2026, 12, 18, hour, 30), may_run=lambda: free)
    assert r.due(idle) is want


def test_not_due_again_after_a_finished_pass_until_the_next_date(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    calls = []
    r = make(tmp_path, [job("a", calls)], clock=clock)
    assert r.due(1300)
    r.run_pass()
    assert calls == ["a"]
    assert not r.due(99999)
    clock.advance(hours=12)             # 14:00 same date: still done
    assert not r.due(99999)
    r.run_pass()                        # a pass that is not forced does nothing either
    assert calls == ["a"]
    clock.advance(hours=12)             # 02:00 the next date
    assert r.due(1300)


def test_jobs_run_in_order_with_one_row_each(tmp_path):
    calls = []
    r = make(tmp_path, [job("measure", calls), job("housekeeping", calls),
                        job("digest", calls)])
    got = r.run_pass()
    assert calls == ["measure", "housekeeping", "digest"]
    assert [x["job"] for x in got] == calls
    assert [x["job"] for x in rows(tmp_path)] == calls
    assert {x["status"] for x in rows(tmp_path)} == {"ok"}
    row = rows(tmp_path)[0]
    assert set(row) == {"t", "night", "job", "status", "s", "summary", "outputs", "error"}
    assert row["night"] == "2026-12-18" and row["summary"] == "measure done"
    s = state(tmp_path)
    assert s["pass"]["finished"] and s["pass"]["done"] == calls
    assert s["jobs"]["measure"]["last_ok"] and s["jobs"]["measure"]["failures"] == 0


# -- pausing and going on ------------------------------------------------------

def test_a_cut_request_pauses_the_pass_and_it_goes_on_at_that_job(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    calls, cut = [], [True]

    def ask(messages, max_tokens=512):
        if cut and cut.pop():
            raise Paused()
        return "keep"

    def asking(ctx):
        calls.append("ask")
        ctx.state["cursor"] = ctx.state.get("cursor", 0) + 1
        ctx.ask([{"role": "user", "content": "x"}])
        return Result(report="retired 2 facts")

    r = make(tmp_path, [job("a", calls), Job("ask", asking, needs_llm=True), job("c", calls)],
             clock=clock, ask=ask)
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [("a", "ok"), ("ask", "paused")]
    s = state(tmp_path)
    assert s["pass"]["paused_at"] == "ask" and not s["pass"]["finished"]
    assert s["jobs"]["ask"]["failures"] == 0
    assert s["jobs"]["ask"]["state"] == {"cursor": 1}       # kept although it paused

    clock.advance(hours=8)              # 10:00, a resumed pass may go on at any hour
    assert not Runner(tmp_path / "night", [], vault=tmp_path, clock=clock).due(100)
    assert r.due(400)
    got = r.run_pass()
    assert calls == ["a", "ask", "ask", "c"]                # a is not run again
    assert [(x["job"], x["status"]) for x in got] == [("ask", "ok"), ("c", "ok")]
    s = state(tmp_path)
    assert s["pass"]["finished"] and s["jobs"]["ask"]["state"] == {"cursor": 2}
    assert r.overnight_line() == "retired 2 facts"


def test_a_pause_waits_before_it_resumes(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)

    def ask(messages, max_tokens=512):
        raise Paused()

    r = make(tmp_path, [Job("ask", lambda ctx: ctx.ask([]) and Result())], clock=clock, ask=ask)
    r.run_pass()
    assert not r.due(99999)             # not straight back into the slot it just gave up
    clock.advance(minutes=6)
    assert r.due(400)


def test_stop_pauses_at_the_next_ask(tmp_path):
    asked = []

    def ask(messages, max_tokens=512):
        asked.append(messages)
        return "fine"

    r = None

    def asking(ctx):
        ctx.ask(["first"])
        r.stop()                        # a conversation opens
        ctx.ask(["second"])
        return Result()

    calls = []
    r = make(tmp_path, [Job("ask", asking, needs_llm=True), job("b", calls)], ask=ask)
    got = r.run_pass()
    assert asked == [["first"]]
    assert [(x["job"], x["status"]) for x in got] == [("ask", "paused")]
    assert calls == []


def test_stop_between_jobs_lets_a_model_free_job_finish_and_starts_no_more(tmp_path):
    calls = []
    r = None

    def quick(ctx):
        calls.append("quick")
        r.stop()
        return Result()

    r = make(tmp_path, [Job("quick", quick), job("b", calls)])
    got = r.run_pass()
    assert calls == ["quick"] and [x["status"] for x in got] == ["ok"]
    assert state(tmp_path)["pass"]["paused_at"] == "b"


def test_a_busy_alfie_pauses_the_pass_before_the_next_job(tmp_path):
    free = [True]
    calls = []

    def first(ctx):
        free[0] = False
        return Result()

    r = make(tmp_path, [Job("first", first), job("b", calls)], may_run=lambda: free[0])
    r.run_pass()
    assert calls == [] and state(tmp_path)["pass"]["paused_at"] == "b"


def test_unavailable_ends_the_pass_without_a_failure(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    calls = []

    def ask(messages, max_tokens=512):
        return "   "                    # an empty reply is not an answer

    r = make(tmp_path, [Job("ask", lambda ctx: ctx.ask([]) and Result(), needs_llm=True),
                        job("b", calls)], clock=clock, ask=ask)
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [("ask", "unavailable")]
    assert got[0]["error"] == "empty reply"
    assert calls == []
    s = state(tmp_path)
    assert s["jobs"]["ask"]["failures"] == 0 and s["pass"]["paused_at"] == "ask"
    clock.advance(minutes=10)
    assert not r.due(99999)             # an unreachable model is not asked every second
    clock.advance(minutes=25)
    assert r.due(400)


def test_a_transport_error_is_the_model_being_down_not_a_failure(tmp_path):
    def ask(messages, max_tokens=512):
        raise ConnectionError("refused")
    r = make(tmp_path, [Job("ask", lambda ctx: ctx.ask([]) and Result(), needs_llm=True)],
             ask=ask)
    got = r.run_pass()
    assert got[0]["status"] == "unavailable" and "refused" in got[0]["error"]
    assert state(tmp_path)["jobs"]["ask"]["failures"] == 0


def test_a_model_job_is_skipped_when_there_is_no_model(tmp_path):
    calls = []
    r = make(tmp_path, [job("needs", calls, needs_llm=True), job("b", calls)])
    got = r.run_pass()
    assert [x["status"] for x in got] == ["skipped", "ok"] and calls == ["b"]


def test_out_of_time_records_partial_and_the_pass_goes_on(tmp_path):
    calls = []

    def slow(ctx):
        ctx.state["cursor"] = 7
        ctx.ask([])                     # cap 0: the cap has run out
        return Result()

    r = make(tmp_path, [Job("slow", slow, needs_llm=True, cap_s=0.0), job("b", calls)],
             ask=lambda m, max_tokens=512: "x")
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [("slow", "partial"), ("b", "ok")]
    s = state(tmp_path)
    assert s["jobs"]["slow"]["failures"] == 0 and s["jobs"]["slow"]["last_ok"] is None
    assert s["jobs"]["slow"]["state"] == {"cursor": 7}
    assert s["pass"]["finished"]


def test_a_partial_result_is_a_success_with_more_to_do(tmp_path):
    r = make(tmp_path, [job("a", [], Result(partial=True, report="3 of 9"))])
    assert [x["status"] for x in r.run_pass()] == ["partial"]
    assert state(tmp_path)["jobs"]["a"]["last_ok"]


def test_a_job_raising_outoftime_itself_is_partial(tmp_path):
    def run(ctx):
        raise OutOfTime()
    r = make(tmp_path, [Job("a", run)])
    assert [x["status"] for x in r.run_pass()] == ["partial"]


# -- failures ------------------------------------------------------------------

def test_three_failures_in_a_row_turn_a_job_off(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    calls = []

    def broken(ctx):
        calls.append("broken")
        raise RuntimeError("boom")

    def make_runner():
        return make(tmp_path, [Job("broken", broken), job("b", calls)], clock=clock)

    for night_no in range(3):
        got = make_runner().run_pass()
        assert got[0]["status"] == "failed" and "boom" in got[0]["error"]
        clock.advance(days=1)
    assert [x["status"] for x in got] == ["failed", "disabled", "ok"]
    s = state(tmp_path)
    assert s["jobs"]["broken"]["failures"] == 3 and s["jobs"]["broken"]["disabled"]
    assert "broken turned off after 3 failures" in json.loads(
        (tmp_path / "night" / "overnight.json").read_text())["line"]

    r = make_runner()
    got = r.run_pass()
    assert calls.count("broken") == 3 and [x["job"] for x in got] == ["b"]
    assert r.status()["disabled"] == ["broken"]
    assert not any(x["status"] == "disabled" for x in got)     # one disabled row only

    s = state(tmp_path)                 # reset by hand: it runs again
    s["jobs"]["broken"]["failures"] = 0
    (tmp_path / "night" / "state.json").write_text(json.dumps(s))
    clock.advance(days=1)
    make_runner().run_pass()
    assert calls.count("broken") == 4


def test_a_success_resets_the_failure_count(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    results = [Result(status=FAILED), Result(status=FAILED), Result(), Result(status=FAILED)]

    def flaky(ctx):
        return results.pop(0)

    for _ in range(4):
        make(tmp_path, [Job("flaky", flaky)], clock=clock).run_pass(force=True)
    assert state(tmp_path)["jobs"]["flaky"]["failures"] == 1


def test_force_skips_a_disabled_job(tmp_path):
    calls = []
    r = make(tmp_path, [job("a", calls)])
    (tmp_path / "night" / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {"a": {"failures": 3}}}))
    r = make(tmp_path, [job("a", calls)])
    r.run_pass(force=True)
    assert calls == []


def test_an_odd_return_or_status_is_a_failure(tmp_path):
    r = make(tmp_path, [Job("none", lambda ctx: None),
                        Job("odd", lambda ctx: Result(status="done"))])
    got = r.run_pass()
    assert [x["status"] for x in got] == ["failed", "failed"]
    assert "not a Result" in got[0]["error"] and "unknown status" in got[1]["error"]


def test_the_row_is_written_whatever_ends_the_job(tmp_path):
    def run(ctx):
        raise SystemExit(1)
    r = make(tmp_path, [Job("exits", run)])
    with pytest.raises(SystemExit):
        r.run_pass()
    assert [(x["job"], x["status"]) for x in rows(tmp_path)] == [("exits", "failed")]
    assert not r.running()


def test_a_process_that_died_inside_a_job_counts_a_failure(tmp_path):
    calls = []
    r = make(tmp_path, [job("a", calls)])
    (tmp_path / "night" / "state.json").write_text(json.dumps(
        {"pass": {"night": "2026-12-18", "started": "x", "done": [], "finished": False,
                  "paused_at": None, "running": "a"}, "jobs": {}}))
    r = make(tmp_path, [job("a", calls)])
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [("a", "failed"), ("a", "ok")]
    assert state(tmp_path)["jobs"]["a"]["failures"] == 0     # the rerun succeeded


# -- the output check ----------------------------------------------------------

def _writer(path, content="x", mtime=None):
    def run(ctx):
        if content is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
            if mtime is not None:
                os.utime(path, (mtime, mtime))
        return Result(outputs=[str(path)])
    return run


@pytest.mark.parametrize("content,age,want,why", [
    ("digest", None, "ok", ""),
    (None, None, "failed", "output missing"),
    ("", None, "failed", "output empty"),
    ("old", 3600, "failed", "not written this run"),
])
def test_output_check(tmp_path, content, age, want, why):
    out = tmp_path / "vault" / "memory" / "digests" / "2026-12-17.md"
    mtime = time.time() - age if age else None
    r = make(tmp_path, [Job("digest", _writer(out, content, mtime))])
    got = r.run_pass()[0]
    assert got["status"] == want and why in got["error"]
    assert state(tmp_path)["jobs"]["digest"]["failures"] == (0 if want == "ok" else 1)


def test_a_relative_output_is_under_the_vault(tmp_path):
    def run(ctx):
        (ctx.vault / "memory").mkdir(parents=True)
        (ctx.vault / "memory" / "entities.yaml").write_text("entities: {}\n")
        return Result(outputs=["memory/entities.yaml"])
    assert make(tmp_path, [Job("e", run)]).run_pass()[0]["status"] == "ok"


# -- files ---------------------------------------------------------------------

def test_state_is_kept_across_a_restart(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)

    def counting(ctx):
        ctx.state["n"] = ctx.state.get("n", 0) + 1
        return Result()

    make(tmp_path, [Job("count", counting)], clock=clock).run_pass()
    r = make(tmp_path, [Job("count", counting)], clock=clock)
    assert not r.due(99999)             # the new process knows tonight is done
    assert r.status()["finished"] and r.status()["night"] == "2026-12-18"
    clock.advance(days=1)
    r.run_pass()
    assert state(tmp_path)["jobs"]["count"]["state"] == {"n": 2}


def test_a_corrupt_state_file_is_moved_aside_and_said(tmp_path):
    (tmp_path / "night").mkdir()
    (tmp_path / "night" / "state.json").write_text('{"pass": {"night": "2026-12-18"')
    calls = []
    r = make(tmp_path, [job("a", calls)])
    aside = list((tmp_path / "night").glob("state.json.corrupt-*"))
    assert len(aside) == 1 and aside[0].read_text().startswith('{"pass"')
    assert any("corrupt" in m and "ERROR" in m for m in r.logs)
    r.run_pass()
    assert calls == ["a"] and state(tmp_path)["pass"]["finished"]


def test_a_state_file_of_the_wrong_shape_is_corrupt_too(tmp_path):
    (tmp_path / "night").mkdir()
    (tmp_path / "night" / "state.json").write_text('{"pass": [], "jobs": {}}')
    make(tmp_path, [])
    assert list((tmp_path / "night").glob("state.json.corrupt-*"))


def test_a_job_state_that_is_not_json_keeps_the_old_one(tmp_path):
    def bad(ctx):
        ctx.state["ok"] = 1
        ctx.state["seen"] = {1, 2}
        return Result()
    r = make(tmp_path, [Job("bad", bad)])
    r.run_pass()
    assert state(tmp_path)["jobs"]["bad"]["state"] == {}
    assert any("not JSON" in m for m in r.logs)


def test_a_second_runner_on_the_same_dir_does_not_run(tmp_path):
    calls = []
    other = make(tmp_path, [job("a", calls)])
    held = other._take_lock()
    try:
        r = make(tmp_path, [job("a", calls)])
        assert r.run_pass(force=True) == [] and calls == []
        assert not r.tick(99999)        # and tick leaves it a while
    finally:
        fcntl.flock(held.fileno(), fcntl.LOCK_UN)
        held.close()
    r.run_pass(force=True)
    assert calls == ["a"]


def test_tick_runs_one_pass_on_its_own_thread(tmp_path):
    gate, started = threading.Event(), threading.Event()

    def waits(ctx):
        started.set()
        gate.wait(5)
        return Result()

    r = make(tmp_path, [Job("waits", waits)])
    assert r.tick(1300)
    assert started.wait(5) and r.running()
    assert not r.tick(1300)             # never a second pass beside the first
    assert r.run_pass(force=True) == []
    gate.set()
    r.join(5)
    assert not r.running() and len(rows(tmp_path)) == 1
    assert not r.tick(99999)            # finished for tonight


def test_tick_never_raises(tmp_path):
    def boom(*a, **k):
        raise RuntimeError("boom")

    r = make(tmp_path, [], may_run=boom)
    assert r.tick(99999) is False
    r = make(tmp_path, [], clock=boom)
    assert r.tick(99999) is False
    assert r.status()
    assert r.overnight_line() == ""
    r = make(tmp_path, [Job("a", boom)], log=boom)
    assert r.tick(1300) is True
    r.join(5)
    assert not r.running()


def test_overnight_line_is_for_today_only(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    r = make(tmp_path, [job("a", [], Result(report="retired 12 facts")),
                        job("b", [], Result(report="")),
                        job("c", [], Result(report="4 items wait for review"))], clock=clock)
    assert r.overnight_line() == ""
    r.run_pass()
    data = json.loads((tmp_path / "night" / "overnight.json").read_text())
    assert data == {"night": "2026-12-18",
                    "line": "retired 12 facts; 4 items wait for review"}
    clock.advance(hours=6)
    assert r.overnight_line() == "retired 12 facts; 4 items wait for review"
    clock.advance(days=1)
    assert r.overnight_line() == ""


def test_overnight_line_is_cut_to_200_characters(tmp_path):
    r = make(tmp_path, [job(f"j{i}", [], Result(report="x" * 60)) for i in range(5)])
    r.run_pass()
    line = r.overnight_line()
    assert len(line) <= night.OVERNIGHT_MAX and line.endswith("...")


def test_overnight_line_waits_for_the_pass_to_finish(tmp_path):
    def ask(messages, max_tokens=512):
        raise Unavailable("down")
    r = make(tmp_path, [job("a", [], Result(report="1 thing")),
                        Job("b", lambda ctx: ctx.ask([]) and Result(), needs_llm=True)],
             ask=ask)
    r.run_pass()
    assert r.overnight_line() == ""


def test_force_runs_again_on_a_date_already_done(tmp_path):
    calls = []
    r = make(tmp_path, [job("a", calls)], clock=Clock(2026, 12, 18, 14, 0))
    r.run_pass(force=True)
    r.run_pass(force=True)
    assert calls == ["a", "a"]


def test_status_reports_each_job(tmp_path):
    r = make(tmp_path, [job("a", []), job("b", [], Result(status=FAILED))])
    r.run_pass()
    st = r.status()
    assert st["night"] == "2026-12-18" and st["running"] is False and st["finished"]
    assert st["jobs"]["a"]["last_ok"] and st["jobs"]["b"]["failures"] == 1
    assert st["disabled"] == []
    json.dumps(st)


def test_rows_survive_a_trim_by_another_job(tmp_path):
    def trim(ctx):
        (ctx.state_dir / "runs.jsonl").write_text("")
        return Result()
    r = make(tmp_path, [job("a", []), Job("trim", trim), job("c", [])])
    r.run_pass()
    assert [x["job"] for x in rows(tmp_path)] == ["trim", "c"]
    assert not list((tmp_path / "night").glob(".*"))         # no temp files left


# -- a model that cannot answer one job ------------------------------------------

def _model_job(calls):
    def run(ctx):
        calls.append("ask")
        ctx.ask([{"role": "user", "content": "x"}])
        return Result(report="asked")
    return Job("ask", run, needs_llm=True)


def _broken_raise(messages, max_tokens=512):
    raise RuntimeError("400 bad request")


def _broken_blank(messages, max_tokens=512):
    return ""


@pytest.mark.parametrize("ask", [_broken_raise, _broken_blank])
def test_a_request_never_answered_is_charged_on_the_third_try_and_the_pass_goes_on(
        tmp_path, ask):
    clock = Clock(2026, 12, 18, 2, 0)
    calls = []
    r = make(tmp_path, [_model_job(calls), job("after", calls)], clock=clock, ask=ask)
    for _ in range(2):
        got = r.run_pass()
        assert [x["status"] for x in got] == ["unavailable"] and "after" not in calls
        assert state(tmp_path)["jobs"]["ask"]["failures"] == 0
        assert not r.due(99999)         # the 30-minute wait stands
        clock.advance(minutes=31)
        assert r.due(400)
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [
        ("ask", "unavailable"), ("ask", "failed"), ("after", "ok")]
    assert "3 times in a row" in got[1]["summary"]
    assert calls == ["ask", "ask", "ask", "after"]
    s = state(tmp_path)
    assert s["pass"]["finished"] and "ask" in s["pass"]["done"]
    assert s["jobs"]["ask"]["failures"] == 1 and s["jobs"]["ask"]["unavailable"] == 0
    assert not r.due(99999)
    assert any("did not answer" in m and "WARNING" in m for m in r.logs)


def test_three_nights_of_no_answer_turn_the_job_off(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    for _ in range(3):
        for _ in range(3):
            make(tmp_path, [_model_job([])], clock=clock, ask=_broken_raise).run_pass()
            clock.advance(minutes=31)
        clock.advance(days=1)
    s = state(tmp_path)
    assert s["jobs"]["ask"]["failures"] == 3 and s["jobs"]["ask"]["disabled"]
    assert "ask turned off after 3 failures" in json.loads(
        (tmp_path / "night" / "overnight.json").read_text())["line"]


def test_a_model_back_after_one_outage_resumes_with_no_charge(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    down = [True]

    def ask(messages, max_tokens=512):
        if down[0]:
            raise Unavailable("the model is not ready")
        return "fine"

    calls = []
    r = make(tmp_path, [_model_job(calls), job("after", calls)], clock=clock, ask=ask)
    r.run_pass()
    assert state(tmp_path)["jobs"]["ask"]["unavailable"] == 1
    down[0] = False
    clock.advance(minutes=31)
    got = r.run_pass()
    assert [(x["job"], x["status"]) for x in got] == [("ask", "ok"), ("after", "ok")]
    s = state(tmp_path)
    assert s["jobs"]["ask"]["failures"] == 0 and s["jobs"]["ask"]["unavailable"] == 0


def test_the_no_answer_count_survives_a_restart_and_a_new_date(tmp_path):
    clock = Clock(2026, 12, 18, 4, 0)
    calls = []

    def runner():
        return make(tmp_path, [_model_job(calls), job("after", calls)], clock=clock,
                    ask=_broken_raise)

    runner().run_pass()
    clock.advance(minutes=31)
    runner().run_pass()
    assert state(tmp_path)["jobs"]["ask"]["unavailable"] == 2
    clock.advance(days=1)               # 04:31 next date: yesterday's pass is closed
    r = runner()
    got = r.run_pass()
    assert any("closed unfinished at ask" in m for m in r.logs)
    assert [x["status"] for x in got] == ["unavailable", "failed", "ok"]
    assert state(tmp_path)["jobs"]["ask"]["failures"] == 1


# -- a stop as the pass starts --------------------------------------------------

@pytest.mark.parametrize("forced", [False, True, "by hand"])
def test_a_stop_as_the_pass_starts_is_honoured(tmp_path, forced):
    asked = []

    def ask(messages, max_tokens=512):
        asked.append(messages)
        return "fine"

    r = make(tmp_path, [_model_job([])], ask=ask)
    in_lock, stopped = threading.Event(), threading.Event()
    take = r._take_lock

    def slow_lock():                    # the stop lands between the claim and the lock
        in_lock.set()
        stopped.wait(5)
        return take()

    r._take_lock = slow_lock
    if forced == "by hand":             # night/run
        assert r.start_pass(force=True)
        t = r._thread
    elif forced:
        t = threading.Thread(target=r.run_pass, kwargs={"force": True})
        t.start()
    else:
        assert r.tick(1300)
        t = r._thread
    assert in_lock.wait(5)
    r.stop()
    stopped.set()
    t.join(5)
    assert asked == [] and not r.running()
    assert state(tmp_path)["pass"]["paused_at"] == "ask"


def test_stop_stamps_its_time_for_the_request_in_flight(tmp_path):
    r = make(tmp_path, [])
    assert r.stopped_at == float("-inf")
    t0 = time.monotonic()
    r.stop()
    assert r.stopped_at >= t0


# -- one thread handle -------------------------------------------------------------

def test_start_pass_by_hand_runs_on_the_one_thread_and_ignores_the_hour(tmp_path):
    calls = []
    r = make(tmp_path, [job("a", calls)], clock=Clock(2026, 12, 18, 14, 0))
    assert not r.due(0)
    assert r.start_pass(force=True)
    r.join(5)
    assert calls == ["a"] and not r.running()
    assert any("pass by hand ended, 1 run row(s)" in m for m in r.logs)
    assert r.start_pass(force=True)     # the one-pass-a-date rule does not hold by hand
    r.join(5)
    assert calls == ["a", "a"]


def test_start_pass_refuses_beside_a_running_pass(tmp_path):
    gate = threading.Event()
    r = make(tmp_path, [Job("waits", lambda ctx: gate.wait(5) and Result())])
    assert r.tick(1300)
    first = r._thread
    assert not r.start_pass(force=True)
    assert r._thread is first
    gate.set()
    r.join(5)
    assert not r.running()


# -- the window ------------------------------------------------------------------

@pytest.mark.parametrize("window", [(22, 4), (3, 3), (-1, 5), (1, 25)])
def test_a_window_that_never_opens_is_refused(tmp_path, window):
    with pytest.raises(ValueError, match="would never open"):
        make(tmp_path, [], window=window)


def test_a_whole_day_window_is_allowed(tmp_path):
    assert make(tmp_path, [], window=(0, 24)).window == (0, 24)


# -- the vault in state.json -----------------------------------------------------

def test_state_names_the_vault(tmp_path):
    make(tmp_path, [])
    assert state(tmp_path)["vault"] == str(tmp_path / "vault")
    r = make(tmp_path, [job("a", [])])
    r.run_pass()
    s = state(tmp_path)
    assert s["vault"] == str(tmp_path / "vault") and s["pass"]["finished"]
    other = tmp_path / "elsewhere"
    Runner(tmp_path / "night", [], vault=other, clock=Clock(2026, 12, 18, 2, 0))
    assert state(tmp_path)["vault"] == str(other)


# -- a job that was turned off -----------------------------------------------------

def test_a_job_turned_off_is_said_every_pass(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    (tmp_path / "night").mkdir()
    (tmp_path / "night" / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {"digest": {"failures": 3}}}))
    calls = []
    for _ in range(2):
        r = make(tmp_path, [job("a", calls, Result(report="retired 2 facts")),
                            job("digest", calls)], clock=clock)
        got = r.run_pass()
        assert [x["job"] for x in got] == ["a"]
        assert r.overnight_line() == "retired 2 facts; digest is turned off"
        assert r.status()["notes"] == ["digest is turned off"]
        clock.advance(days=1)
    assert calls == ["a", "a"]


# -- failures in a row -------------------------------------------------------------

def test_failures_count_only_in_a_row(tmp_path):
    """Three failures weeks apart, with skipped runs between them (apply with
    no snapshot yet, say), do not turn a job off: only a failure counts."""
    clock = Clock(2026, 12, 18, 2, 0)
    seq = ["fail", "skip", "skip", "fail", "skip", "skip", "skip", "fail"]

    def flaky(ctx):
        return Result(status=FAILED) if seq.pop(0) == "fail" else Result(status=night.SKIPPED)

    while seq:
        make(tmp_path, [Job("apply", flaky)], clock=clock).run_pass()
        clock.advance(days=1)
    s = state(tmp_path)
    assert s["jobs"]["apply"]["failures"] == 1 and not s["jobs"]["apply"]["disabled"]


def test_a_time_cap_ends_a_failure_run_but_a_pause_does_not(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    outcomes = ["fail", "partial", "fail", "pause", "fail"]

    def job_run(ctx):
        what = outcomes.pop(0)
        if what == "partial":
            raise OutOfTime()
        if what == "pause":
            raise Paused()
        return Result(status=FAILED)

    while outcomes:
        make(tmp_path, [Job("j", job_run)], clock=clock).run_pass(force=True)
    assert state(tmp_path)["jobs"]["j"]["failures"] == 2


# -- the overnight line over two passes on one date ---------------------------------

def test_a_second_pass_keeps_the_first_pass_reports(tmp_path):
    clock = Clock(2026, 12, 18, 2, 0)
    reports = {"consolidate": ["proposed 146 memory changes", ""],
               "digest": ["wrote 1 day digest", "wrote 3 day digests"]}

    def reporting(name):
        def run(ctx):
            return Result(report=reports[name].pop(0))
        return Job(name, run)

    r = make(tmp_path, [reporting("consolidate"), reporting("digest")], clock=clock)
    r.run_pass()
    assert r.overnight_line() == "proposed 146 memory changes; wrote 1 day digest"
    clock.advance(hours=20, minutes=4)          # 22:04, a pass by hand (night/run)
    r.run_pass(force=True)
    assert r.overnight_line() == "proposed 146 memory changes; wrote 3 day digests"

    clock.advance(hours=4)                      # the next date starts clean
    reports["consolidate"].append("")
    reports["digest"].append("")
    r.run_pass()
    assert r.overnight_line() == ""
    assert json.loads((tmp_path / "night" / "overnight.json").read_text())["line"] == ""


# -- the request ceiling -----------------------------------------------------------------

def test_ctx_ask_refuses_a_request_over_the_ceiling_before_sending(tmp_path):
    sent = []

    def ask(messages, max_tokens=512):
        sent.append(messages)
        return "fine"
    ctx = night.Ctx(vault=tmp_path, state_dir=tmp_path, night="2026-12-18", ask=ask)
    room = night.MAX_PROMPT_CHARS - len("x")
    assert ctx.ask([{"role": "system", "content": "x"},
                    {"role": "user", "content": "y" * room}]) == "fine"
    with pytest.raises(ValueError, match=f"{night.MAX_PROMPT_CHARS + 1} characters"):
        ctx.ask([{"role": "system", "content": "xx"}, {"role": "user", "content": "y" * room}])
    assert len(sent) == 1


def test_a_job_sending_too_much_fails_and_nothing_is_sent(tmp_path):
    sent = []

    def ask(messages, max_tokens=512):
        sent.append(messages)
        return "fine"

    def greedy(ctx):
        ctx.ask([{"role": "user", "content": "z" * (night.MAX_PROMPT_CHARS + 1)}])
        return Result()
    r = make(tmp_path, [Job("greedy", greedy, needs_llm=True)], ask=ask)
    [row] = r.run_pass()
    assert row["status"] == "failed" and "not sent" in row["error"] and sent == []


# -- turning a job back on (memory_review enable) -----------------------------------

def test_an_enable_request_turns_the_job_back_on_at_the_next_pass(tmp_path):
    from alfie_agent import night_store
    (tmp_path / "night").mkdir()
    (tmp_path / "night" / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {"digest": {"failures": 3, "disabled": True}}}))
    calls = []
    r = make(tmp_path, [job("a", calls), job("digest", calls)])
    assert r.status()["disabled"] == ["digest"]
    night_store.request_enable(tmp_path / "night", "digest")
    got = r.run_pass(force=True)
    assert [x["job"] for x in got] == ["a", "digest"] and calls == ["a", "digest"]
    entry = state(tmp_path)["jobs"]["digest"]
    assert entry["failures"] == 0 and entry["disabled"] is False
    assert not (tmp_path / "night" / "enable-digest").exists()
    assert any("digest turned back on" in m and "3 failure" in m for m in r.logs)
    assert r.overnight_line() == ""


def test_an_enable_request_for_an_unknown_job_is_ignored(tmp_path):
    from alfie_agent import night_store
    calls = []
    r = make(tmp_path, [job("a", calls)])
    night_store.request_enable(tmp_path / "night", "nonesuch")
    r.run_pass(force=True)
    assert "nonesuch" not in state(tmp_path)["jobs"]
    assert not (tmp_path / "night" / "enable-nonesuch").exists()
    assert any("'nonesuch', which is not a night job here" in m for m in r.logs)
