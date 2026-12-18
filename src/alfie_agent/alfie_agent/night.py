"""
night — the work Alfie does on his memory while nobody is talking to him.

A fixed list of jobs (``night_jobs/``) run in order, once a night, inside the
agent process: the model has one working slot and its queue lives in this
process (llm_client), so a job that wants the model asks for it here, at
BACKGROUND priority, and gives way to a spoken turn. A second process sending
requests took the engine down on 2026-12-16.

Nothing here speaks or moves the robot: a job gets a ``Ctx`` and nothing else
(no tool registry, no body, no speech path).

This first part is what a job sees (``Job``, ``Result``, ``Ctx`` and the three
exceptions); the ``Runner`` that decides when a pass is due and keeps the run
records follows it. Its files live in the state dir, outside the vault
(their names and how they are written: ``night_store``): ``state.json`` (the
pass and each job's stamps and cursor), ``runs.jsonl`` (one row per job run),
``overnight.json`` (the counts line for the morning) and ``lock``.
``state.json`` also names the vault the runner works on (``vault``), for the
review command.
"""
import fcntl
import json
import os
import threading
import time
import traceback
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from pathlib import Path

from alfie_agent import night_store

# What a job returns. ``SKIPPED`` means it did not run: something it needs was
# not there (no snapshot, no fact yet, no model). A job that ran to its end is
# ``OK`` even when it wrote nothing (no outputs then): its report still counts.
OK, SKIPPED, FAILED = "ok", "skipped", "failed"

# The most one model request may hold: characters over all its messages,
# about 1,500 prompt tokens at 4 to a token. The server reads a prompt to its
# end whoever is waiting (3.75 s for 3,000 words), so this is the longest a
# person who starts talking waits behind the night. ``Ctx.ask`` refuses a
# larger request; the jobs pack theirs below it (consolidate 5,600, digest
# 5,800: the packing the real-model runs were measured with).
MAX_PROMPT_CHARS = 6000


class Paused(Exception):
    """A spoken turn took the model, or a conversation opened: stop here and
    go on from the same place later. Never a failure."""


class Unavailable(Exception):
    """The model could not be reached or answered with nothing. Not the job's
    fault: it is not counted against it, and the pass is tried again later."""


class OutOfTime(Exception):
    """The job's time cap ran out. What it wrote so far stands (jobs write as
    they go and keep their place in ``Ctx.state``); the rest waits a night."""


@dataclass
class Result:
    """What a job reports.

    ``outputs``: every file the job says it wrote; the runner checks each one
    exists and is not empty before it believes ``ok`` (lloyd: a run that wrote
    nothing reported success, and three jobs read a two-day-old file as new).
    ``report``: a few words of counts for the overnight line ("retired 12
    facts"), never a person's name or what anyone said.
    ``partial``: there is more of the same to do on the next pass.
    ``report`` and ``partial`` are read only from an ``ok`` result.
    """

    status: str = OK
    summary: str = ""
    outputs: list = field(default_factory=list)
    report: str = ""
    partial: bool = False


@dataclass
class Job:
    """One night job: ``run(ctx) -> Result``."""

    name: str
    run: callable
    needs_llm: bool = False
    cap_s: float = 600.0


class Ctx:
    """Everything a job may use.

    ``vault``      the vault root (Path), for reading; vault writes go through
                   ``alfie_agent.tools.vault.write`` (audited, path-guarded).
    ``state_dir``  ``~/.alfie_agent/night``: run records, proposals, snapshots.
    ``convlog_dir`` the conversation log root, or None.
    ``night``      the local date this pass started, ``YYYY-MM-DD``.
    ``config``     the ``night_*`` parameters as a dict.
    ``state``      this job's own dict, kept between passes by the runner
                   (a cursor, what was done); JSON-serializable values only.
    """

    def __init__(self, *, vault, state_dir, night, config=None, state=None,
                 convlog_dir=None, ask=None, clock=None, log=None, deadline=None):
        self.vault = Path(vault)
        self.state_dir = Path(state_dir)
        self.convlog_dir = Path(convlog_dir) if convlog_dir else None
        self.night = night
        self.config = dict(config or {})
        self.state = state if state is not None else {}
        self.deadline = deadline        # time.monotonic() value, or None
        self._ask = ask
        self._clock = clock or (lambda: datetime.now().astimezone())
        self._log = log or (lambda msg: None)

    def now(self):
        """The time, timezone-aware, in the robot's local zone."""
        return self._clock()

    def log(self, msg):
        self._log(str(msg))

    def ask(self, messages, max_tokens=512):
        """One model request; returns the reply text.

        Raises ``Paused`` when a spoken turn took the slot, ``Unavailable``
        when the model cannot be reached or says nothing (an empty reply is
        not an answer), ``OutOfTime`` when the job's cap has run out, and
        ``ValueError`` (nothing sent) when the messages hold more than
        ``MAX_PROMPT_CHARS`` characters: a job must cut or leave out what
        does not fit, never send it.
        """
        size = prompt_chars(messages)
        if size > MAX_PROMPT_CHARS:
            raise ValueError(f"a request of {size} characters, over the night's "
                             f"{MAX_PROMPT_CHARS}; not sent")
        if self.deadline is not None and time.monotonic() > self.deadline:
            raise OutOfTime()
        if self._ask is None:
            raise Unavailable("no model")
        text = self._ask(messages, max_tokens=max_tokens)
        if text is None or not str(text).strip():
            raise Unavailable("empty reply")
        return str(text)


def prompt_chars(messages):
    """A request's size as ``MAX_PROMPT_CHARS`` counts it: the characters of
    every message's content (a message that is not a dict counts whole)."""
    return sum(len(str((m.get("content") if isinstance(m, dict) else m) or ""))
               for m in messages)


# ---------------------------------------------------------------------------
# The runner

PAUSED, PARTIAL, DISABLED, UNAVAILABLE = "paused", "partial", "disabled", "unavailable"
OVERNIGHT_MAX = 200     # characters in the overnight line
UNAVAILABLE_LIMIT = 3   # "unavailable" outcomes in a row before the job, not the model, is blamed
LOCK_RETRY_S = 60.0     # after finding the lock held, tick leaves it this long


def _iso(t):
    return t.isoformat(timespec="seconds")


def _new_pass(night, now):
    return {"night": night, "started": _iso(now), "done": [], "finished": False,
            "paused_at": None, "not_before": None, "running": None, "reports": {},
            "notes": []}


def _job_entry(entry=None):
    entry = dict(entry) if isinstance(entry, dict) else {}
    entry.setdefault("last_ok", None)
    entry.setdefault("last_attempt", None)
    entry.setdefault("failures", 0)
    entry.setdefault("disabled", False)
    entry.setdefault("unavailable", 0)     # "unavailable" outcomes in a row
    if not isinstance(entry.get("state"), dict):
        entry["state"] = {}
    return entry


class Runner:
    """Runs the night jobs in order, at most one finished pass per local date.

    Each rule here is a lesson from lloyd, the system this is modelled on:
    a failed job there became due again every 60 s and burned 21 GPU-hours
    (here: one finished pass a date, and ``max_failures`` failures in a row
    turn a job off); a running task was also "due" and two copies interleaved
    (here: ``tick`` never starts a second pass, and a ``flock`` keeps a second
    process out); a run that wrote nothing reported success (here: the output
    check); equal inner and outer timeouts left runs with no record (here: a
    job's row is written in a ``finally``); a bulk edit broke the state files
    and they were skipped silently for six days (here: a corrupt
    ``state.json`` is moved aside and said loudly in the log).

    ``ask(messages, max_tokens=...)`` is the agent's BACKGROUND, preemptible
    model request; it raises ``Paused`` when a spoken turn cut it.
    ``may_run()`` says Alfie is free (no conversation, GR00T run, errand,
    plan). ``clock()`` gives the aware local time. ``window``: the hours
    ``(start, end)`` a pass may start in, ``0 <= start < end <= 24`` (a
    window across midnight never opened, so it is refused here). Nothing here
    raises into the caller once built: ``tick`` runs on the agent's ROS timer.
    """

    def __init__(self, state_dir, jobs, *, vault, ask=None, may_run=None, clock=None,
                 config=None, convlog_dir=None, window=(1, 5), idle_s=1200.0,
                 catchup_idle_s=1800.0, resume_idle_s=300.0, max_failures=3, log=None,
                 unavailable_wait_s=1800.0):
        start, end = window
        if not 0 <= start < end <= 24:
            raise ValueError(
                f"night window {start}:00-{end}:00 would never open: the start hour "
                "must be below the end hour, both from 0 to 24 (a window across "
                "midnight is not supported)")
        self.state_dir = Path(state_dir)
        self.jobs = list(jobs)
        self.vault = Path(vault)
        self.config = dict(config or {})
        self.convlog_dir = convlog_dir
        self.window = (start, end)
        self.idle_s = float(idle_s)
        self.catchup_idle_s = float(catchup_idle_s)
        self.resume_idle_s = float(resume_idle_s)
        self.unavailable_wait_s = float(unavailable_wait_s)
        self.max_failures = int(max_failures)
        self._ask = ask
        self._may_run = may_run or (lambda: True)
        self._clock = clock or (lambda: datetime.now().astimezone())
        self._log = log or (lambda msg: None)
        self._mu = threading.Lock()         # guards _busy and the state dict's shape
        self._busy = False
        self._stop = threading.Event()
        self.stopped_at = float("-inf")     # time.monotonic() of the last stop()
        self._thread = None                 # the thread of the last pass start_pass began
        self._lock_retry_at = None          # tick waits after finding the lock held
        self.state_path = self.state_dir / night_store.STATE_FILE
        self.runs_path = self.state_dir / night_store.RUNS_FILE
        self.overnight_path = self.state_dir / night_store.OVERNIGHT_FILE
        self.lock_path = self.state_dir / night_store.LOCK_FILE
        self._state = {"pass": {}, "jobs": {}}
        try:
            self.state_dir.mkdir(parents=True, exist_ok=True)
            self._state = self._load_state()
            if self._state.get("vault") != str(self.vault):
                self._save_state()      # the review command finds the vault here
        except Exception as e:      # never raise into the agent's start-up
            self.log(f"night: state not read: {e}")

    # -- decisions --------------------------------------------------------

    def due(self, idle_for_s, now=None):
        """Whether a pass should start or go on now. Reads, changes nothing."""
        try:
            now = now or self._clock()
            today = now.date().isoformat()
            p = self._state.get("pass") or {}
            if p.get("night") == today:
                if p.get("finished"):
                    return False
                nb = p.get("not_before")
                if nb and now < datetime.fromisoformat(nb):
                    return False
                return idle_for_s >= self.resume_idle_s and self._free()
            if self.window[0] <= now.hour < self.window[1]:
                return idle_for_s >= self.idle_s and self._free()
            if now.hour >= self.window[1]:
                return idle_for_s >= self.catchup_idle_s and self._free()
            return False
        except Exception as e:
            self.log(f"night: due check failed: {e}")
            return False

    def tick(self, idle_for_s):
        """Called about once a second. Starts a pass on its own daemon thread
        when one is due; True when it started one. Never raises."""
        try:
            if self._lock_retry_at is not None and self._clock() < self._lock_retry_at:
                return False
            if self.running() or not self.due(idle_for_s):
                return False
            return self.start_pass()
        except Exception as e:
            self.log(f"night: tick failed: {e}")
            return False

    def start_pass(self, force=False):
        """Start a pass on its own daemon thread; False when one already runs.

        The one way a pass gets a thread, for ``tick`` (``force`` False) and
        for ``night/run`` (``force`` True: as ``run_pass(force=True)``).
        Raises only when the thread cannot be started.
        """
        if not self._claim():
            return False
        try:
            self._thread = threading.Thread(target=self._pass_thread, args=(force,),
                                            name="night", daemon=True)
            self._thread.start()
        except BaseException:
            self._release()     # the thread did not start, so nothing else will release it
            raise
        return True

    def run_pass(self, *, force=False):
        """Run the jobs in order on the calling thread; returns the rows written.

        ``force`` (the manual service call) ignores the hour, the idle time
        and the one-pass-a-date rule; the lock, disabled jobs and ``stop()``
        still hold. A pass already running returns ``[]``.
        """
        if not self._claim():
            self.log("night: a pass is already running")
            return []
        try:
            return self._run(force)
        finally:
            self._release()

    def running(self):
        """A pass is running in this process."""
        return self._busy

    def join(self, timeout=None):
        """Wait for a pass ``start_pass`` began (agent shutdown, tests)."""
        t = self._thread
        if t is not None:
            t.join(timeout)

    def stop(self):
        """A conversation opened: the pass pauses at its next model request,
        or before its next job, and goes on later from there. ``stopped_at``
        is stamped first: a model request that began before it is cut
        (night_wiring.make_ask)."""
        self.stopped_at = time.monotonic()
        self._stop.set()

    def status(self):
        """For a service reply: the pass, whether it runs, each job's stamps."""
        try:
            with self._mu:
                p = dict(self._state.get("pass") or {})
                jobs = {j.name: _job_entry(self._state["jobs"].get(j.name))
                        for j in self.jobs}
            return {"night": p.get("night"), "running": self.running(),
                    "finished": bool(p.get("finished")), "paused_at": p.get("paused_at"),
                    "done": list(p.get("done") or []),
                    "notes": list(p.get("notes") or []),
                    "jobs": {n: {k: e[k] for k in ("last_ok", "last_attempt", "failures",
                                                   "disabled", "unavailable")}
                             for n, e in jobs.items()},
                    "disabled": [n for n, e in jobs.items() if e["disabled"]]}
        except Exception as e:
            return {"error": str(e)}

    def overnight_line(self, now=None):
        """The counts line of the pass that finished on today's local date, or ''."""
        try:
            now = now or self._clock()
            data = json.loads(self.overnight_path.read_text())
            if data.get("night") == now.date().isoformat():
                return str(data.get("line") or "")
        except Exception:
            pass
        return ""

    def log(self, msg):
        try:
            self._log(str(msg))
        except Exception:
            pass

    # -- the pass ---------------------------------------------------------

    def _free(self):
        try:
            return bool(self._may_run())
        except Exception as e:
            self.log(f"night: may_run failed: {e}")
            return False

    def _claim(self):
        """Mark a pass as running. The stop flag is cleared here, under the
        same mutex, and nowhere later: a ``stop()`` that comes after the
        claim (a conversation opening as the pass starts) is honoured before
        the first job."""
        with self._mu:
            if self._busy:
                return False
            self._busy = True
            self._stop.clear()
            return True

    def _release(self):
        with self._mu:
            self._busy = False

    def _pass_thread(self, force=False):
        try:
            rows = self._run(force)
            if force:
                self.log(f"night: pass by hand ended, {len(rows)} run row(s)")
        except Exception as e:
            if force:
                self.log(f"night: pass by hand failed: {e!r}")
            else:
                self.log(f"night: pass failed:\n{traceback.format_exc()}")
        finally:
            self._release()

    def _run(self, force):
        rows = []
        lock = self._take_lock()
        if lock is None:
            self.log("night: another process holds the lock; no pass")
            try:
                self._lock_retry_at = self._clock() + timedelta(seconds=LOCK_RETRY_S)
            except Exception:
                pass
            return rows
        self._lock_retry_at = None
        try:
            # Another process may have run a pass since this one last read it.
            self._state = self._load_state()
            self._honour_enable_requests()
            now = self._clock()
            today = now.date().isoformat()
            p = self._state["pass"]
            if p.get("running"):        # the process ended inside that job
                rows += self._died_in(p["running"])
                p["running"] = None
                self._save_state()
            if p.get("night") == today and p.get("finished") and not force:
                return rows
            if p.get("night") != today or p.get("finished"):
                if p.get("night") and not p.get("finished"):
                    self.log(f"night: WARNING pass {p['night']} closed unfinished at "
                             f"{p.get('paused_at') or 'its start'}: its date has ended")
                earlier = p.get("reports") if p.get("night") == today else None
                p = self._state["pass"] = _new_pass(today, now)
                if isinstance(earlier, dict):
                    # A second pass the same date (night/run): what the first
                    # one reported stays in the overnight line unless the job
                    # reports again (146 proposals dropped out of it on
                    # 2026-12-17 when a pass by hand found nothing new).
                    p["reports"] = dict(earlier)
                self.log(f"night: pass {today} starts")
            else:
                self.log(f"night: pass {today} goes on at {p.get('paused_at') or 'its start'}")
            p["paused_at"] = None
            p["not_before"] = None
            self._save_state()
            for job in self.jobs:
                if job.name in p["done"]:
                    continue
                if self._stop.is_set() or not (force or self._free()):
                    self._pause(p, job.name, self.resume_idle_s, "a conversation or task")
                    return rows
                entry = self._entry(job.name)
                if entry["disabled"]:
                    # Said in every pass's overnight line and status until
                    # its failures are reset, not only the night it happened.
                    p.setdefault("notes", []).append(f"{job.name} is turned off")
                    p["done"].append(job.name)
                    self._save_state()
                    continue
                status, job_rows = self._run_job(job, entry, p)
                rows += job_rows
                if status == PAUSED:
                    self._pause(p, job.name, self.resume_idle_s, "a conversation took the model")
                    return rows
                if status == UNAVAILABLE:
                    if entry["unavailable"] < UNAVAILABLE_LIMIT:
                        self._pause(p, job.name, self.unavailable_wait_s,
                                    "the model is unavailable")
                        return rows
                    rows += self._give_up(job.name, entry, p)
                p["done"].append(job.name)
                self._save_state()
            p["finished"] = True
            self._save_state()
            self._write_overnight(p)
            self.log(f"night: pass {today} finished")
            return rows
        except Exception:
            self.log(f"night: pass stopped by an error:\n{traceback.format_exc()}")
            return rows
        finally:
            self._drop_lock(lock)

    def _honour_enable_requests(self):
        """``memory_review enable <job>`` left a request: the job's failures
        go back to 0 and it runs again from this pass. A person no longer
        edits ``state.json``, a file this process writes. A request for a
        job this runner does not have is dropped with a line in the log."""
        names = {j.name for j in self.jobs}
        changed = False
        for name, path in night_store.enable_requests(self.state_dir):
            if name in names:
                entry = self._entry(name)
                was = entry["failures"]
                entry["failures"] = 0
                entry["disabled"] = False
                changed = True
                self.log(f"night: {name} turned back on by memory_review enable "
                         f"(it had {was} failure(s) in a row)")
            else:
                self.log(f"night: WARNING an enable request for {name!r}, which is not "
                         "a night job here; ignored")
            try:
                path.unlink()
            except OSError as e:
                self.log(f"night: WARNING enable request {path} not removed: {e}")
        if changed:
            self._save_state()

    def _pause(self, p, job_name, wait_s, why):
        p["paused_at"] = job_name
        p["not_before"] = _iso(self._clock() + timedelta(seconds=wait_s))
        self._save_state()
        self.log(f"night: pass {p['night']} paused at {job_name}: {why}")

    def _entry(self, name):
        with self._mu:
            entry = self._state["jobs"][name] = _job_entry(self._state["jobs"].get(name))
        entry["disabled"] = entry["failures"] >= self.max_failures
        return entry

    def _run_job(self, job, entry, p):
        """Run one job and write its row whatever happens; (status, rows)."""
        started_wall = time.time()
        t0 = time.monotonic()
        now = self._clock()
        entry["last_attempt"] = _iso(now)
        p["running"] = job.name
        self._save_state()
        before = json.dumps(entry["state"])
        status, summary, outputs, error, report = FAILED, "", [], "ended without a result", ""
        returned_ok = False     # the job returned ok (whole or partial) and its outputs hold
        try:
            ctx = Ctx(vault=self.vault, state_dir=self.state_dir, night=p["night"],
                      config=self.config, state=entry["state"], convlog_dir=self.convlog_dir,
                      ask=self._job_ask, clock=self._clock,
                      log=lambda m: self.log(f"night {job.name}: {m}"),
                      deadline=(t0 + job.cap_s) if job.cap_s is not None else None)
            if job.needs_llm and self._ask is None:
                status, summary, error = SKIPPED, "no model configured", ""
            else:
                res = job.run(ctx)
                if not isinstance(res, Result):
                    raise TypeError(f"returned {type(res).__name__}, not a Result")
                status, summary, report = res.status, res.summary, res.report
                outputs = [str(o) for o in res.outputs]
                error = ""
                if status == OK:
                    bad = self._check_outputs(outputs, started_wall)
                    if bad:
                        status, error = FAILED, bad
                    else:
                        returned_ok = True
                        status = PARTIAL if res.partial else OK
                elif status not in (SKIPPED, FAILED):
                    status, error = FAILED, f"unknown status {res.status!r}"
        except Paused:
            status, error = PAUSED, ""
        except Unavailable as e:
            status, error = UNAVAILABLE, str(e) or "unavailable"
        except OutOfTime:
            status, summary, error = PARTIAL, "out of time", ""
        except Exception as e:
            status, error = FAILED, f"{type(e).__name__}: {e}"
            self.log(f"night {job.name}: failed:\n{traceback.format_exc()}")
        finally:
            rows = []
            try:
                try:
                    json.dumps(entry["state"])
                except (TypeError, ValueError) as e:
                    self.log(f"night {job.name}: its state is not JSON ({e}); kept the old one")
                    entry["state"] = json.loads(before)
                p["running"] = None
                if status == FAILED and not summary and error:
                    summary = error[:200]
                if returned_ok and report:
                    p.setdefault("reports", {})[job.name] = str(report)
                rows.append(self._row(p["night"], job.name, status, time.monotonic() - t0,
                                      summary, outputs, error))
                rows += self._count(job.name, entry, status, returned_ok, p)
                self._save_state()
            except Exception:
                self.log(f"night {job.name}: run record not written:\n{traceback.format_exc()}")
        return status, rows

    def _job_ask(self, messages, max_tokens=512):
        """The agent's ask, which also gives way to ``stop()``. A transport
        error is the model being down, not the job failing: ``Unavailable``."""
        if self._stop.is_set():
            raise Paused("a conversation opened")
        if self._ask is None:
            raise Unavailable("no model")
        try:
            return self._ask(messages, max_tokens=max_tokens)
        except (Paused, Unavailable, OutOfTime):
            raise
        except Exception as e:
            raise Unavailable(f"{type(e).__name__}: {e}") from e

    def _check_outputs(self, outputs, started_wall):
        """'' when every output is there, not empty and written during this
        run; else what is wrong. A relative path is under the vault. A
        directory needs only to hold something (copytree keeps old mtimes)."""
        for out in outputs:
            path = Path(out)
            if not path.is_absolute():
                path = self.vault / path
            if not path.exists():
                return f"output missing: {out}"
            if path.is_dir():
                if not any(path.iterdir()):
                    return f"output empty: {out}"
                continue
            st = path.stat()
            if st.st_size == 0:
                return f"output empty: {out}"
            if st.st_mtime < started_wall - 1.0:     # coarse filesystem clocks
                return f"output not written this run: {out}"
        return ""

    def _count(self, name, entry, status, returned_ok, p):
        """Stamp a success or count a failure; returns the ``disabled`` row
        when this failure turned the job off. ``failures`` counts failures in
        a row: any run that ends without one (ok, partial, skipped, a time
        cap) sets it back to 0, so three failures weeks apart with clean
        runs between them do not turn a job off. A pause and an unreachable
        model leave it as it is: neither is the job's fault, nor a run."""
        rows = []
        if status == UNAVAILABLE:
            entry["unavailable"] = int(entry.get("unavailable") or 0) + 1
        else:
            entry["unavailable"] = 0
        if returned_ok:
            entry["last_ok"] = _iso(self._clock())
            entry["failures"] = 0
        elif status in (SKIPPED, PARTIAL):
            entry["failures"] = 0
        elif status == FAILED:
            entry["failures"] = int(entry.get("failures") or 0) + 1
            if entry["failures"] >= self.max_failures and not entry.get("disabled"):
                entry["disabled"] = True
                msg = f"{name} turned off after {entry['failures']} failures"
                self.log(f"night: WARNING {msg}; turn it back on with: memory_review enable "
                         f"{name}")
                p.setdefault("notes", []).append(msg)
                rows.append(self._row(p["night"], name, DISABLED, 0.0, msg, [], ""))
        return rows

    def _give_up(self, name, entry, p):
        """The model has not answered this job ``UNAVAILABLE_LIMIT`` times in
        a row. A model that is down and a request it can never answer (one
        that errors, or always comes back blank) look the same from here;
        retrying forever wedged every later job, so the job is charged one
        failure, as with any other, and the pass goes on without it."""
        msg = f"the model did not answer this job {entry['unavailable']} times in a row"
        self.log(f"night: WARNING {name}: {msg}; counted as a failure, going on")
        rows = [self._row(p["night"], name, FAILED, 0.0, msg, [], "unavailable")]
        return rows + self._count(name, entry, FAILED, False, p)

    def _died_in(self, name):
        """The last pass ended inside ``name`` (the process died or was
        killed): a failure for that job, so a job that takes the process down
        is turned off after ``max_failures`` tries, not retried for ever."""
        p = self._state["pass"]
        entry = self._entry(name)
        self.log(f"night: WARNING the process ended while {name} ran; counted as a failure")
        rows = [self._row(p.get("night"), name, FAILED, 0.0, "the process ended during this job",
                          [], "process ended")]
        return rows + self._count(name, entry, FAILED, False, p)

    # -- files ------------------------------------------------------------

    def _row(self, night, job, status, secs, summary, outputs, error):
        """Append one row to ``runs.jsonl`` and return it (appended and
        fsynced, ``night_store.append_jsonl``). A line torn by a power cut is
        counted by ``memory_review status`` and dropped by housekeeping's
        trim; the next row starts on a line of its own."""
        row = {"t": _iso(self._clock()), "night": night, "job": job, "status": status,
               "s": round(float(secs), 2), "summary": str(summary or "")[:500],
               "outputs": list(outputs or []), "error": str(error or "")[:500]}
        try:
            night_store.append_jsonl(self.runs_path, row)
        except Exception as e:
            self.log(f"night: WARNING run row not written ({e}): {row}")
        return row

    def _write_overnight(self, p):
        parts = [str(p.get("reports", {}).get(j.name) or "").strip() for j in self.jobs]
        parts = [x for x in parts if x] + list(p.get("notes") or [])
        line = "; ".join(parts)
        if len(line) > OVERNIGHT_MAX:
            line = line[:OVERNIGHT_MAX - 3].rstrip(" ;,") + "..."
        try:
            night_store.write_atomic(self.overnight_path,
                                     json.dumps({"night": p["night"], "line": line}))
        except Exception as e:
            self.log(f"night: overnight line not written: {e}")

    def _load_state(self):
        """``state.json``, filled out to its full shape. A missing file is a
        first night. One that cannot be read is moved aside, loudly, and the
        pass starts clean: lloyd skipped its broken state files silently for
        six days."""
        empty = {"pass": {}, "jobs": {}}
        if not self.state_path.exists():
            return empty
        try:
            state = json.loads(self.state_path.read_text())
            if not isinstance(state, dict):
                raise ValueError("not an object")
            if not isinstance(state.get("pass", {}), dict):
                raise ValueError("'pass' is not an object")
            if not isinstance(state.get("jobs", {}), dict):
                raise ValueError("'jobs' is not an object")
            p = state.get("pass") or {}
            if p:
                full = _new_pass(p.get("night"), self._clock())
                full.update(p)
                for key, kind in (("done", list), ("notes", list), ("reports", dict)):
                    if not isinstance(full[key], kind):
                        raise ValueError(f"'pass.{key}' is not a {kind.__name__}")
                p = full
            jobs = {name: _job_entry(e) for name, e in (state.get("jobs") or {}).items()}
            for e in jobs.values():
                e["failures"] = int(e["failures"] or 0)
                e["unavailable"] = int(e["unavailable"] or 0)
                e["disabled"] = e["failures"] >= self.max_failures
            out = {"pass": p, "jobs": jobs}
            if state.get("vault") is not None:
                out["vault"] = str(state["vault"])
            return out
        except Exception as e:
            aside = self.state_path.with_name(
                f"state.json.corrupt-{self._clock().strftime('%Y%m%dT%H%M%S')}")
            try:
                os.replace(self.state_path, aside)
                where = f"moved to {aside}"
            except OSError as e2:
                where = f"could not be moved aside ({e2})"
            self.log(f"night: ERROR {self.state_path} is corrupt ({e}); {where}; "
                     "every job starts clean")
            return empty

    def _save_state(self):
        try:
            with self._mu:
                self._state["vault"] = str(self.vault)
                text = json.dumps(self._state, indent=1)
            night_store.write_atomic(self.state_path, text)
        except Exception as e:
            self.log(f"night: WARNING state not saved: {e}")

    def _take_lock(self):
        """The ``flock``, or None when another runner holds it."""
        try:
            f = open(self.lock_path, "a+")
        except OSError as e:
            self.log(f"night: lock file not opened: {e}")
            return None
        try:
            fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            return f
        except OSError:
            f.close()
            return None

    @staticmethod
    def _drop_lock(f):
        try:
            fcntl.flock(f.fileno(), fcntl.LOCK_UN)
        finally:
            f.close()
