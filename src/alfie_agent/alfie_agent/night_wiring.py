"""
night_wiring — the night runner as agent_node sees it, kept free of ROS so it
can be tested on its own.

  * ``NightControl``  owns the runner: builds it, keeps the idle clock, stops
                      a pass when Alfie gets busy (at the starts the node sees
                      and on its 10 Hz watch), ticks it from the idle timer,
                      and answers ``night/run`` and ``night/status``.
  * ``busy_reason``   whether Alfie is free for a night pass, from one
                      snapshot of the node's existing flags; the reason when
                      he is not. ``activity`` says whether that snapshot
                      resets the idle clock.
  * ``make_ask``      the runner's model request: the node's own
                      ``LLMClient``, BACKGROUND and preemptible, the job's own
                      messages.

Nothing here speaks, publishes or moves anything: the runner's jobs see only
``night.Ctx``.
"""
import json
import time
from pathlib import Path

from alfie_agent import night
from alfie_agent.llm_client import BACKGROUND

# The night_* parameters, with their defaults: agent_node declares each one
# and the jobs get all of them in ``Ctx.config``.
NIGHT_PARAMS = {
    "night_enabled": True,
    "night_state_dir": "~/.alfie_agent/night",
    "night_window_start_hour": 1,
    "night_window_end_hour": 5,
    "night_idle_s": 1200.0,
    "night_catchup_idle_s": 1800.0,
    "night_resume_idle_s": 300.0,
    "night_consolidate_mode": "plan",
    "night_max_requests": 20,
    "night_snapshots_keep": 14,
    "night_runs_keep_days": 90,
}

# What keeps a pass from starting or going on, in the order it is reported:
# (snapshot key, the value that means busy, the reason, whether it is also
# activity, i.e. resets the idle clock). Each is a flag agent_node already
# keeps for its own reasons; the night adds no notion of busy of its own. The
# body's rows are activity; the conversation's are stamped where they happen
# (a wake, a transcript, his speech), and the model being busy is not: it may
# be the night's own request.
_BUSY = (
    ("llm_ready", False, "the model is not ready", False),
    ("groot", True, "a GR00T run is in progress", True),
    ("window_open", True, "a conversation is open", False),
    ("generating", True, "a reply is being generated", False),
    ("speaking", True, "he is speaking or has something to say", False),
    ("compacting", True, "the last conversation is being summarized", False),
    ("unsummarized", True, "the last conversation is waiting to be summarized", False),
    ("task", True, "a skill or errand is running", True),
    ("plan", True, "a plan is under way", True),
    ("head", True, "his head is moving", True),
    ("gesture", True, "a gesture is playing", True),
    ("holding", True, "he is holding something", True),
    ("llm_busy", True, "the model is busy with another request", False),
)

OFF = "night jobs are off (night_enabled is false)"


def busy_reason(snapshot):
    """'' when Alfie is free for a night pass, else the first reason he is not.

    ``snapshot``: a dict of the flags in ``_BUSY``; a flag left out does not
    count. ``llm_ready`` must be there and true: with the model starting or
    restarting nothing is sent.
    """
    for key, bad, why, _ in _BUSY:
        if key == "llm_ready":
            if not snapshot.get("llm_ready"):
                return why
            continue
        if key in snapshot and bool(snapshot[key]) == bad:
            return why
    return ""


def activity(snapshot):
    """Whether ``snapshot`` shows the body doing something (the rows of
    ``_BUSY`` marked as activity): the idle clock starts again."""
    return any(act and key in snapshot and bool(snapshot[key]) == bad
               for key, bad, _, act in _BUSY)


def idle_for(now, last_activity):
    """Seconds since the last activity (0 when the stamp is in the future)."""
    return max(0.0, float(now) - float(last_activity))


def make_ask(llm, *, ready, cut_at, log=None, temperature=0.0):
    """The runner's ``ask(messages, max_tokens=...) -> str``.

    One request through ``llm`` (llm_client.LLMClient) at BACKGROUND priority
    and preemptible: a spoken turn or a plan's step takes the slot from it at
    once, as it does from the conversation summary, which has run this way
    about 15 times a day since 2026-12-17. The job brings its own short
    messages; no pinned system prompt and no tool schema go with them.

    ``ready()``: the model is up; when it is not, nothing is sent
    (``night.Unavailable``). ``cut_at()``: the monotonic time of the last
    ``Runner.stop()`` (``Runner.stopped_at``); a stop after this request
    began cuts it. A request that
    comes back None (cut by a turn, by a stop) raises ``night.Paused``; one cut
    because the model went away raises ``night.Unavailable``. Transport errors
    propagate: the runner counts them as the model not answering (the third in
    a row at one job fails that job for the night).

    ``temperature``: 0 by default, not the conversation's 0.7: these requests
    judge and summarize, and eval/consolidate_eval.py measures them at 0.
    """
    def ask(messages, max_tokens=512):
        if not ready():
            raise night.Unavailable("the model is not ready")
        t0 = time.monotonic()

        def wanted():
            return cut_at() < t0 and ready()

        out = llm.stream_completion(list(messages), is_current=wanted,
                                    max_tokens=int(max_tokens), priority=BACKGROUND,
                                    preemptible=True, temperature=temperature)
        if out is None:
            if not ready():
                raise night.Unavailable("the model went away")
            why = "a turn took the model" if llm.preempted() else "stopped"
            if log is not None:
                log(f"night: request cut ({why})")
            raise night.Paused(why)
        return str(out)
    return ask


class NightControl:
    """The night runner as agent_node sees it.

    ``flags(llm=True)``: the node's snapshot of what it is doing (the keys of
    ``_BUSY``; ``llm``: include ``llm_busy``). ``logger``: rclpy's logger
    (``info``, ``warn``, ``error``, ``throttle_duration_sec``). ``config``:
    the night_* parameters (``NIGHT_PARAMS`` fills in any left out).

    Without a runner (``night_enabled`` false, or a runner that failed to
    build) every call is a no-op that changes nothing, so the node calls it
    unguarded from any thread: no watch, no tick, no idle clock.
    """

    def __init__(self, runner=None, *, flags=None, logger=None, config=None,
                 clock=time.monotonic):
        self.runner = runner
        self.config = dict(NIGHT_PARAMS)
        self.config.update(config or {})
        self._flags = flags or (lambda llm=True: {})
        self._logger = logger
        self._clock = clock
        self.idle_since = clock()       # the idle clock: monotonic time of the last activity
        self._watch_cut = False         # the reason the watch last stopped the pass for

    @classmethod
    def build(cls, cfg, *, llm, ready, flags, logger, vault, convlog_dir=None, qmd_url=None):
        """The runner and its jobs from the night_* parameters ``cfg``.

        Raises when they cannot be built (a module that fails to load, a
        window that never opens): the node logs it and runs without them.
        ``llm``: the node's LLMClient; ``ready()``: the model is up.
        """
        from alfie_agent.night_jobs import jobs as night_jobs
        config = dict(NIGHT_PARAMS)
        config.update({k: v for k, v in cfg.items() if k.startswith("night_")})
        config["qmd_url"] = qmd_url
        ctl = cls(flags=flags, logger=logger, config=config)
        ctl.runner = night.Runner(
            Path(str(config["night_state_dir"])).expanduser(), night_jobs.build(config),
            vault=Path(str(vault)).expanduser(),
            ask=make_ask(llm, ready=ready, cut_at=lambda: ctl.runner.stopped_at, log=ctl.log),
            may_run=ctl.free, config=config, convlog_dir=convlog_dir,
            window=(int(config["night_window_start_hour"]),
                    int(config["night_window_end_hour"])),
            idle_s=float(config["night_idle_s"]),
            catchup_idle_s=float(config["night_catchup_idle_s"]),
            resume_idle_s=float(config["night_resume_idle_s"]),
            log=ctl.log)
        return ctl

    def describe(self):
        """The start-up log line."""
        c = self.config
        return (f"Night jobs: {', '.join(j.name for j in self.runner.jobs)} "
                f"({c['night_consolidate_mode']} mode), "
                f"{int(c['night_window_start_hour']):02d}:00-"
                f"{int(c['night_window_end_hour']):02d}:00 after "
                f"{float(c['night_idle_s']) / 60:.0f} idle min; "
                f"state in {self.runner.state_dir}")

    # -- logging ----------------------------------------------------------

    def log(self, msg):
        """The runner's log: by the word ERROR or WARNING in the line."""
        log = self._logger
        if log is None:
            return
        if "ERROR" in msg:
            log.error(msg)
        elif "WARNING" in msg:
            log.warn(msg)
        else:
            log.info(msg)

    def _warn(self, msg):
        if self._logger is not None:
            self._logger.warn(msg, throttle_duration_sec=60.0)

    # -- busy, free, idle -------------------------------------------------

    def busy(self, llm=True):
        """Why Alfie is not free for a night pass, or '' (``busy_reason``).
        ``llm``: also any request running or queued (not while a pass runs:
        its own request is one)."""
        return busy_reason(self._flags(llm=llm))

    def free(self):
        """The runner's ``may_run``; any trouble reads as not free."""
        try:
            return not self.busy()
        except Exception as e:  # noqa: BLE001
            self._warn(f"night: may_run failed: {e}")
            return False

    def active(self, now=None):
        """Something happened that keeps the night waiting: the idle clock
        starts again. (Not the night's own work.)"""
        if self.runner is not None:
            self.idle_since = self._clock() if now is None else now

    def idle_for(self, now=None):
        """Seconds on the idle clock."""
        return idle_for(self._clock() if now is None else now, self.idle_since)

    # -- the timers -------------------------------------------------------

    def tick(self, now):
        """From the idle timer: note what the body is doing, then let the
        runner decide (a few comparisons unless a pass is due)."""
        if self.runner is None:
            return
        try:
            if activity(self._flags(llm=False)):
                self.idle_since = now
            self.runner.tick(idle_for(now, self.idle_since))
        except Exception as e:  # noqa: BLE001 - never into the timer
            self._warn(f"night: tick failed: {e}")

    def watch(self):
        """From the 10 Hz tick, while a pass runs: stop it within a tick of
        Alfie getting busy, wherever that started (a timer's skill, ab_trial's
        GR00T run, a tool), not only at the starts the node sees.

        Level-triggered: on every tick he is busy while a pass runs, the stop
        is made again (it is idempotent: an Event and a time stamp), so a
        stop lost to a race at a pass's start, or a pass that went on, is
        caught at the next tick. Only a change of reason is logged. One
        boolean check when no pass runs.
        """
        runner = self.runner
        if runner is None:
            return
        try:
            if not runner.running():
                self._watch_cut = False
                return
            why = self.busy(llm=False)
            if why:
                self.stop(why, quiet=(self._watch_cut == why))
                self._watch_cut = why
            else:
                self._watch_cut = False
        except Exception as e:  # noqa: BLE001
            self._warn(f"night: watch failed: {e}")

    def stop(self, why, quiet=False):
        """Have a running pass give way: its request in flight is cut
        (``make_ask``'s ``cut_at``) and it pauses at its next model request
        or before its next job. Any thread; never raises. ``quiet``: no log
        line (the watch repeats a stop every tick while he is busy)."""
        runner = self.runner
        if runner is None:
            return
        try:
            running = runner.running()
            runner.stop()
            if running and not quiet:
                self._logger.info(f"night: pass stopped ({why})")
        except Exception:  # noqa: BLE001 - a start must never fail on this
            pass

    def shutdown(self):
        """Node shutdown: stop the pass and wait for its thread (2 s)."""
        if self.runner is None:
            return
        try:
            self.stop("shutting down")
            self.runner.join(2.0)
        except Exception:  # noqa: BLE001 - shutting down regardless
            pass

    # -- the services -----------------------------------------------------

    def on_run(self, request, response):
        """``night/run``: a pass now, if Alfie is free (it still gives way to
        a conversation). Answers at once; the pass runs on its own thread,
        ignoring the hour, the idle time and the one-pass-a-date rule."""
        try:
            ok, msg = self._run_reply()
        except Exception as e:  # noqa: BLE001 - never into the executor
            ok, msg = False, f"error: {e}"
        if self._logger is not None:
            self._logger.info(f"night/run: {msg}")
        response.success, response.message = ok, msg
        return response

    def _run_reply(self):
        runner = self.runner
        if runner is None:
            return False, OFF
        if runner.running():
            return False, "a night pass is already running"
        why = self.busy()
        if why:
            return False, f"not now: {why}"
        if not runner.start_pass(force=True):
            return False, "a night pass is already running"
        return True, "started"

    def on_status(self, request, response):
        """``night/status``: the runner's status as JSON, plus the idle time,
        why Alfie is not free (or null) and the consolidation mode."""
        try:
            if self.runner is None:
                ok, msg = False, OFF
            else:
                data = dict(self.runner.status())
                data.update({"idle_s": round(self.idle_for()),
                             "busy": self.busy() or None,
                             "mode": self.config.get("night_consolidate_mode")})
                ok, msg = True, json.dumps(data, default=str)
        except Exception as e:  # noqa: BLE001
            ok, msg = False, f"error: {e}"
        response.success, response.message = ok, msg
        return response
