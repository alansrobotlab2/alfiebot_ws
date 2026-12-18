"""
night_wiring — what agent_node hands the night runner, kept free of ROS so it
can be tested on its own.

  * ``busy_reason``  whether Alfie is free for a night pass, from one snapshot
                     of the node's existing flags; the reason when he is not.
  * ``make_ask``     the runner's model request: the node's own ``LLMClient``,
                     BACKGROUND and preemptible, the job's own messages.
  * ``RosterCache``  the names Alfie knows by voice, face or as a pet, for the
                     entity table and the summarizer, without a ROS call on
                     the thread that asks.
  * ``run_reply`` / ``status_reply``  the ``night/run`` and ``night/status``
                     service answers.

Nothing here speaks, publishes or moves anything: the runner's jobs see only
``night.Ctx``.
"""
import json
import threading
import time

from alfie_agent import night
from alfie_agent.llm_client import BACKGROUND

# The night_* parameters handed to the runner (and through it to the jobs).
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
}

# What keeps a pass from starting or going on, in the order it is reported.
# Each is a flag agent_node already keeps for its own reasons; the night adds
# no notion of busy of its own.
_BUSY = (
    ("llm_ready", False, "the model is not ready"),
    ("groot", True, "a GR00T run is in progress"),
    ("window_open", True, "a conversation is open"),
    ("generating", True, "a reply is being generated"),
    ("speaking", True, "he is speaking or has something to say"),
    ("compacting", True, "the last conversation is being summarized"),
    ("unsummarized", True, "the last conversation is waiting to be summarized"),
    ("task", True, "a skill or errand is running"),
    ("plan", True, "a plan is under way"),
    ("head", True, "his head is moving"),
    ("gesture", True, "a gesture is playing"),
    ("holding", True, "he is holding something"),
    ("llm_busy", True, "the model is busy with another request"),
)


def busy_reason(snapshot):
    """'' when Alfie is free for a night pass, else the first reason he is not.

    ``snapshot``: a dict of the flags in ``_BUSY``; a flag left out does not
    count. ``llm_ready`` must be there and true: with the model starting or
    restarting nothing is sent.
    """
    for key, bad, why in _BUSY:
        if key == "llm_ready":
            if not snapshot.get("llm_ready"):
                return why
            continue
        if key in snapshot and bool(snapshot[key]) == bad:
            return why
    return ""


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
    ``Runner.stop()``; a stop after this request began cuts it. A request that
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


def _names_in(listing):
    """Names out of a people listing: ``{name: count}``, a list, or None."""
    if isinstance(listing, dict):
        if "error" in listing:
            return None
        return [str(n) for n in listing if str(n).strip()]
    if isinstance(listing, (list, tuple, set)):
        return [str(n) for n in listing if str(n).strip()]
    return None


class RosterCache:
    """The names Alfie knows by voice, face or as a pet, as of the last refresh.

    ``names()`` is what ``entities.configure(roster=...)`` gets: it is asked on
    the summary thread and the night thread, and the lists come from ROS
    services; a service call made from the executor's own thread would wait
    for a reply that thread is the one to deliver. So ``names()`` only reads
    the cache, and ``refresh`` (the service calls) runs on a worker thread:
    at start-up, after a learn, forget or rename, and again when stale.

    ``sources``: ``{label: callable() -> listing}`` (tools/people.py backend
    shape: ``{name: count}``, a list, or ``{"error": ...}``). A source that
    fails keeps the names it gave last time.
    """

    def __init__(self, sources=None, clock=time.monotonic):
        self.sources = dict(sources or {})
        self._clock = clock
        self._mu = threading.Lock()
        self._by_source = {}
        self._names = []
        self.refreshed_at = None    # monotonic time of the last refresh with no failure
        self.tried_at = None        # monotonic time of the last refresh tried
        self._running = False

    def names(self):
        with self._mu:
            return list(self._names)

    def stale(self, max_age_s, retry_s=60.0):
        """A refresh is due: never complete, or older than ``max_age_s``; not
        tried within ``retry_s``."""
        now = self._clock()
        with self._mu:
            if self._running:
                return False
            if self.tried_at is not None and now - self.tried_at < retry_s:
                return False
            return self.refreshed_at is None or now - self.refreshed_at >= max_age_s

    def refresh(self):
        """Ask every source once (blocking: a worker thread's job). True when
        all answered."""
        with self._mu:
            if self._running:
                return False
            self._running = True
            self.tried_at = self._clock()
        ok = True
        try:
            got = {}
            for label, fn in self.sources.items():
                try:
                    names = _names_in(fn())
                except Exception:   # noqa: BLE001 - a dead service keeps the old names
                    names = None
                if names is None:
                    ok = False
                else:
                    got[label] = names
            with self._mu:
                self._by_source.update(got)
                seen, merged = set(), []
                for label in list(self.sources) + sorted(set(self._by_source)
                                                         - set(self.sources)):
                    for n in self._by_source.get(label, ()):
                        key = n.strip().casefold()
                        if key and key not in seen:
                            seen.add(key)
                            merged.append(n.strip())
                self._names = merged
                if ok:
                    self.refreshed_at = self._clock()
        finally:
            with self._mu:
                self._running = False
        return ok

    def refresh_soon(self, delay_s=0.0):
        """``refresh`` on a daemon thread, after ``delay_s``."""
        def run():
            if delay_s > 0:
                time.sleep(delay_s)
            self.refresh()
        threading.Thread(target=run, name="roster", daemon=True).start()


def run_reply(runner, busy, start):
    """``(success, message)`` for ``night/run``.

    Refuses with the plain reason when Alfie is busy (``busy``: the reason or
    '') or a pass is already running; otherwise calls ``start()`` (which puts
    ``runner.run_pass(force=True)`` on its own thread) and answers at once.
    """
    if runner is None:
        return False, "night jobs are off (night_enabled is false)"
    if runner.running():
        return False, "a night pass is already running"
    if busy:
        return False, f"not now: {busy}"
    start()
    return True, "started"


def status_reply(runner, extra=None):
    """``(success, message)`` for ``night/status``: the runner's status as JSON."""
    if runner is None:
        return False, "night jobs are off (night_enabled is false)"
    data = dict(runner.status())
    data.update(extra or {})
    return True, json.dumps(data, default=str)
