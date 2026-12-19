"""
plan — several things in order: "go to the kitchen, see what's on the counter,
then come back and tell me".

The model writes the request down once, as short plain steps (the ``plan``
tool), and agent_node works through them: one model turn per step
(``step_message``), with every tool, the skills that match *that step* and
what the earlier steps found. A step that moves the body stays open until the
movement ends. Before this, Alfie drove to the kitchen and stopped: "then come
back" was only something he had said (conversation log 2026-12-16 09:34).

Plain steps rather than tool calls written in advance, because a later step can
depend on what an earlier one finds, and because the prefetch offers the model
three skills per message: matched on a whole multi-step request it often leaves
out one that is needed, matched on one step it rarely does.

``Plan`` holds the steps and words them; ``PlanRunner`` works through them on a
thread of its own. Neither knows ROS or the LLM: the runner acts through a small
interface (agent_node's ``_PlanAct``, the fake in test/test_plan.py):

    ready() -> bool       block until a step may start (nobody talking, nothing
                          moving); False when the plan is over
    turn(message, match_on, deciding, tainted) -> Turn | None
                          one model turn; None when someone spoke first and no
                          tool had run
    wait(task, alive) -> (ok, said) | None
                          until the movement a step started ends; None if stopped
    settle(calls, alive)  until a head motion or gesture is over
    sleep(seconds, alive) -> bool
    say(text), log(text)

A step is ``todo``, ``doing``, ``done``, ``failed`` or ``skipped``. The plan is
``running`` until every step is closed, or it is cancelled. A failed step gets a
turn of its own in which the model tries it again (once), skips it or gives up.

What a step read from the web or lloyd is kept from the steps that can move him,
as the harness does within a turn: it is shown only to a step that just says
something, and that turn may not move (``Plan.shows_outside``).
"""
import json
import re
import threading
import time
from dataclasses import dataclass, field

MAX_STEPS = 12
MAX_TRIES = 2            # a step that failed may be tried again once
MAX_WAIT_S = 3600.0
RESULT_MAX = 300         # characters of a step's result shown to later steps

_NUMBERED_RE = re.compile(r"^\s*(?:step\s*)?(?:\d+\s*[.):-]|[-*•])\s*", re.I)
_THEN_RE = re.compile(r"^(?:and\s+)?(?:then|next|after that|finally|lastly)\b[\s,]*", re.I)

_NUMBERS = {"a": 1, "an": 1, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5,
            "six": 6, "seven": 7, "eight": 8, "nine": 9, "ten": 10, "fifteen": 15,
            "twenty": 20, "thirty": 30, "forty-five": 45, "sixty": 60, "half a": 0.5,
            "a few": 3, "a couple of": 2}
_WAIT_RE = re.compile(
    r"^(?:wait|stay|pause|stand by|hold on)\b(?:\s+(?:here|there))?(?:\s+for)?\s+"
    r"(?P<n>\d+(?:\.\d+)?|" + "|".join(sorted(_NUMBERS, key=len, reverse=True)) + r")\s*"
    r"(?P<unit>seconds?|secs?|minutes?|mins?|hours?|moments?)\b[\s.]*$", re.I)


# Commands a clause of a request can start with.
_VERBS = set("""go come head drive run walk move turn back wait stay stop look see check find
search get grab pick take bring carry put drop give hand throw hold tell ask say report let show
wave nod shake tilt dance point introduce follow clean tidy open close return greet visit remind
set finish""".split())
_MOVES = {"go", "come", "head", "drive", "run", "walk", "move", "turn", "back", "return"}
_WORD_RE = re.compile(r"[a-z']+")
# Steps that are only words: every other command needs a tool, so a turn that
# answers one with words alone has done nothing.
_SAYS = {"tell", "say", "ask", "report", "let", "show", "greet", "introduce", "remind",
         "wait", "stay", "stop", "finish", "give"}
_SPEECH_RE = re.compile(r"\b(tell|ask|say|let|remind)\b", re.I)
_AND_RE = re.compile(r"\s*,?\s+and\s+(?:then\s+)?|\s*,\s*(?:then\s+)?", re.I)


def _split_compound(text):
    """Split "come back and report what's there" into two steps. Only after a
    move (the step ends when the move does, so what follows would be lost): in "tell
    Danny to come and eat" or "pick it up and throw it away" the "and" belongs
    to the step."""
    m = _AND_RE.search(text)
    if m is None:
        return [text]
    first, rest = text[:m.start()].strip(" ,"), text[m.end():].strip()
    verbs = [(_WORD_RE.findall(part.lower()) or [""]) for part in (first, rest)]
    if len(verbs[0]) < 2 or verbs[0][0] not in _MOVES or verbs[1][0] not in _VERBS \
            or _SPEECH_RE.search(first):
        return [text]
    return [first] + _split_compound(rest)


def parse_steps(value):
    """The ``steps`` argument as a list of plain strings, one action each: a
    list, a JSON list in a string, or lines of text (numbered or not)."""
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except ValueError:
            pass
    if isinstance(value, str):
        value = value.splitlines()
    if not isinstance(value, (list, tuple)):
        return []
    out = []
    for item in value:
        if isinstance(item, dict):      # {"step": "go to the kitchen"}
            item = next((v for v in item.values() if isinstance(v, str)), "")
        text = " ".join(str(item).split())
        text = _THEN_RE.sub("", _NUMBERED_RE.sub("", text)).strip().rstrip(".")
        if text:
            out += _split_compound(text)
    return out


def wait_seconds(text):
    """How long a step like "wait two minutes" waits, or None if it isn't one.
    Such a step needs no model turn (and a timer would end it at once)."""
    m = _WAIT_RE.match(text.strip())
    if not m:
        return None
    n = m.group("n").lower()
    n = _NUMBERS[n] if n in _NUMBERS else float(n)
    unit = m.group("unit").lower()
    scale = 3600 if unit.startswith("h") else 60 if unit.startswith("min") else \
        5 if unit.startswith("mom") else 1
    return min(MAX_WAIT_S, n * scale)


_LEAD_RE = re.compile(
    r"^(?:(?:hey|ok|okay|alfie|please|now|so|also|just|first|next|finally|lastly|maybe|"
    r"afterwards?|and|then|after that|to|"
    r"(?:can|could|would|will) you|i(?:'d| would) like you to|i (?:want|need) you to|"
    r"you (?:can|could|should)|when you(?:'re| are| get)? (?:done|finished|there|back))\b[\s,]*)+",
    re.I)
_CLAUSE_RE = re.compile(r"[,;.!?]+|\band\b|\bthen\b|\bafter that\b|\bbefore\b", re.I)
_ORDER_RE = re.compile(r"\b(?:then|next|after that|afterwards?|finally|lastly)\b", re.I)
_QUESTION_RE = re.compile(
    r"^(?:(?:hey|ok|okay|so|and|alfie)\b[\s,]*)*(?:what|how|why|who|when|where|which|did|do|does|"
    r"have|has|is|are|was|were)\b", re.I)

CUE = ("(This asks for more than one thing. Unless one skill does all of it, call plan now "
       "with action set and every step in order, each step one single action in their own "
       "words, not a skill's name: \"go to the kitchen\", \"come back\", \"tell {who} what you "
       "saw\". Don't start the first one with skill.)")


def cue(text, who=""):
    """``CUE`` when the request reads like several commands in a row, else ''.

    Only a nudge: the model still decides. Without it the model often just
    starts the first thing, and the rest of the request is lost
    (eval/plan_eval.py)."""
    if _QUESTION_RE.match(text or ""):
        return ""
    commands = 0
    for clause in _CLAUSE_RE.split(text or ""):
        words = _WORD_RE.findall(_LEAD_RE.sub("", clause.strip()).lower())
        commands += bool(words) and words[0] in _VERBS
    # "Go to the lounge, then the kitchen": one command, but in an order.
    if commands >= 2 or (commands and _ORDER_RE.search(text)):
        return CUE.format(who=who or "them")
    return ""


class Plan:
    """The steps and how far they are. Thread-safe: the tool, the step turns,
    the body's worker and the tick all touch it."""

    def __init__(self, steps, request="", who="", origin=None):
        self.request, self.who = request, who
        self.origin = origin          # (x, y, yaw) where it began: "come back here"
        self.t0 = time.monotonic()
        self.ended = None             # why it is over, once it is
        self._lock = threading.RLock()
        self.steps = [self._step(s) for s in steps]

    @staticmethod
    def _step(text):
        return {"text": text, "state": "todo", "result": "", "tries": 0, "outside": False}

    # --- where it is --------------------------------------------------------------

    def current(self):
        """(index, step) of the first step that isn't closed, or (None, None)."""
        with self._lock:
            for i, s in enumerate(self.steps):
                if s["state"] in ("todo", "doing", "failed"):
                    return i, s
            return None, None

    def running(self):
        with self._lock:
            return self.ended is None and self.current()[0] is not None

    def left(self):
        """The steps that were not carried out."""
        with self._lock:
            return [s["text"] for s in self.steps if s["state"] not in ("done", "skipped")]

    def last_step(self):
        """The current step is the last open one."""
        with self._lock:
            return sum(s["state"] in ("todo", "doing", "failed") for s in self.steps) == 1

    def speaks(self, i):
        """Step ``i`` is something to say: words alone can do it."""
        with self._lock:
            return first_verb(self.steps[i]["text"]) in _SAYS

    def moves_on(self, i, name, args):
        """A tool call made in step ``i``, which only says something, that sets
        off on the step after it: go_back for "come back" in "say hello"."""
        with self._lock:
            after = self.steps[i + 1] if i + 1 < len(self.steps) else None
            if name != "skill" or after is None or after["state"] != "todo" \
                    or not self.speaks(i) or first_verb(after["text"]) not in _MOVES:
                return False
            if str(args.get("name") or "").lower().split("_")[0] not in _MOVES:
                return False
            inner = args.get("args") if isinstance(args.get("args"), dict) else args
            place = str(inner.get("place") or "").lower()
            return place in after["text"].lower()      # "tell Sam": the way to Sam is not it

    # --- changing it --------------------------------------------------------------

    def begin(self, i):
        """Mark step ``i`` as being done; False if it no longer should be."""
        with self._lock:
            if self.ended is not None or self.current()[0] != i:
                return False
            s = self.steps[i]
            s.update(state="doing", tries=s["tries"] + 1)
            return True

    def finish(self, i, ok, result="", outside=False):
        """Step ``i`` ended. A late report (it was skipped meanwhile) is dropped.
        ``outside``: the result holds web or relayed content."""
        with self._lock:
            s = self.steps[i]
            if self.ended is not None or s["state"] != "doing":
                return False
            s["state"] = "done" if ok else "failed"
            s["result"] = " ".join(str(result or "").split())[:RESULT_MAX]
            s["outside"] = bool(outside)
            return True

    def reopen(self, i):
        """Step ``i`` was interrupted before it did anything (someone spoke):
        do it again, without counting a try."""
        with self._lock:
            s = self.steps[i]
            if s["state"] == "doing":
                s.update(state="todo", tries=max(0, s["tries"] - 1))

    def retry(self):
        with self._lock:
            i, s = self.current()
            if s is None or s["state"] != "failed":
                return {"error": "no step has failed"}
            if s["tries"] >= MAX_TRIES:
                return {"error": "that step was already tried again; skip it or cancel"}
            s["state"] = "todo"
            return {"ok": True, "trying_again": s["text"]}

    def skip(self, number=None):
        """Skip step ``number`` (1-based; default the current one)."""
        with self._lock:
            i = self.current()[0] if number is None else int(number) - 1
            if i is None or not 0 <= i < len(self.steps):
                return {"error": f"the plan has steps 1 to {len(self.steps)}"}
            s = self.steps[i]
            if s["state"] in ("done", "skipped"):
                return {"error": f"step {i + 1} is already {s['state']}"}
            was = s["state"]
            s["state"] = "skipped"
            return {"ok": True, "skipped": s["text"], "was_doing_it": was == "doing"}

    def add(self, steps):
        with self._lock:
            if len(self.steps) + len(steps) > MAX_STEPS:
                return {"error": f"a plan has at most {MAX_STEPS} steps"}
            self.steps += [self._step(s) for s in steps]
            return {"ok": True, "steps": self.listing()}

    def end(self, why):
        with self._lock:
            if self.ended is None:
                self.ended = why

    # --- wording it ---------------------------------------------------------------

    def shows_outside(self, i):
        """Step ``i`` is told what earlier steps read from outside: it only says
        something, so its turn can do without moving."""
        with self._lock:
            return first_verb(self.steps[i]["text"]) in _SAYS and \
                any(s["outside"] for s in self.steps[:i])

    def listing(self, outside=False):
        """The steps as lines; ``outside``: with what came from the web."""
        with self._lock:
            out = []
            for i, s in enumerate(self.steps, 1):
                result = s["result"]
                if result and s["outside"] and not outside:
                    result = "you will be shown what it found when you tell it"
                note = {"todo": "", "doing": " (doing it now)"}.get(
                    s["state"], f" ({s['state']}{': ' + result if result else ''})")
                out.append(f"{i}. {s['text']}{note}")
            return out

    def describe(self):
        """The plan as a '(...)' line for a turn someone started by speaking."""
        who = f"{self.who} asked for it" if self.who else "you were asked for it"
        return (f"(Working through a plan, because {who}: {'; '.join(self.listing())}. "
                "You go on with it by yourself after this reply. To change it, call "
                "plan: if they want something more done, action add with steps; to leave "
                "one out, action skip with its number; to give it all up, action cancel.)")


def first_verb(text):
    words = _WORD_RE.findall(_LEAD_RE.sub("", text.strip()).lower())
    return words[0] if words else ""


def _header(plan, outside=False):
    who = plan.who or "Someone"
    asked = f'{who} asked: "{plan.request}"\n' if plan.request else ""
    return (f"(Nobody spoke just now. You are working through a plan by yourself.)\n"
            f"{asked}Your plan:\n" + "\n".join(plan.listing(outside)))


def step_message(plan, i):
    """What the model is told to carry out step ``i``."""
    s = plan.steps[i]
    with plan._lock:
        rest = any(x["state"] == "todo" for x in plan.steps[i + 1:])
    lines = [_header(plan, plan.shows_outside(i)), "", f"Do step {i + 1} now: {s['text']}."]
    lines.append("If it needs a tool, call it, with nothing said before the call. If it is "
                 "something to say, say it to them now, using the results above."
                 + (" Do only this step; the others come after it." if rest else "")
                 + " Whatever you write is spoken aloud to the people around you: one or two "
                   "sentences meant for them, never about steps, the plan, tools or what you "
                   "do next.")
    return "\n".join(lines)


def failed_message(plan, i):
    """What the model is told when step ``i`` failed, to choose how to go on."""
    s = plan.steps[i]
    why = "no reason given" if s["outside"] or not s["result"] else s["result"]
    retry = "action retry if trying again could work; " if s["tries"] < MAX_TRIES else ""
    if plan.last_step():
        how = retry + "action cancel to leave it at that (no steps come after it)."
    else:
        how = (retry + "action cancel if a later step happens at the place you didn't get to, "
               "or needs what this step was to get or find out; action skip if the later "
               "steps have nothing to do with it.")
    return "\n".join([
        _header(plan), "", f"Step {i + 1} failed: {why}",
        f"Choose how to go on and call plan once: {how} Then say in one short sentence "
        "to the people around you what went wrong and what you are doing about it, "
        "without talking about steps or tools."])


def ended_line(plan):
    """What to say when the plan stops early without the model's own words."""
    with plan._lock:
        left = [s["text"] for s in plan.steps if s["state"] == "todo"]
    if not left:
        return "So I'm leaving it at that."
    return "So I stopped there, and didn't do the rest: " + "; ".join(left) + "."


@dataclass
class Turn:
    """What one model turn did: its last words, the tools it called as (name,
    arguments, result), the movement it started, and whether web or relayed
    content entered it."""

    reply: str = ""
    calls: list = field(default_factory=list)
    task: object = None
    outside: bool = False


# Tools that only ask about himself: calling one does no step.
_ASIDE = {"skill_list", "task", "plan"}
_MOVERS = {"skill", "turn_head", "gesture"}


def judge(text, turn):
    """(ok, result) of a step whose turn started no movement: done when a tool
    that could do it worked (an extra call that failed doesn't undo it)."""
    verb = first_verb(text)
    # The words are the step: a gesture that went with them may fail.
    aside = _ASIDE | {"gesture"} if verb in _SAYS and turn.reply else _ASIDE
    did = [(name, res) for name, _, res in turn.calls if name not in aside]
    errors = [res["error"] for _, res in did if isinstance(res, dict) and res.get("error")]
    worked = [res for name, res in did if not (isinstance(res, dict) and res.get("error"))
              and (name in _MOVERS or verb not in _MOVES)]
    if worked:
        return True, turn.reply or json.dumps(worked[-1], ensure_ascii=False, default=str)
    if errors:
        return False, errors[-1]
    if verb in _VERBS and verb not in _SAYS:
        return False, "nothing was done: no tool was called"
    return True, turn.reply


class PlanRunner:
    """Works through a plan (see the module docstring)."""

    def __init__(self, plan, act):
        self.plan, self.act = plan, act

    def run(self):
        plan, act = self.plan, self.act
        try:
            while plan.running() and act.ready():
                i, s = plan.current()
                if s is None:
                    break
                if s["state"] == "failed":
                    self._decide(i, s)
                else:
                    self._step(i, s)
        except Exception as e:   # noqa: BLE001 - never leave a plan half alive
            act.log(f"the plan crashed: {e!r}")
            plan.end("something went wrong")
            act.say("Something went wrong. " + ended_line(plan))

    def _step(self, i, s):
        plan, act = self.plan, self.act
        if not plan.begin(i):
            return
        act.log(f"step {i + 1}/{len(plan.steps)}: {s['text']}")

        def alive():
            return plan.ended is None and s["state"] == "doing"
        seconds = wait_seconds(s["text"])
        if seconds is not None:
            if act.sleep(seconds, alive):
                plan.finish(i, True, "waited")
            return
        turn = act.turn(step_message(plan, i), s["text"], tainted=plan.shows_outside(i))
        if turn is None:
            plan.reopen(i)
            return
        if turn.task is not None:
            got = act.wait(turn.task, alive)      # it says how it went itself
            if got is not None:
                self._finish(i, *got, outside=turn.outside)
            return
        act.settle(turn.calls, alive)
        ok, result = judge(s["text"], turn)
        if turn.reply and (turn.calls or ok):
            act.say(turn.reply)
        self._finish(i, ok, result, outside=turn.outside)

    def _finish(self, i, ok, result, outside):
        if self.plan.finish(i, ok, result, outside):
            self.act.log(f"step {i + 1} {'done' if ok else 'failed'}: {result}")

    def _decide(self, i, s):
        plan, act = self.plan, self.act
        if plan.last_step() and s["tries"] >= MAX_TRIES:
            plan.end("the last step failed")      # he has said why
            return
        turn = act.turn(failed_message(plan, i), "", deciding=True)
        if turn is None:
            return                                # someone spoke: ask again after
        reply = turn.reply
        if s["state"] == "failed" and plan.ended is None:
            # No choice made: what it wrote instead is it thinking aloud about
            # steps and tools (50 s of it spoken on 2026-12-18), not an answer.
            plan.end(f"step {i + 1} failed")
            reply = ""
        act.log(f"after the failure: {plan.ended or s['state']}")
        if reply or plan.ended:
            act.say(reply or ended_line(plan))
