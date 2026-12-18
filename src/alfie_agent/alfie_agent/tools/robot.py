"""
robot — tools that read or move Alfie's body: robot_status, turn_head, gesture,
timer, skill, skill_list, task.

agent_node wires this module via ``configure(body=..., detect=..., skills=...)``:
``body`` is the ROS-side ``alfie_agent.body.Body``; ``detect(prompt)`` is the
same nanoowl call the `look` tool uses, so ``turn_head`` can turn toward a named
object; ``skills`` is the ``alfie_agent.skills.SkillRegistry``. ``skill`` runs
only what that registry holds: the policy knows its trained task strings and
nothing else, so there is no free-text way to start it. All
safety checks (e-stop, a running task owning the head, travel limits) live in
Body, next to the state they read, so the model can't talk its way past them.

``MOTION_TOOLS`` lists the tools that move the robot; the harness refuses them
for the rest of a turn once web content has entered it (see harness.run_turn
and tools.guard). ``timer`` is one only when it starts a skill
(``starts_motion``): a reminder is just words, a timer with ``skill`` drives
him later. ``task`` is not one: it only reports and stops, and a stop must
never be refused.
"""
from alfie_agent import head_motion as hm
from alfie_agent.tools import plan as plan_tool

_body = None
_detect = None
_skills = None

MOTION_TOOLS = frozenset({"turn_head", "gesture", "skill"})


def starts_motion(name, arguments):
    """A call to a tool outside MOTION_TOOLS that moves him all the same: a
    timer that runs a skill when it fires."""
    if name != "timer" or not isinstance(arguments, dict):
        return False
    action = str(arguments.get("action") or "set").lower()
    return action == "set" and bool(arguments.get("skill"))


# Horizontal FOV per detector camera stream. left_wide is idle_behavior's
# measured 104 deg; left_center is a 1:1 352-px crop of the 800-px eye, so
# tan(h/2) scales by 352/800 (~59 deg).
_HFOV = {"wide": 104.0, "center": 58.9}


def configure(body=None, detect=None, skills=None):
    global _body, _detect, _skills
    _body = body
    _detect = detect
    _skills = skills
    if body is not None:
        # Timers that run a skill go through the same checks as the skill tool.
        body.skill_runner = lambda name, args, origin=None: _skill(
            {"name": name, "args": args}, origin=origin)


def _err(msg):
    return {"error": msg}


def _need_body():
    return None if _body is not None else _err("my body isn't connected right now.")


def _hfov(source_topic):
    """The whole eye (wide, or full: the same view at native resolution) or
    the center crop."""
    return _HFOV["center"] if "center" in (source_topic or "") else _HFOV["wide"]


# What people call themselves when they mean "turn to whoever is talking".
_ASKER = frozenset({"me", "at me", "here", "over here", "this way", "us", "my face",
                    "my eyes", "the speaker", "speaker", "whoever is talking",
                    "the person talking", "the person speaking", "user", "the user"})


# --- handlers -------------------------------------------------------------------

def _robot_status(params):
    return _need_body() or _body.status()


def _turn_head(params):
    if (e := _need_body()):
        return e
    target = " ".join(str(params.get("target") or "").lower().split())
    if not target:
        return _err("say where or what to look at")
    hold = params.get("seconds")
    hold = None if hold is None else max(1.0, min(30.0, float(hold)))
    if target in hm.DIRECTIONS:
        bearing, elev = hm.DIRECTIONS[target]
        absolute = target in ("forward", "ahead", "center", "straight")
        res = _body.look(bearing, elev, relative=not absolute, hold_s=hold)
        return {**res, "target": target} if "error" not in res else res
    if target in _ASKER:
        return _body.look_at_person(hold_s=hold)
    if (who := _body.knows_person(target)):
        return _body.look_at_person(who, hold_s=hold)
    # Anything else is an object to find with the detector, then turn toward.
    if _detect is None:
        return _err("vision isn't available right now.")
    snap = _detect(target)
    if not snap or snap.get("error"):
        return snap or _err("I couldn't reach the vision detector.")
    dets = sorted(snap.get("detections", []), key=lambda d: -d.get("score", 0.0))
    if not dets:
        return {"found": False, "target": target,
                "result": f"I don't see {target} in front of me."}
    d = dets[0]
    cx, cy = (d["x0"] + d["x1"]) / 2.0, (d["y0"] + d["y1"]) / 2.0
    bearing, elev = hm.image_offset_to_angles(cx, cy, _hfov(snap.get("source_topic")))
    res = _body.look(bearing, elev, relative=True, hold_s=hold)
    if "error" in res:
        return res
    side = "left" if bearing > 3 else "right" if bearing < -3 else "straight ahead"
    return {**res, "found": True, "target": d.get("label") or target,
            "bearing": f"{abs(round(bearing))} degrees {side}"
            if side != "straight ahead" else side}


def _body_gestures():
    """name -> description of the arm / body gestures in the gesture library
    (alfie_gestures clips/), read when the tool list is built."""
    try:
        from alfie_gestures.library import Library
        good, _bad = Library().all()
    except Exception:   # noqa: BLE001 - no gesture package: head gestures only
        return {}
    return {n: c["description"] for n, c in good.items()}


def _gesture(params):
    if (e := _need_body()):
        return e
    name = str(params.get("name") or "").strip().lower().replace(" ", "_")
    if name in hm.GESTURES:
        return _body.gesture(name)
    clips = _body_gestures()
    if name not in clips:
        return _err(f"gestures are: {', '.join(list(hm.GESTURES) + sorted(clips))}")
    hand = str(params.get("hand") or "").strip().lower()
    return _body.play_gesture(name, mirror=hand == "left", origin="agent")


def _timer(params):
    if (e := _need_body()):
        return e
    action = str(params.get("action") or "set").lower()
    if action == "set":
        secs = float(params.get("minutes") or 0) * 60 + float(params.get("seconds") or 0)
        if params.get("at"):
            secs = _seconds_until(str(params["at"]), params.get("day"))
            if secs is None:
                return _err("at must be a clock time like 18:00 or 6:30 pm, and day a "
                            "coming day: tomorrow, friday or 2026-12-24")
        elif params.get("day"):
            return _err("say what time that day, in at")
        skill = params.get("skill")
        if skill and (_skills is None or _skills.get(str(skill)) is None):
            return _err(f"no skill named {skill!r}")
        every = params.get("every_minutes")
        if every and not secs:
            secs = float(every) * 60
        args = params.get("args") if isinstance(params.get("args"), dict) else {}
        return _body.timer_set(secs, params.get("label"), skill=skill or None, args=args,
                               every_s=float(every) * 60 if every else None,
                               **({"remind": params["remind"]} if params.get("remind") else {}))
    if action == "list":
        return _body.timer_list()
    if action == "cancel":
        return _body.timer_cancel(params.get("label"))
    return _err("action must be set, list or cancel")


_DAYS = ("monday", "tuesday", "wednesday", "thursday", "friday", "saturday", "sunday")


def _seconds_until(text, day=None):
    """Seconds from now until a clock time: '18:00', '6:30 pm', '6pm', 'noon'.
    With no ``day`` the next time the clock shows it; else today, tomorrow, a
    weekday (the coming one) or a date (2026-12-24). None if it can't be read
    or has gone by."""
    import datetime as dt
    import re
    text = {"noon": "12:00", "midnight": "00:00"}.get(text.strip().lower(), text)
    m = re.fullmatch(r"\s*(\d{1,2})(?::(\d{2}))?\s*([ap]\.?m\.?)?\s*", text.lower())
    if not m:
        return None
    hour, minute = int(m.group(1)), int(m.group(2) or 0)
    if m.group(3):
        if hour > 12:
            return None
        hour = hour % 12 + (12 if m.group(3).startswith("p") else 0)
    if hour > 23 or minute > 59:
        return None
    now = dt.datetime.now()
    at = now.replace(hour=hour, minute=minute, second=0, microsecond=0)
    day = " ".join(str(day or "").lower().split())
    day = day.removeprefix("on ").removeprefix("next ").removeprefix("this ")
    if not day:
        if at <= now:
            at += dt.timedelta(days=1)
    elif day == "tomorrow":
        at += dt.timedelta(days=1)
    elif day in _DAYS:
        at += dt.timedelta(days=(_DAYS.index(day) - now.weekday()) % 7)
        if at <= now:
            at += dt.timedelta(days=7)
    elif day != "today":
        try:
            at = dt.datetime.combine(dt.date.fromisoformat(day), at.time())
        except ValueError:
            return None
    return (at - now).total_seconds() if at > now else None


def _task(params):
    if (e := _need_body()):
        return e
    action = str(params.get("action") or "").lower().replace(" ", "_")
    if action in ("stop", "cancel"):
        stopped = _body.stop_all("stopped when asked")
        if not stopped:
            return {"ok": True, "result": "nothing was moving"}
        return {"ok": True, "stopped": stopped, "result": "stopped " + " and ".join(
            {"plan": "the plan", "task": "the task", "policy": "the GR00T policy",
             "head": "the head motion"}[s]
            for s in stopped)}
    if action == "status":
        return _body.task_status()
    if action == "stop_watching":
        return _body.stop_watching(str(params.get("who") or "").strip() or None)
    return _err("action must be status or stop, or stop_watching with who "
                "(start one with the skill tool)")


def _skill(params, origin=None):
    if params.get("name") == "plan":     # the model sometimes takes it for a skill
        inner = params.get("args") if isinstance(params.get("args"), dict) else {}
        return plan_tool.call_tool("plan", {**inner, **{
            k: v for k, v in params.items() if k not in ("name", "args")}})
    if _skills is None:
        return _err("my skills aren't loaded right now.")
    # Tolerate arguments given beside the name instead of inside args.
    args = params.get("args")
    if not isinstance(args, dict):
        args = {k: v for k, v in params.items() if k not in ("name", "args")}
    res = _skills.resolve(params.get("name"), args)
    if "plan" not in res:
        return res              # an error, or a prompt skill's instructions
    if (e := _need_body()):
        return e
    if res["plan"].get("kind") == "errand":
        return _body.run_errand(res["plan"], origin=origin)
    return _body.run_skill(res["plan"], origin=origin)


_noticed = None      # {"heard": fn(minutes), "where_is": fn(what), "pointing": fn()}


def configure_noticed(backend):
    global _noticed
    _noticed = backend


def _noticed_tool(params):
    if not _noticed:
        return _err("my senses aren't connected (alfie_senses isn't running).")
    action = str(params.get("action") or "heard").lower().replace(" ", "_")
    if action in ("heard", "sound", "sounds", "hear"):     # the model says these too
        return _noticed["heard"](float(params.get("minutes") or 30))
    if action == "where_is":
        what = str(params.get("what") or "").strip()
        if not what:
            return _err("say what to look up, e.g. keys")
        return _noticed["where_is"](what)
    if action == "pointing":
        return _noticed["pointing"]()
    return _err("action must be heard, where_is or pointing")


def _skill_list(params):
    if _skills is None:
        return _err("my skills aren't loaded right now.")
    return _skills.listing(str(params.get("query") or ""))


# --- MCP-shaped module interface ---

_TOOLS = [
    {
        "name": "robot_status",
        "description": "Your own health: e-stop, motors, servo temperatures and "
                       "voltage, back, computer temperatures, wifi, running task.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "name": "turn_head",
        "description": "Physically turn your head: 'look left/up/at me', 'face "
                       "the door', 'look at the red cup'. Target is a direction "
                       "(left, right, up, down, forward, behind), 'me' for "
                       "whoever is talking to you, a person's name, or an object.",
        "parameters": {
            "type": "object",
            "properties": {"target": {"type": "string"},
                           "seconds": {"type": "number"}},
            "required": ["target"],
        },
    },
    {
        "name": "gesture",
        "description": "Head gesture: nod, shake, tilt or look_around.",
        "parameters": {
            "type": "object",
            "properties": {"name": {"type": "string"}},
            "required": ["name"],
        },
    },  # list_tools adds the body gestures from the gesture library
    {
        "name": "timer",
        "description": "Timers and reminders: action set (minutes/seconds, or at "
                       "a clock time like '18:00', with day for another day: "
                       "tomorrow, friday, 2026-12-24; label), list, or cancel "
                       "(label). You announce when one finishes. 'Remind me to "
                       "...': put what in remind. With skill (+ args) the "
                       "timer runs that skill instead ('at 6 tell everyone "
                       "dinner is ready'); every_minutes repeats it ('check on "
                       "the dog every hour').",
        "parameters": {
            "type": "object",
            "properties": {"action": {"type": "string"},
                           "minutes": {"type": "number"},
                           "seconds": {"type": "number"},
                           "at": {"type": "string"},
                           "day": {"type": "string"},
                           "remind": {"type": "string"},
                           "label": {"type": "string"},
                           "skill": {"type": "string"},
                           "args": {"type": "object"},
                           "every_minutes": {"type": "number"}},
            "required": ["action"],
        },
    },
    {
        "name": "skill",
        "description": "Run one of your skills by name (physical tasks such as "
                       "picking things up, cleaning the room, going somewhere or "
                       "taking someone a message; args as that skill lists "
                       "them). Skills that fit a request are shown to you with "
                       "it; skill_list finds others. Run one ONLY "
                       "when the user asks you to do it now. A question about a "
                       "skill, or about a run that already happened, is NOT a "
                       "request: answer it (task status has the last result).",
        "parameters": {
            "type": "object",
            "properties": {"name": {"type": "string"},
                           "args": {"type": "object"}},
            "required": ["name"],
        },
    },
    {
        "name": "skill_list",
        "description": "List the skills you have, optionally only those matching "
                       "query. For 'what can you do?' or when no shown skill fits.",
        "parameters": {
            "type": "object",
            "properties": {"query": {"type": "string"}},
            "required": [],
        },
    },
    {
        "name": "noticed",
        "description": "What you have noticed on your own: action heard (sounds "
                       "in the last minutes and which way: doorbell, knocking, "
                       "barking, alarms), where_is (what: where and when you last "
                       "saw a thing such as keys, phone, remote, glasses; the "
                       "find_object skill goes and gets it), pointing (where "
                       "someone just pointed: 'go over there' -> go_there).",
        "parameters": {
            "type": "object",
            "properties": {"action": {"type": "string"},
                           "what": {"type": "string"},
                           "minutes": {"type": "number"}},
            "required": ["action"],
        },
    },
    {
        "name": "task",
        "description": "What your body is doing, whoever started it (a request, "
                       "a wave, a timer, an operator): action status (what is "
                       "running and why, its stage, the last result, holding, "
                       "watches), stop (stops whatever is moving you: a skill or "
                       "errand, a GR00T policy run, a head motion) or "
                       "stop_watching (who: a 'tell me when you see' watch).",
        "parameters": {
            "type": "object",
            "properties": {"action": {"type": "string"},
                           "who": {"type": "string"}},
            "required": ["action"],
        },
    },
]

_HANDLERS = {"robot_status": _robot_status, "turn_head": _turn_head,
             "gesture": _gesture, "timer": _timer, "skill": _skill,
             "skill_list": _skill_list, "task": _task, "noticed": _noticed_tool}


def list_tools():
    tools = [dict(t) for t in _TOOLS]
    body = _body_gestures()
    if body:
        for t in tools:
            if t["name"] == "gesture":
                t["description"] = (
                    "Head gesture (nod, shake, tilt, look_around) or a body gesture: "
                    + "; ".join(f"{n} ({d.rstrip('.')})" if d else n
                                for n, d in sorted(body.items()))
                    + ". Body gestures use the right hand; hand: left for the left.")
                t["parameters"] = {
                    "type": "object",
                    "properties": {"name": {"type": "string"},
                                   "hand": {"type": "string", "enum": ["right", "left"]}},
                    "required": ["name"],
                }
    return tools


def spoken_gestures():
    """The body gestures a reply may carry as <g:NAME> tags."""
    try:
        from alfie_gestures.library import Library
        good, _bad = Library().all()
    except Exception:   # noqa: BLE001
        return []
    return sorted(n for n, c in good.items() if c.get("spoken"))


def call_tool(name, arguments):
    handler = _HANDLERS.get(name)
    if handler is None:
        return _err(f"unknown tool: {name}")
    try:
        return handler(arguments or {})
    except (TypeError, ValueError) as e:
        return _err(f"bad arguments: {e}")
