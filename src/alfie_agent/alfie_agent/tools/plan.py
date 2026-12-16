"""
plan — the tool that turns a request with several steps into a plan Alfie works
through by himself (alfie_agent/plan.py).

agent_node wires it with ``configure(backend)``: ``{"start": fn(steps),
"current": fn() -> Plan or None, "skip": fn(number), "cancel": fn()}``. ``start``
and ``skip`` live there because they touch what the body is doing.

``plan`` is refused after web content like a motion tool (``MOTION_TOOLS``): its
steps move the robot. Cancelling never is: ``task`` stop ends a plan too.
"""
from alfie_agent import plan as plans

_backend = None

MOTION_TOOLS = frozenset({"plan"})


def configure(backend=None):
    global _backend
    _backend = backend


def _err(msg):
    return {"error": msg}


def _plan(params):
    if not _backend:
        return _err("I can't work through plans right now.")
    action = str(params.get("action") or ("set" if params.get("steps") else "status")).lower()
    plan = _backend["current"]()
    if action in ("set", "start", "add"):
        steps = plans.parse_steps(params.get("steps"))
        if not steps:
            return _err("give steps: a list of short commands, in order")
        if len(steps) > plans.MAX_STEPS:
            return _err(f"a plan has at most {plans.MAX_STEPS} steps")
        if action == "add" and plan is not None:
            return plan.add(steps)
        return _backend["start"](steps)
    if plan is None:
        return {"ok": True, "result": "no plan is running"} if action in ("status", "cancel") \
            else _err("no plan is running")
    if action == "status":
        return {"steps": plan.listing()}
    if action == "skip":
        return _backend["skip"](params.get("step"))
    if action == "retry":
        return plan.retry()
    if action in ("cancel", "stop"):
        return _backend["cancel"]()
    return _err("action must be set, add, skip, retry, cancel or status")


_TOOLS = [
    {
        "name": "plan",
        "description": "Do several things one after another. When a request has two or "
                       "more things to do in order ('go to the kitchen and then come "
                       "back', 'see what's on the counter, then come tell me'), call "
                       "this once, INSTEAD of skill, with action set and steps: every "
                       "step in order, each one action in plain words with the names, "
                       "places and words they used, not a skill's name. You then carry "
                       "the steps out one by one by yourself. A single thing to do is "
                       "not a plan, even if its skill goes somewhere and returns. For "
                       "the running plan: add (steps at the end), skip (step number), "
                       "retry, cancel, status.",
        "parameters": {
            "type": "object",
            "properties": {"action": {"type": "string"},
                           "steps": {"type": "array", "items": {"type": "string"}},
                           "step": {"type": "integer"}},
            "required": ["action"],
        },
    },
]


def list_tools():
    return [dict(t) for t in _TOOLS]


def call_tool(name, arguments):
    if name != "plan":
        return _err(f"unknown tool: {name}")
    try:
        return _plan(arguments or {})
    except (TypeError, ValueError) as e:
        return _err(f"bad arguments: {e}")
