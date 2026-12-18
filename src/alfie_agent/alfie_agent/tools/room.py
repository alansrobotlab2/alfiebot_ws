"""
room — "which room am I in?" from the map, or via the alfie_room room service.

Where there are no rooms drawn on a map, or Alfie isn't sure where he is on it,
room-awareness is appearance-based: the alfie_room
``room_node`` embeds camera views and matches them against rooms it has been
*taught*. This module is the agent-facing half — tools the LLM can call,
talking to that node over its local HTTP endpoint (the same shape as
``qmd_search`` talking to QMD):

  * ``learn_room(name, replace?)`` -> look all the way around (the head sweeps
    0 to -180, then back through 0 to +180, a view every 45 deg) and remember
    those views as ``name``. Learning again from another spot adds views;
    ``replace`` starts the room over.
  * ``identify_room(look_around?)`` -> which known room this is. With navigation
    running and the rooms drawn on the map (Foxglove Map Editor), that is the
    outline he stands in. Otherwise one look straight ahead; if that isn't a
    confident match (or ``look_around`` is set) the head does the same sweep and
    all the views are matched
    together, which doesn't depend on which way the robot happens to face.
  * ``forget_room(name)`` / ``list_rooms`` -> manage what has been learned.

Configured via ``configure(room_url, body=...)``: the ROS node passes its
``room_url`` param and its ``Body``, which owns the head (``Body.sweep_head``).
Without a body (or with the head unavailable) learning falls back to the one
view in front of the cameras and says so. If the service is down every tool
returns a clear error dict instead of raising, so a missing vision node never
crashes a conversation turn.
"""
import requests

from alfie_agent import head_motion as hm

_ROOM_URL = None
_body = None
# (connect, read). The first request lazily loads the vision model on the node,
# so the read timeout is generous; later requests are fast.
_TIMEOUT = (5, 30)

# Tools that move the head (and forget_room, which destroys learned rooms): the
# harness refuses these for the rest of a turn once web content has entered it.
MOTION_TOOLS = frozenset({"learn_room", "identify_room", "forget_room"})

# An identify sweep stops as soon as the views so far agree: at least this many,
# a confident match, and a clear lead over the runner-up (stricter than the
# node's own margin, since fewer views have been compared).
EARLY_MIN_VIEWS = 3
EARLY_MARGIN = 0.1


def configure(room_url, body=None):
    """Point the room tools at the room_node HTTP base URL
    (e.g. ``http://localhost:8182/``) and the ROS-side Body that turns the head.
    """
    global _ROOM_URL, _body
    _ROOM_URL = (room_url or "").rstrip("/")
    _body = body


def _err(msg):
    return {"error": msg}


def _request(method, path, payload=None):
    if not _ROOM_URL:
        return None, _err("room recognition not configured (no room_url)")
    try:
        if method == "GET":
            r = requests.get(_ROOM_URL + path, timeout=_TIMEOUT)
        else:
            r = requests.post(_ROOM_URL + path, json=payload or {}, timeout=_TIMEOUT)
        data = r.json()
    except requests.exceptions.ConnectionError:
        return None, _err("room recognition unavailable (vision node not running)")
    except requests.exceptions.Timeout:
        return None, _err("room recognition timed out")
    except Exception as e:
        return None, _err(f"room recognition failed: {e}")
    if isinstance(data, dict) and data.get("error") and "forgotten" not in data:
        return None, {"error": data["error"]}
    return data, None


def _post(path, payload=None):
    return _request("POST", path, payload)


def _confident(data, margin=EARLY_MARGIN):
    return (not data.get("unknown") and data.get("room") is not None
            and data.get("score", 0.0) - data.get("runner_up_score", 0.0) >= margin)


def _sweep_captures(early_stop=False):
    """Sweep the head, capturing a view at every stop. With ``early_stop`` the
    views so far are matched after each stop from EARLY_MIN_VIEWS on, and the
    sweep ends once they confidently agree on a room.

    Returns (capture ids, sweep result, error dict); the error is set when the
    head couldn't move at all or a capture failed.
    """
    if _body is None:
        return [], None, _err("my body isn't connected right now")
    ids, failure = [], {}

    def at_stop(yaw):
        data, err = _post("/capture", {"fresh": True, "label": f"yaw {yaw:+.2f}"})
        if err:
            failure.update(err)
            return False
        ids.append(data["capture"])
        if early_stop and len(ids) >= EARLY_MIN_VIEWS:
            interim, ierr = _post("/classify", {"captures": ids, "interim": True})
            if not ierr and _confident(interim):
                return "done"
        return True

    sweep = _body.sweep_head(hm.room_sweep_yaws(), at_stop)
    if failure:
        return ids, sweep, failure
    if not ids and sweep.get("error"):
        return ids, sweep, {"error": sweep["error"]}
    return ids, sweep, None


def _verdict(data, looked_around):
    # ``say`` is the whole answer: recognition knows a room's name, not what
    # is in it, and without a sentence to say the model narrates furniture.
    known = data.get("known_rooms", [])
    out = {"looked_around": looked_around, "views": data.get("views", 1)}
    if data.get("unknown") or not data.get("room"):
        out.update(room=None, known_rooms=known,
                   say=("I haven't learned any rooms yet." if not known else
                        "I don't recognize this room."))
        return out
    out.update(room=data["room"], confidence=data.get("score"),
               say=f"We're in the {data['room']}.")
    if _confident(data):
        _remember(data["room"], "recognized")
    return out


def _room_on_map():
    """The room outline Alfie stands in, when he knows where he is; else None."""
    here = getattr(_body, "room_here", None)
    return here() if here is not None else None


def _remember(room, src):
    """Mark the robot's current spot on the map as ``room`` (when navigation
    runs), so errands can go there. True if remembered."""
    remember = getattr(_body, "remember_place", None)
    return bool(remember and remember(room, src=src))


def _identify_room(params):
    look_around = bool(params.get("look_around"))
    if not look_around:
        here = _room_on_map()
        if here:
            return {"room": here, "looked_around": False, "from": "map",
                    "say": f"We're in the {here}."}
        data, err = _post("/classify", {"fresh": True})
        if err:
            return err
        # Nothing learned, or a confident match: no need to turn around.
        if not data.get("known_rooms") or not data.get("unknown"):
            return _verdict(data, False)
        if _body is None:
            return _verdict(data, False)
    ids, sweep, err = _sweep_captures(early_stop=True)
    if err and not ids:
        if look_around:
            return err
        # The head couldn't move: answer from the one view already taken.
        return {**_verdict(data, False), "note": err["error"]}
    data, cerr = _post("/classify", {"captures": ids})
    if cerr:
        return cerr
    out = _verdict(data, True)
    why = (err or sweep or {}).get("error")
    if why:
        out["note"] = f"{why}: matched {len(ids)} of {sweep.get('of')} views"
    return out


def _learn_room(params):
    name = " ".join(str(params.get("name") or "").split())
    if not name:
        return _err("a room name is required")
    replace = bool(params.get("replace"))
    ids, sweep, err = _sweep_captures()
    note = None
    if err and not ids:
        if sweep is not None and sweep.get("error") == "the sweep was stopped":
            return _err("stopped before I took any views; nothing was learned")
        # The head can't move (task running, head disabled, ...): learn only
        # what is in front of the cameras, and say so.
        note = (f"{err['error']}, so I only learned the view in front of me; "
                "ask me again when I can look around")
        payload = {"name": name, "fresh": True, "replace": replace}
    else:
        payload = {"name": name, "captures": ids, "replace": replace}
        why = (err or sweep or {}).get("error")
        if why:
            note = f"{why}: learned {len(ids)} of {sweep.get('of')} views"
    data, perr = _post("/teach", payload)
    if perr:
        return perr
    learned = data.get("taught", name)
    out = {"learned": learned,
           "views_added": data.get("views_added"),
           "views_total": data.get("exemplars"),
           "replaced": data.get("replaced", replace),
           "say": f"I've learned the {learned}."}
    if _remember(learned, "taught"):
        out["on_map"] = True
        out["say"] = f"I've learned the {learned}, and where it is on my map."
    if note:
        out["note"] = note
    return out


def _forget_room(params):
    name = " ".join(str(params.get("name") or "").split())
    if not name:
        return _err("say which room to forget")
    data, err = _post("/forget", {"name": name})
    if err:
        return err
    if not data.get("forgotten"):
        return {"error": f"I don't know a room called {name}",
                "known_rooms": data.get("known_rooms", [])}
    return {"forgotten": data["forgotten"], "known_rooms": data.get("known_rooms", [])}


def _list_rooms(params):
    data, err = _request("GET", "/rooms")
    if err:
        return err
    rooms = data.get("rooms", {})
    return {"rooms": [{"name": k, "views": v} for k, v in sorted(rooms.items())]}


# --- MCP-shaped module interface (matches the other tool modules) ---

_TOOLS = [
    {
        "name": "identify_room",
        "description": (
            "Identify which room you're in from what your cameras see. Use for "
            "any 'where are you / what room is this?' question — never guess. "
            "Glances ahead first and turns its head around by itself only if "
            "unsure. Set look_around=true ONLY when the user asks you to look "
            "around. Reply with its `say`: it knows the room's name, nothing "
            "about what is in it."
        ),
        "parameters": {
            "type": "object",
            "properties": {"look_around": {"type": "boolean"}},
            "required": [],
        },
    },
    {
        "name": "learn_room",
        "description": (
            "Learn the room you're in under a name when the user teaches you a "
            "place ('this is the kitchen'): you turn your head all the way around "
            "and remember every view. Learning it again from another spot makes "
            "it more reliable; replace=true starts that room over. Never say a "
            "room is learned unless this tool returned it; reply with its `say`."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "name": {"type": "string",
                         "description": "The room's name, e.g. 'kitchen'."},
                "replace": {"type": "boolean"},
            },
            "required": ["name"],
        },
    },
    {
        "name": "forget_room",
        "description": "Forget a learned room entirely, only when the user asks.",
        "parameters": {
            "type": "object",
            "properties": {"name": {"type": "string"}},
            "required": ["name"],
        },
    },
    {
        "name": "list_rooms",
        "description": "The rooms you have learned and how many views of each.",
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
]

_HANDLERS = {"identify_room": _identify_room, "learn_room": _learn_room,
             "forget_room": _forget_room, "list_rooms": _list_rooms}


def list_tools():
    return list(_TOOLS)


def call_tool(name, arguments):
    handler = _HANDLERS.get(name)
    if handler is None:
        return _err(f"unknown tool: {name}")
    return handler(arguments or {})
