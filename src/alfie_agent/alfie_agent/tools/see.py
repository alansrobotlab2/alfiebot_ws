"""
see — "what do you see?" open-vocabulary vision via the NanoOWL detector.

The alfie_nanoowl node runs OWL-ViT over the camera *on demand* (no continuous
GPU load): its ``nanoowl/detect`` service runs one detection and returns the
list. This module is the agent-facing half — one tool the LLM can call to report
what's currently visible, and, because the detector is open-vocabulary, to look
for *anything* the user names.

agent_node owns the ROS I/O and wires this module via ``configure(detect=...)``,
where ``detect(prompt) -> snapshot dict`` performs the service call. If the
detector isn't running, ``detect`` returns an ``{"error": ...}`` dict (or None)
and this tool surfaces it cleanly, so a missing vision node never crashes a turn.

When the language model served can see (agent parameter ``llm_vision``),
``picture()`` is wired too and `look` also returns the camera picture itself
(picture.py): the detector's list gives places and distances, the picture the
rest (colours, counts, writing, what is going on). Either one alone will do.

``closer`` asks for a close-up of one thing instead: the detector finds it, and
``zoom(box)`` (agent_node, from the camera's native-resolution stream) cuts it
out at full sharpness: the whole view is 704 pixels across 104 degrees, too
coarse for a label or a book's spine a metre away.
"""
import threading

from alfie_agent import picture as pic

_detect = None
_picture = None
_zoom = None

# The centre stream is this share of the whole eye, around its middle (704x512
# of 1600x1164 camera pixels): a box found there is placed in the whole eye.
CENTER_SHARE = 0.44

_MAX_OBJECTS = 12      # cap the list handed back to the LLM

# What "what do you see?" looks for. The detector's own default is people, faces
# and hands only, so a room full of things came back as nothing.
GENERAL_PROMPT = ('a person, a dog, a cat, a chair, a couch, a table, a desk, a bed, a door, '
                  'a window, a lamp, a television, a laptop, a monitor, a keyboard, a phone, '
                  'a cup, a bottle, a soda can, a book, a box, a bag, a backpack, a blanket, '
                  'a pillow, a shoe, a toy, a plant, a picture on the wall, a Christmas tree, '
                  'a trash can')
GENERAL_SCORE = 0.2
_PICTURE_WAIT_S = 3.0


def configure(detect=None, picture=None, zoom=None):
    """Wire the tool to the ROS side. ``detect(prompt) -> snapshot dict|error``;
    ``picture() -> JPEG bytes or None`` and ``zoom(box) -> JPEG bytes or None``
    (box: x0, y0, x1, y1 as fractions of the whole eye), only with a model that
    can see."""
    global _detect, _picture, _zoom
    _detect = detect
    _picture = picture
    _zoom = zoom


def whole_eye(box, source_topic=''):
    """``box`` (fractions of the detector's image) as fractions of the whole
    eye: the same, unless the detector looked at the centre stream."""
    if 'center' not in (source_topic or ''):
        return tuple(float(v) for v in box)
    return tuple(0.5 + (float(v) - 0.5) * CENTER_SHARE for v in box)


def _err(msg):
    return {"error": msg}


def _position(x0, x1):
    cx = (x0 + x1) / 2.0
    if cx < 0.34:
        return "to your left"
    if cx > 0.66:
        return "to your right"
    return "ahead of you"


def _distance(x0, y0, x1, y1):
    # Rough distance cue from how much of the frame the box fills.
    frac = max(0.0, (x1 - x0)) * max(0.0, (y1 - y0))
    if frac > 0.25:
        return "close"
    if frac > 0.05:
        return "mid-range"
    return "far"


def _merge(objects):
    """The same thing seen several times in one place is one line with a count
    (best score first, as given)."""
    out = {}
    for o in objects:
        first = out.setdefault((o["object"], o["position"], o["distance"]), o)
        if first is not o:
            first["how_many"] = first.get("how_many", 1) + 1
    return list(out.values())


def _snapshot_to_result(snap, looked_for=None):
    dets = snap.get("detections", [])
    objects = []
    for d in sorted(dets, key=lambda d: d.get("score", 0.0), reverse=True):
        objects.append({
            "object": d.get("label"),
            "confidence": round(float(d.get("score", 0.0)), 2),
            "position": _position(d.get("x0", 0.0), d.get("x1", 0.0)),
            "distance": _distance(d.get("x0", 0.0), d.get("y0", 0.0),
                                  d.get("x1", 0.0), d.get("y1", 0.0)),
        })
    objects = _merge(objects)[:_MAX_OBJECTS]

    result = {
        "seeing": bool(objects),
        "objects": objects,
        "looked_for": snap.get("prompt") if looked_for else "common household things",
        "count": len(objects),
    }
    if looked_for:
        result["requested"] = looked_for
    if objects:
        result["summary"] = "; ".join(
            (f"{o['how_many']} x " if "how_many" in o else "")
            + f"{o['object']} ({o['position']}, {o['distance']})" for o in objects)
    else:
        result["summary"] = "Nothing matching in view right now."
    return result


def _look_closer(params, thing):
    """A close-up of ``thing``; None when it can't be had (the caller then
    looks as usual and says so)."""
    snap = _detect(thing) if _detect is not None else None
    if not isinstance(snap, dict) or snap.get("error"):
        return None
    dets = sorted(snap.get("detections", []), key=lambda d: -d.get("score", 0.0))
    if not dets:
        return None
    d = dets[0]
    box = whole_eye((d["x0"], d["y0"], d["x1"], d["y1"]), snap.get("source_topic"))
    jpeg = _zoom(box)
    if not jpeg:
        return None
    return {"close_up_of": d.get("label") or thing,
            "position": _position(box[0], box[2]),
            "distance": _distance(*box),
            pic.KEY: jpeg, pic.NOTE_KEY: pic.CLOSE_NOTE}


def _look(params):
    if _picture is None:
        return _look_detector(params)
    thing = str((params or {}).get("closer") or "").strip()
    if thing and _zoom is not None:
        close = _look_closer(params, thing)
        if close is not None:
            return close
        params = {**params, "look_for": (params or {}).get("look_for") or thing}
        res = _look(params={k: v for k, v in params.items() if k != "closer"})
        return {**res, "closer": f"I couldn't pick out {thing} for a close-up; "
                                 "this is the whole view."}
    # Both at once: each waits for something else (a frame, the detector).
    got = []
    worker = threading.Thread(target=lambda: got.append(_picture()), daemon=True)
    worker.start()
    result = _look_detector(params)
    worker.join(_PICTURE_WAIT_S)
    jpeg = got[0] if got else None
    if not jpeg:
        return {**result, "note": "The camera picture didn't arrive; this is only the "
                                  "detector's list."}
    if result.get("error"):
        result = {"detector": result["error"]}
    elif not result["seeing"]:
        # "Nothing matching in view" would be taken for an answer.
        result["summary"] = "The detector picked nothing out; go by the picture."
    return {**result, pic.KEY: jpeg}


def look_again(params):
    """`look` in a turn whose words already came with the picture of this
    moment (agent_node, picture_with_question): the close-up if one is asked
    for, else the detector's list alone. No second picture: the model has this
    view, and reading it again is most of what a `look` costs."""
    if str((params or {}).get("closer") or "").strip():
        return _look(params)
    result = _look_detector(params)
    if result.get("error"):
        result = {"detector": result["error"]}
    return {**result, "picture": "the one you were given with what was said: it is "
                                 "this moment. Answer from it."}


def _look_detector(params):
    params = params or {}
    if _detect is None:
        return _err("vision isn't available right now (detector not running).")

    look_for = params.get("look_for")
    if isinstance(look_for, (list, tuple)):
        look_for = ", ".join(str(x) for x in look_for)
    look_for = (look_for or "").strip() or None

    # One on-demand detection via the ROS service.
    snap = _detect(look_for) if look_for else _detect(GENERAL_PROMPT, GENERAL_SCORE)
    if snap is None:
        return _err("I couldn't reach the vision detector.")
    if isinstance(snap, dict) and snap.get("error"):
        return snap
    return _snapshot_to_result(snap, looked_for=look_for)


# --- MCP-shaped module interface (matches the other tool modules) ---

_TOOLS = [
    {
        "name": "look",
        "description": (
            "Report what your cameras see right now (does not move your head) — "
            "use for any 'what/who do you see?', 'is there a ...?', 'what am I "
            "holding?' question; never guess. Open-vocabulary: pass look_for to "
            "search for specific things by name (e.g. 'a red mug, a laptop'). "
            "Returns each object with a rough position (left/ahead/right) and "
            "distance (close/mid-range/far). Takes a moment (the camera look)."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "look_for": {
                    "type": "string",
                    "description": (
                        "Optional comma-separated things to look for, e.g. "
                        "'a person, a phone'. Omit to report whatever is in view."),
                },
            },
            "required": [],
        },
    },
]

# What the tool says of itself when it returns a picture as well.
_PICTURE_DESCRIPTION = (
    "Look through your camera right now (does not move your head): you get the "
    "picture itself, and a list of objects picked out of it with a rough position "
    "(left/ahead/right) and distance (close/mid-range/far). Use it for any "
    "question about what is in front of you: 'what/who do you see?', 'what am I "
    "holding?', 'is there a ...?', colours, counting, reading something, what "
    "someone is doing; never guess. Pass look_for to pick out specific things by "
    "name (e.g. 'a red mug, a laptop'). When what was said already came with a "
    "picture of this moment, answer from that and do not call this. An earlier "
    "picture is how it was then: use it for questions about that moment, and look "
    "again when things may have changed. For small writing or a detail of one "
    "thing, pass closer with its name (e.g. 'the label on the bottle', 'the "
    "book'): you get a close-up of it at full sharpness instead of the whole "
    "view. Takes a moment.")

_CLOSER_PARAM = {
    "type": "string",
    "description": "Optional: one thing to get a close-up of, by name.",
}

_HANDLERS = {"look": _look}


def list_tools():
    if _picture is None:
        return list(_TOOLS)
    out = []
    for t in _TOOLS:
        params = t["parameters"]
        if _zoom is not None:
            params = {**params, "properties": {**params["properties"],
                                               "closer": _CLOSER_PARAM}}
        out.append({**t, "description": _PICTURE_DESCRIPTION if _zoom is not None
                    else _PICTURE_DESCRIPTION.split(" For small writing")[0]
                    + " Takes a moment.", "parameters": params})
    return out


def call_tool(name, arguments):
    handler = _HANDLERS.get(name)
    if handler is None:
        return _err(f"unknown tool: {name}")
    return handler(arguments or {})
