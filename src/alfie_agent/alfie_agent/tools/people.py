"""
people — who Alfie knows, by voice and by face.

Voices live in alfie_asr (speaker_id.py), faces in alfie_face; the only thing
tying a person's voice, face and vault facts together is the name. These tools
keep the two stores in step:

  * ``learn_person``     teach (or forget) a voice, a face, or both
  * ``who_do_you_know``  everyone known, and by what
  * ``rename_person``    rename (or merge) someone in both stores at once

agent_node wires them via ``configure(backend)``: a dict of callables
``enroll_voice(name, forget)``, ``enroll_face(name, forget)``,
``rename_voice(old, new)``, ``rename_face(old, new)`` -> result dicts
(``{"ok", "result"}`` or ``{"error"}``) and ``list_voices()``,
``list_faces()`` -> ``{name: count}`` dicts or ``{"error"}``.
"""

_backend = {}


def configure(backend=None):
    global _backend
    _backend = dict(backend or {})


def _err(msg):
    return {"error": msg}


def _name(params, key="name"):
    return " ".join(str(params.get(key) or "").split())


def _call(key, *args):
    fn = _backend.get(key)
    if fn is None:
        return _err("not available right now.")
    try:
        return fn(*args) or _err("no reply")
    except Exception as e:  # a dead service must not break the turn
        return _err(str(e))


def _learn_person(params):
    name = _name(params)
    if not name:
        return _err("I need the person's name.")
    what = str(params.get("what") or "both").lower()
    if what not in ("both", "voice", "face"):
        what = "both"
    forget = bool(params.get("forget"))
    out = {}
    if what in ("both", "voice"):
        out["voice"] = _call("enroll_voice", name, forget)
    if what in ("both", "face"):
        out["face"] = _call("enroll_face", name, forget)
    return out


def _listing(key):
    res = _call(key)
    return None if "error" in res else res


def _who(_params):
    voices, faces = _listing("list_voices"), _listing("list_faces")
    if voices is None and faces is None:
        return _err("voice and face recognition aren't available right now.")
    people = {}
    for kind, names in (("voice", voices or {}), ("face", faces or {})):
        for n in names:
            key = n.lower()
            people.setdefault(key, {"name": n, "voice": False, "face": False})[kind] = True
    out = {"people": sorted(people.values(), key=lambda p: p["name"].lower())}
    if voices is None:
        out["note"] = "voice recognition isn't running, so voices are missing."
    if faces is None:
        out["note"] = "face recognition isn't running, so faces are missing."
    return out


def _rename(params):
    old, new = _name(params, "old_name"), _name(params, "new_name")
    if not old or not new:
        return _err("I need both the current name and the new one.")
    voice = _call("rename_voice", old, new)
    face = _call("rename_face", old, new)
    out = {"voice": voice, "face": face}
    if not (voice.get("ok") or face.get("ok")):
        out["error"] = f"I don't know anyone called {old}."
    return out


_TOOLS = [
    {
        "name": "learn_person",
        "description": "Learn someone's voice and/or face so you recognize them "
                       "('learn me, I'm Sam', 'remember my face'). what: both "
                       "(default), voice or face. A voice needs a few sentences "
                       "said first; a face needs them facing you within about a "
                       "metre. forget=true deletes it.",
        "parameters": {
            "type": "object",
            "properties": {"name": {"type": "string"},
                           "what": {"type": "string", "enum": ["both", "voice", "face"]},
                           "forget": {"type": "boolean"}},
            "required": ["name"],
        },
    },
    {
        "name": "who_do_you_know",
        "description": "List the people you can recognize, and whether by voice, "
                       "face or both.",
        "parameters": {"type": "object", "properties": {}},
    },
    {
        "name": "rename_person",
        "description": "Rename someone you recognize, voice and face together "
                       "(fixes a misheard name; merges if the new name exists).",
        "parameters": {
            "type": "object",
            "properties": {"old_name": {"type": "string"},
                           "new_name": {"type": "string"}},
            "required": ["old_name", "new_name"],
        },
    },
]

_HANDLERS = {"learn_person": _learn_person, "who_do_you_know": _who,
             "rename_person": _rename}


def list_tools():
    return list(_TOOLS)


def call_tool(name, arguments):
    handler = _HANDLERS.get(name)
    if handler is None:
        return _err(f"unknown tool: {name}")
    return handler(arguments or {})
