"""
facts — entity facts in lloyd's fact-file format, plus the ``fact_get`` tool.

Durable facts extracted at idle compaction (``memory.record_episode``) are filed
per entity and category, in the same shape lloyd's extractor writes
(scripts/memory/next-gen-memory/fact_extractor.py::write_fact_file)::

    memory/facts/<Entity>/<Entity>-<category>.md
    ---
    type: facts
    entity: Alan
    category: preference
    facts:
    - id: pref-001
      fact: Alan likes Diet Coke.
      confidence: 0.8
      created_at: 2026-10-22T...
      source_doc: memory/episodes/2026-10-22-....md
      provenance: ALFIE_VOICE
      expired_at: null
      invalid_at: null
    last_updated: ...
    ---
    # Alan - Preference ...

Same frontmatter, category vocabulary and ``<prefix>-NNN`` id scheme, so the
files stay readable by lloyd's tooling if they are ever synced across. Only the
cheap half of lloyd's pipeline lives here: one name per entity
(``alfie_agent.entities``), refusing a claim the entity already holds
(``same_claim``) and the bitemporal fields. Deciding which of two facts is
stale is the night job's (night_jobs/consolidate.py), as a proposal.

A fact is addressed by (entity, category, id); ids repeat across category
files. It is never deleted: retiring it stamps ``expired_at``,
``expired_reason`` and ``superseded_by`` (``expire_fact``), which
``restore_fact`` clears. ``move_facts`` copies and then retires.

Writes go through the audited ``vault`` tools; reads go straight to disk (the
prefetch facts leg must stay ~ms, see prefetch.py).
"""
import logging
import re
import threading
from datetime import datetime, timezone

import yaml

from . import vault

_log = logging.getLogger(__name__)

FACTS_DIR = "memory/facts"

# lloyd's CATEGORY_VOCAB and fact-id prefixes (app/fact_ids.py).
CATEGORY_PREFIX = {
    "state": "stat", "event": "evnt", "decision": "deci", "preference": "pref",
    "goal": "goal", "skill": "skil", "relationship": "rel", "capability": "capa",
    "constraint": "cons", "configuration": "conf", "hardware": "hard",
    "research": "resr", "general": "fact",
}
_ALIASES = {"preferences": "preference", "likes": "preference",
            "relationships": "relationship", "relations": "relationship",
            "events": "event", "goals": "goal", "skills": "skill",
            "config": "configuration", "status": "state", "fact": "general",
            "facts": "general", "info": "general"}

# Entity names become directory names: keep letters, digits, space, - and _.
_ENTITY_BAD = re.compile(r"[^\w \-]")
_FRONT_RE = re.compile(r"^---\n(.*?)\n---\n", re.DOTALL)


def normalize_category(raw):
    c = (raw or "general").strip().lower()
    c = _ALIASES.get(c, c)
    return c if c in CATEGORY_PREFIX else "general"


def normalize_entity(raw):
    name = " ".join(_ENTITY_BAD.sub("", raw or "").split())[:48]
    return name


# What the summarizer calls someone it has no name for. A fact filed under one
# of these is nobody's: "he" and "Someone" each had a folder of them by
# 2026-12-17, and the prefetch offered the "he" ones for any sentence with the
# word in it.
PLACEHOLDERS = frozenset("""
he she they them him her it we us i me you someone somebody anyone anybody
everyone nobody person people speaker unknown unnamed unidentified stranger
guest visitor human man woman
""".split()) | {"the person", "the speaker", "a person", "unidentified person",
                "unknown person", "another person", "the other person", "the man",
                "the woman", "the guest", "the visitor"}
_USER = ("user", "the user")


def _entity_table():
    # Imported late: alfie_agent.entities imports this module.
    from alfie_agent import entities
    return entities


def _resolve(entity, speakers=()):
    """``entities.resolve``, falling back to an empty table when it is unreadable.

    The summary path must file the fact whatever state the table is in; with
    an empty table "alan" still joins the "Alan" folder.
    """
    table = _entity_table()
    try:
        return table.resolve(entity, speakers)
    except Exception as e:  # noqa: BLE001 - a bad table must not lose a fact
        _log.warning("entity table unreadable, resolving without it: %s", e)
    try:
        return table.resolve(entity, speakers, table={"entities": {}, "candidates": {}})
    except Exception as e:  # noqa: BLE001
        _log.warning("entity resolution failed, filing as named: %s", e)
        name = normalize_entity(entity)
        return ("" if name.lower() in PLACEHOLDERS else name), "plain"


def file_under(entity, speakers=()):
    """The entity a summarizer's fact is filed under, '' for none.

    A placeholder is nobody. ``User`` is the one person identified in the
    episode (``speakers``) when there is exactly one, as is ``UserAlan``;
    with nobody or several identified it stays ``User``. Any other name goes
    through the entity table (``entities.resolve``): an alias or a different
    case of a known name comes back as that name.
    """
    return _resolve(entity, speakers)[0]


def _now():
    return datetime.now(timezone.utc).isoformat()


def _stamp(now):
    if now is None:
        return _now()
    return now.isoformat() if isinstance(now, datetime) else str(now)


def _next_id(facts, category):
    prefix = CATEGORY_PREFIX[category]
    nums = [0]
    for f in facts:
        m = re.match(rf"^{prefix}-(\d+)$", str(f.get("id", "")))
        if m:
            nums.append(int(m.group(1)))
    return f"{prefix}-{max(nums) + 1:03d}"


def _norm_text(text):
    return " ".join(re.findall(r"\w+", (text or "").lower()))


def retired(fact):
    """True when a fact was expired or invalidated."""
    return bool(fact.get("expired_at") or fact.get("invalid_at"))


# --- same claim (lloyd agent_mcp/fact_write_gate.py::same_claim) -------------

# Function words a paraphrase may drop without dropping information, plus the
# modals; lloyd's _CONTAIN_STOP | _RESTATE_IGNORED.
_RESTATE_IGNORED = frozenset(
    "a an the and or of to in on at for with by from as is are was were be been "
    "has have had its it this that into onto "
    "am do does did will would shall should can could may might must".split())
# Words whose presence on one side only changes the claim. lloyd's negations,
# plus what marks an update in the summarizer's English: "no longer", "again",
# "now", "until", a count spelled out. Checked on the raw words.
_MUST_AGREE = frozenset(
    "not no none never neither nor nobody nothing nowhere without "
    "now anymore again still longer yet formerly previously former used stopped "
    "quit until since ago today tonight tomorrow yesterday recently "
    "soon later next last "
    "one two three four five six seven eight nine ten eleven twelve twenty "
    "thirty forty fifty hundred thousand first second third".split())
# A hedge on one side only: "The user's name is Alan" is not a restatement of
# "The user's name is probably Alan" (three such pairs in the vault on
# 2026-12-17); refusing it would keep the guess and drop the certainty.
_HEDGES = frozenset(
    "likely unlikely probably possibly maybe perhaps uncertain unsure unclear "
    "believes believed thinks thought seems seemed apparently".split())
# The tense of the copula and auxiliaries, which _RESTATE_IGNORED drops:
# "Alfie's camera was broken" is not "Alfie's camera is broken". Compared only
# when both sides have one ("should be replayed" / "is to be replayed" agree).
_TENSE = {"is": "present", "are": "present", "am": "present", "has": "present",
          "have": "present", "do": "present", "does": "present",
          "was": "past", "were": "past", "had": "past", "did": "past",
          "will": "future", "shall": "future"}
# How many content words the new fact may add and still restate the old one
# (lloyd RESTATE_EXTRA: at two added words his hand labels turned).
RESTATE_EXTRA = 1
_ALNUM = re.compile(r"[a-z0-9]+")
_DIGIT = re.compile(r"^\d")


def _words(text):
    text = (text or "").lower().replace("\u2019", "'")
    # "isn't" must keep its negation: lloyd's tokenizer made it "isn", "t".
    text = re.sub(r"n't\b", " not", text)
    return frozenset(_ALNUM.findall(text))


def same_claim(a, b):
    """True when fact ``a`` (new) makes a claim fact ``b`` (held) already makes.

    lloyd's deterministic rule, no model: once articles, the copula and the
    modals are dropped, ``a``'s content words are all in ``b``'s, or ``b``'s
    are all in ``a``'s with at most ``RESTATE_EXTRA`` more; and the two agree
    on every number, negation and update word, on hedging and on the copula's
    tense. A swapped word is a different claim ("cameras are broken" /
    "cameras are fixed", "Rontosaurus" / "Brontosaurus"): which of those is
    current, or whether they are one misheard word, is the night job's
    question. Bag of words: "a back that can be calibrated, a head sensor"
    contains "a head that can be calibrated" (one such pair in the vault).
    """
    raw_a, raw_b = _words(a), _words(b)
    con_a = raw_a - _RESTATE_IGNORED
    con_b = raw_b - _RESTATE_IGNORED
    if not con_a or not con_b:
        return False
    if {w for w in raw_a if _DIGIT.match(w)} != {w for w in raw_b if _DIGIT.match(w)}:
        return False
    if raw_a & _MUST_AGREE != raw_b & _MUST_AGREE:
        return False
    if bool(raw_a & _HEDGES) != bool(raw_b & _HEDGES):
        return False
    tense_a = {_TENSE[w] for w in raw_a if w in _TENSE}
    tense_b = {_TENSE[w] for w in raw_b if w in _TENSE}
    if tense_a and tense_b and tense_a != tense_b:
        return False
    return con_a <= con_b or (con_b <= con_a and len(con_a - con_b) <= RESTATE_EXTRA)


def _adds_nothing(text, held_texts):
    """True when a held fact already says everything ``text`` says.

    Stricter than ``same_claim`` on purpose: a new fact one word fuller
    ("Alan is severely allergic to nuts" beside "Alan is allergic to nuts") is
    the same claim but that word is often the point, so it is filed and the
    thinner one is left for the night job to retire.
    """
    key = _norm_text(text)
    con = _words(text) - _RESTATE_IGNORED
    return any(key == _norm_text(h)
               or (same_claim(text, h) and con <= _words(h) - _RESTATE_IGNORED)
               for h in held_texts)


# --- files --------------------------------------------------------------------

def parse_fact_file(text):
    """Return the frontmatter dict of a fact file ({} if unparseable)."""
    m = _FRONT_RE.match(text or "")
    if not m:
        return {}
    try:
        data = yaml.load(m.group(1), Loader=_YAML_LOADER)
    except yaml.YAMLError:
        return {}
    return data if isinstance(data, dict) else {}


# libyaml's loader, same result: the 49 fact files of 2026-12-17 parse in 38 ms
# with it and 292 ms without, and the prefetch reads two entities every turn.
_YAML_LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
# Parsed fact files by path, kept while the file's mtime and size hold.
_parsed = {}


def _parsed_file(path):
    st = path.stat()
    key = (st.st_mtime_ns, st.st_size)
    hit = _parsed.get(str(path))
    if hit is not None and hit[0] == key:
        return hit[1]
    data = parse_fact_file(path.read_text(encoding="utf-8"))
    _parsed[str(path)] = (key, data)
    return data


def _status(f):
    if f.get("invalid_at"):
        return "invalid"
    return "expired" if f.get("expired_at") else "current"


def render_fact_file(entity, category, facts, now):
    front = {"type": "facts", "entity": entity, "category": category,
             "facts": facts, "last_extracted": now, "last_updated": now}
    current = sum(1 for f in facts if not retired(f))
    lines = [f"# {entity} - {category.title()}", "",
             f"**Entity:** {entity}", f"**Category:** {category}",
             f"**Fact Count:** {current} current, {len(facts)} total", "",
             "## Facts", ""]
    for f in facts:
        lines += [f"### {f.get('id')}", "", f"**Fact:** {f.get('fact', '')}",
                  f"**Confidence:** {f.get('confidence', 0.0)}",
                  f"**Status:** {_status(f)}"]
        if f.get("expired_at"):
            why = f.get("expired_reason") or ""
            if f.get("superseded_by"):
                why = f"{why} (by {f['superseded_by']})".strip()
            lines.append(f"**Retired:** {why}" if why else "**Retired:** yes")
        lines.append("")
    return ("---\n" + yaml.safe_dump(front, default_flow_style=False,
                                     sort_keys=False, allow_unicode=True)
            + "---\n\n" + "\n".join(lines))


def _rel(entity, category):
    return f"{FACTS_DIR}/{entity}/{entity}-{category}.md"


# Every read-change-write of a fact file holds this: the summary thread files
# facts while the night thread retires them.
_LOCK = threading.RLock()


class _Unreadable(Exception):
    """A fact file exists but cannot be parsed; it is not overwritten."""


def _folder(entity):
    """The fact folder ``entity`` names, in its on-disk case, or None."""
    root = _facts_root()
    name = normalize_entity(entity)
    if root is None or not name or not root.is_dir():
        return None
    if (root / name).is_dir():
        return name
    want = name.casefold()
    for p in sorted(root.iterdir()):
        if p.is_dir() and p.name.casefold() == want:
            return p.name
    return None


def _load(entity, category):
    """``(rel, facts)`` of one category file; [] when absent.

    Raises ``_Unreadable`` when it exists but is not a fact file: rewriting it
    from an empty list would lose every fact in it.
    """
    rel = _rel(entity, category)
    path = vault._VAULT / rel
    if not path.exists():
        return rel, []
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        raise _Unreadable(f"{rel}: {e}") from e
    data = parse_fact_file(text)
    facts = data.get("facts", [])
    if not data or not isinstance(facts or [], list):
        raise _Unreadable(f"{rel}: not a fact file")
    return rel, [f for f in facts or [] if isinstance(f, dict)]


def _save(entity, category, facts, now):
    res = vault.write(_rel(entity, category),
                      render_fact_file(entity, category, facts, now))
    return isinstance(res, dict) and "error" not in res


def _marker(entity):
    root = _facts_root()
    return root / entity / ".moved" if root is not None else None


def moved_to(entity):
    """Where an entity's facts were moved (its ``.moved`` marker), else ''."""
    path = _marker(entity)
    try:
        return path.read_text(encoding="utf-8").strip() if path else ""
    except OSError:
        return ""


def add_facts(entity, category, texts, *, source_doc=None, confidence=0.8):
    """
    File ``texts`` under ``entity``/``category``; returns the number added.

    The name goes through the entity table first, so "alan" joins "Alan" and a
    placeholder files nothing. Refuses a text that adds nothing to a fact the
    entity already holds in any category, word for word or reworded
    (``_adds_nothing``): on 2026-12-17 the vault held 36 near-duplicate pairs.
    A text that says more is filed. A name nothing matched is noted as a
    candidate for the night job. A table that cannot be read or written never
    costs the fact: it is filed under the name as given.
    """
    category = normalize_category(category)
    name, how = _resolve(entity)
    if not name:
        return 0
    with _LOCK:
        entity = _folder(name) or name
        held = [f.get("fact") for f in all_facts(entity)]
        try:
            rel, facts = _load(entity, category)
        except _Unreadable as e:
            _log.warning("not filing under an unreadable fact file: %s", e)
            return 0
        now = _now()
        added = 0
        for text in texts:
            text = " ".join(str(text or "").split())
            if not _norm_text(text) or _adds_nothing(text, held):
                continue
            held.append(text)
            fact = {"id": _next_id(facts, category), "fact": text,
                    "confidence": confidence, "created_at": now,
                    "provenance": "ALFIE_VOICE", "expired_at": None,
                    "invalid_at": None}
            if source_doc:
                fact["source_doc"] = source_doc
            facts.append(fact)
            added += 1
        if not added:
            return 0
        vault.write(rel, render_fact_file(entity, category, facts, now))
        if moved_to(entity):
            # A fact filed after a move must not be hidden with the old ones.
            vault.write(f"{FACTS_DIR}/{entity}/.moved", "")
    if how == "candidate":
        try:
            _entity_table().note_candidate(entity)
        except Exception as e:  # noqa: BLE001 - the fact is filed already
            _log.warning("could not note candidate %r: %s", entity, e)
    return added


# --- lifecycle (the night jobs' write path) -----------------------------------

def rows(entity, category=None, include_retired=True):
    """Return an entity's facts as dicts with ``category`` added, in file order."""
    folder = _folder(entity)
    if folder is None:
        return []
    return all_facts(folder, category, include_invalid=include_retired)


def _change(entity, category, fact_id, fn, now=None):
    """Apply ``fn(fact) -> bool`` to one fact and save; False when nothing changed."""
    folder = _folder(entity)
    if folder is None:
        return False
    category = normalize_category(category)
    with _LOCK:
        try:
            _, facts = _load(folder, category)
        except _Unreadable as e:
            _log.warning("not changing an unreadable fact file: %s", e)
            return False
        hit = next((f for f in facts if str(f.get("id")) == str(fact_id)), None)
        if hit is None or not fn(hit):
            return False
        return _save(folder, category, facts, _stamp(now))


def expire_fact(entity, category, fact_id, *, reason, by=None, now=None):
    """Retire one fact: stamp ``expired_at``, ``expired_reason`` and ``superseded_by``.

    ``by`` is the surviving fact as "category/id", or None. False when the
    fact is not there or already retired. Nothing is deleted.
    """
    stamp = _stamp(now)

    def fn(f):
        if retired(f):
            return False
        f["expired_at"] = stamp
        f["expired_reason"] = str(reason or "")
        f["superseded_by"] = by
        return True
    return _change(entity, category, fact_id, fn, now)


def restore_fact(entity, category, fact_id):
    """Undo ``expire_fact``: clear the three fields. False when it was not expired.

    A restored fact in a moved folder makes the folder an entity again.
    """
    def fn(f):
        if not f.get("expired_at"):
            return False
        f["expired_at"] = None
        f.pop("expired_reason", None)
        f.pop("superseded_by", None)
        return True
    ok = _change(entity, category, fact_id, fn)
    folder = _folder(entity)
    if ok and folder and moved_to(folder):
        vault.write(f"{FACTS_DIR}/{folder}/.moved", "")
    return ok


def move_facts(src, dst, fact_ids=None, *, now=None):
    """Copy ``src``'s active facts (all, or the "category/id" listed) to ``dst``.

    Copies get new ids in ``dst`` and ``moved_from: "<src>/<category>/<id>"``;
    only after every copy is written are the originals retired with reason
    "moved to <dst>". A fact that adds nothing to one ``dst`` holds is retired
    without a copy (counted in ``held``); a fuller one is copied. When nothing
    of ``src`` stays active it gets a ``.moved`` marker holding ``dst`` and
    stops being listed as an entity. Copies landing in a folder that was
    itself moved out empty its marker, so they are not hidden.
    Returns ``{"moved", "skipped", "held"}`` (``error`` when refused).
    """
    folder = _folder(src)
    dst_name = _folder(dst) or normalize_entity(dst)
    result = {"moved": 0, "skipped": 0, "held": 0}
    if folder is None or not dst_name:
        return {**result, "error": "no such entity" if folder is None else "no destination"}
    if folder == dst_name or dst_name.lower() in PLACEHOLDERS:
        return {**result, "error": "not a destination"}
    stamp = _stamp(now)
    want = None if fact_ids is None else {str(i) for i in fact_ids}
    with _LOCK:
        active = all_facts(folder)
        picked = [f for f in active
                  if want is None or f"{f['category']}/{f.get('id')}" in want]
        if want is not None:
            result["skipped"] = len(want - {f"{f['category']}/{f.get('id')}" for f in picked})
        held = [f.get("fact") for f in all_facts(dst_name)]
        copies, retire = {}, []
        for f in picked:
            cat = f["category"]
            if _adds_nothing(f.get("fact"), held):
                result["held"] += 1
                retire.append(f)
                continue
            if cat not in copies:
                try:
                    copies[cat] = _load(dst_name, cat)[1]
                except _Unreadable as e:
                    _log.warning("move %s -> %s: %s", folder, dst_name, e)
                    result["skipped"] += 1
                    continue
            copy = {k: v for k, v in f.items() if k != "category"}
            copy["id"] = _next_id(copies[cat], cat)
            copy["moved_from"] = f"{folder}/{cat}/{f.get('id')}"
            copy["moved_at"] = stamp
            copies[cat].append(copy)
            held.append(f.get("fact"))
            retire.append(f)
            result["moved"] += 1
        for cat, facts in copies.items():
            if not _save(dst_name, cat, facts, stamp):
                # Nothing is retired unless every copy is on disk.
                return {"moved": 0, "skipped": len(picked), "held": 0,
                        "error": f"could not write {_rel(dst_name, cat)}; copies "
                                 "already written stay, no original was retired"}
        if copies and moved_to(dst_name):
            vault.write(f"{FACTS_DIR}/{dst_name}/.moved", "")
        for f in retire:
            expire_fact(folder, f["category"], f.get("id"),
                        reason=f"moved to {dst_name}", now=stamp)
        if not all_facts(folder):
            vault.write(f"{FACTS_DIR}/{folder}/.moved", dst_name + "\n")
    return result


def _when(value):
    if isinstance(value, datetime):
        dt = value
    else:
        try:
            dt = datetime.fromisoformat(str(value))
        except ValueError:
            return None
    return dt if dt.tzinfo else dt.replace(tzinfo=timezone.utc)


def touched_since(iso):
    """Entities with an active fact created (or moved in) after ``iso``; all when falsy."""
    names = entities()
    if not iso:
        return names
    since = _when(iso)
    out = []
    for name in names:
        for f in all_facts(name):
            stamps = [_when(f.get(k)) for k in ("created_at", "moved_at") if f.get(k)]
            if since is None or any(t and t > since for t in stamps):
                out.append(name)
                break
    return out


# --- reads (direct disk; fast path for prefetch) ------------------------------

def _facts_root():
    return vault._VAULT / FACTS_DIR if vault._VAULT is not None else None


def entities():
    """Return the known entity names (fact directory names).

    A folder filed under a placeholder before ``file_under`` existed is not
    one, nor is a folder whose facts were moved (its ``.moved`` marker names
    where). One stat per folder; the prefetch runs this every turn.
    """
    root = _facts_root()
    if root is None or not root.is_dir():
        return []
    out = []
    for p in root.iterdir():
        if not p.is_dir() or p.name.lower() in PLACEHOLDERS:
            continue
        try:
            if (p / ".moved").stat().st_size:
                continue
        except OSError:
            pass
        out.append(p.name)
    return sorted(out)


def all_facts(entity, category=None, include_invalid=False):
    """Return an entity's current facts as dicts with a ``category`` key added.

    ``include_invalid`` adds the retired ones (expired or invalid).
    """
    root = _facts_root()
    if root is None or not entity:
        return []
    edir = root / entity
    if not edir.is_dir():
        return []
    out = []
    for path in sorted(edir.glob("*.md")):
        try:
            data = _parsed_file(path)
        except OSError:
            continue
        cat = data.get("category") or "general"
        if category and cat != normalize_category(category):
            continue
        for f in data.get("facts") or []:
            if not isinstance(f, dict):
                continue
            if not include_invalid and retired(f):
                continue
            out.append({**f, "category": cat})
    return out


def resolve_entity(name):
    """The fact folder ``name`` means, or None: a folder of that name in any
    case, else the folder of the name it is an alias of in the entity table
    (``Allen`` -> ``Alan`` once the alias exists).

    On the per-turn prefetch path: the table is read through
    ``entities.load``, which parses the YAML only when the file's mtime or
    size changed (one stat per call otherwise). An unreadable table is
    skipped, never an error here.
    """
    want = normalize_entity(name).lower()
    if not want or want in PLACEHOLDERS:
        return None
    known = entities()
    for e in known:
        if e.lower() == want:
            return e
    try:
        table = _entity_table().load()
    except Exception:  # noqa: BLE001 - a bad table must not break a turn
        return None
    for canon, info in (table.get("entities") or {}).items():
        if not any(str(a).lower() == want for a in info.get("aliases") or ()):
            continue
        for e in known:
            if e.lower() == str(canon).lower():
                return e
        return None
    return None


# --- MCP-shaped module interface ---

def _fact_get(params):
    name = (params.get("entity") or "").strip()
    if not name:
        return {"error": "entity is required"}
    entity = resolve_entity(name)
    if entity is None:
        return {"entity": name, "facts": [],
                "note": "no facts on file; known entities: "
                        + (", ".join(entities()[:20]) or "none")}
    facts = all_facts(entity, params.get("category"))
    if not facts and params.get("category"):
        # The model guesses categories ("location"); a miss on the guess should
        # not read as "nothing known".
        facts = all_facts(entity)
    return {"entity": entity,
            "facts": [{"category": f["category"], "fact": f.get("fact", "")}
                      for f in facts[-20:]]}


_TOOLS = [
    {
        "name": "fact_get",
        "description": "Look up what you know about a person, place or thing "
                       "by name (optional category, e.g. preference).",
        "parameters": {
            "type": "object",
            "properties": {"entity": {"type": "string"},
                           "category": {"type": "string"}},
            "required": ["entity"],
        },
    },
]


def list_tools():
    return list(_TOOLS)


def call_tool(name, arguments):
    if name != "fact_get":
        return {"error": f"unknown tool: {name}"}
    return _fact_get(arguments or {})
