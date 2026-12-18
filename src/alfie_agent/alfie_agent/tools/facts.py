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
(``claims.adds_nothing``) and the bitemporal fields. Deciding which of two
facts is stale is the night job's (night_jobs/consolidate.py), as a proposal.

A fact is addressed by (entity, category, id), or within its entity by the
handle "<category>/<id>"; ids repeat across category files. It is never
deleted: retiring it stamps ``expired_at``, ``expired_reason`` and
``superseded_by`` (``expire_fact``), which ``restore_fact`` clears.
``move_facts`` copies and then retires; ``merge_facts`` files one fact for
several and retires them. A retired fact whose claim is filed again is
stamped ``returned_at`` / ``returned_as`` (``add_facts``, read by ``returned``).

Writes go through the audited ``vault`` tools; reads go straight to disk (the
prefetch facts leg must stay ~ms, see prefetch.py).
"""
import logging
import re
import threading
from datetime import datetime, timezone
from pathlib import Path

import yaml

from alfie_agent import claims

from . import vault

_log = logging.getLogger(__name__)

FACTS_DIR = "memory/facts"
# In a folder whose facts were all moved: where they went ("" once one is filed
# or restored there again).
MOVED_MARK = ".moved"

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

# Why the night retired a fact (``expired_reason``). Covered: another fact
# says it (restated, superseded, merged into one that says both). Passing:
# a moment not worth knowing. Either kind filed again as new is stamped
# (``add_facts``): a covered one would have been refused had a fact still
# covered it, so its return is the sign the retirement was wrong.
COVERED_REASONS = ("restated", "superseded", "merged")
PASSING_REASONS = ("not_durable",)
RETURN_REASONS = COVERED_REASONS + PASSING_REASONS


def base_reason(reason):
    """The reason word of an ``expired_reason``: the night's ``apply`` stamps
    "restated (2026-12-18-004)", the reason and the proposal that asked."""
    return str(reason or "").split(" (", 1)[0].strip()


# A fact's ``returned_at`` keeps the newest of its returns.
RETURNS_KEPT = 5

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
# What the summarizer calls the speaker it could not name ("User" folders).
USER_NAMES = ("user", "the user")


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


def retired(fact):
    """True when a fact was expired or invalidated."""
    return bool(fact.get("expired_at") or fact.get("invalid_at"))


# --- files --------------------------------------------------------------------

def _front(text):
    """The frontmatter of a fact file, or None when it has none or it is not a mapping."""
    m = _FRONT_RE.match(text or "")
    if not m:
        return None
    try:
        data = yaml.load(m.group(1), Loader=_YAML_LOADER)
    except yaml.YAMLError:
        return None
    return data if isinstance(data, dict) else None


def parse_fact_file(text):
    """Return the frontmatter dict of a fact file ({} if unparseable)."""
    return _front(text) or {}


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


def _as_list(value):
    """A list field as a list, whatever a hand edit left in it."""
    if isinstance(value, list):
        return value
    return [] if value in (None, "") else [value]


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
        # Lines only a merged or returned fact has: other files render as before.
        if f.get("merged_from"):
            lines.append(f"**Merged from:** {', '.join(map(str, _as_list(f['merged_from'])))}")
        if f.get("returned_at"):
            again = f"**Filed again:** {_as_list(f['returned_at'])[-1]}"
            lines.append(f"{again} (as {f['returned_as']})" if f.get("returned_as") else again)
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


def folder(entity):
    """The fact folder ``entity`` names, in its on-disk case, or None."""
    base = root()
    name = normalize_entity(entity)
    if base is None or not name or not base.is_dir():
        return None
    if (base / name).is_dir():
        return name
    want = name.casefold()
    for p in sorted(base.iterdir()):
        if p.is_dir() and p.name.casefold() == want:
            return p.name
    return None


def path(entity, category):
    """The file ``expire_fact`` and ``add_facts`` change for ``entity``'s
    ``category`` facts: ``<folder>/<folder>-<category>.md`` in the folder's
    on-disk case (the name as given when there is no folder yet); None
    without a vault."""
    base = root()
    if base is None:
        return None
    name = folder(entity) or normalize_entity(entity)
    return base / name / f"{name}-{normalize_category(category)}.md"


class Unaddressable(Exception):
    """The file a fact would be changed in cannot be told for sure (``get``)."""


def get(entity, category, fact_id):
    """One fact (retired or not) from the file ``expire_fact`` would edit,
    with ``category`` added, or None when it is not there.

    Reads take each file's category from its frontmatter (``all_facts``);
    writes address the file by name (``path``). After a hand rename the two
    disagree, and a check made on one would vouch for the other: raises
    ``Unaddressable`` when the file holding the category's facts is not that
    file, two files hold them, or one cannot be read. Read from disk, not the
    per-turn cache.
    """
    name = folder(entity)
    base = root()
    if name is None or base is None:
        return None
    category = normalize_category(category)
    target = path(name, category)
    holders = []
    for p in sorted((base / name).glob("*.md")):
        try:
            data = parse_fact_file(p.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError) as e:
            raise Unaddressable(f"{p.name} cannot be read: {e}") from e
        if normalize_category(data.get("category")) == category:
            holders.append((p, data))
    if len(holders) > 1:
        raise Unaddressable(f"{len(holders)} files in {name} hold {category} facts")
    if not holders:
        return None
    p, data = holders[0]
    if p != target:
        raise Unaddressable(f"{category} facts are in {p.name}, not {target.name}")
    for f in data.get("facts") or []:
        if isinstance(f, dict) and str(f.get("id")) == str(fact_id):
            return {**f, "category": category}
    return None


def _load(entity, category):
    """``(rel, facts)`` of one category file; [] when absent.

    Raises ``_Unreadable`` when it exists but is not a fact file: rewriting it
    from an empty list would lose every fact in it.
    """
    rel = _rel(entity, category)
    where = vault.root() / rel
    if not where.exists():
        return rel, []
    try:
        text = where.read_text(encoding="utf-8")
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
    base = root()
    return base / entity / MOVED_MARK if base is not None else None


def moved_to(entity):
    """Where an entity's facts were moved (its ``.moved`` marker), else ''."""
    marker = _marker(entity)
    try:
        return marker.read_text(encoding="utf-8").strip() if marker else ""
    except OSError:
        return ""


def add_facts(entity, category, texts, *, source_doc=None, confidence=0.8):
    """
    File ``texts`` under ``entity``/``category``; returns the number added.

    The name goes through the entity table first, so "alan" joins "Alan" and a
    placeholder files nothing. Refuses a text that adds nothing to a fact the
    entity already holds in any category, word for word or reworded
    (``claims.adds_nothing``): on 2026-12-17 the vault held 36 near-duplicate pairs.
    A text that says more is filed. A name nothing matched is noted as a
    candidate for the night job. A table that cannot be read or written never
    costs the fact: it is filed under the name as given.

    A filed text that makes the claim of a fact the night retired as covered
    or passing (``RETURN_REASONS``, ``claims.same_claim``) stamps that fact
    ``returned_at`` and ``returned_as``; nothing is refused or restored.
    """
    category = normalize_category(category)
    name, how = _resolve(entity)
    if not name:
        return 0
    with _LOCK:
        entity = folder(name) or name
        mine = all_facts(entity, include_invalid=True)
        held = [f.get("fact") for f in mine if not retired(f)]
        gone = [f for f in mine
                if f.get("expired_at")
                and base_reason(f.get("expired_reason")) in RETURN_REASONS]
        try:
            rel, facts = _load(entity, category)
        except _Unreadable as e:
            _log.warning("not filing under an unreadable fact file: %s", e)
            return 0
        now = _now()
        added = 0
        returns = {}        # (category, id) of a retired fact -> the new fact's handle
        for text in texts:
            text = " ".join(str(text or "").split())
            if not claims.normalized(text) or claims.adds_nothing(text, held):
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
            for g in gone:
                if claims.same_claim(text, str(g.get("fact") or "")):
                    key = (normalize_category(g.get("category")), str(g.get("id")))
                    returns[key] = f"{category}/{fact['id']}"
        if not added:
            return 0
        _mark_returned(facts, category, returns, now)
        vault.write(rel, render_fact_file(entity, category, facts, now))
        for cat in sorted({c for c, _ in returns} - {category}):
            try:
                _, other = _load(entity, cat)
            except _Unreadable as e:
                _log.warning("not stamping a return in an unreadable fact file: %s", e)
                continue
            if _mark_returned(other, cat, returns, now):
                _save(entity, cat, other, now)
        if moved_to(entity):
            # A fact filed after a move must not be hidden with the old ones.
            vault.write(f"{FACTS_DIR}/{entity}/{MOVED_MARK}", "")
    if how == "candidate":
        try:
            _entity_table().note_candidate(entity)
        except Exception as e:  # noqa: BLE001 - the fact is filed already
            _log.warning("could not note candidate %r: %s", entity, e)
    return added


def _mark_returned(facts, category, returns, when):
    """Stamp the retired facts of one ``category`` file's ``facts`` that
    ``returns`` names; True when one was stamped."""
    hit = False
    for f in facts:
        handle = returns.get((category, str(f.get("id"))))
        if handle and f.get("expired_at"):
            f["returned_at"] = (_as_list(f.get("returned_at")) + [when])[-RETURNS_KEPT:]
            f["returned_as"] = handle
            hit = True
    return hit


# --- lifecycle (the night jobs' write path) -----------------------------------

def rows(entity, category=None, include_retired=True):
    """Return an entity's facts as dicts with ``category`` added, in file order."""
    name = folder(entity)
    if name is None:
        return []
    return all_facts(name, category, include_invalid=include_retired)


def _change(entity, category, fact_id, fn, now=None):
    """Apply ``fn(fact) -> bool`` to one fact and save; False when nothing changed."""
    name = folder(entity)
    if name is None:
        return False
    category = normalize_category(category)
    with _LOCK:
        try:
            _, facts = _load(name, category)
        except _Unreadable as e:
            _log.warning("not changing an unreadable fact file: %s", e)
            return False
        hit = next((f for f in facts if str(f.get("id")) == str(fact_id)), None)
        if hit is None or not fn(hit):
            return False
        return _save(name, category, facts, _stamp(now))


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
    name = folder(entity)
    if ok and name and moved_to(name):
        vault.write(f"{FACTS_DIR}/{name}/{MOVED_MARK}", "")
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
    src_name = folder(src)
    dst_name = folder(dst) or normalize_entity(dst)
    result = {"moved": 0, "skipped": 0, "held": 0}
    if src_name is None or not dst_name:
        return {**result, "error": "no such entity" if src_name is None else "no destination"}
    if src_name == dst_name or dst_name.lower() in PLACEHOLDERS:
        return {**result, "error": "not a destination"}
    stamp = _stamp(now)
    want = None if fact_ids is None else {str(i) for i in fact_ids}
    with _LOCK:
        active = all_facts(src_name)
        picked = [f for f in active
                  if want is None or f"{f['category']}/{f.get('id')}" in want]
        if want is not None:
            result["skipped"] = len(want - {f"{f['category']}/{f.get('id')}" for f in picked})
        held = [f.get("fact") for f in all_facts(dst_name)]
        copies, retire = {}, []
        for f in picked:
            cat = f["category"]
            if claims.adds_nothing(f.get("fact"), held):
                result["held"] += 1
                retire.append(f)
                continue
            if cat not in copies:
                try:
                    copies[cat] = _load(dst_name, cat)[1]
                except _Unreadable as e:
                    _log.warning("move %s -> %s: %s", src_name, dst_name, e)
                    result["skipped"] += 1
                    continue
            copy = {k: v for k, v in f.items() if k != "category"}
            copy["id"] = _next_id(copies[cat], cat)
            copy["moved_from"] = f"{src_name}/{cat}/{f.get('id')}"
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
            vault.write(f"{FACTS_DIR}/{dst_name}/{MOVED_MARK}", "")
        for f in retire:
            expire_fact(src_name, f["category"], f.get("id"),
                        reason=f"moved to {dst_name}", now=stamp)
        if not all_facts(src_name):
            vault.write(f"{FACTS_DIR}/{src_name}/{MOVED_MARK}", dst_name + "\n")
    return result


class Refused(Exception):
    """A merge that is not carried out; the message says why."""


def _handles(sources):
    """``sources`` as distinct "<category>/<id>" handles, categories normalized."""
    out = []
    for h in sources or ():
        cat, sep, fid = str(h).partition("/")
        if not sep or not cat or not fid:
            raise Refused(f"{h!r} is not a <category>/<id> handle")
        handle = f"{normalize_category(cat)}/{fid}"
        if handle not in out:
            out.append(handle)
    return out


def _confidence(facts):
    """The highest confidence of ``facts``; 0.8, ``add_facts``'s, when none has one."""
    got = []
    for f in facts:
        try:
            got.append(float(f.get("confidence")))
        except (TypeError, ValueError):
            pass
    return max(got) if got else 0.8


def merge_facts(entity, sources, category, text, *, now=None):
    """Replace two or more active facts of ``entity`` by one; returns its handle.

    ``sources`` are handles ("<category>/<id>"). Under the lock: every source
    must be active; ``text`` is filed in ``category`` with provenance
    ``ALFIE_NIGHT``, ``merged_from`` the sources, the highest of their
    confidences and ``created_at`` ``now``. It is filed though it repeats its
    sources (they are retired next), but not when a third active fact already
    says all of it (``claims.adds_nothing``). Then each source is retired as
    "merged", superseded by it.

    Safe to call again with the same arguments and ``now`` after a crash at
    any point: the fact with this ``merged_from`` and ``created_at`` is found,
    not filed twice, and a source it already retired is left. Undoing is the
    caller's: ``restore_fact`` each source, ``expire_fact`` the merged one.
    Raises ``Refused`` naming what is wrong; checks come before any change.
    """
    name = folder(entity)
    if name is None:
        raise Refused(f"no facts on file for {entity}")
    category = normalize_category(category)
    text = " ".join(str(text or "").split())
    if not claims.claim_words(text):
        raise Refused("the merged text is empty")
    handles = _handles(sources)
    if len(handles) < 2:
        raise Refused("a merge needs two or more different facts")
    stamp = _stamp(now)
    when = _when(stamp)
    if when is None:
        raise Refused(f"{stamp!r} is not a time")
    with _LOCK:
        held = {f"{normalize_category(f.get('category'))}/{f.get('id')}": f
                for f in all_facts(name, include_invalid=True)}
        done = next((h for h, f in held.items()
                     if _when(f.get("created_at")) == when
                     and sorted(map(str, _as_list(f.get("merged_from")))) == sorted(handles)),
                    None)
        if done and retired(held[done]):
            raise Refused(f"{done}, filed by this merge, was retired since")
        picked = []
        for h in handles:
            cat, _, fid = h.partition("/")
            try:
                f = get(name, cat, fid)
            except Unaddressable as e:
                raise Refused(f"{h}: {e}") from e
            if f is None:
                raise Refused(f"{h} is not on file")
            if not retired(f):
                picked.append((h, f))
            elif not (done and f.get("expired_reason") == "merged"
                      and f.get("superseded_by") == done):
                raise Refused(f"{h} is not active")
        if done is None:
            for h, f in held.items():
                if (h not in handles and not retired(f)
                        and claims.adds_nothing(text, [str(f.get("fact") or "")])):
                    raise Refused(f"{h} already says it")
            try:
                _, facts = _load(name, category)
            except _Unreadable as e:
                raise Refused(str(e)) from e
            fact = {"id": _next_id(facts, category), "fact": text,
                    "confidence": _confidence(f for _, f in picked), "created_at": stamp,
                    "provenance": "ALFIE_NIGHT", "merged_from": handles,
                    "expired_at": None, "invalid_at": None}
            facts.append(fact)
            if not _save(name, category, facts, stamp):
                raise Refused(f"could not write {_rel(name, category)}")
            done = f"{category}/{fact['id']}"
        for h, _ in picked:
            cat, _, fid = h.partition("/")
            if not expire_fact(name, cat, fid, reason="merged", by=done, now=stamp):
                raise Refused(f"{h} could not be retired")
    return done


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


# --- a whole tree, wherever it is ----------------------------------------------

class TreeUnreadable(Exception):
    """A fact tree cannot be read whole (missing, unlistable, no fact files)."""


def _file_facts(p):
    """The ``facts`` list of one fact file, or None when it cannot be parsed."""
    try:
        text = p.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return None
    data = _front(text)
    if data is None:
        return None
    items = data.get("facts")
    if items is None:
        return []
    if not isinstance(items, list):
        return None
    return [f for f in items if isinstance(f, dict)]


def _moved_out(folder_path):
    """The folder's facts were moved elsewhere: a ``.moved`` marker that names
    where (as ``entities`` reads it). An emptied marker is what a restore or a
    move back in leaves, and the folder counts again."""
    try:
        return (folder_path / MOVED_MARK).stat().st_size > 0
    except OSError:
        return False


def read_tree(tree):
    """Every fact folder under the fact tree ``tree`` (a path: the vault's
    ``memory/facts``, or a snapshot's copy), whatever vault is configured:
    ``({name: {"facts": [...], "moved": bool}}, [files that did not parse])``.
    Retired facts included, in file order; names relative to ``tree``.

    Raises ``TreeUnreadable`` when the tree is missing, cannot be listed, or
    holds no fact file that parses: an absent store is not an empty one. The
    night's count and snapshot read through this, not the per-turn cache.
    """
    tree = Path(tree)
    if not tree.is_dir():
        raise TreeUnreadable(f"{tree} is missing")
    folders, bad, files = {}, [], 0
    try:
        dirs = sorted(p for p in tree.iterdir() if p.is_dir())
        for d in dirs:
            entry = {"facts": [], "moved": _moved_out(d)}
            for p in sorted(d.glob("*.md")):
                files += 1
                got = _file_facts(p)
                if got is None:
                    bad.append(str(p.relative_to(tree)))
                    continue
                entry["facts"].extend(got)
            folders[d.name] = entry
    except OSError as e:
        raise TreeUnreadable(f"{tree} cannot be read: {e}") from e
    if files == 0:
        raise TreeUnreadable(f"{tree} holds no fact files")
    if files == len(bad):
        raise TreeUnreadable(f"none of the {files} fact files in {tree} parse")
    return folders, bad


def returned(since=None, tree=None):
    """Every retired fact that has come back (``add_facts`` stamped it), newest return first:
    ``{"entity", "handle", "reason", "expired_at", "returned_at", "returned_as"}``,
    ``returned_at`` the newest return.

    A return counts only after the fact's retirement (a fact restored and
    retired again starts afresh). ``since`` (an aware datetime or ISO string)
    keeps those whose newest return is at or after it. ``tree`` is a fact tree
    to read (a snapshot), default the configured vault's. Read-only; what
    cannot be read is skipped, never raised: it feeds a nightly safety check.
    """
    tree = Path(tree) if tree is not None else root()
    floor = _when(since) if since is not None else None
    out = []
    try:
        files = sorted(tree.glob("*/*.md")) if tree is not None else []
    except OSError:
        return []
    for p in files:
        try:
            data = _front(p.read_text(encoding="utf-8")) or {}
        except (OSError, UnicodeDecodeError):
            continue
        items = data.get("facts")
        if not isinstance(items, list):
            continue
        cat = normalize_category(data.get("category"))
        for f in items:
            if not isinstance(f, dict) or not f.get("expired_at") or not f.get("returned_at"):
                continue
            back = [t for t in map(_when, _as_list(f["returned_at"])) if t is not None]
            gone = _when(f["expired_at"])
            if not back or gone is None or max(back) < gone:
                continue
            if floor is not None and max(back) < floor:
                continue
            out.append({"entity": p.parent.name, "handle": f"{cat}/{f.get('id')}",
                        "reason": base_reason(f.get("expired_reason")),
                        "expired_at": str(f["expired_at"]),
                        "returned_at": max(back).astimezone(timezone.utc).isoformat(),
                        "returned_as": f.get("returned_as")})
    out.sort(key=lambda r: r["returned_at"], reverse=True)
    return out


# --- reads (direct disk; fast path for prefetch) ------------------------------

def root():
    """The fact tree of the configured vault (``<vault>/memory/facts``), or None."""
    base = vault.root()
    return base / FACTS_DIR if base is not None else None


def entities():
    """Return the known entity names (fact directory names).

    A folder filed under a placeholder before ``file_under`` existed is not
    one, nor is a folder whose facts were moved (its ``.moved`` marker names
    where). One stat per folder; the prefetch runs this every turn.
    """
    base = root()
    if base is None or not base.is_dir():
        return []
    out = []
    for p in base.iterdir():
        if not p.is_dir() or p.name.lower() in PLACEHOLDERS:
            continue
        try:
            if (p / MOVED_MARK).stat().st_size:
                continue
        except OSError:
            pass
        out.append(p.name)
    return sorted(out)


def all_facts(entity, category=None, include_invalid=False):
    """Return an entity's current facts as dicts with a ``category`` key added.

    ``include_invalid`` adds the retired ones (expired or invalid).
    """
    base = root()
    if base is None or not entity:
        return []
    edir = base / entity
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
