"""
apply — the one code path that changes memory on a proposal's say-so.

``consolidate`` and ``memory_review migrate`` write proposals
(``night_jobs/proposals.py``); a person approves, rejects or asks to undo them
with ``memory_review``. This job carries them out, once a night, in this
order: ``undo_requested`` items, then ``approved`` ones, then (only when
``night_consolidate_mode`` is ``armed``) ``auto`` items still ``pending``,
oldest proposal file first: retirements, then merges (a merge retires a fact
other retirements name as their survivor; the other way round they would all
be refused for a night).

It is the one place where a mistake loses information, so every check fails
closed: any doubt marks the item ``refused`` with a ``note`` saying why, and
nothing is changed. A fact is retired only while it is active with the text
it was proposed with, and in favour of a fact that is active and unchanged;
a ``superseded`` fact only in favour of a newer one, a ``restated`` one by the
rule that made it (``basis``): from the model-less pass only in favour of a
newer fact holding all its words, otherwise in favour of one that says more,
or as much and is newer (``claims``: at the same moment, later in the file).
A ``merge`` files one fact for two (``facts.merge_facts``) only while both
are active with the texts proposed and ``claims.merge_why`` passes the merged
text. Nothing is deleted: a fact is expired (``facts.expire_fact``), a move
copies before it retires.

Nothing changes without this night's snapshot (``housekeeping``): the runner
goes on past a failed housekeeping job, so the check is made here.

Unattended changes are limited: lloyd's unattended apply once merged 151
distinct entities in one night. What may run without a person is one rule,
``unattended_ok``: a retirement the model-less pass found (``same_claim``),
one the model proposed and its second look (``verify``) agreed with and
``claims.agreed_why`` lets through, and a merge ``claims.merge_why`` passes.
All six wrong calls on the gold set named a survivor that did not say what
the retired fact said; the second look asks exactly that. The caps are
settings: ``night_auto_per_entity`` a pass, ``night_auto_per_night`` a local
date (counted from the journal, so repeated hand runs share it), and never
more than ``night_auto_max_share`` of the facts an entity had active when the
pass began; a merge counts as two. What a person approved is not capped.

Nothing unattended runs while too many retirements came back (``paused_why``):
a fact retired because another covers it, then filed again as new, is the
sign the retirement was wrong, and no person has to notice.

Each item is done inside ``proposals.transaction``: its status is read, the
memory changed and the new status written under the proposals lock, so a
``memory_review reject`` cannot land in between and be overridden.

``<state_dir>/applied.jsonl`` is the journal, written first: a ``begin`` row
with the plan and what would undo it, then the change, then an ``apply`` row
(``ref`` names the pair). A pass that finds a ``begin`` without its ``apply``
(the process died in between) checks the memory: the change either happened
(recorded now) or did not (an ``abandon`` row, and the item is done again).
An undo reverses an item's ``apply`` rows in the opposite order and appends
an ``undo`` row each; the undo steps tolerate a change already reversed, so
an undo cut short is simply done again. One that stops on a refusal puts the
item back to ``applied`` with a note, so ``memory_review undo`` can ask again.

The tools' vault (``vault.root()``) must be ``ctx.vault``, the tree
housekeeping snapshotted; otherwise nothing is applied.
"""
import math
from collections import Counter
from datetime import datetime, timedelta, timezone
from pathlib import Path

from alfie_agent import claims, entities, night, night_store
from alfie_agent.night_jobs import proposals, verify
from alfie_agent.tools import facts, memory_tools, vault

APPLIED_FILE = night_store.APPLIED_FILE
# An expire item's reasons (a merge's is "merged", ``facts.merge_facts``'s).
REASONS = ("restated", "superseded", "not_durable", "placeholder")
# Reasons that name the fact that takes over.
NEEDS_BY = ("restated", "superseded")
# The model's reasons the second look asks about and may let run unattended.
AGREED_REASONS = verify.REASONS
# Facts a kind retires, for the caps: a merge retires its two sources.
RETIRES = {"expire": 1, "merge": 2}


class Refused(Exception):
    """The item is not carried out; the message is its ``note``."""


# --- the journal ---------------------------------------------------------------

def journal_path(state_dir):
    return Path(state_dir) / APPLIED_FILE


def read_journal(state_dir):
    """The journal's rows in order. A line that does not parse is skipped:
    an undo that needs it then finds nothing and is refused."""
    rows, _ = night_store.read_jsonl(journal_path(state_dir))
    return rows


def _append_journal(state_dir, row):
    """One row, on disk before the step it records is taken (appended and
    fsynced; a torn last line cannot swallow it)."""
    night_store.append_jsonl(journal_path(state_dir), row)


def _live_rows(journal, item_id):
    """The item's ``apply`` rows that no ``undo`` row has reversed yet."""
    rows = [r for r in journal if r.get("item") == item_id]
    undone = {r.get("undo_of") for r in rows if r.get("op") == "undo"}
    return [r for r in rows if r.get("op") == "apply" and r.get("ref") not in undone]


def _open_begin(journal, item_id):
    """The item's last ``begin`` row with no ``apply`` or ``abandon`` row, or None."""
    rows = [r for r in journal if r.get("item") == item_id]
    closed = {r.get("ref") for r in rows if r.get("op") in ("apply", "abandon")}
    begun = [r for r in rows if r.get("op") == "begin" and r.get("ref") not in closed]
    return begun[-1] if begun else None


# --- helpers -------------------------------------------------------------------

def _norm(text):
    return " ".join(str(text or "").split())


def _fact(entity, category, fact_id):
    """The fact (retired or not) from the file ``expire_fact`` would edit, or
    None (``facts.get``); Refused when that file cannot be told for sure."""
    try:
        return facts.get(entity, category, fact_id)
    except facts.Unaddressable as e:
        raise Refused(str(e)) from e


def _when(value):
    try:
        dt = datetime.fromisoformat(str(value or ""))
    except ValueError:
        return None
    return dt if dt.tzinfo else dt.replace(tzinfo=timezone.utc)


def _keep_newer(entity, gone, keep, old, new):
    """Whether ``keep`` comes after ``gone`` in the age order consolidate
    judged them in (``claims``): created later, or at the same moment and
    later in file order. ``old`` and ``new`` are their ``created_at``."""
    if new != old:
        return new > old
    order = [f"{f['category']}/{f.get('id')}" for f in facts.rows(entity)]
    g = f"{gone['category']}/{gone.get('id')}"
    k = f"{keep['category']}/{keep.get('id')}"
    return g in order and k in order and order.index(k) > order.index(g)


def _restated_ok(entity, gone, keep, old, new, basis):
    """'' when ``keep`` may stand for ``gone`` by the rule of whatever made
    the item, else why not. ``same_claim`` (the model-less pass): the older
    goes, to a fact holding all of its content words (``claims.subsumed``).
    Anything else (the model's answer, a person's file): the fact whose
    content words strictly contain the other's stays whatever the dates,
    otherwise the newer one (``claims.stands_for``). The second look's
    agreement does not lift this: it said SAME for a fact that holds every
    word of its survivor and more."""
    a, b = gone.get("fact"), keep.get("fact")
    newer = _keep_newer(entity, gone, keep, old, new)
    if basis == "same_claim":
        if not claims.same_claim(a, b):
            return "no longer the same claim"
        ok = claims.subsumed(a, b, newer)
    else:
        ok = claims.stands_for(claims.claim_words(a), claims.claim_words(b), newer)
    return "" if ok else "says less, or no more and is not newer"


def _verdict(item):
    """The second look's verdict on an item, '' when it has none."""
    look = item.get("verify")
    return str(look.get("verdict") or "") if isinstance(look, dict) else ""


def awaits_second_look(item):
    """Whether a pending model-made retirement waits for the ``verify`` job's
    next pass (no second look yet, or an unclear one it asks again,
    ``verify.wanted``): it is neither carried out nor turned over to a person."""
    return verify.wanted(item)


def _sources(item):
    """A merge item's two ``(handle, text)`` pairs, or None when it is not complete."""
    src = item.get("sources")
    if not isinstance(src, list) or len(src) != 2:
        return None
    out = []
    for s in src:
        if not isinstance(s, dict) or "/" not in str(s.get("handle") or "") \
                or not _norm(s.get("fact")):
            return None
        out.append((str(s["handle"]), str(s["fact"])))
    return out if out[0][0] != out[1][0] else None


def unattended_ok(item):
    """'' when an item may be applied with nobody involved, else why not.

    The one rule, judged from the item's own texts whatever else said so:
    a pending item marked ``auto`` that is
    - an ``expire`` the model-less pass made (``basis`` ``same_claim``): the
      newer fact holds every content word of the older;
    - an ``expire`` for restated, superseded or not_durable that the second
      look agreed with, and ``claims.agreed_why`` lets through (a number, a
      negation, a hedge or a change of subject is never trusted to the model);
    - a ``merge`` the second look wrote, whose text ``claims.merge_why``
      passes for its two sources (adds nothing, loses nothing).
    Aliases, moves and MEMORY.md edits always wait for a person.
    """
    if item.get("auto") is not True:
        return "not marked automatic"
    kind, entity = item.get("kind"), item.get("entity") or ""
    if kind == "merge":
        if item.get("basis") != "verify":
            return "a merge the second look did not write: a person decides"
        pair = _sources(item)
        if pair is None or not _norm(item.get("text")):
            return "not a complete merge item"
        why = claims.merge_why(entity, pair[0][1], pair[1][1], item.get("text"))
        return f"the merge guard refuses it: {why}" if why else ""
    if kind != "expire":
        return "not a kind that runs unattended"
    reason, gone, keep = item.get("reason"), item.get("fact"), item.get("by_fact")
    if item.get("basis") == "same_claim":
        if reason != "restated":
            return f"{reason}: a person decides"
        if not gone or not keep:
            return "the survivor's text is not in the item"
        if not claims.same_claim(gone, keep):
            return "no longer the same claim"
        # Nothing is lost by construction; checked all the same.
        return claims.too_much_extra(entity, gone, keep)
    if reason not in AGREED_REASONS:
        return f"{reason}: a person decides"
    verdict = _verdict(item)
    if verdict != "agree":
        return f"the second look did not agree ({verdict or 'none yet'})"
    if not gone:
        return "the fact's text is not in the item"
    return claims.agreed_why(reason, gone, keep or "")


def _stamp_reason(item):
    return f"{item.get('reason')} ({item.get('id')})"


# --- expire ----------------------------------------------------------------------
# Each kind: prepare (all checks, no change; the plan holds what would undo
# it), perform (the change), probe (after a crash: did it happen? the undo,
# or None when it did not; Refused when it cannot be told).

def _prepare_expire(item, now):
    entity, category, fact_id = item.get("entity"), item.get("category"), item.get("fact_id")
    reason = item.get("reason")
    if not entity or not category or not fact_id:
        raise Refused("not a complete expire item")
    if reason not in REASONS:
        raise Refused(f"unknown reason {reason!r}")
    category = facts.normalize_category(category)
    fact = _fact(entity, category, fact_id)
    if fact is None:
        raise Refused("the fact is not on file")
    if facts.retired(fact):
        raise Refused("the fact is already retired")
    if _norm(fact.get("fact")) != _norm(item.get("fact")) or not _norm(item.get("fact")):
        raise Refused("the fact's text changed since it was proposed")
    by = item.get("by")
    if reason in NEEDS_BY:
        if not by or "/" not in str(by):
            raise Refused(f"{reason} without the fact that takes over")
        by_cat, _, by_id = str(by).partition("/")
        if (facts.normalize_category(by_cat), by_id) == (category, str(fact_id)):
            raise Refused("retired in favour of itself")
        other = _fact(entity, by_cat, by_id)
        if other is None or facts.retired(other):
            raise Refused(f"{by} is no longer active")
        if item.get("by_fact") is not None and _norm(other.get("fact")) != _norm(item["by_fact"]):
            raise Refused(f"{by} changed since it was proposed")
        old, new = _when(fact.get("created_at")), _when(other.get("created_at"))
        if old is None or new is None:
            raise Refused("a fact of the pair has no date")
        if reason == "superseded" and not new > old:
            raise Refused(f"{by} is not newer")
        why = (_restated_ok(entity, fact, other, old, new, item.get("basis"))
               if reason == "restated" else "")
        if why:
            raise Refused(f"{by} {why}")
        by = f"{facts.normalize_category(by_cat)}/{by_id}"
    else:
        by = None
    undo = {"entity": entity, "category": category, "fact_id": str(fact_id),
            "reason": _stamp_reason(item)}
    return {**undo, "by": by, "undo": undo}


def _perform_expire(plan):
    if not facts.expire_fact(plan["entity"], plan["category"], plan["fact_id"],
                             reason=plan["reason"], by=plan["by"]):
        raise Refused("the fact file could not be changed")
    return plan["undo"]


def _probe_expire(plan):
    fact = _fact(plan["entity"], plan["category"], plan["fact_id"])
    if fact is None:
        raise Refused("the fact is not on file")
    if facts.retired(fact):
        if fact.get("expired_reason") == plan["reason"]:
            return plan["undo"]
        raise Refused("the fact was retired by something else")
    return None


def _undo_expire(undo):
    fact = _fact(undo["entity"], undo["category"], undo["fact_id"])
    if fact is None:
        raise Refused(f"{undo['category']}/{undo['fact_id']} is not on file")
    if not facts.retired(fact):
        return                                  # already active again
    if fact.get("expired_reason") != undo["reason"]:
        raise Refused(f"{undo['category']}/{undo['fact_id']} was retired again since")
    if not facts.restore_fact(undo["entity"], undo["category"], undo["fact_id"]):
        raise Refused(f"{undo['category']}/{undo['fact_id']} could not be restored")


# --- merge -------------------------------------------------------------------------

def _prepare_merge(item, now):
    """Both sources active with the texts proposed, the merged text passed by
    ``claims.merge_why`` from the texts as they are now, the category one the
    store knows, and no third active fact that already says it all."""
    entity, pair = item.get("entity"), _sources(item)
    text = _norm(item.get("text"))
    if not entity or pair is None or not text:
        raise Refused("not a complete merge item")
    raw = str(item.get("category") or "").strip().lower()
    category = facts.normalize_category(raw)
    if category != raw:
        raise Refused(f"category {item.get('category')!r} is not one the store files in")
    handles, now_texts = [], []
    for handle, proposed in pair:
        cat, _, fid = handle.partition("/")
        fact = _fact(entity, cat, fid)
        if fact is None:
            raise Refused(f"{handle} is not on file")
        if facts.retired(fact):
            raise Refused(f"{handle} is no longer active")
        if _norm(fact.get("fact")) != _norm(proposed):
            raise Refused(f"{handle} changed since it was proposed")
        handles.append(f"{facts.normalize_category(cat)}/{fid}")
        now_texts.append(fact.get("fact"))
    if handles[0] == handles[1]:
        raise Refused("a merge of a fact with itself")
    why = claims.merge_why(entity, now_texts[0], now_texts[1], text)
    if why:
        raise Refused(f"the merge guard refuses it: {why}")
    for f in facts.rows(entity, include_retired=False):
        h = f"{f['category']}/{f.get('id')}"
        if h not in handles and claims.adds_nothing(text, [str(f.get("fact") or "")]):
            raise Refused(f"{h} already says it")
    return {"entity": entity, "sources": handles, "category": category, "text": text,
            "stamp": now.astimezone(timezone.utc).isoformat()}


def _merge_undo(plan, merged):
    return {"entity": plan["entity"], "sources": plan["sources"], "merged": merged}


def _merged_fact(plan):
    """The handle of the fact this merge filed (its ``merged_from`` and
    stamp), and the fact, or ``(None, None)``."""
    when, want = _when(plan["stamp"]), sorted(plan["sources"])
    for f in facts.rows(plan["entity"], include_retired=True):
        got = f.get("merged_from")
        got = got if isinstance(got, list) else [got] if got else []
        if _when(f.get("created_at")) == when and sorted(map(str, got)) == want:
            return f"{f['category']}/{f.get('id')}", f
    return None, None


def _perform_merge(plan):
    try:
        merged = facts.merge_facts(plan["entity"], plan["sources"], plan["category"],
                                   plan["text"], now=plan["stamp"])
    except facts.Refused as e:
        # merge_facts checks before it changes anything; a write that failed
        # part-way leaves the merged fact and maybe one source retired: put
        # that back, so a refused item changed nothing.
        merged, _ = _merged_fact(plan)
        if merged:
            try:
                _undo_merge(_merge_undo(plan, merged))
            except Refused as why:
                raise Refused(f"merge refused: {e}; and could not be put back: {why}") from e
        raise Refused(f"merge refused: {e}") from e
    return _merge_undo(plan, merged)


def _probe_merge(plan):
    """``merge_facts`` files the merged fact before it retires a source: no
    merged fact, nothing happened. Otherwise it is finished with the same
    stamp, which ``merge_facts`` allows: what it already did is not done twice."""
    merged, fact = _merged_fact(plan)
    if merged is None:
        return None
    if facts.retired(fact):
        raise Refused(f"{merged}, filed by this merge, was retired since")
    undo = _merge_undo(plan, merged)
    try:
        facts.merge_facts(plan["entity"], plan["sources"], plan["category"], plan["text"],
                          now=plan["stamp"])
    except facts.Refused as e:
        undo["unfinished"] = f"the merge could not be finished: {e}"
    return undo


def _undo_merge(undo):
    """Restore the sources first, then retire the merged fact: stopped half
    way, all three are active, and nothing is lost."""
    entity, merged = undo["entity"], undo["merged"]
    for handle in undo.get("sources", []):
        cat, _, fid = handle.partition("/")
        fact = _fact(entity, cat, fid)
        if fact is None:
            raise Refused(f"{handle} is not on file")
        if not facts.retired(fact):
            continue                            # already active again
        if fact.get("expired_reason") != "merged" or fact.get("superseded_by") != merged:
            raise Refused(f"{handle} was retired again since")
        if not facts.restore_fact(entity, cat, fid):
            raise Refused(f"{handle} could not be restored")
    cat, _, fid = merged.partition("/")
    fact = _fact(entity, cat, fid)
    if fact is None or facts.retired(fact):
        return
    if not facts.expire_fact(entity, cat, fid, reason="undone"):
        raise Refused(f"{merged} could not be retired")


# --- move_facts --------------------------------------------------------------------

def _prepare_move(item, now):
    src, dst, ids = item.get("src"), item.get("dst"), item.get("fact_ids")
    if not src or not dst:
        raise Refused("not a complete move item")
    if ids is not None and (not isinstance(ids, list) or not ids):
        raise Refused("fact_ids must be a list")
    active = {f"{f['category']}/{f.get('id')}" for f in facts.rows(src, include_retired=False)}
    if not active:
        raise Refused(f"{src} has no active facts")
    note = ""
    if ids is not None:
        # What ``memory_review show`` promised: the facts retired since are
        # left out and the rest still move.
        missing = [str(k) for k in ids if str(k) not in active]
        ids = [str(k) for k in ids if str(k) in active]
        if not ids:
            raise Refused(f"none of its facts is still active in {src}")
        if missing:
            note = (f"{_plural(len(missing), 'fact')} no longer active in {src} left out: "
                    + ", ".join(missing[:5]) + (" ..." if len(missing) > 5 else ""))
    plan = {"src": src, "dst": dst, "ids": ids,
            "stamp": now.astimezone(timezone.utc).isoformat()}
    if note:
        plan["note"] = note
    return plan


def _moved(plan):
    """``(originals, copies)`` this move's stamp marks in the two folders."""
    stamp = plan["stamp"]
    originals = [f"{f['category']}/{f.get('id')}"
                 for f in facts.rows(plan["src"], include_retired=True)
                 if f.get("expired_at") == stamp
                 and str(f.get("expired_reason", "")).startswith("moved to ")]
    copies = [f"{f['category']}/{f.get('id')}"
              for f in facts.rows(plan["dst"], include_retired=False)
              if f.get("moved_at") == stamp]
    return originals, copies


def _retire_strays(plan, why):
    """Retire copies a move wrote before it stopped (its originals stay active)."""
    for key in _moved(plan)[1]:
        cat, _, fid = key.partition("/")
        facts.expire_fact(plan["dst"], cat, fid, reason=why)


def _move_undo(plan, originals, copies):
    return {"src": plan["src"], "dst": plan["dst"], "originals": originals, "copies": copies}


def _perform_move(plan):
    res = facts.move_facts(plan["src"], plan["dst"], plan["ids"], now=plan["stamp"])
    if res.get("error"):
        _retire_strays(plan, "a move that did not finish")
        raise Refused(f"move refused: {res['error']}")
    originals, copies = _moved(plan)
    if not originals:
        raise Refused("nothing was moved")
    return _move_undo(plan, originals, copies)


def _probe_move(plan):
    """Originals are retired only after every copy is written, one file at a
    time: any original stamped means the copies are all there, but a crash
    may have stopped the retiring part-way (and before the ``.moved``
    marker). The move is run again with the same stamp: an original whose
    copy is already in the destination adds nothing there, so it is retired
    without a second copy, and the marker is written when nothing is left."""
    originals, copies = _moved(plan)
    if not originals:
        _retire_strays(plan, "a move that did not finish")
        return None
    ids = plan.get("ids")
    if ids is None:
        # Only what was on file when the move began, not facts filed since.
        began = _when(plan["stamp"])
        ids = [f"{f['category']}/{f.get('id')}"
               for f in facts.rows(plan["src"], include_retired=False)
               if (t := _when(f.get("created_at"))) is not None and t <= began]
    res = facts.move_facts(plan["src"], plan["dst"], ids, now=plan["stamp"])
    originals, copies = _moved(plan)
    undo = _move_undo(plan, originals, copies)
    if res.get("error"):
        undo["unfinished"] = f"the move could not be finished: {res['error']}"
    return undo


def _undo_move(undo, item_id):
    """Restore the originals first, then retire the copies: stopped half way,
    both are active, and nothing is lost."""
    for key in undo.get("originals", []):
        cat, _, fid = key.partition("/")
        fact = _fact(undo["src"], cat, fid)
        if fact is None:
            raise Refused(f"{undo['src']}/{key} is not on file")
        if facts.retired(fact):
            if not str(fact.get("expired_reason", "")).startswith("moved to "):
                raise Refused(f"{undo['src']}/{key} was retired again since")
            if not facts.restore_fact(undo["src"], cat, fid):
                raise Refused(f"{undo['src']}/{key} could not be restored")
    for key in undo.get("copies", []):
        cat, _, fid = key.partition("/")
        fact = _fact(undo["dst"], cat, fid)
        if fact is None or facts.retired(fact):
            continue
        if not facts.expire_fact(undo["dst"], cat, fid, reason=f"undo of {item_id}"):
            raise Refused(f"{undo['dst']}/{key} could not be retired")


# --- alias -------------------------------------------------------------------------

def _table():
    try:
        return entities.load()
    except entities.Corrupt as e:
        raise Refused(f"the entity table cannot be read: {e}") from e


def _prepare_alias(item, now):
    alias, canonical = item.get("alias"), item.get("canonical")
    if not alias or not canonical:
        raise Refused("not a complete alias item")
    alias, canonical = facts.normalize_entity(alias), facts.normalize_entity(canonical)
    before = _table()
    key = next((c for c in before["entities"] if c.casefold() == canonical.casefold()), None)
    held = (before["entities"].get(key) or {}).get("aliases") or []
    added = ([alias] if alias.casefold() != canonical.casefold()
             and alias.casefold() not in {a.casefold() for a in held} else [])
    gone = {k: v for k, v in before["candidates"].items()
            if k.casefold() in (alias.casefold(), canonical.casefold())}
    undo = {"alias": alias, "canonical": key or canonical, "added": added,
            "declared": key is None, "candidates": gone}
    return {"alias": alias, "canonical": canonical, "undo": undo}


def _perform_alias(plan):
    try:
        if not entities.add_alias(plan["alias"], plan["canonical"]):
            raise Refused("the entity table holds a conflicting name")
    except entities.Corrupt as e:
        raise Refused(f"the entity table cannot be read: {e}") from e
    if _probe_alias(plan) is None:
        raise Refused("the alias did not land")
    return plan["undo"]


def _probe_alias(plan):
    table = _table()
    for canon, info in table["entities"].items():
        if canon.casefold() == plan["canonical"].casefold():
            names = {a.casefold() for a in info.get("aliases") or []} | {canon.casefold()}
            return plan["undo"] if plan["alias"].casefold() in names else None
    return None


def _undo_alias(undo):
    try:
        entities.restore(undo)
    except (entities.Corrupt, OSError, ValueError) as e:
        raise Refused(f"the entity table could not be changed back: {e}") from e


# --- MEMORY.md -----------------------------------------------------------------------
# Every read-change-write holds memory_tools.LOCK, the lock the conversation's
# memory_add / memory_replace / memory_remove hold.

def _memory_entries():
    """The entries, refusing a file the memory tools would rewrite lossily
    (they keep only ``- `` lines under their own heading)."""
    try:
        return memory_tools.read_entries_exact()
    except memory_tools.Lossy as e:
        raise Refused(str(e)) from e


def _write_memory(entries):
    res = memory_tools.write_entries(entries)
    if not isinstance(res, dict) or "error" in res:
        raise Refused(f"MEMORY.md not written: {(res or {}).get('error')}")


def _prepare_memory(item, now):
    action, entry = item.get("action"), item.get("entry")
    if action not in ("remove", "replace") or not entry:
        raise Refused("not a complete memory_md item")
    line = None
    if action == "replace":
        line = memory_tools.clean_entry(item.get("replacement"))
        if not line:
            raise Refused("replace without a replacement")
        if memory_tools.check_injection(line):
            raise Refused("the replacement reads like an instruction")
        if memory_tools.strip_date(line) == line:
            line = f"{line} ({now.date().isoformat()})"
    with memory_tools.LOCK:
        entries = _memory_entries()
        hits = [i for i, e in enumerate(entries) if e == entry]
        if len(hits) != 1:
            raise Refused(f"the entry matches {len(hits)} lines, not one")
        if line is not None and line in entries:
            raise Refused("the replacement is already an entry")
    return {"action": action, "entry": entry, "line": line,
            "undo": {"index": hits[0], "entry": entry, "now": line}}


def _perform_memory(plan):
    with memory_tools.LOCK:
        entries = _memory_entries()
        hits = [i for i, e in enumerate(entries) if e == plan["entry"]]
        if len(hits) != 1:
            raise Refused(f"the entry matches {len(hits)} lines, not one")
        i = hits[0]
        if plan["line"] is None:
            entries.pop(i)
        else:
            entries[i] = plan["line"]
        _write_memory(entries)
    return {"index": i, "entry": plan["entry"], "now": plan["line"]}


def _probe_memory(plan):
    with memory_tools.LOCK:
        entries = _memory_entries()
    has_old = entries.count(plan["entry"])
    if plan["line"] is None:
        if has_old == 0:
            return plan["undo"]
        if has_old == 1:
            return None
    else:
        has_new = entries.count(plan["line"])
        if has_new == 1 and has_old == 0:
            return plan["undo"]
        if has_new == 0 and has_old == 1:
            return None
    raise Refused("MEMORY.md changed since; cannot tell whether the change was made")


def _undo_memory(undo):
    with memory_tools.LOCK:
        entries = _memory_entries()
        old, now = undo["entry"], undo.get("now")
        if now is None:
            if old in entries:
                return
            entries.insert(min(int(undo.get("index") or 0), len(entries)), old)
        else:
            hits = [i for i, e in enumerate(entries) if e == now]
            if not hits and old in entries:
                return
            if len(hits) != 1:
                raise Refused("the replaced entry is no longer one line")
            entries[hits[0]] = old
        _write_memory(entries)


KINDS = {
    "expire": (_prepare_expire, _perform_expire, _probe_expire),
    "merge": (_prepare_merge, _perform_merge, _probe_merge),
    "move_facts": (_prepare_move, _perform_move, _probe_move),
    "alias": (_prepare_alias, _perform_alias, _probe_alias),
    "memory_md": (_prepare_memory, _perform_memory, _probe_memory),
}


# --- the job -------------------------------------------------------------------------

class _Pass:
    def __init__(self, ctx):
        self.ctx = ctx
        self.sd = ctx.state_dir
        self.journal = read_journal(self.sd)
        self.counts = Counter()
        self.files = set()
        self.wrote_journal = False
        self.notes = []

    def now(self):
        return self.ctx.now()

    def _row(self, op, item, **fields):
        row = {"t": self.now().isoformat(timespec="seconds"), "op": op, "item": item["id"],
               "kind": item.get("kind"), "entity": item.get("entity") or item.get("src"),
               "category": item.get("category"), "fact_id": item.get("fact_id"), **fields}
        _append_journal(self.sd, row)
        self.journal.append(row)
        self.wrote_journal = True
        return row

    def _new_ref(self, item_id):
        n = sum(1 for r in self.journal if r.get("item") == item_id and r.get("op") == "begin")
        return f"{item_id}#{n}"

    def unattended_today(self):
        """Facts retired unattended on today's local date (a merge counts two)."""
        today = self.now().date().isoformat()
        return sum(RETIRES.get(r.get("kind"), 1) for r in self.journal
                   if r.get("op") == "apply" and r.get("unattended") is True
                   and str(r.get("t", ""))[:10] == today)

    def apply(self, name, item_id, expect, unattended=False):
        """Carry out one item inside a proposals transaction; True when applied."""
        with proposals.transaction(self.sd, name) as doc:
            item = next((i for i in (doc or {}).get("items", []) if i.get("id") == item_id),
                        None)
            if item is None or item.get("status") != expect:
                return False            # the review command moved it on since
            self.files.add(name)
            stamp = self.now().isoformat(timespec="seconds")
            kind = item.get("kind")
            if unattended:
                if awaits_second_look(item):
                    return False        # verify's next pass, not a person's
                why = unattended_ok(item)
                if why:
                    item.update(auto=False, note=why)
                    self.counts["held"] += 1
                    return False
            if _live_rows(self.journal, item_id):
                # Changed and journaled before a crash; only the status was lost.
                item.update(status="applied", applied_at=stamp, note="found applied")
                self.counts[f"applied_{kind}"] += 1
                return True
            if kind not in KINDS:
                item.update(status="refused", note=f"unknown kind {kind!r}")
                self.counts["refused"] += 1
                return False
            prepare, perform, probe = KINDS[kind]
            ref = None
            try:
                begun = _open_begin(self.journal, item_id)
                if begun is not None:
                    undo = probe(begun.get("plan") or {})
                    if undo is not None:
                        self._row("apply", item, ref=begun["ref"], undo=undo,
                                  unattended=unattended)
                        note = "; ".join(x for x in ("found applied", undo.get("unfinished"))
                                         if x)
                        item.update(status="applied", applied_at=stamp, note=note)
                        self.counts[f"applied_{kind}"] += 1
                        return True
                    self._row("abandon", item, ref=begun["ref"])
                plan = prepare(item, self.now())
                ref = self._new_ref(item_id)
                self._row("begin", item, ref=ref, plan=plan)
                undo = perform(plan)
            except Refused as e:
                if ref is not None:
                    self._row("abandon", item, ref=ref)
                item.update(status="refused", note=str(e))
                self.counts["refused"] += 1
                self.ctx.log(f"refused {item_id}: {e}")
                return False
            self._done(item, ref, undo, unattended)
            item.update(status="applied", applied_at=stamp)
            if plan.get("note"):
                item["note"] = plan["note"]
            self.counts[f"applied_{kind}"] += 1
            return True

    def _done(self, item, ref, undo, unattended):
        """The ``apply`` row: the change is made and this undoes it."""
        self._row("apply", item, ref=ref, undo=undo, unattended=unattended)

    def undo(self, name, item_id):
        with proposals.transaction(self.sd, name) as doc:
            item = next((i for i in (doc or {}).get("items", []) if i.get("id") == item_id),
                        None)
            if item is None or item.get("status") != "undo_requested":
                return
            self.files.add(name)
            rows = _live_rows(self.journal, item_id)
            if not rows:
                item.update(status="refused", note="nothing recorded to undo")
                self.counts["refused"] += 1
                return
            try:
                for row in reversed(rows):
                    kind, undo = row.get("kind"), row.get("undo") or {}
                    if kind == "expire":
                        _undo_expire(undo)
                    elif kind == "merge":
                        _undo_merge(undo)
                    elif kind == "move_facts":
                        _undo_move(undo, item_id)
                    elif kind == "alias":
                        _undo_alias(undo)
                    elif kind == "memory_md":
                        _undo_memory(undo)
                    else:
                        raise Refused(f"cannot undo kind {kind!r}")
                    self._row("undo", item, undo=undo, undo_of=row.get("ref"))
            except (Refused, KeyError, TypeError, ValueError) as e:
                # Back to applied, so ``memory_review undo`` can ask again:
                # every undo step may be repeated, and the steps that finished
                # have their ``undo`` rows, so a second try does only the rest.
                item.update(status="applied",
                            note=f"undo stopped: {e}; ask again once that is fixed")
                self.counts["undo_stopped"] += 1
                self.ctx.log(f"WARNING undo of {item_id} stopped: {e}")
                return
            item.update(status="undone",
                        note=f"undone {self.now().isoformat(timespec='seconds')}")
            self.counts["undone"] += 1


def _setting(config, key):
    """A ``night_*`` setting: the runner's config, else the parameter's default
    (a Ctx built by hand, in tests, carries only some)."""
    return config.get(key, night_store.NIGHT_PARAMS[key])


def _automatic(item):
    """A pending item an armed pass looks at: a retirement or a merge marked
    ``auto``. One ``unattended_ok`` refuses is turned over to a person, its
    ``auto`` cleared, not left looking automatic; one with no second look
    yet is left as it is."""
    return item.get("auto") is True and item.get("kind") in RETIRES


def paused_why(journal, now, config):
    """'' when unattended changes may run, else the sentence saying why not.

    ``regret``: facts retired because another covers them (restated,
    superseded, merged) whose claim was filed again as new in the last
    ``night_regret_days`` (``facts.returned``): had a fact still covered it,
    ``add_facts`` would have refused it. ``unattended``: the facts retired
    with nobody involved in the same window, from the journal (a merge counts
    two; a row without ``unattended: true`` counts as a person's). Paused
    while ``regret`` reaches ``night_regret_min``, or ``night_regret_share``
    of ``unattended`` when that is more; it clears by itself as the returns
    age out of the window.
    """
    days = float(_setting(config, "night_regret_days"))
    since = now - timedelta(days=days)
    regret = [r for r in facts.returned(since=since)
              if r.get("reason") in facts.COVERED_REASONS]
    unattended = 0
    for r in journal:
        t = _when(r.get("t"))
        if r.get("op") == "apply" and r.get("unattended") is True and t and t >= since:
            unattended += RETIRES.get(r.get("kind"), 1)
    need = max(float(_setting(config, "night_regret_min")),
               float(_setting(config, "night_regret_share")) * unattended)
    if not regret or len(regret) < need:
        return ""
    n = len(regret)
    return (f"automatic changes paused: {_plural(n, 'retired fact')} "
            f"{'was' if n == 1 else 'were'} filed again in the last {days:g} days")


def _active_counts(sd):
    """``{entity (casefolded): active facts}`` for the entities of the pending
    automatic items, counted once when the pass begins: the share cap is of
    what an entity had then, not of what is left after each retirement."""
    names = {str(i.get("entity") or "") for _, i in proposals.all_items(sd, status="pending")
             if _automatic(i)}
    return {n.casefold(): len(facts.rows(n, include_retired=False)) for n in names if n}


def _plural(n, word, many=None):
    return f"{n} {word if n == 1 else (many or word + 's')}"


def _other_vault(ctx):
    """'' when the memory tools are configured on ``ctx.vault``, else why not.

    housekeeping snapshots ``ctx.vault``; the changes go through the tools'
    own vault (``vault.root()``). On two different trees the snapshot gate
    would pass over a tree that has no snapshot."""
    configured = vault.root()
    if configured is None:
        return "no vault is configured for the memory tools; nothing applied"
    if not ctx.vault:
        return "the job was given no vault; nothing applied"
    a = Path(configured).expanduser().resolve()
    b = Path(ctx.vault).expanduser().resolve()
    if a != b:
        return (f"the memory tools write to {a} but tonight's snapshot is of {b}; "
                "nothing applied")
    return ""


def _unattended(run_, sd, active, config):
    """Carry out the pending automatic items ``unattended_ok`` lets through,
    within the caps; returns how many the caps held back (they stay pending
    and automatic for the next pass)."""
    per_entity = int(_setting(config, "night_auto_per_entity"))
    per_night = int(_setting(config, "night_auto_per_night"))
    share = float(_setting(config, "night_auto_max_share"))
    total, per, capped = run_.unattended_today(), Counter(), 0
    items = [p for p in proposals.all_items(sd, status="pending") if _automatic(p[1])]
    # Retirements first: a merge may retire the survivor they name.
    items.sort(key=lambda p: p[1].get("kind") == "merge")
    for name, item in items:
        if awaits_second_look(item):
            continue
        if unattended_ok(item):                 # turned over to a person, not capped
            run_.apply(name, item["id"], "pending", unattended=True)
            continue
        ent = str(item.get("entity") or "").casefold()
        n = RETIRES[item["kind"]]
        if (total + n > per_night or per[ent] + n > per_entity
                or per[ent] + n > math.floor(share * active.get(ent, 0))):
            capped += 1
            continue
        if run_.apply(name, item["id"], "pending", unattended=True):
            total += n
            per[ent] += n
    return capped


def run(ctx):
    """Carry out the proposals that may run (``night.Result``)."""
    # The runner's config carries every night_* key; a Ctx built by hand
    # (tests) may not, and then gets the parameter's own default.
    mode = ctx.config.get("night_consolidate_mode",
                          night_store.NIGHT_PARAMS["night_consolidate_mode"])
    armed = str(mode).strip().lower() == "armed"
    sd = ctx.state_dir
    wrong = _other_vault(ctx)
    if wrong:
        ctx.log(f"WARNING {wrong}")
        return night.Result(status=night.FAILED, summary=wrong)
    if night_store.night_snapshot(sd, ctx.night) is None:
        msg = (f"no snapshot of the memory for {ctx.night} in "
               f"{Path(sd) / night_store.SNAPSHOTS_DIR}; "
               "nothing applied, every item left as it was")
        ctx.log(f"WARNING {msg}")
        return night.Result(status=night.SKIPPED, summary=msg)
    run_ = _Pass(ctx)
    bad = proposals.corrupt(sd)
    if bad:
        run_.notes.append(f"unreadable proposal files left alone: {', '.join(bad)}")
        ctx.log(f"WARNING unreadable proposal files: {', '.join(bad)}")

    active = _active_counts(sd) if armed else {}

    # 1. Undo, newest change first.
    wanted = proposals.all_items(sd, status="undo_requested")

    def last_change(pair):
        idx = [i for i, r in enumerate(run_.journal) if r.get("item") == pair[1].get("id")]
        return max(idx) if idx else -1
    for name, item in sorted(wanted, key=last_change, reverse=True):
        run_.undo(name, item["id"])

    # 2. What a person approved: not capped.
    for name, item in proposals.all_items(sd, status="approved"):
        run_.apply(name, item["id"], "approved")

    # 3. Armed: what may run unattended, retirements before merges, capped.
    capped, paused, look, you = 0, "", 0, 0
    if armed:
        paused = paused_why(run_.journal, run_.now(), ctx.config)
        if paused:
            ctx.log(f"WARNING {paused}")
        else:
            capped = _unattended(run_, sd, active, ctx.config)
    pending = [it for _, it in proposals.all_items(sd, status="pending")]
    if armed:
        look = sum(1 for it in pending if awaits_second_look(it))
        you = sum(1 for it in pending if not awaits_second_look(it) and not _automatic(it))
    c = run_.counts
    parts = []
    if c["applied_expire"]:
        parts.append(f"retired {_plural(c['applied_expire'], 'fact')}")
    if c["applied_merge"]:
        parts.append(f"merged {c['applied_merge']}")
    if c["applied_move_facts"]:
        parts.append(f"made {_plural(c['applied_move_facts'], 'move')}")
    if c["applied_alias"]:
        parts.append(f"added {_plural(c['applied_alias'], 'alias', 'aliases')}")
    if c["applied_memory_md"]:
        n = c["applied_memory_md"]
        parts.append(f"changed {_plural(n, 'MEMORY.md entry', 'MEMORY.md entries')}")
    if c["undone"]:
        parts.append(f"undid {_plural(c['undone'], 'change')}")
    if c["refused"]:
        parts.append(f"refused {c['refused']}")
    if c["undo_stopped"]:
        parts.append(f"{_plural(c['undo_stopped'], 'undo')} stopped part-way")
    if armed:
        # Counts only: this reaches the morning's line and Alfie's context.
        tail = [paused]
        if look:
            tail.append(f"{look} {'waits' if look == 1 else 'wait'} for a second look")
        if you:
            tail.append(f"{you} {'waits' if you == 1 else 'wait'} for you")
        report = "; ".join(x for x in [", ".join(parts)] + tail if x)
    else:
        if pending:
            parts.append(f"{_plural(len(pending), 'item waits', 'items wait')} for review")
        report = ", ".join(parts)
    summary = report or "nothing to apply"
    if capped:
        summary += f"; {capped} automatic held by the caps"
    if c["held"]:
        summary += f"; {c['held']} automatic turned over to a person"
    if not armed:
        summary += "; plan mode, automatic items not applied"
    if run_.notes:
        summary += "; " + "; ".join(run_.notes)
    # Ran to its end: ok, whether or not it touched a file. In plan mode it
    # usually touches none, and "N items wait for review" must still reach
    # the overnight line (the runner keeps the report of an ok run only).
    outputs = [str(proposals.directory(sd) / f"{n}.json") for n in sorted(run_.files)]
    if run_.wrote_journal:
        outputs.append(str(journal_path(sd)))
    return night.Result(status=night.OK, summary=summary, outputs=outputs, report=report,
                        partial=bool(capped))
