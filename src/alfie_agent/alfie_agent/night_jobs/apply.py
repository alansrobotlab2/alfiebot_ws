"""
apply — the one code path that changes memory on a proposal's say-so.

``consolidate`` and ``memory_review migrate`` write proposals
(``night_jobs/proposals.py``); a person approves, rejects or asks to undo them
with ``memory_review``. This job carries them out, once a night, in this
order: ``undo_requested`` items, then ``approved`` ones, then (only when
``night_consolidate_mode`` is ``armed``) ``auto`` items still ``pending``,
oldest proposal file first.

It is the one place where a mistake loses information, so every check fails
closed: any doubt marks the item ``refused`` with a ``note`` saying why, and
nothing is changed. A fact is retired only while it is active with the text
it was proposed with, and in favour of a fact that is active and unchanged;
a ``superseded`` fact only in favour of a newer one, a ``restated`` one by the
rule that made it (``basis``): from the model-less pass only in favour of a
newer fact holding all its words, otherwise in favour of one that says more,
or as much and is not older. Nothing is deleted: a fact is expired
(``facts.expire_fact``), a move copies before it retires.

Nothing changes without this night's snapshot (``housekeeping``): the runner
goes on past a failed housekeeping job, so the check is made here.

Unattended changes are limited: lloyd's unattended apply once merged 151
distinct entities in one night. In ``armed`` mode only ``expire`` items for
``restated`` run without a person (``superseded`` says something stopped being
true: a person judges that), only when the two facts share
``consolidate.AUTO_MIN_SHARED`` content words (one wrong model line must not
retire an unrelated fact) and the retired one holds at most
``consolidate.AUTO_MAX_EXTRA`` words its survivor lacks (nothing of note is
lost), and at most ``CAP_PER_ENTITY`` per entity
and ``CAP_PER_DAY`` per local date, counted from the journal so repeated hand
runs on one day share the caps. What a person approved is not capped.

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

The tools' vault (``vault._VAULT``) must be ``ctx.vault``, the tree
housekeeping snapshotted; otherwise nothing is applied.
"""
import json
import os
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from alfie_agent import entities, night
from alfie_agent.night_jobs import consolidate, proposals
from alfie_agent.tools import facts, memory_tools, vault

APPLIED_FILE = "applied.jsonl"
SNAPSHOTS = "snapshots"
CAP_PER_ENTITY = 5
CAP_PER_DAY = 25
# Reasons an armed pass may apply without a person.
AUTO_REASONS = ("restated",)
REASONS = ("restated", "superseded", "not_durable", "placeholder")
# Reasons that name the fact that takes over.
NEEDS_BY = ("restated", "superseded")


class Refused(Exception):
    """The item is not carried out; the message is its ``note``."""


# --- the journal ---------------------------------------------------------------

def journal_path(state_dir):
    return Path(state_dir) / APPLIED_FILE


def read_journal(state_dir):
    """The journal's rows in order. A line that does not parse is skipped:
    an undo that needs it then finds nothing and is refused."""
    path = journal_path(state_dir)
    if not path.exists():
        return []
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict):
            out.append(row)
    return out


def _append_journal(state_dir, row):
    """One row, on disk before the step it records is taken."""
    path = journal_path(state_dir)
    path.parent.mkdir(parents=True, exist_ok=True)
    lead = ""
    if path.exists() and path.stat().st_size:
        with open(path, "rb") as fh:
            fh.seek(-1, os.SEEK_END)
            if fh.read(1) != b"\n":
                lead = "\n"          # a torn last line must not swallow this one
    with open(path, "a", encoding="utf-8") as fh:
        fh.write(lead + json.dumps(row, ensure_ascii=False) + "\n")
        fh.flush()
        os.fsync(fh.fileno())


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
    """The fact (retired or not) from the file ``expire_fact`` would edit, or None.

    ``facts.rows`` reads every file of the folder and takes the category from
    each file's frontmatter, while ``expire_fact`` edits
    ``<folder>-<category>.md``; after a hand rename they differ. Refused when
    that file is not the one holding the category, or two files hold it.
    """
    folder = facts._folder(entity)
    root = facts._facts_root()
    if folder is None or root is None:
        return None
    category = facts.normalize_category(category)
    target = vault._VAULT / facts._rel(folder, category)
    holders = []
    for path in sorted((root / folder).glob("*.md")):
        try:
            data = facts.parse_fact_file(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError) as e:
            raise Refused(f"{path.name} cannot be read: {e}") from e
        if facts.normalize_category(data.get("category")) == category:
            holders.append((path, data))
    if len(holders) > 1:
        raise Refused(f"{len(holders)} files in {folder} hold {category} facts")
    if not holders:
        return None
    path, data = holders[0]
    if path != target:
        raise Refused(f"{category} facts are in {path.name}, not {target.name}")
    for f in data.get("facts") or []:
        if isinstance(f, dict) and str(f.get("id")) == str(fact_id):
            return {**f, "category": category}
    return None


def _when(value):
    try:
        dt = datetime.fromisoformat(str(value or ""))
    except ValueError:
        return None
    return dt if dt.tzinfo else dt.replace(tzinfo=timezone.utc)


def _claim(text):
    """Content words as ``facts.same_claim`` compares them."""
    return facts._words(text) - facts._RESTATE_IGNORED


def _stands_for(gone, keep, gone_at, keep_at, basis):
    """The restated rule of whatever made the item. ``same_claim`` (the
    model-less pass): the older goes, to a fact holding all of its content
    words. Anything else (the model's answer, a person's file): the fact
    whose content words strictly contain the other's stays whatever the
    dates, otherwise the newer (or same-time) one (consolidate.stands_for)."""
    a, b = _claim(gone.get("fact")), _claim(keep.get("fact"))
    if basis == "same_claim":
        return a <= b and keep_at >= gone_at
    if a < b:
        return True
    return not b < a and keep_at >= gone_at


def unattended_ok(item):
    """'' when an item may be applied with nobody involved, else why not.

    Whatever its ``auto`` says, and from the item's two texts: only expire
    items for restated, only when the two facts are plainly about the same
    thing (the model-less pass's own rule, or ``consolidate.unattended_why``
    for anything else) and the retired one says nothing its survivor lacks
    beyond ``consolidate.AUTO_MAX_EXTRA`` words.
    """
    if item.get("kind") != "expire":
        return "not a kind that runs unattended"
    if item.get("reason") not in AUTO_REASONS:
        return f"{item.get('reason')}: a person decides"
    if item.get("auto") is not True:
        return "not marked automatic"
    gone, keep = item.get("fact"), item.get("by_fact")
    if not gone or not keep:
        return "the survivor's text is not in the item"
    entity = item.get("entity") or ""
    if item.get("basis") == "same_claim":
        if not facts.same_claim(gone, keep):
            return "no longer the same claim"
        # Nothing is lost by construction; checked all the same.
        return consolidate.too_much_extra(entity, gone, keep)
    return consolidate.unattended_why(entity, item.get("reason"), gone, keep)


def _stamp_reason(item):
    return f"{item.get('reason')} ({item.get('id')})"


def snapshot_for(state_dir, night_):
    """This night's snapshot folder holding fact files (``<night>`` or a later
    ``<night>.<HHMM>``), or None."""
    root = Path(state_dir) / SNAPSHOTS
    if not root.is_dir():
        return None
    for d in sorted(root.iterdir(), reverse=True):
        if not d.is_dir() or not (d.name == night_ or d.name.startswith(night_ + ".")):
            continue
        if any((d / "facts").rglob("*.md")):
            return d
    return None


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
        if reason == "restated" and not _stands_for(fact, other, old, new,
                                                    item.get("basis")):
            raise Refused(f"{by} says less, or no more and is older")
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
        began = facts._when(plan["stamp"])
        ids = [f"{f['category']}/{f.get('id')}"
               for f in facts.rows(plan["src"], include_retired=False)
               if (t := facts._when(f.get("created_at"))) is not None and t <= began]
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


def _remove_alias(alias, canonical):
    """Take ``alias`` off ``canonical`` under the entity table's lock (False,
    harmlessly, when it is already gone)."""
    return entities.remove_alias(alias, canonical)


def _undo_alias(undo):
    try:
        with entities._LOCK:
            for alias in undo.get("added", []):
                _remove_alias(alias, undo["canonical"])
            table = entities.load()
            info = table["entities"].get(undo["canonical"])
            changed = False
            if undo.get("declared") and info is not None and not info["aliases"]:
                del table["entities"][undo["canonical"]]
                changed = True
            for name, rec in (undo.get("candidates") or {}).items():
                if name not in table["candidates"]:
                    table["candidates"][name] = rec
                    changed = True
            if changed:
                entities.save(table)
    except (entities.Corrupt, OSError, ValueError) as e:
        raise Refused(f"the entity table could not be changed back: {e}") from e


# --- MEMORY.md -----------------------------------------------------------------------
# Every read-change-write holds memory_tools.LOCK, the lock the conversation's
# memory_add / memory_replace / memory_remove hold.

def _memory_entries():
    """The entries, refusing a file the memory tools would rewrite lossily
    (they keep only ``- `` lines under their own heading)."""
    path = vault._VAULT / memory_tools.MEMORY_PATH
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as e:
        raise Refused(f"MEMORY.md cannot be read: {e}") from e
    entries = memory_tools.read_entries()
    if memory_tools.render(entries).strip() != text.strip():
        raise Refused("MEMORY.md holds lines the memory tools would drop")
    return entries


def _write_memory(entries):
    res = memory_tools._write(entries)
    if not isinstance(res, dict) or "error" in res:
        raise Refused(f"MEMORY.md not written: {(res or {}).get('error')}")


def _prepare_memory(item, now):
    action, entry = item.get("action"), item.get("entry")
    if action not in ("remove", "replace") or not entry:
        raise Refused("not a complete memory_md item")
    line = None
    if action == "replace":
        line = memory_tools._clean_entry(item.get("replacement"))
        if not line:
            raise Refused("replace without a replacement")
        if memory_tools.check_injection(line):
            raise Refused("the replacement reads like an instruction")
        if not memory_tools._DATED_RE.search(line):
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
        """``(total, {entity: n})`` applied unattended on today's local date."""
        today = self.now().date().isoformat()
        per = Counter()
        for r in self.journal:
            if (r.get("op") == "apply" and r.get("unattended")
                    and str(r.get("t", ""))[:10] == today):
                per[str(r.get("entity") or "").casefold()] += 1
        return sum(per.values()), per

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


def _auto_candidate(item):
    """A pending item an armed pass looks at: an expire marked ``auto``. One
    ``unattended_ok`` refuses (an older file's superseded item, say) is turned
    over to a person, its ``auto`` cleared, not left looking automatic."""
    return item.get("auto") is True and item.get("kind") == "expire"


def _plural(n, word, many=None):
    return f"{n} {word if n == 1 else (many or word + 's')}"


def _other_vault(ctx):
    """'' when the memory tools are configured on ``ctx.vault``, else why not.

    housekeeping snapshots ``ctx.vault``; the changes go through the tools'
    own vault (``vault._VAULT``). On two different trees the snapshot gate
    would pass over a tree that has no snapshot."""
    configured = vault._VAULT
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


def run(ctx):
    """Carry out the proposals that may run (``night.Result``)."""
    armed = str(ctx.config.get("night_consolidate_mode", "plan")).strip().lower() == "armed"
    sd = ctx.state_dir
    wrong = _other_vault(ctx)
    if wrong:
        ctx.log(f"WARNING {wrong}")
        return night.Result(status=night.FAILED, summary=wrong)
    if snapshot_for(sd, ctx.night) is None:
        msg = (f"no snapshot of the memory for {ctx.night} in {Path(sd) / SNAPSHOTS}; "
               "nothing applied, every item left as it was")
        ctx.log(f"WARNING {msg}")
        return night.Result(status=night.SKIPPED, summary=msg)
    run_ = _Pass(ctx)
    bad = proposals.corrupt(sd)
    if bad:
        run_.notes.append(f"unreadable proposal files left alone: {', '.join(bad)}")
        ctx.log(f"WARNING unreadable proposal files: {', '.join(bad)}")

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

    # 3. Armed: automatic retirements, capped per local date.
    capped = 0
    if armed:
        total, per = run_.unattended_today()
        for name, item in proposals.all_items(sd, status="pending"):
            if not _auto_candidate(item):
                continue
            if unattended_ok(item):             # turned over to a person, not capped
                run_.apply(name, item["id"], "pending", unattended=True)
                continue
            ent = str(item.get("entity", "")).casefold()
            if total >= CAP_PER_DAY or per[ent] >= CAP_PER_ENTITY:
                capped += 1
                continue
            if run_.apply(name, item["id"], "pending", unattended=True):
                total += 1
                per[ent] += 1

    waiting = [it for _, it in proposals.all_items(sd, status="pending")
               if not (armed and _auto_candidate(it))]
    c = run_.counts
    parts = []
    if c["applied_expire"]:
        parts.append(f"retired {_plural(c['applied_expire'], 'fact')}")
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
    if waiting:
        parts.append(f"{_plural(len(waiting), 'item waits', 'items wait')} for review")
    report = ", ".join(parts)
    summary = report or "nothing to apply"
    if capped:
        summary += f"; {capped} automatic held by today's caps"
    if c["held"]:
        summary += f"; {c['held']} automatic turned over to a person"
    if not armed:
        summary += "; plan mode, automatic items not applied"
    if run_.notes:
        summary += "; " + "; ".join(run_.notes)
    outputs = [str(proposals.directory(sd) / f"{n}.json") for n in sorted(run_.files)]
    if run_.wrote_journal:
        outputs.append(str(journal_path(sd)))
    if not run_.files:
        return night.Result(status=night.SKIPPED, summary=summary)
    return night.Result(status=night.OK, summary=summary, outputs=outputs, report=report,
                        partial=bool(capped))
