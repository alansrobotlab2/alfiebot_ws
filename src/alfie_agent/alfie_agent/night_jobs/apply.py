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
or as much and is not older. Nothing is deleted: a fact is
expired (``facts.expire_fact``), a move copies before it retires.

Unattended changes are capped: lloyd's unattended apply once merged 151
distinct entities in one night. In ``armed`` mode at most ``CAP_PER_ENTITY``
automatic retirements per entity and ``CAP_PER_PASS`` per pass, and only
``expire`` items for ``restated`` or ``superseded``; the rest wait. What a
person approved is their decision and is not capped.

Every change appends one line to ``<state_dir>/applied.jsonl`` holding what is
needed to reverse it; an undo reverses an item's lines in the opposite order
and appends its own. A fact retired here carries the item id in its
``expired_reason``, so a change made just before a crash is recognised and
recorded on the next pass instead of being refused.
"""
import json
import os
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from alfie_agent import entities, night
from alfie_agent.night_jobs import proposals
from alfie_agent.tools import facts, memory_tools

APPLIED_FILE = "applied.jsonl"
CAP_PER_ENTITY = 5
CAP_PER_PASS = 25
# Reasons an armed pass may apply without a person.
AUTO_REASONS = ("restated", "superseded")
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
    """One row, flushed to disk before the item's status changes."""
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


# --- helpers -------------------------------------------------------------------

def _norm(text):
    return " ".join(str(text or "").split())


def _fact(entity, category, fact_id):
    """The fact (retired or not), or None."""
    category = facts.normalize_category(category)
    for f in facts.rows(entity, category, include_retired=True):
        if str(f.get("id")) == str(fact_id):
            return f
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


def _stamp_reason(item):
    return f"{item.get('reason')} ({item.get('id')})"


# --- expire ----------------------------------------------------------------------

def _apply_expire(item):
    """Retire one fact; ``(undo, found)`` where ``found`` means it was already
    retired by this very item (a crash before the journal line)."""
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
    stamp = _stamp_reason(item)
    undo = {"entity": entity, "category": category, "fact_id": str(fact_id), "reason": stamp}
    if facts.retired(fact):
        if fact.get("expired_reason") == stamp:
            return undo, True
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
    if not facts.expire_fact(entity, category, fact_id, reason=stamp, by=by):
        raise Refused("the fact file could not be changed")
    return undo, False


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

def _apply_move(item, now):
    src, dst, ids = item.get("src"), item.get("dst"), item.get("fact_ids")
    if not src or not dst:
        raise Refused("not a complete move item")
    if ids is not None and (not isinstance(ids, list) or not ids):
        raise Refused("fact_ids must be a list")
    active = {f"{f['category']}/{f.get('id')}" for f in facts.rows(src, include_retired=False)}
    if not active:
        raise Refused(f"{src} has no active facts")
    if ids is not None:
        missing = [k for k in ids if str(k) not in active]
        if missing:
            raise Refused(f"no longer active in {src}: {', '.join(map(str, missing[:5]))}")
    stamp = now.astimezone(timezone.utc).isoformat()
    res = facts.move_facts(src, dst, ids, now=stamp)
    if res.get("error"):
        raise Refused(f"move refused: {res['error']}")
    reason_prefix = "moved to "
    originals = [f"{f['category']}/{f.get('id')}" for f in facts.rows(src, include_retired=True)
                 if f.get("expired_at") == stamp
                 and str(f.get("expired_reason", "")).startswith(reason_prefix)]
    copies = [f"{f['category']}/{f.get('id')}" for f in facts.rows(dst, include_retired=False)
              if f.get("moved_at") == stamp]
    if not originals:
        raise Refused("nothing was moved")
    return {"src": src, "dst": dst, "originals": originals, "copies": copies,
            "moved": res.get("moved", 0), "held": res.get("held", 0)}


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

def _apply_alias(item):
    alias, canonical = item.get("alias"), item.get("canonical")
    if not alias or not canonical:
        raise Refused("not a complete alias item")
    try:
        before = entities.load()
        if not entities.add_alias(alias, canonical):
            raise Refused("the entity table holds a conflicting name")
        after = entities.load()
    except entities.Corrupt as e:
        raise Refused(f"the entity table cannot be read: {e}") from e
    key = next((c for c in after["entities"] if c.casefold() == canonical.casefold()), None)
    if key is None:
        raise Refused("the alias did not land")
    old = (before["entities"].get(key) or {}).get("aliases") or []
    new = after["entities"][key].get("aliases") or []
    added = [a for a in new if a.casefold() not in {o.casefold() for o in old}]
    return {"alias": alias, "canonical": key, "added": added,
            "declared": key not in before["entities"],
            "candidates": {k: v for k, v in before["candidates"].items()
                           if k not in after["candidates"]}}


def _undo_alias(undo):
    try:
        table = entities.load()
        info = table["entities"].get(undo["canonical"])
        if info is not None:
            drop = {a.casefold() for a in undo.get("added", [])}
            info["aliases"] = [a for a in info["aliases"] if a.casefold() not in drop]
            if undo.get("declared") and not info["aliases"]:
                del table["entities"][undo["canonical"]]
        for name, rec in (undo.get("candidates") or {}).items():
            table["candidates"].setdefault(name, rec)
        entities.save(table)
    except (entities.Corrupt, OSError, ValueError) as e:
        raise Refused(f"the entity table could not be changed back: {e}") from e


# --- MEMORY.md -----------------------------------------------------------------------

def _memory_entries(vault_root):
    """The entries, refusing a file the memory tools would rewrite lossily
    (they keep only ``- `` lines under their own heading)."""
    path = Path(vault_root) / memory_tools.MEMORY_PATH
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


def _apply_memory(item, vault_root, now):
    action, entry = item.get("action"), item.get("entry")
    if action not in ("remove", "replace") or not entry:
        raise Refused("not a complete memory_md item")
    entries = _memory_entries(vault_root)
    hits = [i for i, e in enumerate(entries) if e == entry]
    if len(hits) != 1:
        raise Refused(f"the entry matches {len(hits)} lines, not one")
    i = hits[0]
    line = None
    if action == "remove":
        entries.pop(i)
    else:
        line = memory_tools._clean_entry(item.get("replacement"))
        if not line:
            raise Refused("replace without a replacement")
        if memory_tools.check_injection(line):
            raise Refused("the replacement reads like an instruction")
        if not memory_tools._DATED_RE.search(line):
            line = f"{line} ({now.date().isoformat()})"
        if line in entries:
            raise Refused("the replacement is already an entry")
        entries[i] = line
    _write_memory(entries)
    return {"index": i, "entry": entry, "now": line}


def _undo_memory(undo, vault_root):
    entries = _memory_entries(vault_root)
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


# --- the job -------------------------------------------------------------------------

class _Pass:
    def __init__(self, ctx):
        self.ctx = ctx
        self.sd = ctx.state_dir
        self.journal = read_journal(self.sd)
        self.counts = Counter()
        self.files = set()
        self.wrote_journal = False
        self.auto_entity = Counter()
        self.auto_total = 0
        self.notes = []

    def now(self):
        return self.ctx.now()

    def _row(self, op, item, undo, undo_of=None):
        """Append one journal row. An ``apply`` row gets ``ref`` (the item id
        and a count, as an item can be applied again after an undo); an
        ``undo`` row names the ``ref`` it reversed in ``undo_of``."""
        row = {"t": self.now().isoformat(timespec="seconds"), "op": op, "item": item["id"],
               "kind": item.get("kind"), "entity": item.get("entity") or item.get("src"),
               "category": item.get("category"), "fact_id": item.get("fact_id"),
               "undo": undo}
        if op == "apply":
            n = sum(1 for r in self.journal if r.get("item") == item["id"]
                    and r.get("op") == "apply")
            row["ref"] = f"{item['id']}#{n}"
        else:
            row["undo_of"] = undo_of
        _append_journal(self.sd, row)
        self.journal.append(row)
        self.wrote_journal = True
        return row

    def _set(self, name, item_id, **fields):
        proposals.update(self.sd, item_id, **fields)
        self.files.add(name)

    def _current(self, name, item, status):
        """The item as the file holds it now, or None when the review command
        changed it since this pass listed it."""
        hit = proposals.find(self.sd, item["id"])
        if hit is None or hit[1].get("status") != status:
            return None
        return hit[1]

    def apply(self, name, item, status):
        item = self._current(name, item, status)
        if item is None:
            return False
        kind = item.get("kind")
        stamp = self.now().isoformat(timespec="seconds")
        if _live_rows(self.journal, item["id"]):
            # Changed and journaled before a crash; only the status was lost.
            self._set(name, item["id"], status="applied", applied_at=stamp,
                      note="found applied")
            self.counts[f"applied_{kind}"] += 1
            return True
        try:
            found = False
            if kind == "expire":
                undo, found = _apply_expire(item)
            elif kind == "move_facts":
                undo = _apply_move(item, self.now())
            elif kind == "alias":
                undo = _apply_alias(item)
            elif kind == "memory_md":
                undo = _apply_memory(item, self.ctx.vault, self.now())
            else:
                raise Refused(f"unknown kind {kind!r}")
        except Refused as e:
            self._set(name, item["id"], status="refused", note=str(e))
            self.counts["refused"] += 1
            self.ctx.log(f"refused {item['id']}: {e}")
            return False
        self._row("apply", item, undo)
        self._set(name, item["id"], status="applied", applied_at=stamp,
                  note="found applied" if found else item.get("note", ""))
        self.counts[f"applied_{kind}"] += 1
        return True

    def undo(self, name, item):
        item = self._current(name, item, "undo_requested")
        if item is None:
            return
        rows = _live_rows(self.journal, item["id"])
        if not rows:
            self._set(name, item["id"], status="refused",
                      note="nothing recorded to undo")
            self.counts["refused"] += 1
            return
        try:
            for row in reversed(rows):
                kind, undo = row.get("kind"), row.get("undo") or {}
                if kind == "expire":
                    _undo_expire(undo)
                elif kind == "move_facts":
                    _undo_move(undo, item["id"])
                elif kind == "alias":
                    _undo_alias(undo)
                elif kind == "memory_md":
                    _undo_memory(undo, self.ctx.vault)
                else:
                    raise Refused(f"cannot undo kind {kind!r}")
                self._row("undo", item, undo, undo_of=row.get("ref"))
        except (Refused, KeyError, TypeError, ValueError) as e:
            self._set(name, item["id"], status="refused", note=f"undo stopped: {e}")
            self.counts["refused"] += 1
            self.ctx.log(f"undo of {item['id']} stopped: {e}")
            return
        self._set(name, item["id"], status="undone",
                  note=f"undone {self.now().isoformat(timespec='seconds')}")
        self.counts["undone"] += 1


def _auto_ok(item):
    return (item.get("auto") is True and item.get("kind") == "expire"
            and item.get("reason") in AUTO_REASONS)


def _plural(n, word, many=None):
    return f"{n} {word if n == 1 else (many or word + 's')}"


def run(ctx):
    """Carry out the proposals that may run (``night.Result``)."""
    armed = str(ctx.config.get("night_consolidate_mode", "plan")).strip().lower() == "armed"
    run_ = _Pass(ctx)
    sd = ctx.state_dir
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
        run_.undo(name, item)

    # 2. What a person approved: not capped.
    for name, item in proposals.all_items(sd, status="approved"):
        run_.apply(name, item, "approved")

    # 3. Armed: automatic retirements, capped.
    capped = 0
    if armed:
        for name, item in proposals.all_items(sd, status="pending"):
            if not _auto_ok(item):
                continue
            ent = str(item.get("entity", "")).casefold()
            if (run_.auto_total >= CAP_PER_PASS
                    or run_.auto_entity[ent] >= CAP_PER_ENTITY):
                capped += 1
                continue
            if run_.apply(name, item, "pending"):
                run_.auto_total += 1
                run_.auto_entity[ent] += 1

    waiting = [it for _, it in proposals.all_items(sd, status="pending")
               if not (armed and _auto_ok(it))]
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
    if waiting:
        parts.append(f"{_plural(len(waiting), 'item waits', 'items wait')} for review")
    report = ", ".join(parts)
    summary = report or "nothing to apply"
    if capped:
        summary += f"; {capped} automatic held by the caps"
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
