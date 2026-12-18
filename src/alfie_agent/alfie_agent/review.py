"""
review — ``memory_review``: what the night jobs propose, for a person to decide.

The night jobs write their proposals to ``<state_dir>/proposals/<name>.json``
(``night_jobs/proposals.py``): retire this fact, merge two into one, move
those, add an alias, drop a MEMORY.md line; the second look (``verify``)
notes on each retirement whether it agrees. This command shows them, sets
their status (approve, reject, ask for an undo), lists what was decided with
nobody involved (``log``), builds the one-time cleanup of the legacy fact
folders (``migrate``), says how the last night pass went (``status``) and
turns a job the runner turned off back on (``enable``)::

    memory_review list [--all] [--kind K] [--entity E] [--file F]
    memory_review show <id>
    memory_review approve <id>... | --file F | --entity E [--kind K] [--reason R] [--yes]
    memory_review reject  <id>... | --file F | --entity E [--kind K] [--reason R] [--yes]
    memory_review undo <id>... | --file F [--yes]
    memory_review log [--days N] [--returned]
    memory_review migrate [--dry-run] [--user-to NAME]
    memory_review status
    memory_review enable <job>

It never edits the vault. The agent process is the only writer of fact files
(its summary thread files facts while its night thread retires them, under one
lock); a second writer would race both. Approved items are carried out by the
agent's ``apply`` job on its next pass. The vault is only read, to show
whether a proposal has gone stale (through apply's own read-only checks) and
to build ``migrate``. Which vault: ``--vault``, else the one the runner
records in ``state.json``, else ``~/obsidian``. In the state dir it writes
proposal files and ``enable-<job>`` requests, which the runner carries out
(``state.json`` is the agent's alone).

No ROS imports: it runs from a plain shell as well as through ``ros2 run``.
Exit codes: 0 done, 1 nothing matched (or a file is corrupt), 2 usage error.
"""
import argparse
import json
import os
import re
import shutil
import sys
from collections import Counter
from datetime import datetime, timedelta
from pathlib import Path

from alfie_agent import claims, entities, night_store
from alfie_agent.night_jobs import apply, proposals
from alfie_agent.tools import facts, vault

DEFAULT_STATE_DIR = night_store.DEFAULT_STATE_DIR
DEFAULT_VAULT = "~/obsidian"
RUN_NOW = "ros2 service call /alfie/night/run std_srvs/srv/Trigger"
MEMORY_MD = "alfie/MEMORY.md"

OK, NOTHING, USAGE = 0, 1, 2

_KIND_WORDS = {"expire": "retire", "merge": "merge", "move_facts": "move", "alias": "alias",
               "memory_md": "MEMORY.md"}
# What a person may type for --kind.
_KIND_ARGS = {"expire": "expire", "retire": "expire", "merge": "merge",
              "move_facts": "move_facts", "move": "move_facts", "alias": "alias",
              "memory_md": "memory_md", "memory": "memory_md"}
_KIND_CHOICES = "retire, merge, move, alias or memory_md"
_REASON_WORDS = {"restated": "restated by", "superseded": "superseded by",
                 "not_durable": "not worth keeping",
                 "placeholder": "placeholder name",
                 "merged": "merged into one"}
_REASON_LONG = {"placeholder": "filed under a placeholder name, so it is about nobody in "
                               "particular",
                "not_durable": "not worth keeping (passing, or not about anyone)"}
_MOVE_WORDS = {"user_folder": "filed as User<Name>",
               "case": "the same name in another case",
               "alias": "an alias in the entity table",
               "declared": "a declared name in another spelling",
               "roster": "a known voice or face name in another spelling",
               "existing": "the same name in another case",
               "user_unsorted": "the whole User folder; you decide"}
_SOURCE_WORDS = {"night": "night pass", "migrate": "one-time cleanup"}
_STATUS_WIDTH = max(len(s) for s in proposals.STATUSES)


# --- output -------------------------------------------------------------------

class _Out:
    """Where text goes, how wide a line may be, and whether to use colour.

    Colour only on a terminal (and not with NO_COLOR): the output is also read
    through ``less`` and grep, where escape codes are noise.
    """

    def __init__(self):
        self.out = sys.stdout
        self.err = sys.stderr
        self.tty = bool(getattr(self.out, "isatty", lambda: False)()
                        and not os.environ.get("NO_COLOR"))
        self.width = max(60, shutil.get_terminal_size((100, 24)).columns)

    def line(self, text=""):
        print(text, file=self.out)

    def error(self, text):
        print(text, file=self.err)

    def bold(self, text):
        return f"\033[1m{text}\033[0m" if self.tty else text

    def warn(self, text):
        return f"\033[33m{text}\033[0m" if self.tty else text


def _one_line(text):
    return " ".join(str(text or "").split())


def _clip(text, n):
    text = _one_line(text)
    if n is None or len(text) <= n:
        return text
    return text[:max(0, n - 1)].rstrip() + "…"


def _cut(text, n):
    """Cut a line already laid out (its spacing kept) to ``n`` characters."""
    if n is None or len(text) <= n:
        return text
    return text[:max(0, n - 1)].rstrip() + "…"


def _fit2(a, b, budget):
    """Clip two texts to share ``budget`` characters, the shorter whole if it fits."""
    a, b = _one_line(a), _one_line(b)
    if budget is None or len(a) + len(b) <= budget:
        return a, b
    budget = max(budget, 16)
    half = budget // 2
    if len(a) <= half:
        return a, _clip(b, budget - len(a))
    if len(b) <= half:
        return _clip(a, budget - len(b)), b
    return _clip(a, budget - half), _clip(b, half)


def _when(iso):
    """'2026-12-18 03:12' from an ISO stamp, in local time when it has a zone."""
    if not iso:
        return ""
    try:
        dt = datetime.fromisoformat(str(iso))
    except ValueError:
        return str(iso)
    if dt.tzinfo:
        dt = dt.astimezone()
    return dt.strftime("%Y-%m-%d %H:%M")


def _plural(n, word):
    return f"{n} {word}" if n == 1 else f"{n} {word}s"


# --- describing an item -------------------------------------------------------

def _group_key(item):
    """The entity an item is about, for grouping and ``--entity``."""
    kind = item.get("kind")
    if kind == "move_facts":
        return str(item.get("src") or "")
    if kind == "alias":
        return str(item.get("canonical") or "")
    if kind == "memory_md":
        return "MEMORY.md"
    return str(item.get("entity") or "")


def _names_in(item):
    keys = ("entity", "src", "dst", "alias", "canonical")
    return {str(item[k]).casefold() for k in keys if item.get(k)}


def _ref(by, category):
    """``pref-007`` when ``by`` is in the same category, else ``category/id``."""
    by = str(by or "")
    if category and by.startswith(f"{category}/"):
        return by[len(category) + 1:]
    return by


def _fact_count(item):
    ids = item.get("fact_ids")
    return "all facts" if ids is None else _plural(len(ids), "fact")


def _what(item, budget=None):
    """What would happen, in plain words, after the id and kind word."""
    kind = item.get("kind")
    if kind == "expire":
        return _cut(_what_expire(item, budget), budget)
    if kind == "merge":
        return _cut(_what_merge(item, budget), budget)
    if kind == "move_facts":
        why = _MOVE_WORDS.get(item.get("reason"), item.get("reason") or "")
        text = f"{item.get('src')} -> {item.get('dst')}  {_fact_count(item)}"
        return _cut(f"{text}  ({why})" if why else text, budget)
    if kind == "alias":
        return _cut(f'"{item.get("alias")}" means {item.get("canonical")}', budget)
    if kind == "memory_md":
        if item.get("action") == "replace":
            room = None if budget is None else budget - 20
            a, b = _fit2(item.get("entry"), item.get("replacement"), room)
            return f'replace "{a}" with "{b}"'
        return f'remove "{_clip(item.get("entry"), None if budget is None else budget - 9)}"'
    return _cut(json.dumps(item, ensure_ascii=False), budget)


def _shared(a, b):
    """How many opening words ``a`` and ``b`` have in common (never all of ``b``)."""
    wa, wb = _one_line(a).split(), _one_line(b).split()
    n = 0
    while n < min(len(wa), len(wb)) - 1 and wa[n] == wb[n]:
        n += 1
    return n


def _drop_words(text, n):
    """``text`` from its ``n``-th word on, marked "…the Brontosaurus." when cut."""
    words = _one_line(text).split()
    return "…" + " ".join(words[n:]) if n else " ".join(words)


def _keep_tail(text, n, room):
    """``text`` cut to ``room`` by shortening its first ``n`` words, not the rest.

    A restatement usually differs after a shared opening; the differing words
    are what lets a person judge the pair from one line.
    """
    words = _one_line(text).split()
    rest = " ".join(words[n:])
    keep = room - len(rest) - 1
    if keep >= 8:
        return _clip(" ".join(words[:n]), keep) + " " + rest
    return _clip("…" + rest, room)


def _what_expire(item, budget):
    """The fact and, for a restatement, the fact it keeps, both cut to share ``budget``.

    On a narrow terminal the kept fact's text goes first (its id stays), then
    the line is cut: every line fits the width, so 200 items stay one screen
    line each.
    """
    where = f"{item.get('entity')} {item.get('category')}/{item.get('fact_id')}"
    reason = item.get("reason") or ""
    tail = f"  ({_REASON_WORDS.get(reason, reason)})" if reason else ""
    if item.get("by") and reason in ("restated", "superseded"):
        head = f"{reason} by {_ref(item['by'], item.get('category'))}"
        tail = f"  {head}"
        room = None if budget is None else budget - len(where) - len(head) - 8
        if item.get("by_fact") and (room is None or room >= 24):
            fact = item.get("fact")
            n = _shared(fact, item["by_fact"])
            n = n if n >= 2 else 0
            a, b = _fit2(fact, _drop_words(item["by_fact"], n), room)
            if n and a != _one_line(fact):
                a = _keep_tail(fact, n, len(a))
            return f'{where} "{a}"  {head} "{b}"'
    room = None if budget is None else max(12, budget - len(where) - len(tail) - 3)
    return f'{where} "{_clip(item.get("fact"), room)}"{tail}'


def _sources(item):
    """A merge item's sources as ``[(handle, text)]``, whatever their shape."""
    out = []
    for s in item.get("sources") or []:
        if isinstance(s, dict):
            out.append((str(s.get("handle") or "?"), _one_line(s.get("fact"))))
    return out


def _what_merge(item, budget):
    """The two sources' ids and the merged text: the sources are in ``show``."""
    ids = " + ".join(_ref(h, item.get("category")) for h, _ in _sources(item))
    where = f"{item.get('entity')} {ids} -> "
    room = None if budget is None else max(12, budget - len(where) - 2)
    return f'{where}"{_clip(item.get("text"), room)}"'


def _look(item):
    """The second look's verdict in a few words, '' when it has none."""
    look = item.get("verify")
    if not isinstance(look, dict) or not look.get("verdict"):
        return ""
    verdict, why = look["verdict"], _one_line(look.get("why"))
    if verdict == "agree":
        was = look.get("was_reason")
        return "second look: agrees" + (f", as {item.get('reason')}" if was else "")
    if verdict == "disagree":
        return f"second look: keeps both ({why})" if why else "second look: keeps both"
    if verdict == "merge":
        return f"merged instead: {look.get('merge_item') or '?'}"
    return f"second look: {verdict}"


def _line(item, width=None, status=False):
    head = f"  {item.get('id', '?')}"
    if status:
        head += f"  {str(item.get('status', '?')):<{_STATUS_WIDTH}}"
    head += f"  {_KIND_WORDS.get(item.get('kind'), item.get('kind') or '?'):<7}  "
    look = _clip(_look(item), 48)
    tail = f"  [{look}]" if look else ""
    budget = None if width is None else max(24, width - len(head) - len(tail))
    return head + _what(item, budget) + tail


# How the second look closed an item, by its verdict (``decided_by: verify``).
_CLOSED_BY_LOOK = {"disagree": "kept as they are by the second look",
                   "merge": "merged instead"}


def _by_status(items):
    """Counts by status, the second look's closings (``decided_by: verify``)
    apart from a person's: "rejected 2, kept as they are by the second look 12"."""
    counts = Counter()
    for item in items:
        status = item.get("status")
        if status == "rejected" and item.get("decided_by") == "verify":
            verdict = (item.get("verify") or {}).get("verdict")
            status = _CLOSED_BY_LOOK.get(verdict, _CLOSED_BY_LOOK["disagree"])
        counts[status] += 1
    labels = []
    for s in proposals.STATUSES:
        labels += [s] + (list(_CLOSED_BY_LOOK.values()) if s == "rejected" else [])
    return ", ".join(f"{s.replace('_', ' ')} {counts[s]}" for s in labels if counts.get(s))


# --- reading proposal files ---------------------------------------------------

def _docs(state_dir):
    """``({name: doc}, [corrupt names])`` in ``proposals.names`` order."""
    docs, bad = {}, []
    for name in proposals.names(state_dir):
        try:
            doc = proposals.load(state_dir, name)
        except proposals.Corrupt:
            bad.append(name)
            continue
        if doc is not None:
            docs[name] = doc
    return docs, bad


def _rows(docs):
    return [(name, item) for name, doc in docs.items() for item in doc.get("items", [])]


def _filter(rows, *, status=None, kind=None, entity=None, file=None, reason=None):
    out = []
    for name, item in rows:
        if status and item.get("status") != status:
            continue
        if kind and item.get("kind") != kind:
            continue
        if file and name != file:
            continue
        if reason and item.get("reason") != reason:
            continue
        if entity and entity.casefold() not in _names_in(item):
            continue
        out.append((name, item))
    return out


def _report_corrupt(out, bad):
    for name in bad:
        out.error(out.warn(f"Proposal file {name}.json cannot be read; it is left as it is. "
                           "Fix or move it by hand."))


def _resolve_id(rows, raw, in_play):
    """``((name, item), '')`` for a full id or a unique suffix, else ``(None, why)``.

    A suffix (``004`` or ``-004``) is looked up in the files ``in_play`` (those
    holding items the command can act on) and only then in all files; it must
    name exactly one item.
    """
    raw = str(raw).strip()
    for name, item in rows:
        if item.get("id") == raw:
            return (name, item), ""
    suffix = raw.lstrip("-")
    if suffix.isdigit():
        suffix = f"{int(suffix):03d}"
    if not suffix:
        return None, f"{raw!r} is not an item id"
    hits = [r for r in rows if str(r[1].get("id", "")).endswith("-" + suffix)]
    near = [r for r in hits if r[0] in in_play] or hits
    if len(near) == 1:
        return near[0], ""
    if not near:
        return None, f"no item {raw}"
    ids = ", ".join(r[1].get("id") for r in near)
    return None, f"{raw} is ambiguous; it could be: {ids}"


def _resolve_ids(out, rows, raws, in_play):
    """The items named by ``raws``; on any bad id prints why and returns an exit code."""
    picked, code = [], OK
    for raw in raws:
        hit, why = _resolve_id(rows, raw, in_play)
        if hit is None:
            out.error(why)
            code = max(code, USAGE if "ambiguous" in why else NOTHING)
        elif hit not in picked:
            picked.append(hit)
    return picked, code


# --- changing statuses --------------------------------------------------------

def _set_status(state_dir, picks, expect, status):
    """Set ``status`` on the picked items that still have status ``expect``.

    Checked under the proposals lock (``proposals.set_status``): the agent's
    apply job may have applied a pending item since this command read it.
    Returns ``(changed ids, {id: status found})``.
    """
    stamp = datetime.now().astimezone().isoformat(timespec="seconds")
    return proposals.set_status(state_dir, [item.get("id") for _, item in picks],
                                status, expect, reviewed_at=stamp)


def _confirm(question):
    try:
        answer = _input(f"{question} [y/N] ")
    except EOFError:
        return False
    return answer.strip().lower() in ("y", "yes")


_input = input


def _skipped_words(counts):
    return ", ".join(f"{n} {s.replace('_', ' ')}" for s, n in sorted(counts.items()))


def _change(args, out, *, expect, status, verb):
    """approve, reject and undo: pick items, confirm a bulk pick, set the status."""
    state_dir = Path(args.state_dir).expanduser()
    docs, bad = _docs(state_dir)
    _report_corrupt(out, bad)
    rows = _rows(docs)
    if args.file and args.file not in docs:
        out.error(f"No proposal file {args.file}" + (" (it is corrupt)." if args.file in bad
                                                     else "."))
        return NOTHING
    kind = _KIND_ARGS.get(args.kind) if getattr(args, "kind", None) else None
    if args.ids:
        in_play = {n for n, i in rows if i.get("status") == expect}
        picked, code = _resolve_ids(out, rows, args.ids, in_play)
        if code:
            out.line("Nothing changed.")
            return code
        bulk = False
    else:
        picked = _filter(rows, file=args.file, entity=getattr(args, "entity", None),
                         kind=kind, reason=getattr(args, "reason", None))
        bulk = True
    if not picked:
        out.line("No proposal item matches that. Nothing changed.")
        return NOTHING
    todo = [(n, i) for n, i in picked if i.get("status") == expect]
    skipped = Counter(i.get("status") for n, i in picked if i.get("status") != expect)
    if not todo:
        out.line(f"Nothing to {verb}: {_skipped_words(skipped)}. "
                 f"Only {expect.replace('_', ' ')} items can be changed this way.")
        return NOTHING
    if bulk and not args.yes:
        out.line(f"This would {verb} {_plural(len(todo), 'item')}:")
        for _, item in todo:
            out.line(_line(item, out.width))
        if not _confirm(f"{verb.capitalize()} these {len(todo)}?"):
            out.line("Nothing changed (not confirmed; --yes skips the question).")
            return NOTHING
    try:
        changed, moved_on = _set_status(state_dir, todo, expect, status)
    except proposals.Corrupt as e:
        out.error(f"Proposal file cannot be read, nothing changed in it: {e}")
        return NOTHING
    skipped.update(moved_on.values())
    past = {"approve": "Approved", "reject": "Rejected", "undo": "Undo requested for"}[verb]
    text = f"{past} {_plural(len(changed), 'item')}."
    if skipped:
        text += f" Skipped {sum(skipped.values())}: {_skipped_words(skipped)}."
    out.line(text)
    if moved_on:
        out.line("Some items changed while this ran (the agent's apply job); "
                 "they were left as the agent set them.")
    if changed and status == "approved":
        out.line("Nothing in the vault changes yet. They are applied on the next night pass, "
                 f"or now with: {RUN_NOW}")
    elif changed and status == "undo_requested":
        out.line("The agent reverses them on the next night pass, "
                 f"or now with: {RUN_NOW}")
    elif changed:
        out.line("Rejected items stay in the file as a record; the vault is not touched.")
    return OK if changed else NOTHING


# --- the vault, read-only -----------------------------------------------------

def _fact_now(entity, category, fact_id):
    """``(fact or None, problem)``: the fact as apply will read it (retired
    ones included, from the file it would change), or why that file cannot
    be told."""
    try:
        return facts.get(entity, category, fact_id), ""
    except facts.Unaddressable as e:
        return None, str(e)


def _fact_state(f, proposed_text=None, problem=""):
    """``(words, stale)`` for one fact as it is now."""
    if problem:
        return f"cannot be read as the apply job reads it: {problem}", True
    if f is None:
        return "not in the vault any more", True
    if facts.retired(f):
        why = f.get("expired_reason") or ("invalid" if f.get("invalid_at") else "")
        by = f" (by {f['superseded_by']})" if f.get("superseded_by") else ""
        when = _when(f.get("expired_at") or f.get("invalid_at"))
        return f"retired {when}: {why}{by}".rstrip(": "), True
    if proposed_text is not None and _one_line(f.get("fact")) != _one_line(proposed_text):
        return f'active, but its text changed since: now "{_one_line(f.get("fact"))}"', True
    return "active, text unchanged", False


def _show_expire(out, item):
    stale = []
    f, problem = _fact_now(item.get("entity"), item.get("category"), item.get("fact_id"))
    words, bad = _fact_state(f, item.get("fact"), problem)
    out.line(f"  {item.get('category')}/{item.get('fact_id')}: {words}")
    if bad:
        stale.append("the fact is not as proposed")
    if item.get("by"):
        cat, _, fid = str(item["by"]).partition("/")
        if not fid:
            cat, fid = item.get("category"), cat
        g, problem = _fact_now(item.get("entity"), cat, fid)
        words, bad = _fact_state(g, item.get("by_fact"), problem)
        out.line(f"  {cat}/{fid} (the one kept): {words}")
        if bad:
            stale.append("the fact it keeps instead is not as proposed")
    return stale


def _show_merge(out, item):
    """Each source as it is now, and the merge guard's verdict on the texts
    as they are now (the texts proposed where a source is gone)."""
    stale, texts = [], []
    for handle, proposed in _sources(item):
        cat, _, fid = handle.partition("/")
        f, problem = _fact_now(item.get("entity"), cat, fid)
        words, bad = _fact_state(f, proposed, problem)
        out.line(f"  {handle}: {words}")
        if bad:
            stale.append(f"{handle} is not as proposed")
        texts.append(f.get("fact") if f is not None and not problem else proposed)
    if len(texts) == 2:
        why = claims.merge_why(item.get("entity") or "", texts[0], texts[1], item.get("text"))
        out.line("  The merge guard now: " + (f"refuses it: {why}" if why
                                              else "passes it (adds nothing, loses nothing)"))
    return stale


def _show_move(out, item):
    stale = []
    src, dst = item.get("src"), item.get("dst")
    if not facts.folder(src):
        out.line(f"  {src}: no such folder")
        return [f"{src} is gone"]
    if facts.moved_to(src):
        out.line(f"  {src}: already moved to {facts.moved_to(src)}")
        stale.append(f"{src} was moved already")
    held = facts.rows(src)
    n_active = sum(1 for f in held if not facts.retired(f))
    out.line(f"  {src}: {_plural(n_active, 'active fact')}, {len(held) - n_active} retired")
    dst_folder = facts.folder(dst)
    if dst_folder:
        n = len(facts.rows(dst_folder, include_retired=False))
        out.line(f"  {dst}: exists, {_plural(n, 'active fact')}"
                 + (f"; moved on to {facts.moved_to(dst_folder)}" if facts.moved_to(dst_folder)
                    else ""))
    else:
        out.line(f"  {dst}: no folder yet; the move would make it")
    index = {f"{f['category']}/{f.get('id')}": f for f in held}
    ids = item.get("fact_ids")
    if ids is None:
        ids = [k for k, f in index.items() if not facts.retired(f)]
        out.line(f"  Every active fact of {src} at the time it is applied; now {len(ids)}:")
    else:
        out.line(f"  The {_plural(len(ids), 'fact')} listed:")
    state = Counter()
    for key in ids:
        f = index.get(key)
        if f is None:
            state["missing"] += 1
            out.line(f"    {key}  MISSING")
        elif facts.retired(f):
            state["retired"] += 1
            out.line(f'    {key}  retired ({f.get("expired_reason") or "invalid"})  '
                     f'"{_one_line(f.get("fact"))}"')
        else:
            state["active"] += 1
            out.line(f'    {key}  "{_one_line(f.get("fact"))}"')
    if state["missing"] or state["retired"]:
        stale.append(f"{state['missing'] + state['retired']} of the facts are no longer active "
                     "(the rest would still move)")
    return stale


def _show_alias(out, item):
    try:
        table = entities.load()
    except entities.Corrupt as e:
        out.line(f"  The entity table cannot be read: {e}")
        return ["the entity table is unreadable"]
    alias, canonical = item.get("alias"), item.get("canonical")
    canon, how = entities.resolve(alias, table=table)
    out.line(f'  "{alias}" resolves now to {canon or "nobody"} ({how})')
    declared = canonical in (table.get("entities") or {})
    out.line(f"  {canonical}: " + ("declared in the entity table" if declared
                                   else "not declared yet; approving declares it"))
    if canon and canon.casefold() == str(canonical).casefold() and how == "alias":
        return ["the alias is already in the table"]
    return []


def _show_memory_md(out, item):
    path = vault.root() / MEMORY_MD
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as e:
        out.line(f"  {MEMORY_MD} cannot be read: {e}")
        return [f"{MEMORY_MD} is unreadable"]
    if str(item.get("entry") or "") in text:
        out.line(f"  The entry is still in {MEMORY_MD}.")
        return []
    out.line(f"  The entry is no longer in {MEMORY_MD} word for word.")
    return ["the entry changed or is gone"]


def _apply_refuses(item):
    """Why the apply job would refuse ``item`` now, or '': apply's own
    prepare step for the item's kind, which only reads (it plans the change
    and what would undo it; ``perform`` is the step that writes)."""
    kind = item.get("kind")
    if kind not in apply.KINDS:
        return f"unknown kind {kind!r}"
    prepare = apply.KINDS[kind][0]
    try:
        prepare(item, datetime.now().astimezone())
    except apply.Refused as e:
        return str(e)
    except Exception as e:  # noqa: BLE001 - a check that breaks is a doubt, as in apply
        return f"{type(e).__name__}: {e}"
    return ""


def cmd_show(args, out):
    state_dir = Path(args.state_dir).expanduser()
    vault.configure(args.vault)
    docs, bad = _docs(state_dir)
    rows = _rows(docs)
    in_play = {n for n, i in rows if i.get("status") == "pending"}
    hit, why = _resolve_id(rows, args.id, in_play)
    if hit is None:
        out.error(why + (f" (unreadable files: {', '.join(bad)})" if bad else ""))
        return USAGE if "ambiguous" in why else NOTHING
    name, item = hit
    doc = docs[name]
    kind = item.get("kind")
    out.line(out.bold(f"{item.get('id')}  {item.get('status')}"))
    source = _SOURCE_WORDS.get(doc.get("source"), doc.get("source"))
    out.line(f"File:       {name}.json ({source}, made {_when(doc.get('created'))})")
    shown = {"id", "status", "kind"}
    if kind == "expire":
        out.line(f"What:       retire {item.get('entity')} "
                 f"{item.get('category')}/{item.get('fact_id')}")
        out.line(f"Fact:       \"{_one_line(item.get('fact'))}\" (as proposed)")
        reason = item.get("reason") or ""
        why = _REASON_LONG.get(reason, _REASON_WORDS.get(reason, reason)) or "no reason given"
        out.line(f"Why:        {why}" + (f" {item.get('by')}" if item.get("by") else ""))
        if item.get("by_fact"):
            out.line(f"Kept:       \"{_one_line(item.get('by_fact'))}\"")
        shown |= {"entity", "category", "fact_id", "fact", "reason", "by", "by_fact"}
    elif kind == "merge":
        src = _sources(item)
        out.line(f"What:       merge {_plural(len(src), 'fact')} of {item.get('entity')} into one "
                 f"({item.get('category')})")
        roles = ("the one the judge wanted retired", "the one it wanted kept")
        for n, (handle, text) in enumerate(src):
            role = f" ({roles[n]})" if n < len(roles) else ""
            out.line(f"Source {n + 1}:   {handle}{role}")
            out.line(f"            \"{text}\"")
        out.line(f"Merged:     \"{_one_line(item.get('text'))}\"")
        if item.get("from_item"):
            out.line(f"Instead of: {item['from_item']}")
        shown |= {"entity", "sources", "category", "text", "reason", "from_item", "basis"}
    elif kind == "move_facts":
        out.line(f"What:       move {_fact_count(item)} from {item.get('src')} "
                 f"to {item.get('dst')}")
        if item.get("reason"):
            out.line(f"Why:        {_MOVE_WORDS.get(item['reason'], item['reason'])}")
        shown |= {"src", "dst", "fact_ids", "reason"}
    elif kind == "memory_md":
        out.line(f"What:       {item.get('action') or 'change'} a {MEMORY_MD} entry")
        out.line(f"Entry:      \"{item.get('entry')}\"")
        if item.get("action") == "replace":
            out.line(f"With:       \"{item.get('replacement')}\"")
        shown |= {"action", "entry", "replacement"}
    else:
        out.line(f"What:       {_KIND_WORDS.get(kind, kind)} {_what(item)}")
        shown |= {"alias", "canonical"}
    if apply.awaits_second_look(item):
        auto = "not yet: the second look asks the model about it on the next pass"
    elif item.get("auto"):
        auto = "yes, once the night job is armed it applies this unattended"
    else:
        auto = "no, only after you approve it"
    out.line(f"Automatic:  {auto}")
    shown.add("auto")
    look = item.get("verify")
    if isinstance(look, dict):
        phrase = _look(item).removeprefix("second look: ")
        out.line(f"Second look: {phrase or 'none'}"
                 + (f", {_when(look.get('at'))}" if look.get("at") else "")
                 + (f", asked {_plural(int(look['tries']), 'time')}"
                    if isinstance(look.get("tries"), int) else ""))
        if look.get("answer"):
            out.line(f"            answered: \"{_one_line(look['answer'])}\"")
        if look.get("solo_answer"):
            out.line("            then, asked whether the fact alone is a passing moment: "
                     f"\"{_one_line(look['solo_answer'])}\"")
        if look.get("was_reason"):
            was_by = f" for {look['was_by']}" if look.get("was_by") else ""
            out.line(f"            the judge had said: {look['was_reason']}{was_by}")
        if look.get("why"):
            out.line(f"            why: {_one_line(look['why'])}")
        shown.add("verify")
    if item.get("decided_by") == "verify":
        out.line("Decided by: the second look, with nobody involved")
        shown.add("decided_by")
    for key in ("note", "reviewed_at", "applied_at"):
        shown.add(key)
        if item.get(key):
            out.line(f"{key.replace('_', ' ').capitalize() + ':':<11} {item[key]}")
    for key, value in item.items():
        if key not in shown:
            out.line(f"{key + ':':<11} {json.dumps(value, ensure_ascii=False)}")
    out.line("")
    out.line("In the vault now:")
    show = {"expire": _show_expire, "merge": _show_merge, "move_facts": _show_move,
            "alias": _show_alias, "memory_md": _show_memory_md}.get(kind)
    stale = show(out, item) if show else []
    status = item.get("status")
    if status in ("pending", "approved"):
        out.line("")
        refused = _apply_refuses(item)
        if refused:
            out.line(out.warn(f"Gone stale: the apply job would refuse it now: {refused}."))
        elif stale:
            out.line("Changed since, but the apply job would still carry it out: "
                     + "; ".join(stale) + ".")
        else:
            out.line("Still as proposed.")
    if status == "pending":
        out.line(f"Decide: memory_review approve {item.get('id')}   "
                 f"or   memory_review reject {item.get('id')}")
    elif status == "applied":
        out.line(f"To reverse it: memory_review undo {item.get('id')}")
    return OK


# --- list ---------------------------------------------------------------------

def cmd_list(args, out):
    state_dir = Path(args.state_dir).expanduser()
    docs, bad = _docs(state_dir)
    kind = _KIND_ARGS.get(args.kind) if args.kind else None
    if args.kind and not kind:
        out.error(f"Unknown kind {args.kind!r}; one of: {_KIND_CHOICES}.")
        return USAGE
    every = _filter(_rows(docs), kind=kind, entity=args.entity, file=args.file)
    shown = every if args.all else _filter(every, status="pending")
    width = None if args.wide else out.width
    if not docs and not bad:
        out.line(f"No proposals yet ({proposals.directory(state_dir)} is empty).")
        return NOTHING
    if not shown:
        out.line("Nothing waiting for review." if not args.all
                 else "No proposal item matches that.")
    for name, doc in docs.items():
        items = [i for n, i in shown if n == name]
        if not items:
            continue
        pending = sum(1 for i in items if i.get("status") == "pending")
        source = _SOURCE_WORDS.get(doc.get("source"), doc.get("source") or "")
        out.line(out.bold(f"{name}  ({source}, made {_when(doc.get('created'))}; "
                          f"{pending} pending)"))
        groups = {}
        for item in items:
            groups.setdefault(_group_key(item), []).append(item)
        for i, key in enumerate(sorted(groups, key=lambda k: (k.casefold(), k))):
            if i:
                out.line("")
            for item in groups[key]:
                out.line(_line(item, width, status=args.all))
        out.line("")
    counts = Counter(i.get("status") for _, i in every)
    if counts:
        out.line("By status: " + _by_status(i for _, i in every))
    _report_corrupt(out, bad)
    if shown:
        out.line("See one in full: memory_review show <id> (its last digits, e.g. 004, are "
                 "enough).")
        if width is not None:
            out.line("Long facts are cut to fit the terminal; list --wide prints them whole.")
    if counts.get("pending"):
        out.line("Decide: memory_review approve <id>... or reject <id>...; "
                 "--file NAME or --entity NAME picks many.")
    out.line("What ran with nobody involved, to undo any of it: memory_review log")
    return NOTHING if bad or not shown else OK


# --- migrate ------------------------------------------------------------------

def _folders():
    base = facts.root()
    if base is None or not base.is_dir():
        return []
    return sorted(p.name for p in base.iterdir() if p.is_dir())


def _active_ids(folder):
    return [f"{f['category']}/{f.get('id')}" for f in facts.rows(folder, include_retired=False)]


def _is_user(folder):
    return folder.casefold() in facts.USER_NAMES


def _decided(rows):
    """Keys of migrate items a person already decided on, so a re-run leaves them out.

    Rejected and undone items stay out; an approved one is waiting to be applied.
    """
    keys = set()
    for name, item in rows:
        if item.get("status") not in ("approved", "rejected", "undo_requested", "undone"):
            continue
        keys.add(_key(item))
    return keys


def _key(item):
    if item.get("kind") == "expire":
        return ("expire", item.get("entity"), item.get("category"), str(item.get("fact_id")))
    return ("move_facts", item.get("src"), item.get("dst"))


def _plan(table):
    """The one-time cleanup: ``(items, notes)``. Reads the vault, writes nothing.

    ``notes``: ``user`` (the User folder's active fact count), ``user_guess``
    (names the ``User<Name>`` folders were filed for), ``unknown_user``
    (``User<Name>`` folders whose name matches nobody).
    """
    folders = _folders()
    items, notes = [], {"user": 0, "user_guess": [], "unknown_user": [], "moved": []}
    moves = {}
    live = {}
    for folder in folders:
        if facts.moved_to(folder):
            notes["moved"].append(folder)
            continue
        ids = _active_ids(folder)
        if ids:
            live[folder] = ids
    for folder in sorted(live):
        if folder.casefold() in facts.PLACEHOLDERS:
            for f in facts.rows(folder, include_retired=False):
                items.append({"kind": "expire", "auto": False, "entity": folder,
                              "category": f["category"], "fact_id": f.get("id"),
                              "fact": f.get("fact", ""), "reason": "placeholder",
                              "by": None, "by_fact": None})
            continue
        if _is_user(folder):
            notes["user"] = len(live[folder])
            notes["user_path"] = str(facts.root() / folder)
            continue
        canon, how = entities.resolve(folder, table=table)
        if how == "user" and canon and not _is_user(canon) and canon != folder:
            moves[folder] = (canon, "user_folder")
            notes["user_guess"].append(canon)
            continue
        declared = canon in (table.get("entities") or {})
        if canon and canon != folder and (facts.folder(canon) or declared):
            moves[folder] = (canon, how)
        elif folder.casefold().startswith("user") and folder[4:].strip():
            notes["unknown_user"].append(folder)
    # Folders that differ only in case and that the table does not settle: the
    # one with the most active facts keeps its spelling.
    by_case = {}
    for folder in live:
        if folder.casefold() in facts.PLACEHOLDERS or _is_user(folder) or folder in moves:
            continue
        by_case.setdefault(folder.casefold(), []).append(folder)
    declared = set(table.get("entities") or {})
    for group in by_case.values():
        if len(group) < 2:
            continue
        keep = sorted(group, key=lambda f: (f not in declared, -len(live[f]),
                                            not f[:1].isupper(), f))[0]
        for folder in group:
            if folder != keep:
                moves[folder] = (keep, "case")
    for src in sorted(moves, key=str.casefold):
        dst, why = moves[src]
        seen = {src}
        # A chain (userdanny -> danny -> Danny) goes straight to its end, and a
        # destination that was itself moved away to where it went.
        while True:
            nxt = moves.get(dst, (None,))[0] or facts.moved_to(dst) or None
            if not nxt or nxt in seen:
                break
            seen.add(dst)
            dst = nxt
        if dst == src or facts.folder(dst) == src:
            # Folder lookups ignore case: "Danny" with only a "danny" folder is
            # that folder, and move_facts refuses it as not a destination. Its
            # facts are found under either spelling; nothing to move.
            continue
        items.append({"kind": "move_facts", "auto": False, "src": src, "dst": dst,
                      "fact_ids": live[src], "reason": why})
    return items, notes


def _user_item(table, name):
    """The one ``move_facts`` item for the whole User folder, or ``(None, why)``."""
    user = next((f for f in _folders() if _is_user(f) and not facts.moved_to(f)), None)
    ids = _active_ids(user) if user else []
    if not ids:
        return None, "The User folder holds no active facts."
    clean = facts.normalize_entity(name)
    canon, how = entities.resolve(clean, table=table)
    if not canon or _is_user(canon) or how in ("placeholder", "user"):
        return None, f"{name!r} cannot take the User facts."
    if how == "candidate" and not facts.folder(canon):
        known = ", ".join(e for e in facts.entities() if not e.casefold().startswith("user"))
        return None, f"Nobody called {name!r} is known. Known: {known}."
    return {"kind": "move_facts", "auto": False, "src": user, "dst": canon,
            "fact_ids": ids, "reason": "user_unsorted"}, ""


def _print_plan(out, items, notes):
    expire = [i for i in items if i["kind"] == "expire"]
    moves = [i for i in items if i["kind"] == "move_facts"]
    per_folder = Counter(i["entity"] for i in expire)
    out.line(f"Retire, filed under a placeholder name ({_plural(len(expire), 'fact')}):")
    for folder, n in sorted(per_folder.items(), key=lambda x: x[0].casefold()):
        out.line(f"  {folder:<16} {_plural(n, 'fact')}")
    if not expire:
        out.line("  none")
    out.line(f"Move to the name they belong under ({_plural(len(moves), 'folder')}):")
    for item in moves:
        why = _MOVE_WORDS.get(item.get("reason"), item.get("reason"))
        out.line(f"  {item['src']} -> {item['dst']:<10} {_plural(len(item['fact_ids']), 'fact')}"
                 f"  ({why})")
    if not moves:
        out.line("  none")
    for folder in notes["unknown_user"]:
        out.line(f"  {folder}: no known entity matches its name; left as it is.")
    if notes["moved"]:
        out.line(f"Already moved, left alone: {', '.join(notes['moved'])}")


def _print_user_note(out, notes, user_item):
    if user_item is not None:
        return
    n = notes["user"]
    if not n:
        return
    guess = notes["user_guess"][0] if len(set(notes["user_guess"])) == 1 else "<Name>"
    out.line("")
    out.line(out.bold("Needs a person:"))
    out.line(f"  User  {_plural(n, 'fact')}. They were filed before speakers were identified; "
             "most but not all are about one person.")
    out.line(f"  Nothing is proposed for them. Read them first: {notes['user_path']}/")
    out.line("  To propose moving every one to a single person (you still approve it): "
             f"memory_review migrate --user-to {guess}")


def cmd_migrate(args, out):
    state_dir = Path(args.state_dir).expanduser()
    vault.configure(args.vault)
    root = facts.root()
    if root is None or not root.is_dir():
        out.error(f"No fact folders under {root}; is --vault right?")
        return NOTHING
    try:
        table = entities.load()
    except entities.Corrupt as e:
        out.error(out.warn(f"The entity table cannot be read ({e}); planning without it, "
                           "so no alias is used."))
        table = {"entities": {}, "candidates": {}}
    docs, bad = _docs(state_dir)
    bad_migrate = [n for n in bad if n.startswith("migrate-")]
    if bad_migrate:
        _report_corrupt(out, bad_migrate)
        out.error("A migrate file cannot be read, so whether it still waits on you is unknown. "
                  "Nothing written.")
        return NOTHING
    rows = _rows(docs)
    open_files = [n for n in docs if n.startswith("migrate-")
                  and any(i.get("status") == "pending" for i in docs[n]["items"])]
    user_item = None
    if args.user_to:
        user_item, why = _user_item(table, args.user_to)
        if user_item is None:
            out.error(why + " Nothing written.")
            return NOTHING
        for name, item in rows:
            if (item.get("kind") == "move_facts" and item.get("src") == user_item["src"]
                    and item.get("status") in ("pending", "approved")):
                out.error(f"The User folder is already proposed as {item.get('id')} "
                          f"({item.get('status')}). Nothing written.")
                return NOTHING
    if open_files and not args.dry_run:
        name = open_files[-1]
        if user_item is None:
            pending = sum(1 for i in docs[name]["items"] if i.get("status") == "pending")
            out.error(f"{name} still has {_plural(pending, 'pending item')}; decide those first "
                      f"(memory_review list --file {name}), then run migrate again. "
                      "Nothing written.")
            return NOTHING
        added = proposals.append(state_dir, name, [user_item], source="migrate")
        n = _plural(len(user_item["fact_ids"]), "fact")
        out.line(f"Added {added[0]['id']} to {name}: move {n}"
                 f" from {user_item['src']} to {user_item['dst']}. It waits for you: "
                 f"memory_review show {added[0]['id']}")
        return OK
    items, notes = _plan(table)
    # Whatever file it was decided in: a night pass proposes these retirements
    # and moves too, and a person's no there is a no here.
    done = _decided(rows)
    waiting = {_key(i) for n, i in rows
               if i.get("status") == "pending" and not n.startswith("migrate-")}
    left_out = [i for i in items if _key(i) in done]
    asked = [i for i in items if _key(i) in waiting and _key(i) not in done]
    items = [i for i in items if _key(i) not in done and _key(i) not in waiting]
    if user_item is not None:
        items.append(user_item)
    n_folders = len(_folders())
    n_facts = sum(len(_active_ids(f)) for f in _folders())
    out.line(out.bold(f"One-time cleanup of {root} ({_plural(n_folders, 'folder')}, "
                      f"{_plural(n_facts, 'active fact')})"))
    _print_plan(out, items, notes)
    if user_item is not None:
        out.line(f"The whole User folder -> {user_item['dst']}: "
                 f"{_plural(len(user_item['fact_ids']), 'fact')}, as one item for you to approve.")
    if left_out:
        out.line(f"Left out, decided before: {_plural(len(left_out), 'item')}.")
    if asked:
        out.line(f"Left out, already waiting for you in a night pass's file: "
                 f"{_plural(len(asked), 'item')}.")
    _print_user_note(out, notes, user_item)
    out.line("")
    name = f"migrate-{datetime.now().astimezone().date().isoformat()}"
    if open_files:
        out.line(out.warn(f"{open_files[-1]} still has pending items; a real run would refuse "
                          "until they are decided."))
    if not items:
        out.line("Nothing to propose.")
        return OK
    kinds = Counter(_KIND_WORDS[i["kind"]] for i in items)
    summary = ", ".join(f"{k} {n}" for k, n in sorted(kinds.items()))
    if args.dry_run:
        out.line(f"Dry run: would write {_plural(len(items), 'item')} ({summary}) to {name}.json; "
                 "nothing written.")
        return OK
    added = proposals.append(state_dir, name, items, source="migrate")
    out.line(f"Wrote {_plural(len(added), 'item')} ({summary}) to "
             f"{proposals.directory(state_dir) / (name + '.json')}.")
    out.line("None is applied until you approve it. Next: "
             f"memory_review list --file {name}")
    return OK


# --- log ----------------------------------------------------------------------

_AFTER = {"undone": "undone since", "undo_requested": "undo asked"}
_STAMP_ID = re.compile(r"\(([^()\s]+)\)\s*$")


def _time(value):
    """An aware datetime from an ISO stamp (a stamp without a zone is local), or None."""
    try:
        dt = datetime.fromisoformat(str(value or ""))
    except ValueError:
        return None
    return dt if dt.tzinfo else dt.astimezone()


def _alone(state_dir, rows, since):
    """What was decided with nobody involved since ``since``, by local night:
    ``{night: {"retired" | "merged" | "kept": [(item, journal row or None)]}}``.

    Retired and merged: the journal's ``apply`` rows marked ``unattended``.
    Kept: retirements the second look closed (``decided_by: verify``) because
    it did not agree; one it turned into a merge shows as that merge."""
    index = {i.get("id"): i for _, i in rows}
    nights = {}
    for row in apply.read_journal(state_dir):
        t = _time(row.get("t"))
        if row.get("op") != "apply" or row.get("unattended") is not True \
                or t is None or t < since:
            continue
        bare = {"id": row.get("item"), "kind": row.get("kind"), "entity": row.get("entity")}
        item = index.get(row.get("item")) or bare
        key = "merged" if row.get("kind") == "merge" else "retired"
        nights.setdefault(t.astimezone().date().isoformat(), {}).setdefault(key, []).append(
            (item, row))
    for _, item in rows:
        look = item.get("verify") if isinstance(item.get("verify"), dict) else {}
        t = _time(look.get("at"))
        if item.get("decided_by") != "verify" or item.get("status") != "rejected" \
                or look.get("verdict") != "disagree" or t is None or t < since:
            continue
        nights.setdefault(t.astimezone().date().isoformat(), {}).setdefault("kept", []).append(
            (item, None))
    return nights


def _log_retired(out, item, pad):
    after = _AFTER.get(item.get("status"), "")
    out.line(f"    {item.get('id')}  {item.get('entity')} {item.get('category')}/"
             f"{item.get('fact_id')} \"{_one_line(item.get('fact'))}\""
             + (f"  ({after})" if after else ""))
    reason = item.get("reason") or ""
    if item.get("by"):
        out.line(f"{pad}{reason}; kept {item['by']} \"{_one_line(item.get('by_fact'))}\"")
    else:
        out.line(f"{pad}{_REASON_WORDS.get(reason, reason)}")


def _log_merged(out, item, row, pad):
    after = _AFTER.get(item.get("status"), "")
    src = _sources(item)
    merged = ((row or {}).get("undo") or {}).get("merged") or "?"
    out.line(f"    {item.get('id')}  {item.get('entity')} "
             f"{' + '.join(h for h, _ in src)} -> {merged}" + (f"  ({after})" if after else ""))
    out.line(pad + " + ".join(f'"{t}"' for _, t in src))
    out.line(f'{pad}-> "{_one_line(item.get("text"))}"')


def _log_kept(out, item, pad):
    look = item.get("verify") or {}
    out.line(f"    {item.get('id')}  {item.get('entity')} {item.get('category')}/"
             f"{item.get('fact_id')} \"{_one_line(item.get('fact'))}\"")
    why = _one_line(look.get("why")) or "it did not agree"
    keep = f" for {item['by']} \"{_one_line(item.get('by_fact'))}\"" if item.get("by") else ""
    out.line(f"{pad}{item.get('reason')}{keep} turned down: {why}")


def _retired_by(rows, entity, handle, fact):
    """The proposal item that retired ``fact`` (``handle`` of ``entity``):
    the id apply stamps in ``expired_reason``, or the merge whose source it was."""
    hit = _STAMP_ID.search(str((fact or {}).get("expired_reason") or ""))
    if hit:
        return hit.group(1)
    for _, item in rows:
        if item.get("kind") == "merge" and str(item.get("entity")).casefold() == \
                str(entity).casefold() and handle in [h for h, _ in _sources(item)] \
                and item.get("status") in ("applied", "undo_requested"):
            return item.get("id")
    return ""


def _log_returned(out, rows, since, days):
    back = facts.returned(since=since)
    if not back:
        out.line(f"No retired fact was filed again in the last {_plural(days, 'day')}.")
        return False
    out.line(out.bold(f"Retired facts filed again, the last {_plural(days, 'day')} "
                      "(newest first):"))
    for r in back:
        cat, _, fid = str(r.get("handle")).partition("/")
        f, _ = _fact_now(r.get("entity"), cat, fid)
        item = _retired_by(rows, r.get("entity"), r.get("handle"), f)
        counts = ("  counts toward the pause" if r.get("reason") in facts.COVERED_REASONS
                  else "")
        out.line(f"  {r.get('entity')} {r.get('handle')} "
                 f"\"{_one_line((f or {}).get('fact'))}\"" + (f"  ({item})" if item else ""))
        out.line(f"      retired {_when(r.get('expired_at'))} ({r.get('reason')}), filed again "
                 f"{_when(r.get('returned_at'))} as {r.get('returned_as')}{counts}")
    return True


def cmd_log(args, out):
    """What was decided with nobody involved: newest night first, each with
    its id for ``memory_review undo``. Reads the journal, the proposal files
    and (``--returned``) the vault; writes nothing."""
    state_dir = Path(args.state_dir).expanduser()
    vault.configure(args.vault)
    if args.days < 1:
        out.error("--days must be 1 or more.")
        return USAGE
    since = datetime.now().astimezone() - timedelta(days=args.days)
    docs, bad = _docs(state_dir)
    rows = _rows(docs)
    if args.returned:
        found = _log_returned(out, rows, since, args.days)
        paused = apply.paused_why(apply.read_journal(state_dir),
                                  datetime.now().astimezone(), {})
        if paused:
            out.line(out.warn(paused[0].upper() + paused[1:] + "."))
        _report_corrupt(out, bad)
        return OK if found else NOTHING
    nights = _alone(state_dir, rows, since)
    if not nights:
        out.line(f"Nothing was decided with nobody involved in the last "
                 f"{_plural(args.days, 'day')}.")
        _report_corrupt(out, bad)
        return NOTHING
    out.line(out.bold(f"Decided with nobody involved, the last {_plural(args.days, 'day')} "
                      "(newest night first):"))
    pad = " " * 22
    for night in sorted(nights, reverse=True):
        out.line(night)
        got = nights[night]
        if got.get("retired"):
            out.line("  Retired:")
            for item, _ in got["retired"]:
                _log_retired(out, item, pad)
        if got.get("merged"):
            out.line("  Merged, one fact for two:")
            for item, row in got["merged"]:
                _log_merged(out, item, row, pad)
        if got.get("kept"):
            out.line("  Kept as they are by the second look:")
            for item, _ in got["kept"]:
                _log_kept(out, item, pad)
    out.line("Reverse one: memory_review undo <id> (the next night pass carries it out). "
             "Retired facts filed again since: memory_review log --returned")
    _report_corrupt(out, bad)
    return OK


# --- status -------------------------------------------------------------------

def _read_json(path):
    """``(data, error)``: (None, None) when the file is absent."""
    if not path.exists():
        return None, None
    try:
        return json.loads(path.read_text(encoding="utf-8")), None
    except (OSError, ValueError) as e:
        return None, str(e)


def _runs_tail(path, keep=400):
    """The rows in the last ``keep`` lines of ``runs.jsonl`` and how many of
    those lines did not parse."""
    try:
        rows, bad = night_store.read_jsonl(path, tail=keep)
    except (OSError, UnicodeDecodeError):
        return [], 0
    return rows, len(bad)


def cmd_status(args, out):
    state_dir = Path(args.state_dir).expanduser()
    code = OK
    state, err = _read_json(state_dir / night_store.STATE_FILE)
    if err or (state is not None and not isinstance(state, dict)):
        out.error(out.warn(f"state.json cannot be read ({err or 'not an object'}); "
                           "the agent moves it aside at its next pass."))
        state, code = None, NOTHING
    runs, bad_runs = _runs_tail(state_dir / night_store.RUNS_FILE)
    p = (state or {}).get("pass") or {}
    jobs = (state or {}).get("jobs") or {}
    night = p.get("night") or (runs[-1].get("night") if runs else None)
    if not night:
        out.line(f"No night pass has run yet (nothing in {state_dir}).")
    else:
        if p.get("finished"):
            how = "finished"
        elif p.get("paused_at"):
            how = f"paused at {p['paused_at']}"
        elif p:
            how = "not finished"
        else:
            how = "no pass record"
        started = f", started {_when(p.get('started'))}" if p.get("started") else ""
        out.line(out.bold(f"Last night pass: {night}{started}, {how}"))
        last = {}
        for row in runs:
            if row.get("night") == night:
                last[row.get("job")] = row
        # In the order they last ran: a job new since the night's first pass
        # (verify, after an update) would otherwise come last.
        for job, row in sorted(last.items(), key=lambda kv: str(kv[1].get("t") or "")):
            summary = _one_line(row.get("summary") or row.get("error") or "")
            head = f"  {str(job):<13} {str(row.get('status')):<11} "
            out.line(head + _clip(summary, out.width - len(head)))
        if not last:
            out.line("  No job rows for that night in runs.jsonl.")
        for job, entry in jobs.items():
            if isinstance(entry, dict) and int(entry.get("failures") or 0) and not \
                    entry.get("disabled"):
                out.line(f"  {job}: {_plural(int(entry['failures']), 'failure')} in a row")
    disabled = [j for j, e in jobs.items() if isinstance(e, dict) and e.get("disabled")]
    asked = [j for j, _ in night_store.enable_requests(state_dir)]
    off = [j for j in disabled if j not in asked]
    if off:
        out.line(out.warn(f"Disabled: {', '.join(off)}. Each failed three passes in a row and "
                          "is turned off; turn one back on with: memory_review enable <job>"))
    if asked:
        out.line(f"Turned back on at the next pass (memory_review enable): {', '.join(asked)}.")
    # apply's own rule, with the settings' defaults (the node's own values
    # are not readable from here).
    vault.configure(args.vault)
    paused = apply.paused_why(apply.read_journal(state_dir), datetime.now().astimezone(), {})
    if paused:
        out.line(out.warn(paused[0].upper() + paused[1:] + ". Approved items still run; it "
                          "clears by itself as those returns age. Which: "
                          "memory_review log --returned"))
    overnight, _ = _read_json(state_dir / night_store.OVERNIGHT_FILE)
    if isinstance(overnight, dict) and overnight.get("line"):
        out.line(f"Overnight line ({overnight.get('night')}): {overnight['line']}")
    if bad_runs:
        out.line(f"runs.jsonl: {_plural(bad_runs, 'line')} did not parse.")
    docs, bad = _docs(state_dir)
    rows = _rows(docs)
    counts = Counter(i.get("status") for _, i in rows)
    if counts:
        out.line("Proposals: " + _by_status(i for _, i in rows))
        per_file = Counter(n for n, i in rows if i.get("status") == "pending")
        if per_file:
            out.line("  pending in: " + ", ".join(f"{n} ({k})" for n, k in per_file.items()))
    else:
        out.line("Proposals: none yet.")
    if bad:
        _report_corrupt(out, bad)
        code = NOTHING
    return code


# --- enable -------------------------------------------------------------------

def _job_names():
    from alfie_agent.night_jobs import jobs
    return [name for name, *_ in jobs.ORDER]


def cmd_enable(args, out):
    """Ask the runner to turn a job back on: a request file it carries out at
    the start of its next pass (its failures back to 0). ``state.json`` is
    the agent's; this command does not write it."""
    state_dir = Path(args.state_dir).expanduser()
    names = _job_names()
    if args.job not in names:
        out.error(f"No night job {args.job!r}; one of: {', '.join(names)}.")
        return USAGE
    state, _ = _read_json(state_dir / night_store.STATE_FILE)
    entry = ((state or {}).get("jobs") or {}).get(args.job) if isinstance(state, dict) else None
    if isinstance(entry, dict) and not entry.get("disabled") \
            and not int(entry.get("failures") or 0):
        out.line(f"{args.job} is not turned off; nothing to do.")
        return NOTHING
    if not state_dir.is_dir():
        out.error(f"No night state in {state_dir}; is --state-dir right?")
        return NOTHING
    try:
        night_store.request_enable(state_dir, args.job)
    except OSError as e:
        out.error(f"The request could not be written: {e}")
        return NOTHING
    out.line(f"{args.job} is turned back on at the start of the next night pass "
             f"(its failures set to 0), or now with: {RUN_NOW}")
    return OK


# --- command line -------------------------------------------------------------

def _parser():
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--state-dir", default=argparse.SUPPRESS,
                        help=f"night state folder (default {DEFAULT_STATE_DIR})")
    common.add_argument("--vault", default=argparse.SUPPRESS,
                        help="vault root, only read (default: the one the agent records "
                             f"in state.json, else {DEFAULT_VAULT})")
    p = argparse.ArgumentParser(
        prog="memory_review", parents=[common],
        description="See and decide what Alfie's night jobs propose for his memory. "
                    "This never edits the vault; the agent applies what you approve.")
    sub = p.add_subparsers(dest="cmd", metavar="command")
    sub.required = True

    s = sub.add_parser("list", parents=[common], help="items waiting for review")
    s.add_argument("--all", action="store_true", help="every status, not only pending")
    s.add_argument("--kind", help=_KIND_CHOICES)
    s.add_argument("--entity", help="only items about this name")
    s.add_argument("--file", help="only this proposal file (e.g. 2026-12-18)")
    s.add_argument("--wide", action="store_true", help="do not cut long lines")

    s = sub.add_parser("show", parents=[common],
                       help="one item in full, checked against the vault")
    s.add_argument("id")

    for verb, text in (("approve", "approve pending items"), ("reject", "reject pending items")):
        s = sub.add_parser(verb, parents=[common], help=text)
        s.add_argument("ids", nargs="*", metavar="id")
        s.add_argument("--file", help="every pending item of this proposal file")
        s.add_argument("--entity", help="every pending item about this name")
        s.add_argument("--kind", help=f"narrow to {_KIND_CHOICES}")
        s.add_argument("--reason", help="narrow to items with this reason "
                                        "(restated, superseded, not_durable, placeholder, merged)")
        s.add_argument("--yes", action="store_true", help="do not ask before a bulk change")

    s = sub.add_parser("undo", parents=[common], help="ask the agent to reverse applied items")
    s.add_argument("ids", nargs="*", metavar="id")
    s.add_argument("--file", help="every applied item of this proposal file")
    s.add_argument("--yes", action="store_true", help="do not ask before a bulk change")

    s = sub.add_parser("migrate", parents=[common],
                       help="propose the one-time cleanup of the legacy fact folders")
    s.add_argument("--dry-run", action="store_true", help="print the plan, write nothing")
    s.add_argument("--user-to", metavar="NAME",
                   help="also propose moving the whole User folder to NAME")

    s = sub.add_parser("log", parents=[common],
                       help="what was decided with nobody involved, newest night first")
    s.add_argument("--days", type=int, default=7, help="how far back (default 7)")
    s.add_argument("--returned", action="store_true",
                   help="retired facts whose claim was filed again")

    sub.add_parser("status", parents=[common], help="how the last night pass went")

    s = sub.add_parser("enable", parents=[common],
                       help="turn a night job that failed three passes in a row back on")
    s.add_argument("job")
    return p


def _recorded_vault(state_dir):
    """The vault the runner works on, as it records it in ``state.json``
    (``vault``); ``DEFAULT_VAULT`` when it records none."""
    state, _ = _read_json(Path(state_dir).expanduser() / night_store.STATE_FILE)
    if isinstance(state, dict) and isinstance(state.get("vault"), str) and state["vault"]:
        return state["vault"]
    return DEFAULT_VAULT


def main(argv=None):
    """Entry point of ``memory_review``; returns the exit code."""
    try:
        args = _parser().parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else USAGE
    args.state_dir = getattr(args, "state_dir", DEFAULT_STATE_DIR)
    args.vault = getattr(args, "vault", None) or _recorded_vault(args.state_dir)
    out = _Out()
    try:
        code = _dispatch(args, out)
        sys.stdout.flush()
        return code
    except BrokenPipeError:
        # Output piped into head or less that quit early: not an error. The
        # interpreter flushes stdout again at exit, so point it at nothing.
        try:
            os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        except (OSError, ValueError):
            pass
        return OK


def _dispatch(args, out):
    if args.cmd in ("approve", "reject", "undo"):
        has_selector = args.file or getattr(args, "entity", None)
        if args.ids and has_selector:
            out.error("Give item ids or a selector (--file / --entity), not both.")
            return USAGE
        if not args.ids and not has_selector:
            out.error(f"{args.cmd}: name item ids, or --file"
                      + (" or --entity." if args.cmd != "undo" else "."))
            return USAGE
        if getattr(args, "kind", None) and args.kind not in _KIND_ARGS:
            out.error(f"Unknown kind {args.kind!r}; one of: {_KIND_CHOICES}.")
            return USAGE
        if args.cmd == "undo":
            return _change(args, out, expect="applied", status="undo_requested", verb="undo")
        status = "approved" if args.cmd == "approve" else "rejected"
        return _change(args, out, expect="pending", status=status, verb=args.cmd)
    return {"list": cmd_list, "show": cmd_show, "log": cmd_log, "migrate": cmd_migrate,
            "status": cmd_status, "enable": cmd_enable}[args.cmd](args, out)


if __name__ == "__main__":
    sys.exit(main())
