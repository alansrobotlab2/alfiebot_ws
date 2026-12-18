"""
measure — one row a night of the numbers the other night jobs exist to move.

``<state_dir>/measure.jsonl`` holds one JSON row per night (a second pass on
the same night replaces its row). Before any night job ran, the vault measured
414 current facts and 0 retired, 20 fact folders (two of them placeholders,
``he`` and ``Someone``), 43 near-duplicate pairs by the rule below, a 584-byte
``MEMORY.md`` of 6 entries and 464 episode notes: consolidation should bring
the pairs and the placeholder folders down without the current facts falling
off a cliff.

Read-only apart from its own file, no network, nothing from ROS: it may run
while Alfie is talking.

The fact tree is the job's vault's (``ctx.vault``), read with the fact
store's own parser (``facts.read_tree``), not through the vault the tools
are configured on. A vault with nothing to measure yet (no fact tree, or no
fact file in it) skips the job: no row, and no failure that would turn the job
off. A fact tree that cannot be read fails it. Neither writes a row of zeros,
which would read as "consolidation retired everything".
Conversation fields are null, not zero, when there is no conversation log.

``returned_covered`` / ``returned_passing``: retired facts whose claim was
filed again in the last 14 days (``facts.returned``), the signal that
unattended retirement is going wrong.
"""
import itertools
import json
import re
from datetime import timedelta

import yaml

from alfie_agent import memory, night, night_store
from alfie_agent.night_jobs import proposals
from alfie_agent.tools import facts

MEASURE_FILE = night_store.MEASURE_FILE
ENTITIES_FILE = "memory/entities.yaml"
MEMORY_MD = "alfie/MEMORY.md"
EPISODES_DIR = "memory/episodes"
DIGESTS_DIR = "memory/digests"

# Tools that keep or look up memory, counted per day to see whether the model
# uses them at all (2026-12-16: one memory_add and one memory_remove in 46 turns).
MEMORY_TOOLS = frozenset({"memory_add", "memory_replace", "memory_remove", "fact_get"})
PREFETCH_LEGS = ("facts", "vault", "skills", "earlier")

NEAR_DUP_JACCARD = 0.6
# Function words a paraphrase may drop without dropping information: lloyd's
# fact_write_gate ``_CONTAIN_STOP``, the list its ``same_claim`` rule starts
# from. The count is sensitive to this list (on 2026-12-17 the vault gave 36
# pairs with only "a an the is" dropped, 43 with this one); the extra pairs
# this list finds were real restatements ("Lisa is located in the media room"
# / "Lisa is likely located in or associated with the media room"). Do not
# change it without restating the series: the trend is what matters.
_STOP = frozenset(
    "a an the and or of to in on at for with by from as is are was were be been "
    "has have had its it this that into onto".split())
_WORD = re.compile(r"[a-z0-9]+")


# --- the facts ---

def metric_words(text):
    """The words the near-duplicate count compares: its own frozen stop list
    (``_STOP``), not ``claims.claim_words``, which may be tuned."""
    return frozenset(w for w in _WORD.findall(str(text or "").lower()) if w not in _STOP)


def near_duplicates(texts):
    """The index pairs ``(i, j)``, i < j, of ``texts`` whose content-word sets
    have Jaccard >= 0.6."""
    sets = [metric_words(t) for t in texts]
    return [(i, j) for (i, a), (j, b) in itertools.combinations(enumerate(sets), 2)
            if a and b and len(a & b) / len(a | b) >= NEAR_DUP_JACCARD]


def near_duplicate_pairs(texts):
    """How many pairs of ``texts`` are near duplicates (``near_duplicates``)."""
    return len(near_duplicates(texts))


def fact_counts(folders):
    """The fact fields of the row, from ``facts.read_tree``'s folders."""
    current = retired = entities = placeholders = pairs = 0
    for name, entry in folders.items():
        live = [f for f in entry["facts"] if not facts.retired(f)]
        current += len(live)
        retired += len(entry["facts"]) - len(live)
        pairs += near_duplicate_pairs([f.get("fact", "") for f in live])
        if not live:
            continue
        if name.lower() in facts.PLACEHOLDERS:
            placeholders += 1
        elif not entry["moved"]:
            entities += 1
    return {"facts_current": current, "facts_retired": retired,
            "entities": entities, "placeholder_folders": placeholders,
            "near_duplicate_pairs": pairs}


# How far back the safety net counts retired facts filed again.
RETURNED_DAYS = 14


def returned_counts(tree, now):
    """Retired facts filed again whose newest return is in the last
    ``RETURNED_DAYS`` days (``facts.returned``): ``returned_covered``, retired
    because another fact said it, and then filed as new, which the write gate
    would have refused had that fact still covered it (a wrong retirement);
    ``returned_passing``, retired as a passing moment and filed again."""
    back = facts.returned(since=now - timedelta(days=RETURNED_DAYS), tree=tree)
    return {"returned_covered": sum(r["reason"] in facts.COVERED_REASONS for r in back),
            "returned_passing": sum(r["reason"] in facts.PASSING_REASONS for r in back)}


# --- the rest of the vault ---

def candidate_count(vault):
    """Names waiting in ``entities.yaml``; 0 before the file exists, None when
    it cannot be parsed."""
    path = vault / ENTITIES_FILE
    if not path.exists():
        return 0
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, UnicodeDecodeError, yaml.YAMLError):
        return None
    if not isinstance(data, dict):
        return None
    cands = data.get("candidates") or {}
    return len(cands) if isinstance(cands, (dict, list)) else None


def memory_md(vault):
    """(bytes, entries) of MEMORY.md, entries counted as memory_tools reads
    them; (None, None) when the file is absent."""
    path = vault / MEMORY_MD
    try:
        raw = path.read_bytes()
    except FileNotFoundError:
        return None, None
    except OSError:
        return None, None
    text = raw.decode("utf-8", errors="replace")
    entries = sum(1 for line in text.splitlines()
                  if line.startswith("- ") and line[2:].strip())
    return len(raw), entries


def episode_time(path):
    """When an episode note was written (UTC): the time stamped in its name,
    else, read through ``memory.read_episode_note``, the note's own ``ts``."""
    ts = memory.read_episode_note(None, path.name).ts
    if ts is not None:
        return ts
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return None
    return memory.read_episode_note(text, path.name).ts


def episode_counts(vault, day, tz):
    d = vault / EPISODES_DIR
    if not d.is_dir():
        return None, None
    total = in_day = 0
    for path in d.glob("*.md"):
        total += 1
        ts = episode_time(path)
        if ts is not None and ts.astimezone(tz).date() == day:
            in_day += 1
    return total, in_day


def digest_count(vault):
    d = vault / DIGESTS_DIR
    return sum(1 for _ in d.glob("*.md")) if d.is_dir() else 0


def conversation_counts(convlog_dir, day):
    """The day's conversations (files with a turn in them), turns, the share
    of turns each prefetch leg found something for, and memory tool calls.
    All None when there is no log."""
    none = {"convs_day": None, "turns_day": None, "prefetch": None,
            "memory_tool_calls_day": None}
    if convlog_dir is None or not convlog_dir.is_dir():
        return none
    convs = turns = tools = 0
    hits = dict.fromkeys(PREFETCH_LEGS + ("skipped",), 0)
    d = convlog_dir / day.isoformat()
    for path in sorted(d.glob("*.jsonl")) if d.is_dir() else []:
        had_turn = False
        try:
            with open(path, encoding="utf-8") as f:
                lines = f.readlines()
        except (OSError, UnicodeDecodeError):
            continue
        for line in lines:
            try:
                ev = json.loads(line)
            except ValueError:
                continue    # a line cut short while the file was being written
            if not isinstance(ev, dict):
                continue
            kind = ev.get("ev")
            if kind == "turn":
                had_turn = True
                turns += 1
                pf = ev.get("prefetch")
                if isinstance(pf, dict):
                    for leg in PREFETCH_LEGS:
                        if _positive(pf.get(leg)):
                            hits[leg] += 1
                    if pf.get("skipped"):
                        hits["skipped"] += 1
            elif kind == "tool" and ev.get("name") in MEMORY_TOOLS:
                tools += 1
        convs += had_turn
    prefetch = ({k: round(v / turns, 3) for k, v in hits.items()} if turns else None)
    return {"convs_day": convs, "turns_day": turns, "prefetch": prefetch,
            "memory_tool_calls_day": tools}


def _positive(value):
    try:
        return float(value) > 0
    except (TypeError, ValueError):
        return False


def proposals_pending(state_dir):
    """Pending proposal items, and the proposal files that did not parse
    (read by ``proposals``, which also skips a damaged file)."""
    pending = sum(1 for _, it in proposals.all_items(state_dir, status="pending"))
    return pending, [f"{name}.json" for name in proposals.corrupt(state_dir)]


# --- the series file ---

def read_rows(path):
    """The rows of a JSONL series; raises ValueError naming the first line
    that does not parse (the file is then left alone: a series with a hole in
    it is not grown or rewritten)."""
    rows, bad = night_store.read_jsonl(path)
    if bad:
        raise ValueError(f"{path.name} line {bad[0]} does not parse as a row")
    return rows


def upsert_row(path, row):
    rows = read_rows(path)
    for i, old in enumerate(rows):
        if old.get("night") == row["night"]:
            rows[i] = row
            break
    else:
        rows.append(row)
    night_store.rewrite_jsonl(path, rows)


# --- the job ---

def measure(ctx):
    """The row for this night. Raises ``facts.TreeUnreadable`` as is."""
    now = ctx.now()
    day = now.date() - timedelta(days=1)
    # The vault the job was given, read with the store's own parser.
    folders, bad_files = facts.read_tree(ctx.vault / facts.FACTS_DIR)
    md_bytes, md_entries = memory_md(ctx.vault)
    ep_total, ep_day = episode_counts(ctx.vault, day, now.tzinfo)
    pending, bad_proposals = proposals_pending(ctx.state_dir)
    row = {"t": now.isoformat(timespec="seconds"), "night": ctx.night, "day": day.isoformat()}
    row.update(fact_counts(folders))
    row["fact_files_unreadable"] = len(bad_files)
    row.update(returned_counts(ctx.vault / facts.FACTS_DIR, now))
    row["candidates"] = candidate_count(ctx.vault)
    row.update({"memory_md_bytes": md_bytes, "memory_md_entries": md_entries,
                "episodes_total": ep_total, "episodes_day": ep_day,
                "digests": digest_count(ctx.vault)})
    row.update(conversation_counts(ctx.convlog_dir, day))
    row["proposals_pending"] = pending
    return row, bad_files, bad_proposals


def run(ctx):
    path = ctx.state_dir / MEASURE_FILE
    empty = night_store.no_facts_yet(ctx.vault / facts.FACTS_DIR)
    if empty:
        return night.Result(status=night.SKIPPED, summary=f"nothing to measure yet: {empty}")
    try:
        row, bad_files, bad_proposals = measure(ctx)
    except facts.TreeUnreadable as e:
        return night.Result(status=night.FAILED, summary=f"not measured: {e}")
    try:
        upsert_row(path, row)
    except ValueError as e:
        return night.Result(status=night.FAILED,
                            summary=f"{e}; left as it is, row not written")
    summary = (f"{row['facts_current']} current, {row['facts_retired']} retired facts, "
               f"{row['entities']} entities, {row['near_duplicate_pairs']} near-duplicate pairs")
    if row["turns_day"] is not None:
        summary += f"; {row['turns_day']} turns on {row['day']}"
    for key, what in (("returned_covered", "retired as covered"),
                      ("returned_passing", "retired as passing")):
        if row[key]:
            summary += f"; {row[key]} {what} filed again in {RETURNED_DAYS} days"
    if bad_files:
        summary += f"; unreadable fact files: {', '.join(bad_files[:5])}"
        ctx.log(f"measure: unreadable fact files {bad_files}")
    if row["candidates"] is None:
        summary += f"; {ENTITIES_FILE} does not parse"
    if bad_proposals:
        summary += f"; unreadable proposals: {', '.join(bad_proposals[:5])}"
    return night.Result(status=night.OK, summary=summary, outputs=[str(path)])
