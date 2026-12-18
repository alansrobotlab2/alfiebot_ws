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

A missing or unreadable fact tree fails the job instead of writing a row of
zeros; a row of zeros would read as "consolidation retired everything".
Conversation fields are null, not zero, when there is no conversation log.
"""
import itertools
import json
import os
import re
from datetime import datetime, timedelta, timezone

import yaml

from alfie_agent import night
from alfie_agent.tools.facts import FACTS_DIR, PLACEHOLDERS

MEASURE_FILE = "measure.jsonl"
ENTITIES_FILE = "memory/entities.yaml"
MEMORY_MD = "alfie/MEMORY.md"
EPISODES_DIR = "memory/episodes"
DIGESTS_DIR = "memory/digests"
MOVED_MARK = ".moved"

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
_FRONT_RE = re.compile(r"^---\n(.*?)\n---\n", re.DOTALL)
_EPISODE_STAMP = "%Y-%m-%d-%H%M%S"


class Unreadable(Exception):
    """The fact store cannot be measured (missing, unlistable, no fact files)."""


# --- the fact tree (own reader: it must not depend on the agent's vault setup) ---

def read_fact_file(path):
    """The ``facts`` list of one fact file, or None when it cannot be parsed."""
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return None
    m = _FRONT_RE.match(text)
    if not m:
        return None
    try:
        data = yaml.safe_load(m.group(1))
    except yaml.YAMLError:
        return None
    if not isinstance(data, dict):
        return None
    facts = data.get("facts")
    if facts is None:
        return []
    if not isinstance(facts, list):
        return None
    return [f for f in facts if isinstance(f, dict)]


def is_retired(fact):
    return bool(fact.get("expired_at") or fact.get("invalid_at"))


def _moved_out(folder):
    """The folder's facts were moved elsewhere: a ``.moved`` marker that names
    where (as ``facts.entities`` reads it). An emptied marker is what a restore
    or a move back in leaves, and the folder counts again."""
    try:
        return (folder / MOVED_MARK).stat().st_size > 0
    except OSError:
        return False


def read_fact_tree(facts_root):
    """Every fact folder: ``{name: {"facts": [...], "moved": bool}}`` plus the
    list of files that could not be parsed.

    Raises ``Unreadable`` when the tree is missing, cannot be listed, or holds
    no fact file at all: an absent store is not an empty one.
    """
    if not facts_root.is_dir():
        raise Unreadable(f"{facts_root} is missing")
    folders, bad, files = {}, [], 0
    try:
        dirs = sorted(p for p in facts_root.iterdir() if p.is_dir())
        for d in dirs:
            entry = {"facts": [], "moved": _moved_out(d)}
            for path in sorted(d.glob("*.md")):
                files += 1
                facts = read_fact_file(path)
                if facts is None:
                    bad.append(str(path.relative_to(facts_root)))
                    continue
                entry["facts"].extend(facts)
            folders[d.name] = entry
    except OSError as e:
        raise Unreadable(f"{facts_root} cannot be read: {e}") from e
    if files == 0:
        raise Unreadable(f"{facts_root} holds no fact files")
    if files == len(bad):
        raise Unreadable(f"none of the {files} fact files in {facts_root} parse")
    return folders, bad


def content_words(text):
    return frozenset(w for w in _WORD.findall(str(text or "").lower()) if w not in _STOP)


def near_duplicate_pairs(texts):
    """Pairs of ``texts`` whose content-word sets have Jaccard >= 0.6."""
    sets = [content_words(t) for t in texts]
    n = 0
    for a, b in itertools.combinations(sets, 2):
        if a and b and len(a & b) / len(a | b) >= NEAR_DUP_JACCARD:
            n += 1
    return n


def fact_counts(folders):
    current = retired = entities = placeholders = pairs = 0
    for name, entry in folders.items():
        live = [f for f in entry["facts"] if not is_retired(f)]
        current += len(live)
        retired += len(entry["facts"]) - len(live)
        pairs += near_duplicate_pairs([f.get("fact", "") for f in live])
        if not live:
            continue
        if name.lower() in PLACEHOLDERS:
            placeholders += 1
        elif not entry["moved"]:
            entities += 1
    return {"facts_current": current, "facts_retired": retired,
            "entities": entities, "placeholder_folders": placeholders,
            "near_duplicate_pairs": pairs}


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
    """When an episode note was written (UTC), from its name or its ``ts:``."""
    try:
        return datetime.strptime(path.stem[:17], _EPISODE_STAMP).replace(tzinfo=timezone.utc)
    except ValueError:
        pass
    try:
        with open(path, encoding="utf-8") as f:
            head = f.read(400)
    except (OSError, UnicodeDecodeError):
        return None
    m = re.search(r"^ts:\s*(\S+)", head, re.MULTILINE)
    if not m:
        return None
    try:
        ts = datetime.fromisoformat(m.group(1))
    except ValueError:
        return None
    return ts if ts.tzinfo else ts.replace(tzinfo=timezone.utc)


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
    """Pending proposal items, and the proposal files that did not parse."""
    d = state_dir / "proposals"
    pending, bad = 0, []
    for path in sorted(d.glob("*.json")) if d.is_dir() else []:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            items = data.get("items") or []
            pending += sum(1 for it in items
                           if isinstance(it, dict) and it.get("status") == "pending")
        except (OSError, UnicodeDecodeError, ValueError, AttributeError, TypeError):
            bad.append(path.name)
    return pending, bad


# --- the series file ---

def read_rows(path):
    """The rows of a JSONL series; raises ValueError naming the first line
    that does not parse (the file is then left alone)."""
    if not path.exists():
        return []
    rows = []
    with open(path, encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError as e:
                raise ValueError(f"{path.name} line {n} does not parse") from e
            if not isinstance(row, dict):
                raise ValueError(f"{path.name} line {n} is not an object")
            rows.append(row)
    return rows


def write_rows(path, rows):
    """Replace a JSONL file by writing a sibling and renaming it over: a cut
    write leaves the old file whole (lloyd: a bare cp shrank an 11-row series
    to 1)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def upsert_row(path, row):
    rows = read_rows(path)
    for i, old in enumerate(rows):
        if old.get("night") == row["night"]:
            rows[i] = row
            break
    else:
        rows.append(row)
    write_rows(path, rows)


# --- the job ---

def measure(ctx):
    """The row for this night. Raises ``Unreadable`` (fact tree) as is."""
    now = ctx.now()
    day = now.date() - timedelta(days=1)
    folders, bad_files = read_fact_tree(ctx.vault / FACTS_DIR)
    md_bytes, md_entries = memory_md(ctx.vault)
    ep_total, ep_day = episode_counts(ctx.vault, day, now.tzinfo)
    pending, bad_proposals = proposals_pending(ctx.state_dir)
    row = {"t": now.isoformat(timespec="seconds"), "night": ctx.night, "day": day.isoformat()}
    row.update(fact_counts(folders))
    row["fact_files_unreadable"] = len(bad_files)
    row["candidates"] = candidate_count(ctx.vault)
    row.update({"memory_md_bytes": md_bytes, "memory_md_entries": md_entries,
                "episodes_total": ep_total, "episodes_day": ep_day,
                "digests": digest_count(ctx.vault)})
    row.update(conversation_counts(ctx.convlog_dir, day))
    row["proposals_pending"] = pending
    return row, bad_files, bad_proposals


def run(ctx):
    path = ctx.state_dir / MEASURE_FILE
    try:
        row, bad_files, bad_proposals = measure(ctx)
    except Unreadable as e:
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
    if bad_files:
        summary += f"; unreadable fact files: {', '.join(bad_files[:5])}"
        ctx.log(f"measure: unreadable fact files {bad_files}")
    if row["candidates"] is None:
        summary += f"; {ENTITIES_FILE} does not parse"
    if bad_proposals:
        summary += f"; unreadable proposals: {', '.join(bad_proposals[:5])}"
    return night.Result(status=night.OK, summary=summary, outputs=[str(path)])
