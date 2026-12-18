"""
housekeeping — the nightly restore point, a search-daemon check, and trimming
the run log.

1. Copies ``memory/facts``, ``memory/entities.yaml`` and ``alfie/MEMORY.md`` to
   ``<state_dir>/snapshots/<night>/`` before any job of the pass changes them.
   A pass can be started by hand several times a day: when the memory changed
   since this night's latest snapshot, a further one is taken as
   ``<night>.<HHMM>``, so facts filed between two passes are never in no
   snapshot; when nothing changed, none is. Snapshots of the newest
   ``night_snapshots_keep`` (14) nights are kept. On 2026-12-17 a copy was 49
   fact files and MEMORY.md, 0.18 MB (0.4 MB on disk). A missing or empty fact
   tree is not copied: it would sit there looking like a valid restore point.
   No fact tree, or one with no fact in it yet, is a vault nobody has told
   anything: the job is ``skipped``, not failed, so a new vault does not turn
   it off. A tree that cannot be read fails it (a corrupt store is not an
   empty one). Pruning never removes the last snapshot that has facts in it.
2. Asks the search daemon (``qmd_url``) for ``/health`` once, 2 s. A down
   daemon is reported in the summary, never a failure: it is not this job's to
   fix.
3. Drops ``runs.jsonl`` rows older than ``night_runs_keep_days`` (90), and the
   lines that do not parse (they cannot be dated; the summary counts them).

It writes nothing in the vault. Every JSONL rewrite goes through a sibling file
and a rename (``night_store.rewrite_jsonl``; lloyd: a bare cp shrank an 11-row
series to 1).
"""
import hashlib
import json
import os
import shutil
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from urllib.parse import urlsplit, urlunsplit

from alfie_agent import night, night_store
from alfie_agent.night_store import SNAPSHOT_FACTS, SNAPSHOT_MANIFEST as MANIFEST
from alfie_agent.tools.facts import FACTS_DIR, TreeUnreadable, read_tree

COPIED = (("memory/entities.yaml", "entities.yaml"), ("alfie/MEMORY.md", "MEMORY.md"))
DEFAULT_QMD_URL = "http://localhost:8181/query"
QMD_TIMEOUT_S = 2.0


class Refused(Exception):
    """The snapshot was not made, for the reason given."""


class NothingYet(Exception):
    """There is no fact to snapshot yet: no fact tree, or no fact in it."""


# --- snapshot ---

def _tree_size(root):
    files = size = 0
    for p in root.rglob("*"):
        if p.is_file():
            files += 1
            size += p.stat().st_size
    return files, size


def _files(facts_dir, extras):
    """(name in a snapshot, path) of every file a snapshot holds or would hold."""
    out = []
    if facts_dir.is_dir():
        out += [(f"facts/{p.relative_to(facts_dir).as_posix()}", p)
                for p in facts_dir.rglob("*") if p.is_file()]
    out += [(name, path) for name, path in extras if path.is_file()]
    return sorted(out)


def _digest(files):
    h = hashlib.sha256()
    for name, path in files:
        h.update(name.encode("utf-8") + b"\0")
        h.update(path.read_bytes() + b"\0")
    return h.hexdigest()


def source_digest(vault):
    """The content of the three snapshotted sources, as one hash."""
    return _digest(_files(vault / FACTS_DIR,
                          [(name, vault / rel) for rel, name in COPIED]))


def snapshot_digest(folder):
    """The same hash over a snapshot's copy (read from disk, so a snapshot
    made before digests were recorded, or by hand, compares too)."""
    return _digest(_files(folder / SNAPSHOT_FACTS,
                          [(name, folder / name) for _, name in COPIED]))


def snapshot(ctx):
    """Copy the memory files to ``snapshots/<night>/`` (or ``<night>.<HHMM>``
    when this night has one already and the memory changed since its latest);
    returns ``(folder, '')``, or ``(None, why none was made)``.

    The copy is made in a hidden sibling folder and renamed into place, so a
    pass cut off half-way leaves no folder that looks complete; the next pass
    starts that copy again. Raises ``NothingYet`` when there is no fact to
    copy yet and ``Refused`` when the fact tree cannot be read.
    """
    root = ctx.state_dir / night_store.SNAPSHOTS_DIR
    taken = night_store.snapshots(ctx.state_dir, ctx.night)
    digest = None
    if taken:
        latest = taken[-1]
        digest = source_digest(ctx.vault)
        if snapshot_digest(latest) == digest:
            return None, f"snapshot {latest.name} is current"
        name = f"{ctx.night}.{ctx.now():%H%M}"
        if (root / name).exists():
            return None, f"snapshot {name} already there"
    else:
        name = ctx.night
    dest = root / name
    empty = night_store.no_facts_yet(ctx.vault / FACTS_DIR)
    if empty:
        raise NothingYet(empty)
    try:
        folders, bad = read_tree(ctx.vault / FACTS_DIR)
    except TreeUnreadable as e:
        raise Refused(str(e)) from e
    facts = sum(len(v["facts"]) for v in folders.values())
    if facts == 0:
        raise NothingYet(f"{ctx.vault / FACTS_DIR} holds no facts")
    root.mkdir(parents=True, exist_ok=True)
    for stale in root.glob(".*.tmp"):
        shutil.rmtree(stale, ignore_errors=True)
    tmp = root / f".{name}.tmp"
    shutil.copytree(ctx.vault / FACTS_DIR, tmp / SNAPSHOT_FACTS)
    copied = [SNAPSHOT_FACTS]
    for rel, fname in COPIED:
        src = ctx.vault / rel
        if src.is_file():
            shutil.copy2(src, tmp / fname)
            copied.append(fname)
    files, size = _tree_size(tmp)
    manifest = {"night": ctx.night, "name": name,
                "made": ctx.now().isoformat(timespec="seconds"),
                "facts": facts, "fact_files_unreadable": bad, "copied": copied,
                "files": files, "bytes": size, "digest": snapshot_digest(tmp)}
    with open(tmp / MANIFEST, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=1)
    os.replace(tmp, dest)
    return dest, ""


def _has_facts(folder):
    """Whether a snapshot holds at least one fact. Its manifest says so; a
    folder without one (made by hand) is read."""
    try:
        data = json.loads((folder / MANIFEST).read_text(encoding="utf-8"))
        return int(data.get("facts") or 0) > 0
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    try:
        folders, _ = read_tree(folder / SNAPSHOT_FACTS)
    except TreeUnreadable:
        return False
    return any(v["facts"] for v in folders.values())


def prune(state_dir, keep):
    """Remove the snapshots of all but the newest ``keep`` nights (every
    snapshot of a kept night stays); returns the names removed.

    When none of the kept ones has facts, the newest older one that does is
    kept too: the last good restore point is never the one pruned.
    """
    snaps = night_store.snapshots(state_dir)[::-1]          # newest first
    nights = sorted({night_store.snapshot_night(p.name) for p in snaps}, reverse=True)
    kept_nights = set(nights[:max(1, int(keep))])
    kept = [p for p in snaps if night_store.snapshot_night(p.name) in kept_nights]
    extra = [p for p in snaps if p not in kept]
    if extra and not any(_has_facts(p) for p in kept):
        for p in extra:
            if _has_facts(p):
                extra.remove(p)
                break
    removed = []
    for p in extra:
        shutil.rmtree(p, ignore_errors=True)
        if not p.exists():
            removed.append(p.name)
    return removed


# --- search daemon ---

def health_url(qmd_url):
    parts = urlsplit(qmd_url or DEFAULT_QMD_URL)
    return urlunsplit((parts.scheme, parts.netloc, "/health", "", ""))


def daemon_answers(qmd_url, timeout=QMD_TIMEOUT_S):
    """(True, '') when the daemon answers 200, else (False, why)."""
    url = health_url(qmd_url)
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            if resp.status == 200:
                return True, ""
            return False, f"HTTP {resp.status}"
    except urllib.error.HTTPError as e:
        return False, f"HTTP {e.code}"
    except (urllib.error.URLError, OSError, ValueError) as e:
        return False, str(getattr(e, "reason", e))


# --- run log ---

def _row_time(row):
    t = row.get("t")
    if isinstance(t, (int, float)) and not isinstance(t, bool):
        return datetime.fromtimestamp(t, timezone.utc)
    if isinstance(t, str):
        try:
            ts = datetime.fromisoformat(t)
        except ValueError:
            return None
        return ts if ts.tzinfo else ts.astimezone()
    return None


def trim_runs(state_dir, now, keep_days):
    """Drop run rows older than ``keep_days``; returns ``(rows dropped,
    unparsable lines dropped, problem)``.

    A row whose time cannot be read is kept. A line that is not a row (one
    torn by a power cut) cannot be dated and goes with the old rows: kept, it
    stopped the trimming for good. The file is not rewritten when nothing
    would go, nor when it changed while being read (the runner appends to it).
    """
    path = state_dir / night_store.RUNS_FILE
    if not path.exists():
        return 0, 0, ""
    before = path.stat()
    try:
        rows, bad = night_store.read_jsonl(path)
    except (OSError, UnicodeDecodeError) as e:
        return 0, 0, f"{night_store.RUNS_FILE} not read ({e}); left as it is"
    cutoff = now - timedelta(days=keep_days)
    kept = [r for r in rows if (_row_time(r) or now) >= cutoff]
    dropped = len(rows) - len(kept)
    if not dropped and not bad:
        return 0, 0, ""
    after = path.stat()
    if (after.st_size, after.st_mtime_ns) != (before.st_size, before.st_mtime_ns):
        return 0, 0, f"{night_store.RUNS_FILE} changed while being read; not trimmed"
    night_store.rewrite_jsonl(path, kept)
    return dropped, len(bad), ""


# --- the job ---

def _setting(cfg, key):
    """A ``night_*`` setting; a Ctx built by hand (tests) may leave it out."""
    return cfg.get(key, night_store.NIGHT_PARAMS[key])


def run(ctx):
    cfg = ctx.config
    outputs, notes, status = [], [], night.OK
    try:
        folder, why = snapshot(ctx)
        if folder is None:
            notes.append(why)
        else:
            outputs.append(str(folder))
            info = json.loads((folder / MANIFEST).read_text(encoding="utf-8"))
            notes.append(f"snapshot {folder.name}: {info['files']} files, "
                         f"{info['bytes'] / 1e6:.2f} MB")
    except NothingYet as e:
        # Not a fault: failed, three such nights would turn the job off, and
        # with it every snapshot after the first fact is filed.
        status = night.SKIPPED
        notes.append(f"nothing to snapshot yet: {e}")
    except Refused as e:
        status = night.FAILED
        notes.append(f"snapshot refused: {e}")
        ctx.log(f"housekeeping: snapshot refused: {e}")
    except OSError as e:
        status = night.FAILED
        notes.append(f"snapshot failed: {e}")
        ctx.log(f"housekeeping: snapshot failed: {e}")

    removed = prune(ctx.state_dir, _setting(cfg, "night_snapshots_keep"))
    if removed:
        notes.append(f"pruned {len(removed)} snapshot(s)")

    ok, why = daemon_answers(cfg.get("qmd_url") or DEFAULT_QMD_URL)
    notes.append("search daemon ok" if ok else f"search daemon not answering ({why})")

    dropped, torn, problem = trim_runs(ctx.state_dir, ctx.now(),
                                       _setting(cfg, "night_runs_keep_days"))
    if dropped or torn:
        outputs.append(str(ctx.state_dir / night_store.RUNS_FILE))
    if dropped:
        notes.append(f"trimmed {dropped} run row(s)")
    if torn:
        notes.append(f"dropped {torn} run line(s) that did not parse")
    if problem:
        notes.append(problem)
        ctx.log(f"housekeeping: {problem}")
    return night.Result(status=status, summary="; ".join(notes), outputs=outputs)
