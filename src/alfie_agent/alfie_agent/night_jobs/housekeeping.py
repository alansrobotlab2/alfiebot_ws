"""
housekeeping — the nightly restore point, a search-daemon check, and trimming
the run log.

1. Copies ``memory/facts``, ``memory/entities.yaml`` and ``alfie/MEMORY.md`` to
   ``<state_dir>/snapshots/<night>/`` before any job of the pass changes them,
   and keeps the newest ``night_snapshots_keep`` (14). On 2026-12-17 the copy
   was 49 fact files and MEMORY.md, 0.18 MB (0.4 MB on disk). A missing or
   empty fact tree is not copied: it would sit there looking like a valid
   restore point. Pruning never removes the last snapshot that has facts in it.
2. Asks the search daemon (``qmd_url``) for ``/health`` once, 2 s. A down
   daemon is reported in the summary, never a failure: it is not this job's to
   fix.
3. Drops ``runs.jsonl`` rows older than ``night_runs_keep_days`` (90).

It writes nothing in the vault. Every JSONL rewrite goes through a sibling file
and a rename, and a file with a line that does not parse is left as it is
(lloyd: a bare cp shrank an 11-row series to 1).
"""
import json
import os
import re
import shutil
import urllib.error
import urllib.request
from datetime import datetime, timedelta, timezone
from urllib.parse import urlsplit, urlunsplit

from alfie_agent import night
from alfie_agent.night_jobs import measure
from alfie_agent.tools.facts import FACTS_DIR

SNAPSHOTS = "snapshots"
MANIFEST = "snapshot.json"
RUNS_FILE = "runs.jsonl"
COPIED = (("memory/entities.yaml", "entities.yaml"), ("alfie/MEMORY.md", "MEMORY.md"))
DEFAULT_KEEP = 14
DEFAULT_RUNS_KEEP_DAYS = 90
DEFAULT_QMD_URL = "http://localhost:8181/query"
QMD_TIMEOUT_S = 2.0
_NIGHT_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")


class Refused(Exception):
    """The snapshot was not made, for the reason given."""


# --- snapshot ---

def _tree_size(root):
    files = size = 0
    for p in root.rglob("*"):
        if p.is_file():
            files += 1
            size += p.stat().st_size
    return files, size


def snapshot(ctx):
    """Copy the memory files to ``snapshots/<night>/``; returns the manifest
    path, or None when this night's snapshot already exists.

    The copy is made in a hidden sibling folder and renamed into place, so a
    pass cut off half-way leaves no folder that looks complete; the next pass
    starts that copy again.
    """
    root = ctx.state_dir / SNAPSHOTS
    dest = root / ctx.night
    if dest.exists():
        return None
    try:
        folders, bad = measure.read_fact_tree(ctx.vault / FACTS_DIR)
    except measure.Unreadable as e:
        raise Refused(str(e)) from e
    facts = sum(len(v["facts"]) for v in folders.values())
    if facts == 0:
        raise Refused(f"{ctx.vault / FACTS_DIR} holds no facts")
    root.mkdir(parents=True, exist_ok=True)
    for stale in root.glob(".*.tmp"):
        shutil.rmtree(stale, ignore_errors=True)
    tmp = root / f".{ctx.night}.tmp"
    shutil.copytree(ctx.vault / FACTS_DIR, tmp / "facts")
    copied = ["facts"]
    for rel, name in COPIED:
        src = ctx.vault / rel
        if src.is_file():
            shutil.copy2(src, tmp / name)
            copied.append(name)
    files, size = _tree_size(tmp)
    manifest = {"night": ctx.night, "made": ctx.now().isoformat(timespec="seconds"),
                "facts": facts, "fact_files_unreadable": bad, "copied": copied,
                "files": files, "bytes": size}
    with open(tmp / MANIFEST, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=1)
    os.replace(tmp, dest)
    return dest / MANIFEST


def _has_facts(folder):
    """Whether a snapshot holds at least one fact. Its manifest says so; a
    folder without one (made by hand) is read."""
    try:
        data = json.loads((folder / MANIFEST).read_text(encoding="utf-8"))
        return int(data.get("facts") or 0) > 0
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    try:
        folders, _ = measure.read_fact_tree(folder / "facts")
    except measure.Unreadable:
        return False
    return any(v["facts"] for v in folders.values())


def prune(state_dir, keep):
    """Remove all but the newest ``keep`` snapshots; returns the names removed.

    When none of the kept ones has facts, the newest older one that does is
    kept too: the last good restore point is never the one pruned.
    """
    root = state_dir / SNAPSHOTS
    if not root.is_dir():
        return []
    nights = sorted((p for p in root.iterdir() if p.is_dir() and _NIGHT_RE.match(p.name)),
                    key=lambda p: p.name, reverse=True)
    keep = max(1, int(keep))
    kept, extra = nights[:keep], nights[keep:]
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
    """Drop run rows older than ``keep_days``; returns (rows dropped, problem).

    A row whose time cannot be read is kept. The file is not rewritten when
    nothing would go, nor when it changed while being read (the runner appends
    to it).
    """
    path = state_dir / RUNS_FILE
    if not path.exists():
        return 0, ""
    before = path.stat()
    try:
        rows = measure.read_rows(path)
    except (ValueError, OSError, UnicodeDecodeError) as e:
        return 0, f"{e}; left as it is"
    cutoff = now - timedelta(days=keep_days)
    kept = [r for r in rows if (_row_time(r) or now) >= cutoff]
    dropped = len(rows) - len(kept)
    if not dropped:
        return 0, ""
    after = path.stat()
    if (after.st_size, after.st_mtime_ns) != (before.st_size, before.st_mtime_ns):
        return 0, f"{RUNS_FILE} changed while being read; not trimmed"
    measure.write_rows(path, kept)
    return dropped, ""


# --- the job ---

def run(ctx):
    cfg = ctx.config
    outputs, notes, status = [], [], night.OK
    try:
        manifest = snapshot(ctx)
        if manifest is None:
            notes.append(f"snapshot {ctx.night} already there")
        else:
            outputs.append(str(manifest))
            info = json.loads(manifest.read_text(encoding="utf-8"))
            notes.append(f"snapshot {ctx.night}: {info['files']} files, "
                         f"{info['bytes'] / 1e6:.2f} MB")
    except Refused as e:
        status = night.FAILED
        notes.append(f"snapshot refused: {e}")
        ctx.log(f"housekeeping: snapshot refused: {e}")
    except OSError as e:
        status = night.FAILED
        notes.append(f"snapshot failed: {e}")
        ctx.log(f"housekeeping: snapshot failed: {e}")

    removed = prune(ctx.state_dir, cfg.get("night_snapshots_keep", DEFAULT_KEEP))
    if removed:
        notes.append(f"pruned {len(removed)} snapshot(s)")

    ok, why = daemon_answers(cfg.get("qmd_url") or DEFAULT_QMD_URL)
    notes.append("search daemon ok" if ok else f"search daemon not answering ({why})")

    dropped, problem = trim_runs(ctx.state_dir, ctx.now(),
                                 cfg.get("night_runs_keep_days", DEFAULT_RUNS_KEEP_DAYS))
    if dropped:
        outputs.append(str(ctx.state_dir / RUNS_FILE))
        notes.append(f"trimmed {dropped} run row(s)")
    if problem:
        notes.append(problem)
        ctx.log(f"housekeeping: {problem}")
    return night.Result(status=status, summary="; ".join(notes), outputs=outputs)
