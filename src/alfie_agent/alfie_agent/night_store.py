"""
night_store — the night's state directory: what its files are called, the
night settings' defaults, and the few ways those files are read and written.

The runner (``night.py``), the jobs (``night_jobs/``), the wiring
(``night_wiring.py``) and the review command (``review.py``) all go through
this module, so a file has one name and one rule:

  * ``write_atomic``   a whole file through a temp file beside it, fsync and a
                       rename: a power cut leaves the old file or the new one
                       (the robot lost power without a shutdown on 2026-12-17).
  * ``read_jsonl``     the rows of a JSONL file and the lines that did not
                       parse. What a bad line means is the caller's policy:
                       the measure series refuses to grow past one, the apply
                       journal goes on without it, the review command counts it.
  * ``append_jsonl``   one row, appended and fsynced (the apply journal: the row
                       must be on disk before the step it records).
  * ``rewrite_jsonl``  a whole JSONL file through ``write_atomic``.
  * ``snapshots`` / ``night_snapshot``  which snapshot folders belong to a
                       night, and the latest of them that holds fact files.

Standard library only, and nothing from the package: ``night.py`` uses it and
stays ignorant of its jobs.
"""
import json
import os
import re
import stat
import tempfile
from pathlib import Path

DEFAULT_STATE_DIR = "~/.alfie_agent/night"

# The night_* parameters with their defaults: agent_node declares each one
# (through night_wiring.NIGHT_PARAMS) and the jobs get all of them in
# ``Ctx.config``. A job's own fallback reads its default here.
NIGHT_PARAMS = {
    "night_enabled": True,
    "night_state_dir": DEFAULT_STATE_DIR,
    "night_window_start_hour": 1,
    "night_window_end_hour": 5,
    "night_idle_s": 1200.0,
    "night_catchup_idle_s": 1800.0,
    "night_resume_idle_s": 300.0,
    "night_consolidate_mode": "plan",
    "night_max_requests": 20,
    # The second look (night_jobs/verify.py): requests a pass; an item takes
    # one to three (a pair question, the solo question, a merge sentence).
    "night_verify_max_requests": 300,
    # Unattended changes (apply): per entity a pass, per local date, and the
    # share of an entity's active facts (at the pass's start) one pass may retire.
    "night_auto_per_entity": 20,
    "night_auto_per_night": 60,
    "night_auto_max_share": 0.5,
    # The pause rule (apply): unattended retirement stops while, within
    # night_regret_days, retired facts filed again number at least
    # max(night_regret_min, night_regret_share * the facts retired unattended).
    "night_regret_days": 14,
    "night_regret_min": 3,
    "night_regret_share": 0.1,
    "night_snapshots_keep": 14,
    "night_runs_keep_days": 90,
}

# The files and folders of the state dir.
STATE_FILE = "state.json"           # the pass, each job's stamps and place; the vault
RUNS_FILE = "runs.jsonl"            # one row per job run
OVERNIGHT_FILE = "overnight.json"   # the counts line for the morning
LOCK_FILE = "lock"                  # the runner's flock
MEASURE_FILE = "measure.jsonl"      # measure's series, one row a night
APPLIED_FILE = "applied.jsonl"      # apply's journal
PROPOSALS_DIR = "proposals"         # <name>.json
PROPOSALS_LOCK = ".lock"            # in PROPOSALS_DIR
SNAPSHOTS_DIR = "snapshots"         # <night>/ and <night>.<HHMM>/
SNAPSHOT_MANIFEST = "snapshot.json"  # in each snapshot
SNAPSHOT_FACTS = "facts"            # the fact tree's copy in each snapshot
# ``memory_review enable <job>`` leaves ``enable-<job>``; the runner honours
# it at the start of its next pass and removes it.
ENABLE_PREFIX = "enable-"

# ``<night>`` (a pass's first snapshot) or ``<night>.<HHMM>`` (a later one the
# same night); any other name in the folder is not a snapshot.
_SNAPSHOT_NAME = re.compile(r"^(\d{4}-\d{2}-\d{2})(\.\d{4})?$")
_JOB_NAME = re.compile(r"^[a-z][a-z0-9_]{0,40}$")


# --- whole files ------------------------------------------------------------

def write_atomic(path, text):
    """Write ``text`` to ``path`` through a temp file beside it, fsync and a
    rename, so a cut write leaves the old file whole (lloyd: a bare cp shrank
    an 11-row series to 1). A file replaced keeps its permissions; a new one
    is private to the user. The folder must exist."""
    path = Path(path)
    try:
        mode = stat.S_IMODE(os.stat(path).st_mode)
    except OSError:
        mode = None
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            if mode is not None:
                os.fchmod(f.fileno(), mode)
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


# --- JSONL ------------------------------------------------------------------

def read_jsonl(path, tail=None):
    """``(rows, bad)``: the JSON objects of a JSONL file in order, and the
    numbers (from 1) of the lines that are not one. Blank lines are neither.
    ``tail``: only the last ``tail`` lines are read. A missing file is
    ``([], [])``; ``OSError`` and ``UnicodeDecodeError`` go up.

    What a bad line means is the caller's to decide; ``bad`` is never empty
    by accident, so a caller that refuses a damaged file can.
    """
    path = Path(path)
    if not path.exists():
        return [], []
    lines = path.read_text(encoding="utf-8").splitlines()
    first = 0
    if tail is not None:
        first = max(0, len(lines) - int(tail))
    rows, bad = [], []
    for n, line in enumerate(lines[first:], first + 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except ValueError:
            bad.append(n)
            continue
        if isinstance(row, dict):
            rows.append(row)
        else:
            bad.append(n)
    return rows, bad


def append_jsonl(path, row):
    """Append one row and fsync it: on disk before the caller goes on. A torn
    last line (a write cut by a power loss) gets a newline first, so it cannot
    swallow this row."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lead = ""
    if path.exists() and path.stat().st_size:
        with open(path, "rb") as fh:
            fh.seek(-1, os.SEEK_END)
            if fh.read(1) != b"\n":
                lead = "\n"
    with open(path, "a", encoding="utf-8") as fh:
        fh.write(lead + json.dumps(row, ensure_ascii=False) + "\n")
        fh.flush()
        os.fsync(fh.fileno())


def rewrite_jsonl(path, rows):
    """Replace a JSONL file with ``rows`` (``write_atomic``)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    write_atomic(path, "".join(json.dumps(row, ensure_ascii=False, default=str) + "\n"
                               for row in rows))


# --- snapshots --------------------------------------------------------------

def snapshot_night(name):
    """The night a snapshot folder name belongs to, or None when the name is
    not a snapshot's."""
    m = _SNAPSHOT_NAME.match(str(name))
    return m.group(1) if m else None


def snapshots(state_dir, night=None):
    """The snapshot folders, oldest first (by name: ``<night>`` before its
    ``<night>.<HHMM>``); with ``night``, only that night's."""
    root = Path(state_dir) / SNAPSHOTS_DIR
    if not root.is_dir():
        return []
    return sorted((p for p in root.iterdir()
                   if p.is_dir() and (n := snapshot_night(p.name)) is not None
                   and (night is None or n == night)),
                  key=lambda p: p.name)


def has_fact_files(folder):
    """Whether a snapshot's fact tree holds a fact file."""
    return any((Path(folder) / SNAPSHOT_FACTS).rglob("*.md"))


def night_snapshot(state_dir, night):
    """This night's latest snapshot that holds fact files, or None: the
    restore point apply needs before it changes anything."""
    for folder in reversed(snapshots(state_dir, night)):
        if has_fact_files(folder):
            return folder
    return None


# --- the fact tree, before it is read ---------------------------------------

def no_facts_yet(tree):
    """Why the fact tree ``tree`` has nothing to read yet ('' when it may).

    No tree, or a tree with no fact file (``<tree>/<entity>/*.md``), is a
    vault nobody has told anything yet: nothing to snapshot or measure, not
    a fault. A tree that exists and cannot be listed is not empty: '' here,
    and the reader that follows reports it.
    """
    tree = Path(tree)
    if not tree.exists():
        return f"{tree} is missing"
    try:
        if not tree.is_dir():
            return ""
        for d in tree.iterdir():
            if d.is_dir() and any(d.glob("*.md")):
                return ""
    except OSError:
        return ""
    return f"{tree} holds no fact files"


# --- turning a job back on --------------------------------------------------

def valid_job_name(name):
    """Whether ``name`` can be a job's name (and so a request file's)."""
    return bool(_JOB_NAME.match(str(name)))


def request_enable(state_dir, job):
    """Leave the request that turns ``job`` back on at the next pass; returns
    its path. Raises ``ValueError`` for a name no job can have."""
    if not valid_job_name(job):
        raise ValueError(f"not a job name: {job!r}")
    path = Path(state_dir) / f"{ENABLE_PREFIX}{job}"
    write_atomic(path, f"{job}\n")
    return path


def enable_requests(state_dir):
    """``[(job, path)]`` of the requests waiting, by name."""
    d = Path(state_dir)
    if not d.is_dir():
        return []
    out = []
    for p in sorted(d.glob(f"{ENABLE_PREFIX}*")):
        job = p.name[len(ENABLE_PREFIX):]
        if p.is_file() and valid_job_name(job):
            out.append((job, p))
    return out
