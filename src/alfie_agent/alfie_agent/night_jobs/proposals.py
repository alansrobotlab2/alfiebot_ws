"""
proposals — what the night jobs would change, written down before it is done.

One JSON file per night (``<state_dir>/proposals/<name>.json``) holds a list of
items: retire this fact, merge two into one, move those, add an alias, drop a
MEMORY.md line. The consolidate job appends items, the verify job stamps its
second look on them (and appends a ``merge`` in place of a retirement),
``memory_review`` (a second process) sets their status, and the apply job
carries out the ones that may run and stamps them.

``decided_by: "verify"`` on an item marks a status the second look set; with
none, a person (or apply) set it.

Two processes change these files, so every change is one locked
read-change-write (``flock`` on ``proposals/.lock``) and lands by rename. A
file that cannot be parsed is never written over: it is the record of what was
proposed and approved.
"""
import fcntl
import json
from contextlib import contextmanager
from datetime import datetime
from pathlib import Path

from alfie_agent import night_store

STATUSES = ("pending", "approved", "rejected", "applied", "refused",
            "undo_requested", "undone")
KINDS = ("expire", "merge", "move_facts", "alias", "memory_md")


class Corrupt(Exception):
    """A proposal file exists and cannot be read. Nothing may replace it."""


def directory(state_dir):
    return Path(state_dir) / night_store.PROPOSALS_DIR


def _path(state_dir, name):
    return directory(state_dir) / f"{name}.json"


@contextmanager
def _locked(state_dir):
    d = directory(state_dir)
    d.mkdir(parents=True, exist_ok=True)
    with open(d / night_store.PROPOSALS_LOCK, "w") as fh:
        fcntl.flock(fh, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(fh, fcntl.LOCK_UN)


def _read(path):
    if not path.exists():
        return None
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        raise Corrupt(f"{path.name}: {e}") from e
    if not isinstance(doc, dict) or not isinstance(doc.get("items"), list):
        raise Corrupt(f"{path.name}: not a proposal file")
    return doc


def _write(path, doc):
    night_store.write_atomic(path, json.dumps(doc, indent=1, ensure_ascii=False) + "\n")


def _now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def names(state_dir):
    """The proposal files' names, oldest first."""
    d = directory(state_dir)
    if not d.is_dir():
        return []
    files = [p for p in d.glob("*.json") if not p.name.startswith(".")]
    return [p.stem for p in sorted(files, key=lambda p: (p.stat().st_mtime, p.name))]


def load(state_dir, name):
    """One proposal file as a dict, None when there is none. Raises ``Corrupt``."""
    return _read(_path(state_dir, name))


def append(state_dir, name, items, source="night"):
    """Add ``items`` (dicts without ``id``) to ``name``; returns them with ids.

    Each item gets ``id`` (``<name>-NNN``), and ``status`` ``pending``,
    ``note`` ``''`` and ``applied_at`` None unless it already says otherwise.
    Called after every model request, so a pass cut off keeps what it found.
    """
    with _locked(state_dir):
        path = _path(state_dir, name)
        doc = _read(path) or {"name": name, "created": _now(), "source": source,
                              "items": []}
        out = add_items(doc, name, items)
        if out:
            _write(path, doc)
        return out


def add_items(doc, name, items):
    """Add ``items`` to ``doc``, file ``name``'s dict (from ``transaction``),
    as ``append`` does, ids and defaults included; returns them. The caller
    holds the lock: verify closes a retirement and adds the merge that
    replaces it in one write."""
    n = len(doc["items"])
    out = []
    for item in items:
        n += 1
        row = {"id": f"{name}-{n:03d}", **item}
        row.setdefault("status", "pending")
        row.setdefault("note", "")
        row.setdefault("applied_at", None)
        doc["items"].append(row)
        out.append(row)
    return out


def all_items(state_dir, status=None, kind=None):
    """``(name, item)`` for every item, oldest file first, optionally filtered.

    A corrupt file is skipped here (reading must not stop the others) and is
    named by ``corrupt()``.
    """
    out = []
    for name in names(state_dir):
        try:
            doc = load(state_dir, name)
        except Corrupt:
            continue
        for item in (doc or {}).get("items", []):
            if status and item.get("status") != status:
                continue
            if kind and item.get("kind") != kind:
                continue
            out.append((name, item))
    return out


def corrupt(state_dir):
    """Names of proposal files that cannot be read."""
    bad = []
    for name in names(state_dir):
        try:
            load(state_dir, name)
        except Corrupt:
            bad.append(name)
    return bad


def find(state_dir, item_id):
    """``(name, item)`` for ``item_id``, or None."""
    name = str(item_id).rsplit("-", 1)[0]
    try:
        doc = load(state_dir, name)
    except Corrupt:
        return None
    for item in (doc or {}).get("items", []):
        if item.get("id") == item_id:
            return name, item
    return None


def update(state_dir, item_id, **fields):
    """Set fields (``status``, ``note``, ``applied_at``, ...) on one item.

    Returns the item as written, or None when there is no such item. Raises
    ``ValueError`` for a status that is not one of ``STATUSES`` and ``Corrupt``
    when the file cannot be read.
    """
    if "status" in fields and fields["status"] not in STATUSES:
        raise ValueError(f"unknown status: {fields['status']}")
    name = str(item_id).rsplit("-", 1)[0]
    with _locked(state_dir):
        path = _path(state_dir, name)
        doc = _read(path)
        if doc is None:
            return None
        for item in doc["items"]:
            if item.get("id") == item_id:
                item.update(fields)
                _write(path, doc)
                return item
    return None


def set_status(state_dir, item_ids, status, expect, **fields):
    """Set ``status`` on the items that still have status ``expect``.

    One locked read-change-write per file, checked under the lock: the apply
    job may have applied a pending item since ``memory_review`` read it, and
    an unchecked write would turn an applied item back into an approved one.
    Returns ``(changed ids, {id: status found, or 'gone'})``. Raises
    ``Corrupt`` when a file cannot be read.
    """
    if status not in STATUSES:
        raise ValueError(f"unknown status: {status}")
    by_file = {}
    for item_id in item_ids:
        by_file.setdefault(str(item_id).rsplit("-", 1)[0], set()).add(item_id)
    changed, moved_on = [], {}
    for name, ids in by_file.items():
        with _locked(state_dir):
            path = _path(state_dir, name)
            doc = _read(path)
            if doc is None:
                moved_on.update({i: "gone" for i in ids})
                continue
            hit = False
            for item in doc["items"]:
                if item.get("id") not in ids:
                    continue
                if item.get("status") != expect:
                    moved_on[item.get("id")] = item.get("status")
                    continue
                item["status"] = status
                item.update(fields)
                changed.append(item.get("id"))
                hit = True
            for missing in ids - {i.get("id") for i in doc["items"]}:
                moved_on[missing] = "gone"
            if hit:
                _write(path, doc)
    return changed, moved_on


@contextmanager
def transaction(state_dir, name):
    """Hold the proposals lock over one file while its items are acted on.

    Yields the file's dict (None when there is none); whatever the caller
    changed in it is written when the block ends without an exception. The
    apply job does each item inside one of these, so "read the status, change
    the vault, write the status" cannot be interleaved with ``memory_review``:
    without it a reject that landed between the read and the write was applied
    anyway, after the command had said "Rejected". Raises ``Corrupt``.
    """
    with _locked(state_dir):
        path = _path(state_dir, name)
        doc = _read(path)
        before = json.dumps(doc, sort_keys=True)
        yield doc
        if doc is not None and json.dumps(doc, sort_keys=True) != before:
            _write(path, doc)
