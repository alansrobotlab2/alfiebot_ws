"""
entities — one name per person, place or thing that facts are filed under.

Names reach the fact store from a speech recognizer through the summarizer, so
the same person arrives spelled and cased several ways. On the real vault on
2026-12-17 there were 20 fact folders for 414 facts, among them ``User`` (85
facts), ``UserAlan``, ``Someone``, ``he`` and ``Diana and Darren``. This module
keeps the table that says which spelling is the real one::

    memory/entities.yaml
    entities:
      Alan:
        kind: person
        aliases: [Allen, UserAlan]
    candidates:
      Ronto: {first_seen: ..., last_seen: ..., seen: 1}

``entities`` are declared (by a person, or by an approved night proposal);
``candidates`` are names that turned up once with nothing to match them, kept
for the night job to ask about (a mishearing of a known name, a new name, or
noise). ``resolve`` never guesses by sound: a sound-alike is a proposal.

The file is hand-editable. A table that cannot be parsed raises ``Corrupt`` and
is never overwritten; an absent one is a fresh start. Reads are cached on the
file's mtime because ``facts.file_under`` runs once per summarized fact.
"""
import copy
import threading
import time
from datetime import datetime, timezone

import yaml

from alfie_agent.tools import facts, vault

ENTITIES_PATH = "memory/entities.yaml"

_HEADER = (
    "# Alfie's entity table: one name per person, place or thing facts are filed under.\n"
    "# entities: declared names, each with a kind and the aliases that mean it.\n"
    "# candidates: names heard once with nothing to match; the night job asks about them.\n"
    "# Hand edits are fine; keep it valid YAML (an unreadable table stops all writes to it).\n"
)

# Writers read, change and save the whole table; the summary thread and the
# night thread both write it.
_LOCK = threading.RLock()
_cache = {"key": None, "table": None}
_roster = None


class Corrupt(Exception):
    """The entity table exists but cannot be read as a table."""


def configure(roster=None):
    """Set where the names Alfie knows by voice, face or as a pet come from.

    ``roster``: a callable returning an iterable of names, or None for none.
    """
    global _roster
    _roster = roster


def _empty():
    return {"entities": {}, "candidates": {}}


def _path():
    base = vault.root()
    return base / ENTITIES_PATH if base is not None else None


def _aliases(raw, name):
    if raw is None:
        return []
    if isinstance(raw, str):
        raw = [raw]
    if not isinstance(raw, list):
        raise Corrupt(f"aliases of {name!r} is not a list")
    out = []
    for a in raw:
        a = facts.normalize_entity(str(a)) if a is not None else ""
        if a and a.casefold() not in {x.casefold() for x in out}:
            out.append(a)
    return out


def _parse(text):
    """The table in ``text``; raises Corrupt for anything but a table."""
    if not (text or "").strip():
        # A half-written file reads as empty; treating it as a fresh table
        # would overwrite every declared name at the next save.
        raise Corrupt("entity table is empty")
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise Corrupt(f"entity table is not YAML: {e}") from e
    if not isinstance(data, dict):
        raise Corrupt("entity table is not a mapping")
    table = {k: v for k, v in data.items() if k not in ("entities", "candidates")}
    ents = data.get("entities") or {}
    cands = data.get("candidates") or {}
    if not isinstance(ents, dict) or not isinstance(cands, dict):
        raise Corrupt("entities and candidates must be mappings")
    table["entities"] = {}
    for name, info in ents.items():
        if info is None:
            info = {}
        if not isinstance(info, dict):
            raise Corrupt(f"entity {name!r} is not a mapping")
        info = dict(info)
        info["kind"] = str(info.get("kind") or "")
        info["aliases"] = _aliases(info.get("aliases"), name)
        table["entities"][str(name)] = info
    table["candidates"] = {}
    for name, info in cands.items():
        table["candidates"][str(name)] = dict(info) if isinstance(info, dict) else {}
    return table


def load():
    """Return the entity table, ``{"entities": {}, "candidates": {}}`` when absent.

    Raises ``Corrupt`` when the file exists but is not a table. The result is
    the caller's to change (a copy of the cached one).
    """
    path = _path()
    if path is None:
        return _empty()
    try:
        st = path.stat()
    except FileNotFoundError:
        return _empty()
    except OSError as e:
        raise Corrupt(f"cannot stat entity table: {e}") from e
    key = (str(path), st.st_mtime_ns, st.st_size)
    with _LOCK:
        if _cache["key"] != key:
            try:
                text = path.read_text(encoding="utf-8")
            except OSError as e:
                raise Corrupt(f"cannot read entity table: {e}") from e
            _cache["table"] = _parse(text)
            _cache["key"] = key
        return copy.deepcopy(_cache["table"])


def save(table):
    """Write ``table`` through ``vault.write``.

    Refuses (raises ``Corrupt``) when the file on disk cannot be read: it may
    hold names a person typed, and a fresh table would erase them.
    """
    with _LOCK:
        load()
        if not isinstance(table, dict) or not isinstance(table.get("entities", {}), dict):
            raise ValueError("not an entity table")
        out = {k: v for k, v in table.items() if k not in ("entities", "candidates")}
        out["entities"] = table.get("entities") or {}
        out["candidates"] = table.get("candidates") or {}
        text = _HEADER + yaml.safe_dump(out, default_flow_style=False, sort_keys=False,
                                        allow_unicode=True)
        _parse(text)  # never write what load() would then refuse
        res = vault.write(ENTITIES_PATH, text)
        _cache["key"] = None
        if not isinstance(res, dict) or "error" in res:
            raise OSError((res or {}).get("error", "entity table write failed"))


def _roster_names():
    if _roster is None:
        return []
    try:
        names = _roster() or []
        return [facts.normalize_entity(str(n)) for n in names if n]
    except Exception:  # noqa: BLE001 - a broken roster source must not stop filing
        return []


def _folders():
    base = facts.root()
    if base is None or not base.is_dir():
        return []
    try:
        return [p.name for p in base.iterdir() if p.is_dir()]
    except OSError:
        return []


def _existing(name):
    """The fact folder ``name`` is in any case, when it still holds active facts.

    The exact spelling wins; otherwise the folder with the most active facts.
    """
    want = name.casefold()
    held = [(len(facts.all_facts(f)), f) for f in sorted(_folders())
            if f.casefold() == want and want not in facts.PLACEHOLDERS]
    held = [(n, f) for n, f in held if n]
    if not held:
        return None
    if any(f == name for _, f in held):
        return name
    return max(held, key=lambda x: x[0])[1]


def _lookup(name, table, roster):
    """Steps alias, declared, roster and existing for ``name``, or (None, None)."""
    want = name.casefold()
    ents = table.get("entities") or {}
    for canon, info in ents.items():
        if any(a.casefold() == want for a in info.get("aliases") or []):
            return canon, "alias"
    for canon in ents:
        if canon.casefold() == want:
            return canon, "declared"
    for who in roster:
        if who and who.casefold() == want:
            return who, "roster"
    folder = _existing(name)
    if folder:
        return folder, "existing"
    return None, None


def resolve(name, speakers=(), table=None):
    """Return ``(canonical, how)`` for a name the summarizer used; '' is nobody.

    First match wins: ``placeholder`` (he, someone: ''), ``user`` ("User" is
    the one identified speaker when there is exactly one, else "User";
    "UserAlan" is Alan), ``alias``, ``declared``, ``roster`` (a voice, face or
    pet name, in its spelling), ``existing`` (a fact folder with active facts,
    any case), else ``candidate`` (the cleaned name). Raises ``Corrupt`` when
    ``table`` is None and the table on disk cannot be read.
    """
    clean = facts.normalize_entity(name)
    low = clean.lower()
    if not clean or low in facts.PLACEHOLDERS:
        return "", "placeholder"
    if table is None:
        table = load()
    known = sorted({str(s).strip() for s in speakers or () if str(s).strip()})
    if low in facts.USER_NAMES:
        return (known[0] if len(known) == 1 else "User"), "user"
    roster = _roster_names()
    if low.startswith("user") and low[4:].strip():
        rest = clean[4:].strip()
        for who in known:
            if who.lower() == rest.lower():
                return who, "user"
        canon, _ = _lookup(rest, table, roster)
        if canon:
            return canon, "user"
    canon, how = _lookup(clean, table, roster)
    if canon:
        return canon, how
    return clean, "candidate"


def add_alias(alias, canonical, kind=None):
    """Record that ``alias`` means ``canonical``; declares ``canonical`` if new.

    Returns True when the alias now resolves to ``canonical``. False when it
    cannot: a placeholder or empty name, a name already declared as someone
    else, or an alias of someone else. Raises ``Corrupt`` for an unreadable
    table rather than replace it.
    """
    alias = facts.normalize_entity(alias)
    canonical = facts.normalize_entity(canonical)
    if not alias or not canonical:
        return False
    if alias.lower() in facts.PLACEHOLDERS or canonical.lower() in facts.PLACEHOLDERS:
        return False
    with _LOCK:
        table = load()
        ents = table["entities"]
        canon = next((c for c in ents if c.casefold() == canonical.casefold()), None)
        for other, info in ents.items():
            if other == canon:
                continue
            if any(a.casefold() == canonical.casefold() for a in info["aliases"]):
                return False  # canonical is itself someone's alias
            if other.casefold() == alias.casefold():
                return False
            if any(a.casefold() == alias.casefold() for a in info["aliases"]):
                return False
        changed = False
        if canon is None:
            canon = canonical
            ents[canon] = {"kind": kind or "", "aliases": []}
            changed = True
        info = ents[canon]
        if kind and not info.get("kind"):
            info["kind"] = kind
            changed = True
        if (alias.casefold() != canon.casefold()
                and all(a.casefold() != alias.casefold() for a in info["aliases"])):
            info["aliases"].append(alias)
            changed = True
        for gone in [c for c in table["candidates"]
                     if c.casefold() in (alias.casefold(), canon.casefold())]:
            del table["candidates"][gone]
            changed = True
        if changed:
            save(table)
        return True


def remove_alias(alias, canonical):
    """Take ``alias`` off ``canonical`` (undoing ``add_alias``); False when it is not there.

    The entity itself stays declared. Load, change and save happen under the
    module lock, so a candidate noted meanwhile is not lost. Raises
    ``Corrupt`` for an unreadable table rather than replace it.
    """
    alias = facts.normalize_entity(alias)
    canonical = facts.normalize_entity(canonical)
    if not alias or not canonical:
        return False
    with _LOCK:
        table = load()
        canon = next((c for c in table["entities"]
                      if c.casefold() == canonical.casefold()), None)
        if canon is None:
            return False
        info = table["entities"][canon]
        keep = [a for a in info["aliases"] if a.casefold() != alias.casefold()]
        if len(keep) == len(info["aliases"]):
            return False
        info["aliases"] = keep
        save(table)
        return True


def restore(undo):
    """Put the table back as it was before an alias was added (night apply's
    undo; ``undo`` as its alias plan records it).

    ``undo``: ``canonical``, ``added`` (the aliases the change added, taken
    off again), ``declared`` (``canonical`` was declared by the change: it
    goes once it has no alias left) and ``candidates`` (the candidate records
    the change removed, put back unless the name is a candidate again). All
    under the table's lock, so a candidate noted meanwhile is kept; a step
    already undone is skipped, so a repeat does nothing. Raises ``Corrupt``,
    ``OSError`` or ``ValueError`` when the table cannot be read or written.
    """
    with _LOCK:
        for alias in undo.get("added", []):
            remove_alias(alias, undo["canonical"])
        table = load()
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
            save(table)


def note_candidate(name, now=None):
    """Remember a name that matched nothing, for the night job to ask about.

    A declared name or alias is not a candidate. Raises ``Corrupt`` for an
    unreadable table rather than replace it.
    """
    name = facts.normalize_entity(name)
    if not name or name.lower() in facts.PLACEHOLDERS:
        return
    stamp = (now or datetime.now(timezone.utc)).isoformat()
    with _LOCK:
        table = load()
        want = name.casefold()
        for canon, info in table["entities"].items():
            if canon.casefold() == want or any(a.casefold() == want for a in info["aliases"]):
                return
        key = next((c for c in table["candidates"] if c.casefold() == want), name)
        rec = table["candidates"].setdefault(key, {})
        rec.setdefault("first_seen", stamp)
        rec["last_seen"] = stamp
        rec["seen"] = int(rec.get("seen") or 0) + 1
        save(table)


def names_for_prompt(limit=30):
    """Canonical names worth showing the summarizer, so it spells them one way.

    Declared names first, then the roster, then fact folders by how many
    active facts they hold. Never ``User``, a placeholder, an alias or a
    folder that was moved.
    """
    try:
        table = load()
    except Corrupt:
        table = _empty()
    out, seen = [], set()
    aliases = {a.casefold() for info in table["entities"].values() for a in info["aliases"]}

    def take(name):
        key = name.casefold()
        if (not name or key in seen or key in aliases or key in facts.USER_NAMES
                or key in facts.PLACEHOLDERS):
            return
        seen.add(key)
        out.append(name)

    for name in table["entities"]:
        take(name)
    for name in _roster_names():
        take(name)
    counted = [(len(facts.all_facts(e)), e) for e in facts.entities()]
    for n, name in sorted(counted, key=lambda x: (-x[0], x[1])):
        if n and not name.lower().startswith("user"):
            take(name)
    return out[:limit]


# ---------------------------------------------------------------------------
# The names known by voice, face or as a pet

def _names_in(listing):
    """Names out of a people listing: ``{name: count}``, a list, or None."""
    if isinstance(listing, dict):
        if "error" in listing:
            return None
        return [str(n) for n in listing if str(n).strip()]
    if isinstance(listing, (list, tuple, set)):
        return [str(n) for n in listing if str(n).strip()]
    return None


class RosterCache:
    """The names Alfie knows by voice, face or as a pet, as of the last refresh.

    ``names()`` is what ``entities.configure(roster=...)`` gets: it is asked on
    the summary thread and the night thread, and the lists come from ROS
    services; a service call made from the executor's own thread would wait
    for a reply that thread is the one to deliver. So ``names()`` only reads
    the cache, and ``refresh`` (the service calls) runs on a worker thread:
    at start-up, after a learn, forget or rename, and again when stale.

    ``sources``: ``{label: callable() -> listing}`` (tools/people.py backend
    shape: ``{name: count}``, a list, or ``{"error": ...}``). A source that
    fails keeps the names it gave last time.
    """

    def __init__(self, sources=None, clock=time.monotonic):
        self.sources = dict(sources or {})
        self._clock = clock
        self._mu = threading.Lock()
        self._by_source = {}
        self._names = []
        self.refreshed_at = None    # monotonic time of the last refresh with no failure
        self.tried_at = None        # monotonic time of the last refresh tried
        self._running = False

    def names(self):
        with self._mu:
            return list(self._names)

    def stale(self, max_age_s, retry_s=60.0):
        """A refresh is due: never complete, or older than ``max_age_s``; not
        tried within ``retry_s``."""
        now = self._clock()
        with self._mu:
            if self._running:
                return False
            if self.tried_at is not None and now - self.tried_at < retry_s:
                return False
            return self.refreshed_at is None or now - self.refreshed_at >= max_age_s

    def refresh(self):
        """Ask every source once (blocking: a worker thread's job). True when
        all answered."""
        with self._mu:
            if self._running:
                return False
            self._running = True
            self.tried_at = self._clock()
        ok = True
        try:
            got = {}
            for label, fn in self.sources.items():
                try:
                    names = _names_in(fn())
                except Exception:   # noqa: BLE001 - a dead service keeps the old names
                    names = None
                if names is None:
                    ok = False
                else:
                    got[label] = names
            with self._mu:
                self._by_source.update(got)
                seen, merged = set(), []
                for label in list(self.sources) + sorted(set(self._by_source)
                                                         - set(self.sources)):
                    for n in self._by_source.get(label, ()):
                        key = n.strip().casefold()
                        if key and key not in seen:
                            seen.add(key)
                            merged.append(n.strip())
                self._names = merged
                if ok:
                    self.refreshed_at = self._clock()
        finally:
            with self._mu:
                self._running = False
        return ok

    def refresh_soon(self, delay_s=0.0):
        """``refresh`` on a daemon thread, after ``delay_s``."""
        def run():
            if delay_s > 0:
                time.sleep(delay_s)
            self.refresh()
        threading.Thread(target=run, name="roster", daemon=True).start()
