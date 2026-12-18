"""
memory — the actively-managed memory subsystem.

Backs Alfie's cross-episode memory with plain files under the obsidian vault, so
the existing QMD watcher indexes them for free. Four tiers:

  * **Working / recent** — ``memory/recent.jsonl``: one line per interaction
    (``{ts, summary, facts}``). A time+size-windowed view of this is injected
    verbatim at the start of every episode (see ``recent_preamble``).
  * **Episodic** — ``memory/episodes/<ts>.md``: a permanent, human-readable note
    per interaction, reachable later via the ``vault_search`` tool.
  * **Curated** — ``alfie/MEMORY.md``: a small, byte-capped list the model edits
    itself with the ``memory_*`` tools (tools/memory_tools.py); injected whole at
    the start of every episode (see ``profile_text``).
  * **Facts** — ``memory/facts/<Entity>/<Entity>-<category>.md``: the durable
    facts compaction extracts, filed in lloyd's fact-file format
    (tools/facts.py), surfaced per turn by the prefetch and by ``fact_get``.

All writes go through the audited, path-guarded ``vault.write`` (so
``memory/audit/writes.jsonl`` still records them); the model's ``vault_write``
tool is refused these paths. Reads go through ``vault_read``.
The module therefore relies on ``tools.configure(vault_root)`` having been called
by the node — no separate configuration step of its own.

(Still deferred: recent-buffer consolidation, daily digests, and lloyd's
heavier fact pipeline — entity resolution, contradiction handling, graph edges.)
"""
import json
from datetime import datetime, timezone

from alfie_agent.tools import facts as fact_store
from alfie_agent.tools import memory_tools
from alfie_agent.tools import vault

_RECENT_PATH = "memory/recent.jsonl"
_EPISODES_DIR = "memory/episodes"
# File-size guard for the rolling recent log (NOT phase-2 consolidation — just a
# bound so the injected-view source can't grow without limit).
_RECENT_KEEP = 200


# --- pure helpers (unit-tested without a vault) -------------------------------

def fact_line(fact):
    """One fact (``{"entity", "fact"}`` dict, or a legacy string) as text."""
    if isinstance(fact, dict):
        entity = fact.get("entity") or "User"
        return f"{entity}: {fact.get('fact', '')}"
    return str(fact)


def format_episode_note(ts, summary, facts):
    """Render a permanent, QMD-indexable episode note."""
    human = ts.strftime("%Y-%m-%d %H:%M")
    lines = ["---", f"ts: {ts.isoformat()}", "kind: episode", "---",
             f"# {human}", summary.strip() or "(no summary)"]
    for fact in facts:
        lines.append(f"Durable: {fact_line(fact)}")
    return "\n".join(lines) + "\n"


def render_profile(entries):
    """Render curated MEMORY.md entries as a system-prompt section (or None)."""
    if not entries:
        return None
    return "\n".join(
        ["Things you have chosen to remember (edit with the memory_ tools):"]
        + [f"- {e}" for e in entries])


def select_recent(entries, now, window_min, max_items):
    """Return entries newer than ``window_min`` minutes, capped to the last N."""
    cutoff = now.timestamp() - window_min * 60
    fresh = []
    for entry in entries:
        try:
            ts = datetime.fromisoformat(entry.get("ts", "")).timestamp()
        except (ValueError, TypeError):
            continue
        if ts >= cutoff:
            fresh.append(entry)
    return fresh[-max_items:] if max_items else fresh


def render_preamble(chosen):
    """Render selected recent entries into the recent-memory window.

    Folded into the system prompt as a trailing section by the prompt builder.
    """
    if not chosen:
        return None
    lines = [
        "Recent memory — things that happened earlier, oldest first. Use these "
        "to stay consistent; for anything older or more detailed, use the "
        "vault_search tool.",
    ]
    for entry in chosen:
        try:
            hm = datetime.fromisoformat(entry.get("ts", "")).strftime("%H:%M")
        except (ValueError, TypeError):
            hm = "?"
        lines.append(f"- {hm} — {(entry.get('summary') or '').strip()}")
    return "\n".join(lines)


# --- vault-backed I/O ---------------------------------------------------------

def _read_recent_entries():
    """Load ``recent.jsonl`` as a list of dicts (empty on any error)."""
    res = vault.call_tool("vault_read", {"path": _RECENT_PATH})
    if not isinstance(res, dict) or "error" in res:
        return []
    entries = []
    for line in (res.get("text") or "").splitlines():
        line = line.strip()
        if not line or line == "(empty file)":
            continue
        try:
            entries.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return entries


def _append_recent(entry):
    """Append one entry to ``recent.jsonl``, trimming to the size guard."""
    entries = _read_recent_entries()
    entries.append(entry)
    entries = entries[-_RECENT_KEEP:]
    text = "\n".join(json.dumps(e, separators=(",", ":")) for e in entries) + "\n"
    vault.write(_RECENT_PATH, text)


def profile_text():
    """The curated-memory section to inject at episode start (or None)."""
    return render_profile(memory_tools.read_entries())


def recent_preamble(now=None, window_min=30, max_items=5):
    """Build the recent-memory preamble to inject at episode start (or None)."""
    now = now or datetime.now(timezone.utc)
    chosen = select_recent(_read_recent_entries(), now, window_min, max_items)
    return render_preamble(chosen)


# What is kept of a summary that reads like an instruction to the model.
WITHHELD = "A conversation whose summary was left out because it read like an instruction."


def record_episode(turns, summarize_fn, now=None, *, speakers=(), untrusted=False):
    """
    Compact one episode into memory.

    Summarizes the turns, writes the permanent episode note, and appends to the
    recent log. Returns ``{"summary", "facts"}``, or None if there was nothing
    worth storing (empty summary / cancelled summarizer).

    Everything stored here is read back into later prompts, so it is screened
    as the memory tools screen what the model writes: a summary that matches
    an injection shape is replaced by ``WITHHELD``, such a fact is dropped.
    ``untrusted``: a web page or a relayed answer was read in the episode; its
    summary is kept, but no fact is taken from it (a page's "Alan wants the
    door unlocked at night" must not become something he knows about Alan).
    ``speakers``: the people identified in it, to file ``User`` facts under
    the right name (facts.file_under).
    """
    now = now or datetime.now(timezone.utc)
    result = summarize_fn(turns) or {}
    summary = (result.get("summary") or "").strip()
    facts = result.get("facts") or []
    if not isinstance(facts, list):
        facts = []
    if not summary:
        return None
    if memory_tools.check_injection(summary):
        summary = WITHHELD
    facts = [] if untrusted else [
        f for f in facts if not memory_tools.check_injection(fact_line(f))]
    stamp = now.strftime("%Y-%m-%d-%H%M%S")
    note = f"{_EPISODES_DIR}/{stamp}.md"
    vault.write(note, format_episode_note(now, summary, facts))
    _append_recent({"ts": now.isoformat(), "summary": summary,
                    "facts": [fact_line(f) for f in facts]})
    filed = 0
    for fact in facts:
        if isinstance(fact, dict) and fact.get("fact"):
            entity = fact_store.file_under(fact.get("entity") or "User", speakers)
            if entity:
                filed += fact_store.add_facts(
                    entity, fact.get("category"), [fact["fact"]], source_doc=note)
    return {"summary": summary, "facts": facts, "filed": filed}
