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

A fifth view bridges days: ``memory/digests/<YYYY-MM-DD>.md``, a few sentences
per local day that the night job ``night_jobs/digest.py`` writes from that
day's episode notes, and ``digest_preamble`` reads back at the start of every
conversation (the recent window above only reaches 30 minutes back).

Facts are tidied by the night jobs (night.py, ``night_jobs/``): repeated and
stale ones are proposed for retirement, and retired only from a proposal.
``recent.jsonl`` itself is only trimmed (``_RECENT_KEEP``); the digests are
what carries a day forward. lloyd's typed graph edges are not built here.
"""
import json
import re
from collections import namedtuple
from datetime import datetime, timedelta, timezone

from alfie_agent.tools import facts as fact_store
from alfie_agent.tools import memory_tools
from alfie_agent.tools import vault

_RECENT_PATH = "memory/recent.jsonl"
_EPISODES_DIR = "memory/episodes"
DIGESTS_DIR = "memory/digests"
# A digest body's ceiling (characters): two of them, with their framing, are
# read into every conversation's system prompt.
DIGEST_MAX_CHARS = 600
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


# The episode note's format: written by ``format_episode_note``, read back
# only by ``read_episode_note`` (the night jobs read notes through it).
_EPISODE_TS = "ts"
_EPISODE_UNTRUSTED = "untrusted"
_NO_SUMMARY = "(no summary)"
_DURABLE = "Durable:"
# A note's file name: its UTC time, ``<_EPISODE_STAMP>.md``.
_EPISODE_STAMP = "%Y-%m-%d-%H%M%S"

EpisodeNote = namedtuple("EpisodeNote", "ts summary untrusted")
EpisodeNote.__doc__ = """One episode note as read back (``read_episode_note``)."""


def format_episode_note(ts, summary, facts, untrusted=False):
    """Render a permanent, QMD-indexable episode note.

    ``untrusted``: the conversation read a web page or a relayed answer; the
    frontmatter says so (``untrusted: true``) and the day's digest leaves the
    note out. Notes written before 2026-12-18 have no such line and count as
    trusted.
    """
    human = ts.strftime("%Y-%m-%d %H:%M")
    head = ["---", f"{_EPISODE_TS}: {ts.isoformat()}", "kind: episode"]
    if untrusted:
        head.append(f"{_EPISODE_UNTRUSTED}: true")
    lines = head + ["---", f"# {human}", summary.strip() or _NO_SUMMARY]
    for fact in facts:
        lines.append(f"{_DURABLE} {fact_line(fact)}")
    return "\n".join(lines) + "\n"


def _stamp_time(name):
    """The UTC time in an episode note's file name, or None."""
    try:
        return datetime.strptime(name.removesuffix(".md")[:17], _EPISODE_STAMP).replace(
            tzinfo=timezone.utc)
    except ValueError:
        return None


def read_episode_note(text, name):
    """``EpisodeNote(ts, summary, untrusted)`` of the note ``text`` in the file
    ``name``.

    ``ts``: the frontmatter's ``ts`` (a naive time is taken as UTC, as
    written), else the time stamped in the file name, else None.
    ``summary``: the note's text less its heading and ``Durable:`` lines
    (those are filed as facts already); "" when the note has none.
    ``untrusted``: the frontmatter says ``untrusted: true``.
    ``text`` None: the file could not be read; only the name's time is known.
    """
    if text is None:
        return EpisodeNote(_stamp_time(name), "", False)
    meta, body = parse_note(text)
    meta = meta or {}
    try:
        ts = datetime.fromisoformat(meta.get(_EPISODE_TS, ""))
        ts = ts if ts.tzinfo else ts.replace(tzinfo=timezone.utc)
    except (TypeError, ValueError):
        ts = _stamp_time(name)
    summary = " ".join(line.strip() for line in body.splitlines()
                       if line.strip() and not line.lstrip().startswith(("#", _DURABLE)))
    return EpisodeNote(ts, "" if summary == _NO_SUMMARY else summary,
                       meta.get(_EPISODE_UNTRUSTED, "").lower() == "true")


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


_DAYS = ("Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday")
_MONTHS = ("January", "February", "March", "April", "May", "June", "July",
           "August", "September", "October", "November", "December")


def day_label(day):
    """'Tuesday 16 December' for a date (English whatever the locale)."""
    return f"{_DAYS[day.weekday()]} {day.day} {_MONTHS[day.month - 1]}"


def parse_note(text):
    """``(meta, body)`` of a note with a ``---`` frontmatter of ``key: value``
    lines; ``meta`` is None when the note has no closed frontmatter."""
    lines = (text or "").splitlines()
    if not lines or lines[0].strip() != "---":
        return None, text or ""
    meta = {}
    for i, line in enumerate(lines[1:], start=1):
        if line.strip() == "---":
            return meta, "\n".join(lines[i + 1:])
        key, sep, value = line.partition(":")
        if sep and key.strip():
            meta[key.strip()] = value.strip()
    return None, text


_SENTENCE_END_RE = re.compile(r"[.!?](?=[\"')\]]*(?:\s|$))")


def cut_at_sentence(text, limit):
    """``text`` cut to at most ``limit`` characters at a sentence end.

    Text that is short enough and ends a sentence is kept whole; otherwise
    whatever follows the last sentence end within the limit goes (a reply cut
    off by its token cap ends mid-sentence). One long sentence with no end
    inside the limit is cut at a word and ends in '...'.
    """
    text = " ".join((text or "").split())
    if len(text) <= limit and (not text or text.rstrip("\"')]").endswith((".", "!", "?"))):
        return text
    ends = [m.end() for m in _SENTENCE_END_RE.finditer(text) if m.end() <= limit]
    if ends:
        cut = text[:ends[-1]]
        tail = text[ends[-1]:]
        while tail[:1] in ("\"", "'", ")", "]") and len(cut) < limit:
            cut, tail = cut + tail[0], tail[1:]
        return cut.strip()
    if len(text) <= limit:
        return text
    word = text[:max(limit - 3, 0)].rsplit(" ", 1)[0].rstrip(",;:- ")
    return word + "..." if word else ""


# The day digest note's format: written by ``format_digest_note``, read back
# only by ``read_digest_note``.
_DIGEST_KIND = "digest"
_DIGEST_COMPLETE = "complete"


def format_digest_note(day, body, episodes, written):
    """The digest note for ``day``: frontmatter (``status: complete`` last, so
    a torn write never reads as complete), a heading for search, the body."""
    return "\n".join([
        "---", f"kind: {_DIGEST_KIND}", f"day: {day.isoformat()}", f"episodes: {episodes}",
        f"written: {written.isoformat(timespec='seconds')}", f"status: {_DIGEST_COMPLETE}",
        "---", f"# {day_label(day)} {day.year}", body, ""])


def read_digest_note(text):
    """``(state, body)`` of a digest note's text.

    ``("complete", body)``: the frontmatter parses, says ``kind: digest`` and
    ``status: complete``, and the body (less its heading) has text.
    ``("unfinished", None)``: a digest note that is not complete, its
    frontmatter cut short included (the night job was cut off writing it).
    ``("foreign", None)``: not a digest note (a person's own file).
    """
    meta, body = parse_note(text)
    if (meta and meta.get("kind") == _DIGEST_KIND
            and meta.get("status") == _DIGEST_COMPLETE):
        body = " ".join(line.strip() for line in body.splitlines()
                        if line.strip() and not line.lstrip().startswith("#"))
        if body:
            return _DIGEST_COMPLETE, body
    if meta is None and (text or "").startswith("---\n"):     # frontmatter cut short
        meta = dict(line.partition(": ")[::2] for line in text.splitlines()[1:6])
    return ("unfinished" if meta and meta.get("kind") == _DIGEST_KIND else "foreign"), None


def read_digest(text):
    """The body of a complete digest note, or None.

    A note the night job was cut off writing, or one a person broke by hand,
    is not read into a prompt (``read_digest_note``).
    """
    return read_digest_note(text)[1]


def render_digests(today, digests, max_chars=900, overnight=""):
    """The earlier-days section: ``digests`` is ``[(date, body)]``, oldest
    first, ``overnight`` the night pass's counts line. None when empty.

    Held to ``max_chars`` in all: the newest day keeps the most, an older one
    is cut at a sentence end to what is left, or dropped. Two full 600-char
    digests would otherwise put 1,300 characters in front of every turn.
    """
    head = (f"What happened on earlier days, oldest first (today is "
            f"{day_label(today)}); vault_search finds more:")
    tail = ""
    overnight = " ".join((overnight or "").split())
    if overnight and not memory_tools.check_injection(overnight):
        tail = "- Last night's memory work: " + cut_at_sentence(overnight, 200)
    room = max_chars - len(head) - 1 - (len(tail) + 1 if tail else 0)
    lines = []
    for day, body in sorted(digests, reverse=True):
        prefix = f"- {day_label(day)}: "
        allowed = room - len(prefix)
        cut = cut_at_sentence(body, allowed) if allowed >= 60 else ""
        if not cut:
            break
        lines.insert(0, prefix + cut)
        room -= len(prefix) + len(cut) + 1
    if not lines and not tail:
        return None
    return "\n".join([head] + lines + ([tail] if tail else []))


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


# How far back the earlier-days section looks: a digest older than this is
# no longer "earlier days", and each day probed is one small file read.
_DIGEST_LOOKBACK_DAYS = 7


def digest_preamble(now=None, days=2, max_chars=900, overnight=""):
    """The earlier-days section for the start of a conversation (or None).

    The last ``days`` complete digests before today's local date (within a
    week), oldest first, then ``overnight`` (the night pass's counts line)
    when given. ``now``: an aware time in the robot's zone (its date is
    "today"); default the system's local time. Called for every
    conversation, so it reads at most a week of small files, asks no model,
    and never raises: anything wrong gives None or fewer days. A body that
    reads like an instruction (a hand edit, say) is skipped.
    """
    try:
        now = now or datetime.now().astimezone()
        today = now.date()
        found = []
        for back in range(1, _DIGEST_LOOKBACK_DAYS + 1):
            if len(found) >= days:
                break
            day = today - timedelta(days=back)
            res = vault.call_tool("vault_read",
                                  {"path": f"{DIGESTS_DIR}/{day.isoformat()}.md"})
            if not isinstance(res, dict) or "error" in res:
                continue
            body = read_digest(res.get("text") or "")
            if body and not memory_tools.check_injection(body):
                found.append((day, body))
        return render_digests(today, found, max_chars=max_chars, overnight=overnight)
    except Exception:   # noqa: BLE001 - a conversation must start regardless
        return None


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
    vault.write(note, format_episode_note(now, summary, facts, untrusted=untrusted))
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
