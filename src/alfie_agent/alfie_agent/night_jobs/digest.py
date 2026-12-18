"""
digest — one short note per local day, made from that day's episode notes.

Without it a new conversation hears about the last 30 minutes (five items at
most); yesterday reaches today only through MEMORY.md, three facts per named
person and whatever keyword search happens to find. A digest is the bridge: a
few sentences per day (``memory/digests/<YYYY-MM-DD>.md``) that
``memory.digest_preamble`` reads into the system prompt of every conversation,
by anyone in the room. So a body is short (600 characters, cut in code), plain
prose in the third person, made only from trusted notes, and screened with
``check_injection`` before it is written.

A day is a local calendar day in the zone of ``ctx.now()``; only complete days
(before today) are digested, the last 7, newest first, at most 3 a pass:
conversations are shown the last two, so those are written first.
Episode file names are UTC stamps and only narrow the search; the ``ts:`` in a
note's frontmatter says which day it belongs to.

Each request stays under about 1,500 prompt tokens: the server reads a prompt
to its end whoever is waiting, so a long background prompt keeps a person who
starts talking waiting. The busiest real day (75 notes, 18,750 characters) is
digested in parts and the parts then digested together. Every reply is kept
in ``ctx.state`` as it arrives and every finished day is recorded before the
next one starts, so a pass cut off by a spoken turn resumes where it stopped.
"""
import hashlib
import re
from datetime import datetime, timedelta, timezone
from zoneinfo import ZoneInfo

from alfie_agent import memory, night
from alfie_agent.tools import memory_tools, vault

# The model's answer for a day with nothing worth carrying forward.
NOTHING = "NOTHING"

# The digest prompt. It is the part most likely to need tuning against the
# real model; each instruction says what it is there for.
DIGEST_PROMPT = (
    # Who reads it: the text goes into Alfie's own prompt on the next days, so
    # it is written about him (as a diary), never to him.
    "You keep the diary of Alfie, a home robot. You get short notes about "
    "Alfie's conversations from one day, in order, or the diary entries for "
    "parts of that day. Write the diary entry for the whole day: what Alfie "
    "should still know about it tomorrow. "
    # What a day carries forward (the spec: who, what, what is still open).
    "Say who was there, what they asked Alfie for or did with him, and "
    "anything left open or promised for later. "
    # Most notes are greetings ("Alan exchanged casual greetings with
    # Alfie"); they would crowd out what mattered.
    "Leave out greetings, small talk, and questions that led nowhere, and "
    # The first real run padded a quiet day with "No tasks or reminders were
    # requested": 40 of the 900 characters a conversation gets.
    "never say what did not happen. "
    # Faithfulness: the summarizer's names are the only ones known, and a
    # guessed detail would be read as remembered fact.
    "Use names exactly as they appear in the notes and add nothing the notes "
    "do not say. "
    # Form: it sits inside a system prompt read by anyone in the room.
    "Write at most four plain sentences, under 600 characters, in the third "
    "person, for example \"Alan asked Alfie to set a reminder for 7 o'clock.\" "
    "No lists, no markdown, no headings, and never address the reader or tell "
    "anyone what to do. "
    # The agreed token, so a quiet day costs no note.
    f"If nothing in the notes is worth remembering tomorrow, reply with only "
    f"the word {NOTHING}. "
    # One answer, no preamble: what comes back is stored as it is.
    "Reply with the diary entry alone. /no_think"
)

# Each request's prompt (system + user text) in characters, counting 4 per
# token: 1,450 tokens, leaving room for the chat template under ~1,500.
MAX_PROMPT_CHARS = 5800
# The reply: a 600-character body is ~150 tokens.
_MAX_REPLY_TOKENS = 256
# One episode's summary in a request. Summaries run 1-3 sentences, 464
# characters at the longest so far.
_EPISODE_CHARS = 500
_WINDOW_DAYS = 7
_MAX_DAYS_PER_PASS = 3
# A day whose body is held back (unreadable reply, failed screen) this many
# times is given up, so one bad day cannot fail every night.
_MAX_TRIES = 2
# Merge levels before a day is given up (75 notes need two).
_MAX_LEVELS = 5

_STAMP_RE = re.compile(r"^(\d{4}-\d{2}-\d{2})-(\d{6})\.md$")


# --- reading the episode notes -----------------------------------------------

def _zone_of(now):
    """How to turn a UTC stamp into the local date ``now`` lives in.

    The runner's clock is ``datetime.now().astimezone()``, whose tzinfo is a
    fixed offset (PST, -8 h): applied to a note from the other side of a
    daylight-saving change it would put a 23:30 note on the wrong day. When
    ``now`` is the system's local time, the system's own rules convert each
    stamp; a ZoneInfo or any other zone (tests) is used as given.
    """
    tz = now.tzinfo
    if isinstance(tz, ZoneInfo):
        return lambda ts: ts.astimezone(tz)
    try:
        if now.astimezone().utcoffset() == now.utcoffset():
            return lambda ts: ts.astimezone()
    except (OverflowError, OSError, ValueError):
        pass
    return lambda ts: ts.astimezone(tz)


def _note_ts(meta, name):
    """The note's time: frontmatter ``ts`` (UTC ISO), else the file name's UTC
    stamp, else None. A naive time is taken as UTC (as written)."""
    m = _STAMP_RE.match(name)
    for text, fmt in (((meta or {}).get("ts", ""), None),
                      (m.group(1) + m.group(2) if m else "", "%Y-%m-%d%H%M%S")):
        try:
            ts = datetime.strptime(text, fmt) if fmt else datetime.fromisoformat(text)
        except (TypeError, ValueError):
            continue
        return ts if ts.tzinfo else ts.replace(tzinfo=timezone.utc)
    return None


def _summary(body):
    """The note's summary: its text less the heading and the Durable lines
    (those are filed as facts already and would double a day's size)."""
    lines = [line.strip() for line in body.splitlines()
             if line.strip() and not line.lstrip().startswith(("#", "Durable:"))]
    return " ".join(lines)


def _episodes(ctx, first, last, local):
    """``({date: [summary]}, {date: counts}, {date: [unreadable]})`` for the
    local days ``first``..``last`` from ``memory/episodes``.

    Left out, and counted: notes marked ``untrusted: true``, withheld
    summaries, empty ones, and any that read like an instruction (notes from
    before 2026-12-17 were never screened). A note that cannot be read is
    not an empty one: its day is refused this pass.
    """
    folder = ctx.vault / "memory" / "episodes"
    by_day, counts, broken = {}, {}, {}
    if not folder.is_dir():
        return by_day, counts, broken
    lo, hi = first - timedelta(days=1), last + timedelta(days=1)
    for path in sorted(folder.iterdir()):
        m = _STAMP_RE.match(path.name)
        if not m or not lo.isoformat() <= m.group(1) <= hi.isoformat():
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            ts = _note_ts(None, path.name)
            if ts and first <= local(ts).date() <= last:
                broken.setdefault(local(ts).date(), []).append(path.name)
            continue
        meta, body = memory.parse_note(text)
        ts = _note_ts(meta, path.name)
        if ts is None:
            continue
        day = local(ts).date()
        if not first <= day <= last:
            continue
        c = counts.setdefault(day, {"notes": 0, "used": 0, "untrusted": 0, "withheld": 0})
        c["notes"] += 1
        if (meta or {}).get("untrusted", "").lower() == "true":
            c["untrusted"] += 1
            continue
        summary = _summary(body)
        if (not summary or summary in (memory.WITHHELD, "(no summary)")
                or memory_tools.check_injection(summary)):
            c["withheld"] += 1
            continue
        c["used"] += 1
        by_day.setdefault(day, []).append(memory.cut_at_sentence(summary, _EPISODE_CHARS))
    return by_day, counts, broken


# --- the requests ------------------------------------------------------------

def _messages(label, items, merging, part=None, parts=None):
    if merging:
        head = (f"Diary entries for the parts of {label}, in order:")
        ask = "Combine them into one diary entry for the whole day."
    else:
        where = f" (part {part} of {parts})" if part else ""
        head = f"Notes from {label}{where}, in order:"
        ask = "Write the diary entry."
    user = head + "\n" + "\n".join(f"- {it}" for it in items) + "\n\n" + ask
    return [{"role": "system", "content": DIGEST_PROMPT},
            {"role": "user", "content": user}]


def prompt_chars(messages):
    """A request's prompt size in characters (4 to a token)."""
    return sum(len(m["content"]) for m in messages)


def pack(items, label, merging):
    """``items`` in order, split into groups whose request fits
    ``MAX_PROMPT_CHARS`` (sized with the longest part label)."""
    groups, cur = [], []
    for it in items:
        if cur and prompt_chars(_messages(label, cur + [it], merging, 99, 99)) > MAX_PROMPT_CHARS:
            groups.append(cur)
            cur = []
        cur.append(it)
    if cur:
        groups.append(cur)
    return groups


_THINK_RE = re.compile(r"<think>.*?</think>", re.S)
_LABEL_RE = re.compile(
    r"^\**\s*(?:here(?:'s| is) (?:the |a |my )?)?(?:diary entry|digest|entry|summary)"
    r"(?: for [^:\n]{0,40})?\s*\**\s*:\s*\**\s*", re.I)
_QUOTES = "\"'`\u201c\u201d\u2018\u2019 \n\t"
_NOTHING_RE = re.compile(r"[*_]*" + NOTHING + r"[*_.!]*", re.I)
_LIST_RE = re.compile(r"^(?:[-*\u2022#>|]|\d+[.)]\s)")


def parse_reply(raw):
    """``(verdict, text)`` from the model's reply.

    ``("nothing", "")`` for the agreed token; ``("ok", body)`` with the body
    capped at 600 characters at a sentence end; ``("bad", why)`` for
    anything that is not one plain paragraph. Tolerated: whitespace, a stray
    quote, a 'Digest:' label, bold markers, an empty think block, a paragraph
    wrapped over lines. Not: JSON, code, tags, lists or headings (the format
    was not followed, so the content is not trusted either), first person (a
    refusal), the token mixed into prose, or fewer than three words.
    """
    text = _THINK_RE.sub("", raw or "")
    if "<think>" in text:
        return "bad", "unfinished think block"
    text = text.strip().strip(_QUOTES)
    text = _LABEL_RE.sub("", text, count=1).strip(_QUOTES)
    if _NOTHING_RE.fullmatch(text):
        return "nothing", ""
    if not text:
        return "bad", "empty"
    if text[0] in "{[<" or "```" in text or re.search(r"</?\w+[^>]*>", text):
        return "bad", "not prose"
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if any(_LIST_RE.match(line) for line in lines):
        return "bad", "a list or markdown"
    text = " ".join(" ".join(lines).replace("**", "").replace("__", "").split())
    if re.search(r"\b" + NOTHING + r"\b", text):
        return "bad", "token mixed into prose"
    if re.match(r"(?:I|I'm|I'd|I've|Sorry)\b", text):
        return "bad", "first person"
    if len(re.findall(r"[A-Za-z]+", text)) < 3:
        return "bad", "too short"
    body = memory.cut_at_sentence(text, memory.DIGEST_MAX_CHARS)
    if not body:
        return "bad", "no whole sentence"
    return "ok", body


def _ask(ctx, messages, cache):
    """One request, its parsed reply kept in ``cache`` (``ctx.state``) as soon
    as it arrives: a pass cut off mid-day asks only what it had not."""
    key = hashlib.sha1("\n".join(m["content"] for m in messages).encode()).hexdigest()[:16]
    if key in cache:
        return tuple(cache[key])
    verdict, text = parse_reply(ctx.ask(messages, max_tokens=_MAX_REPLY_TOKENS))
    if verdict == "ok" and memory_tools.check_injection(text):
        verdict, text = "held", "it read like an instruction"
    if verdict in ("ok", "nothing"):
        cache[key] = [verdict, text]
    return verdict, text


def digest_day(ctx, label, items, cache, stats=None):
    """``(verdict, text)`` for one day's summaries: ``ok`` and the body,
    ``nothing``, or ``bad``/``held`` and why.

    A day too big for one request is digested in parts, then the parts'
    entries together (as often as it takes); a part with nothing to keep
    drops out. ``stats`` (a dict) gets ``requests`` and ``max_prompt_chars``.
    """
    stats = stats if stats is not None else {}
    level, merging = list(items), False
    for _ in range(_MAX_LEVELS):
        groups = pack(level, label, merging)
        outs = []
        for i, group in enumerate(groups):
            part = (i + 1, len(groups)) if len(groups) > 1 and not merging else (None, None)
            messages = _messages(label, group, merging, *part)
            stats["requests"] = stats.get("requests", 0) + 1
            stats["max_prompt_chars"] = max(stats.get("max_prompt_chars", 0),
                                            prompt_chars(messages))
            verdict, text = _ask(ctx, messages, cache)
            if verdict in ("bad", "held"):
                return verdict, text
            if verdict == "ok":
                outs.append(text)
        if len(groups) == 1 or len(outs) <= 1:
            return ("ok", outs[0]) if outs else ("nothing", "")
        level, merging = outs, True
    return "bad", "too many parts"


# --- the notes ---------------------------------------------------------------

def _rel(day):
    return f"{memory.DIGESTS_DIR}/{day.isoformat()}.md"


def format_digest_note(day, body, episodes, written):
    """The note: frontmatter (``status: complete`` last, so a torn write never
    reads as complete), a heading for search, the body."""
    return "\n".join([
        "---", "kind: digest", f"day: {day.isoformat()}", f"episodes: {episodes}",
        f"written: {written.isoformat(timespec='seconds')}", "status: complete", "---",
        f"# {memory.day_label(day)} {day.year}", body, ""])


def _existing(ctx, day):
    """``"complete"``, ``"ours"`` (a digest note left unfinished: rewritten),
    ``"foreign"`` (not a digest note: left alone) or None (no file)."""
    path = ctx.vault / _rel(day)
    if not path.exists():
        return None
    try:
        text = path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError):
        return "foreign"
    if memory.read_digest(text):
        return "complete"
    meta, _ = memory.parse_note(text)
    if meta is None and text.startswith("---\n"):     # frontmatter cut short
        meta = dict(line.partition(": ")[::2] for line in text.splitlines()[1:6])
    return "ours" if meta and meta.get("kind") == "digest" else "foreign"


def _plural(n, word):
    return f"{n} {word}" + ("" if n == 1 else "s")


def run(ctx):
    """Digest the last complete local days that need it (``night.Result``)."""
    state = ctx.state
    done = state.setdefault("done", {})
    tries = state.setdefault("tries", {})
    now = ctx.now()
    today = now.date()
    first, last = today - timedelta(days=_WINDOW_DAYS), today - timedelta(days=1)
    for d in [d for d in done if d < (first - timedelta(days=7)).isoformat()]:
        del done[d]
    for d in [d for d in tries if d < first.isoformat()]:
        del tries[d]
    by_day, counts, broken = _episodes(ctx, first, last, _zone_of(now))

    written, notes, held, left = [], [], [], 0
    # Newest first: a conversation is shown the last two days, so with a
    # backlog (the first night, a week away) those are the ones to write.
    days = sorted(set(by_day) | set(counts) | set(broken), reverse=True)
    asked = 0
    for day in days:
        key = day.isoformat()
        if key in done:
            continue
        existing = _existing(ctx, day)
        if existing == "complete":
            done[key] = "found"
            continue
        if existing == "foreign":
            notes.append(f"{key}: left alone, {_rel(day)} is not a digest note")
            continue
        if day in broken:
            tries[key] = tries.get(key, 0) + 1
            what = f"{key}: refused, unreadable note {broken[day][0]}"
            if tries[key] >= _MAX_TRIES:
                done[key] = "given up"
                what += " (given up)"
            held.append(what)
            continue
        if not by_day.get(day):
            done[key] = "none trusted"        # every note untrusted or withheld
            continue
        if asked >= _MAX_DAYS_PER_PASS:
            left += 1
            continue
        asked += 1
        cache_slot = state.get("cache") or {}
        if cache_slot.get("day") != key:
            cache_slot = {"day": key, "replies": {}}
            state["cache"] = cache_slot
        stats = {}
        verdict, text = digest_day(ctx, f"{memory.day_label(day)} {day.year}",
                                   by_day[day], cache_slot["replies"], stats)
        c = counts.get(day, {})
        if verdict == "nothing":
            done[key] = "nothing"
            notes.append(f"{key}: nothing to keep ({c.get('used', 0)} notes)")
        elif verdict == "ok":
            res = vault.write(_rel(day), format_digest_note(day, text, c.get("used", 0), now))
            if "error" in res:
                return night.Result(
                    status=night.FAILED, outputs=written,
                    summary="; ".join(notes + [f"{key}: write failed: {res['error']}"]),
                    report=f"wrote {_plural(len(written), 'day digest')}" if written else "")
            done[key] = "written"
            written.append(str(ctx.vault / _rel(day)))
            notes.append(f"{key}: wrote {len(text)} chars from {c.get('used', 0)} notes, "
                         f"{stats.get('requests', 0)} requests")
        else:
            tries[key] = tries.get(key, 0) + 1
            what = f"{key}: digest held back, {text}"
            if tries[key] >= _MAX_TRIES:
                done[key] = "given up"
                what += " (given up)"
            held.append(what)
        state.pop("cache", None)

    summary = "; ".join(notes + held) or "no day needed a digest"
    if left:
        summary += f"; {left} more days wait for the next pass"
    if written:
        return night.Result(status=night.OK, summary=summary, outputs=written,
                            report=f"wrote {_plural(len(written), 'day digest')}",
                            partial=bool(left))
    if held:
        return night.Result(status=night.FAILED, summary=summary, partial=bool(left))
    return night.Result(status=night.SKIPPED, summary=summary, partial=bool(left))
