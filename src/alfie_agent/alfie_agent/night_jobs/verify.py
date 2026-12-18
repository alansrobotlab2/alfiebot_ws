"""
verify — the night job that gives each proposed retirement a second look.

On the hand-labelled gold set (171 real facts, 2026-12-17) the consolidation's
choice of which fact to retire was right 92 % of the time (68 of 74), but the
reason it gave matched the label only 60 %, and all six wrong calls named a
survivor B that does not say what the retired fact A says. This job asks the
model again about one item, alone, with short questions of one line each
(measured on the real model 2026-12-18: what they let through was right 33
times of 35; a three-line "what does each say" form made the model find a
difference every time and never answer SAME, so it was dropped). When the
pair question turns the judge down, the fact is asked about on its own: the
judge often had the right fact for the wrong reason.

Which items: pending ``expire`` items for restated, superseded or not_durable
that the model proposed (``basis != "same_claim"``: the model-less pass needs
no second opinion), not yet looked at, or looked at with an unclear answer
fewer than ``MAX_TRIES`` times; every proposal file, oldest first, in file
order; at most ``night_verify_max_requests`` requests a pass (an item started
within it may take its remaining requests beyond it), the rest wait. An item
that no longer describes the vault (its fact retired or reworded, its
survivor gone) is skipped, not stamped: apply refuses it, and consolidate
proposes again.

The flow for one item (``check``; 1 to 3 requests):

  1. superseded: ``SUPERSEDED_PROMPT``. REPLACED -> agree (superseded).
     BOTH -> 2.
  2. restated, or superseded that got BOTH: ``RESTATED_PROMPT``.
     SAME -> ``claims.agreed_why``: a veto -> 4. Else, when A holds more than
     ``claims.AUTO_MAX_EXTRA`` content words B lacks (``too_much_extra``) ->
     3; else agree (restated).
     MERGE: <sentence> -> ``claims.merge_why`` passes -> a merge item; else 4.
     DIFFERENT -> 4.
  3. ``MERGE_WRITE_PROMPT``: one sentence for both. ``merge_why`` passes ->
     a merge item; NONE or refused -> disagree, both kept (not 4: the model
     called A the same thing as B, which stays).
  4. ``NOT_DURABLE_PROMPT`` about A alone. PASSING -> agree (not_durable; the
     judge's reason and survivor kept as ``verify.was_reason`` /
     ``verify.was_by``); LASTING -> disagree.
  5. not_durable: ``NOT_DURABLE_PROMPT`` only.

A reply that fits no form at any step makes the item ``unclear``: nothing is
written but its ``verify`` (with ``tries``), and a later pass asks it again
from step 1.

The verdict goes on the item as ``verify`` (``proposals``'s module docstring
and the README give the fields), written once the item's questions are done,
under the proposals lock, and only while the item is still pending: a
person's decision made meanwhile, even between its requests, wins. A pause
between two requests writes nothing; the next pass asks the item again from
step 1. In ``armed`` mode a ``disagree`` also closes the item (``status:
rejected``, ``decided_by: verify``), and the pass first closes the pending
items an earlier ``plan`` pass stamped ``disagree``. A merge closes the item
in either mode and appends the merge item in the same write. It reads the
vault and writes proposal files only; it never changes a fact.

``check(item, ask)`` is the questions and the rules without any file, for the
eval (``eval/consolidate_eval.py --verify``) and the tests.
"""
import re
from datetime import datetime

from alfie_agent import claims, night, night_store
from alfie_agent.night_jobs import consolidate, proposals
from alfie_agent.tools import facts

REASONS = ("restated", "superseded", "not_durable")
# The two reasons whose item names the fact that stays.
PAIRED = ("restated", "superseded")
# An unclear answer is asked once more on a later pass, then left to a person.
MAX_TRIES = 2
# The ``answer`` kept on the item: the first reply's first line, cut.
ANSWER_CHARS = 200
# What a request may hold (system + user text): the consolidation's packing
# limit, below the night's ceiling with room for the chat template. Two facts
# and a short prompt are far below it; only a fact too long for consolidate's
# own requests can reach it, and such an item is not asked.
MAX_PROMPT_CHARS = consolidate.MAX_PROMPT_CHARS
# Reply budgets: a merge sentence (at most claims.MERGE_MAX_CHARS, about 80
# tokens) and an empty think block; one word otherwise.
_MERGE_REPLY_TOKENS = 120
_WORD_REPLY_TOKENS = 16

# The opening every question shares: what the facts are and where they came from.
_FACTS_ARE = (
    # Who keeps the facts and what they are for, so the model reads them as a
    # memory about one subject, not as a text to grade.
    "Alfie, a home robot, keeps facts about the people and things in his home "
    "to use in later conversations. "
)
_MISHEARD = (
    # The speech recognizer misspells names ("Rontosaurus" for Brontosaurus):
    # a spelling is not a difference.
    "The facts were heard through a speech recognizer that misspells names "
    "and words: a word that sounds the same counts as the same word. "
)

# Restated: does B say everything A says? All six wrong calls on the gold set
# fail exactly this.
RESTATED_PROMPT = (
    _FACTS_ARE
    # The input.
    + "You get two facts he has on file about one person or thing, A and B, "
    "each with the date it was learned. "
    # The one question, and why it is asked: A goes if the answer is yes.
    "A is about to be retired because B is thought to say the same thing. "
    "Check whether B says everything A says. "
    + _MISHEARD
    # The answer that lets A go.
    + "Answer SAME when B says everything A says, so nothing is lost if A is "
    "retired. "
    # The merge: the same thing, with a detail A has and B lacks.
    "Answer MERGE when A and B are about the same thing, both can be true, "
    "and A says something B does not: then write one sentence that says "
    "everything A and B say. "
    # claims.merge_why refuses a sentence with a word neither fact has, or a
    # word of theirs changed in form ("interacts" for "interacting"), or one
    # left out: said plainly, or the merges fail on wording.
    "Build that sentence only from the words of A and B, each written exactly "
    "as it is there, joined with words such as and, with or who. Leave out no "
    "word of either and add no word or idea of your own. "
    # The word check cannot tell a merge from two different things joined by
    # "and" ("is in the lounge" and "is in the office"): only this can.
    "Answer DIFFERENT when A and B are about different things, such as two "
    "places, two favourites or two people, or cannot both be true: those are "
    "never one sentence joined by and. "
    # The safe answer keeps both facts.
    "When in doubt, answer DIFFERENT. "
    # The answer form the parser checks.
    "Reply with one line only: SAME, DIFFERENT, or MERGE: <the sentence>. /no_think"
)

# Superseded: does the newer B show A has stopped being true?
SUPERSEDED_PROMPT = (
    _FACTS_ARE
    # The input.
    + "You get two facts he has on file about one person or thing, A and B, "
    "each with the date it was learned; B is the newer. "
    # The one question, and why it is asked.
    "A is about to be retired because B is thought to show that A is no "
    "longer true. Check that. "
    + _MISHEARD
    # The answer that lets A go.
    + "Answer REPLACED when B shows that A has stopped being true: A was true "
    "once, and B says what is true now. "
    # The first real run retired "left hand is stuck open" for a list of
    # gestures: two facts that are both true, or about different things.
    "Answer BOTH when A and B can both be true at the same time, or B is "
    "about something else. "
    # The safe answer keeps A.
    "When in doubt, answer BOTH. "
    # The answer form the parser checks.
    "Reply with one word only: REPLACED or BOTH. /no_think"
)

# Not durable: a passing moment, or worth knowing later?
NOT_DURABLE_PROMPT = (
    _FACTS_ARE
    # The input.
    + "You get one fact he has on file about one person or thing, with the "
    "date it was learned. "
    # The one question, and why it is asked.
    "It is about to be retired because it was thought to be true only for a "
    "moment. Check that. "
    + _MISHEARD
    # The answer that lets it go, with the kinds of passing moment the
    # summarizer files most (two thirds of what should be retired).
    + "Answer PASSING when it was true only for a moment and is not worth "
    "knowing a month from now: where someone was, who was present, what was "
    "asked, a reading, a greeting. "
    # What is worth keeping, so a durable fact about a moment is not lost.
    "Answer LASTING when it is still worth knowing a month from now: who "
    "someone is, what they like, own or do, a plan, how something works. "
    # The safe answer keeps the fact.
    "When in doubt, answer LASTING. "
    # The answer form the parser checks.
    "Reply with one word only: PASSING or LASTING. /no_think"
)

# reason -> (system prompt, the answer that agrees, the answer that keeps,
# why a keep answer keeps, reply budget). Restated also takes MERGE.
QUESTIONS = {
    "restated": (RESTATED_PROMPT, "SAME", "DIFFERENT",
                 "the second look: they are about different things", _MERGE_REPLY_TOKENS),
    "superseded": (SUPERSEDED_PROMPT, "REPLACED", "BOTH",
                   "the second look: both can be true", _WORD_REPLY_TOKENS),
    "not_durable": (NOT_DURABLE_PROMPT, "PASSING", "LASTING",
                    "the second look: worth knowing later", _WORD_REPLY_TOKENS),
}

# Step 3, asked only when the model said SAME but A holds detail B lacks:
# retiring A would lose it, and the restated question's own MERGE was seldom
# chosen. Merges the guard passed were sometimes one claim said twice.
MERGE_WRITE_PROMPT = (
    _FACTS_ARE
    # The input.
    + "You get two facts he has on file about one person or thing, A and B. "
    # Why it is asked: one fact should stand for both, and A's details must
    # not be lost.
    "They are about the same thing, but A has details B lacks. Write one "
    "sentence that says everything A and B say. "
    # claims.merge_why refuses a word neither fact has, a word left out, or a
    # word whose form changed: said plainly, with an example of a form.
    "Build it only from the words of A and B, each written exactly as it is "
    "there (if a fact says 'likes', write 'likes', not 'liked'), joined with "
    "words such as and, with or who. "
    # ... and a sentence that repeats itself.
    "Leave out nothing, add nothing of your own, and do not say anything twice. "
    # A made-up example of the form.
    "For example, A 'Sam likes tea and old maps.' and B 'Sam likes tea and "
    "jazz.' give: Sam likes tea and old maps and jazz. "
    # The answer form; NONE so a pair that cannot be one sentence is not forced.
    "Reply with the sentence only. If it cannot be done, reply with only the "
    "word NONE. /no_think"
)
MERGE = "MERGE"
WRITE = "write"
NONE = "NONE"
TOO_LONG = "not asked: too long for one request"
UNCLEAR = "the reply fit no answer form"
FULLER = "SAME, but every word of B is in A and A says more: retiring A would lose it"
LASTING_WHY = QUESTIONS["not_durable"][3]

_MERGE_RE = re.compile(r"^merge\b\s*[:\-\u2013\u2014]?\s*(.*)$", re.I)
_LEAD_RE = re.compile(r"^(?:answer|sentence)\s*[:\-]\s*", re.I)
_TRIM = "\"'`*_\u201c\u201d\u2018\u2019 "


def _norm(text):
    return " ".join(str(text or "").split())


def _date(value):
    """The day a fact was learned, as the question shows it."""
    if isinstance(value, datetime):
        dt = value
    else:
        try:
            dt = datetime.fromisoformat(str(value or ""))
        except ValueError:
            return "date unknown"
    return dt.date().isoformat()


def _iso(t):
    return t.isoformat(timespec="seconds")


def _handle(category, fact_id):
    return f"{facts.normalize_category(category)}/{fact_id}"


# --- the questions ------------------------------------------------------------

def messages(item, dates=None, question=None):
    """``(messages, max_tokens)`` of one question about an ``expire`` item.

    ``question``: restated, superseded, not_durable (the item's own reason
    when None) or ``WRITE`` (step 3). ``dates``: ``(learned, by_learned)``,
    the two facts' ``created_at`` (None when not known). Raises
    ``ValueError`` for an item no question fits.
    """
    reason = item.get("reason")
    if item.get("kind") != "expire" or reason not in QUESTIONS:
        raise ValueError(f"no second look for a {item.get('kind')} item for {reason!r}")
    question = question or reason
    learned, by_learned = dates or (None, None)
    entity = item.get("entity") or "someone"
    fact = _norm(item.get("fact"))
    if question == WRITE:
        user = (f"Facts about {entity}:\nA {fact}\nB {_norm(item.get('by_fact'))}\n\n"
                "Write one sentence for both.")
        return ([{"role": "system", "content": MERGE_WRITE_PROMPT},
                 {"role": "user", "content": user}], _MERGE_REPLY_TOKENS)
    system, _, _, _, budget = QUESTIONS[question]
    if question == "not_durable":
        user = (f"A fact about {entity}, learned {_date(learned)}:\n{fact}\n\n"
                "Is it passing or lasting?")
    else:
        asked = ("Does B say everything A says?" if question == "restated"
                 else "Does B show that A is no longer true?")
        user = (f"Facts about {entity}:\nA ({_date(learned)}) {fact}\n"
                f"B ({_date(by_learned)}) {_norm(item.get('by_fact'))}\n\n{asked}")
    return [{"role": "system", "content": system}, {"role": "user", "content": user}], budget


def _lines(raw):
    text = consolidate._strip_think(raw)
    return [x.strip() for x in (text or "").splitlines() if x.strip()]


def parse_reply(question, raw):
    """``(answer, sentence, line)`` from a reply to one question.

    ``answer`` is one of that question's words (or ``MERGE`` for restated,
    with its ``sentence``), None when the reply fits no form. Tolerated: case,
    quotes, bold, a trailing period, "Answer:", a think block, the merge
    sentence on the line after a bare "MERGE:". Only the first line counts.
    ``line`` is that line, for the record.
    """
    _, agree, keep, _, _ = QUESTIONS[question]
    lines = _lines(raw)
    if not lines:
        return None, None, ""
    line = lines[0]
    s = _LEAD_RE.sub("", line.strip(_TRIM)).strip(_TRIM)
    if question == "restated":
        m = _MERGE_RE.match(s)
        if m:
            sentence = m.group(1).strip(_TRIM) or (lines[1].strip(_TRIM) if len(lines) > 1
                                                   else "")
            sentence = _norm(sentence)
            return (MERGE, sentence, line) if sentence else (None, None, line)
    word = s.rstrip(".!").strip(_TRIM).upper()
    return (word, None, line) if word in (agree, keep) else (None, None, line)


def parse_written(raw):
    """``(sentence or None, line)`` from a reply to the merge-writing question.

    The sentence is None for NONE and '' when the reply is empty. A "MERGE:"
    or "Sentence:" lead and quotes are dropped; only the first line counts.
    """
    lines = _lines(raw)
    if not lines:
        return "", ""
    line = lines[0]
    s = _LEAD_RE.sub("", line.strip(_TRIM)).strip(_TRIM)
    m = _MERGE_RE.match(s)
    if m:
        s = m.group(1).strip(_TRIM)
    if s.rstrip(".!").strip(_TRIM).upper() == NONE:
        return None, line
    return _norm(s), line


def _lost(item):
    """Say what retiring A for B would lose, '' for little.

    '' when it is at most ``claims.AUTO_MAX_EXTRA`` content words, else
    "A holds N words B lacks (...)".
    """
    note = claims.too_much_extra(item.get("entity") or "", item.get("fact") or "",
                                 item.get("by_fact") or "")
    return "A " + note.split(";")[0].replace("its survivor", "B") if note else ""


def check(item, ask, *, dates=None, now=None):
    """The second look at one ``expire`` item; no file is read or written.

    ``ask(messages, max_tokens=...) -> str``, as ``night.Ctx.ask``; 1 to 3
    requests. ``dates``: the two facts' ``created_at`` (``messages``).
    ``now``: the time stamped as ``at`` (local time when None). Returns the
    ``verify`` field's content: ``verdict`` (agree, disagree, merge,
    unclear), ``answer`` (the first reply's first line), ``why``, ``at``,
    ``tries``, ``said`` (each step's answer, "BOTH / SAME / PASSING"); for
    an agree ``reason`` (the reason agreed on) and, when that is not the
    judge's, ``was_reason`` (and ``was_by`` when the survivor is dropped);
    ``solo_answer`` when step 4 was asked. Also, not for the item: ``steps``
    (``[(question, answer)]``), ``tried`` (every merge sentence and the
    guard's note, ``[{"step", "text", "why"}]``) and, for a merge, ``text``.
    An item too long to ask is unclear at ``MAX_TRIES`` without a request.
    The runner's exceptions from ``ask`` go up.
    """
    now = now or datetime.now().astimezone()
    reason = item.get("reason")
    out = {"verdict": "unclear", "answer": "", "why": UNCLEAR, "at": _iso(now),
           "tries": int((item.get("verify") or {}).get("tries") or 0) + 1, "said": "",
           "steps": [], "tried": []}
    if night.prompt_chars(messages(item, dates)[0]) > MAX_PROMPT_CHARS:
        return dict(out, why=TOO_LONG, tries=max(out["tries"], MAX_TRIES))

    def asked(question):
        msgs, budget = messages(item, dates, question)
        raw = ask(msgs, max_tokens=budget)
        if not out["steps"]:
            out["answer"] = (_lines(raw) or [""])[0][:ANSWER_CHARS]
        return raw

    def said(question, word):
        out["steps"].append((question, word or "?"))
        out["said"] = " / ".join(w for _, w in out["steps"])

    def agree(agreed):
        out.update(verdict="agree", why="", reason=agreed)
        if agreed != reason:
            out["was_reason"] = reason
            if agreed == "not_durable":
                out["was_by"] = item.get("by")
        return out

    def solo(why):
        raw = asked("not_durable")
        word = parse_reply("not_durable", raw)[0]
        said("not_durable", word)
        if reason != "not_durable":
            out["solo_answer"] = (_lines(raw) or [""])[0][:ANSWER_CHARS]
        if word == "PASSING":
            return agree("not_durable")
        if word == "LASTING":
            return dict(out, verdict="disagree",
                        why=f"{why}; and A is worth knowing later" if why else LASTING_WHY)
        return dict(out, verdict="unclear", why=UNCLEAR)

    if reason == "not_durable":
        return solo("")
    if reason == "superseded":
        word = parse_reply("superseded", asked("superseded"))[0]
        said("superseded", word)
        if word == "REPLACED":
            veto = claims.agreed_why("superseded", item.get("fact") or "",
                                     item.get("by_fact") or "")
            return agree("superseded") if not veto else solo(veto)
        if word != "BOTH":
            return out
    word, sentence, _ = parse_reply("restated", asked("restated"))
    said("restated", word)
    if word == "DIFFERENT":
        return solo(QUESTIONS["restated"][3])
    if word == MERGE:
        why = claims.merge_why(item.get("entity") or "", item.get("fact") or "",
                               item.get("by_fact") or "", sentence)
        out["tried"].append({"step": "restated", "text": sentence, "why": why})
        if not why:
            return dict(out, verdict="merge", why="", text=sentence)
        return solo(f"the merge was refused: {why}")
    if word != "SAME":
        return out
    veto = claims.agreed_why("restated", item.get("fact") or "", item.get("by_fact") or "")
    if veto:
        return solo(f"SAME, but {veto}")
    if claims.claim_words(item.get("by_fact") or "") < claims.claim_words(item.get("fact") or ""):
        # The model said SAME for "plays the cello in a city orchestra" beside
        # "plays the cello" (a probe, 2026-12-18): two words are under the
        # lost-words limit, and they are the point. The judge never proposes
        # this way round (claims.stands_for) and apply refuses it; so does this.
        return dict(out, verdict="disagree", why=FULLER)
    lost = _lost(item)
    if not lost:
        return agree("restated")
    sentence, _ = parse_written(asked(WRITE))
    said(WRITE, NONE if sentence is None else ("sentence" if sentence else ""))
    if sentence == "":
        return out
    if sentence is None:
        return dict(out, verdict="disagree", why=f"{lost}; the model wrote no sentence for both")
    why = claims.merge_why(item.get("entity") or "", item.get("fact") or "",
                           item.get("by_fact") or "", sentence)
    out["tried"].append({"step": WRITE, "text": sentence, "why": why})
    if not why:
        return dict(out, verdict="merge", why="", text=sentence)
    return dict(out, verdict="disagree", why=f"{lost}; no sentence for both passed: {why}")


def merge_item(item, text):
    """The ``merge`` item that replaces expire ``item`` (no id yet): the
    retired fact first, the survivor second, filed in the survivor's category."""
    by = str(item.get("by") or "")
    return {"kind": "merge", "auto": True, "entity": item.get("entity"),
            "sources": [{"handle": _handle(item.get("category"), item.get("fact_id")),
                         "fact": item.get("fact")},
                        {"handle": by, "fact": item.get("by_fact")}],
            "category": facts.normalize_category(by.partition("/")[0]),
            "text": text, "reason": "merged", "basis": "verify",
            "from_item": item.get("id"), "note": ""}


# --- which items -----------------------------------------------------------------

def wanted(item):
    """True for a pending item the second look should ask about."""
    if item.get("status") != "pending" or item.get("kind") != "expire":
        return False
    if item.get("reason") not in REASONS or item.get("basis") == "same_claim":
        return False
    seen = item.get("verify")
    if not isinstance(seen, dict):
        return True
    return seen.get("verdict") == "unclear" and int(seen.get("tries") or 0) < MAX_TRIES


def _active(entity, category, fact_id, text):
    """The fact's ``created_at`` (or '') when it is active with ``text``, else None."""
    try:
        f = facts.get(entity, category, fact_id)
    except facts.Unaddressable:
        return None
    if f is None or facts.retired(f) or not _norm(text) or _norm(f.get("fact")) != _norm(text):
        return None
    return f.get("created_at") or ""


def as_proposed(item):
    """``(learned, by_learned)`` when ``item`` still describes the vault (its
    fact active with the proposed text; for restated and superseded its
    survivor too, with ``by_fact``'s), else None. Read as apply reads it."""
    entity = item.get("entity")
    if not entity or not item.get("category") or not item.get("fact_id"):
        return None
    learned = _active(entity, item.get("category"), item.get("fact_id"), item.get("fact"))
    if learned is None:
        return None
    if item.get("reason") not in PAIRED:
        return learned, None
    cat, _, fid = str(item.get("by") or "").partition("/")
    if not cat or not fid:
        return None
    by_learned = _active(entity, cat, fid, item.get("by_fact"))
    return None if by_learned is None else (learned, by_learned)


# --- the job -----------------------------------------------------------------------

# What of ``check``'s result goes on the item.
_FIELDS = ("verdict", "answer", "why", "at", "tries", "said", "reason", "was_reason",
           "was_by", "solo_answer")


def _record(state_dir, name, item_id, result, armed):
    """Write one item's verdict, under the lock, if it is still pending.

    Returns the verdict written, or why nothing was ('decided': a person or
    apply got there first; 'gone')."""
    with proposals.transaction(state_dir, name) as doc:
        item = next((i for i in (doc or {}).get("items", []) if i.get("id") == item_id), None)
        if item is None:
            return "gone"
        if item.get("status") != "pending":
            return "decided"
        verdict = result["verdict"]
        field = {k: result[k] for k in _FIELDS if k in result}
        item["verify"] = field
        item["auto"] = verdict == "agree"
        if verdict == "agree" and result.get("reason") not in (None, item.get("reason")):
            item["reason"] = result["reason"]
            if result["reason"] == "not_durable":
                item["by"], item["by_fact"] = None, None
        if verdict == "merge":
            new, = proposals.add_items(doc, name, [merge_item(item, result["text"])])
            field["merge_item"] = new["id"]
        if verdict == "merge" or (verdict == "disagree" and armed):
            item["status"] = "rejected"
            item["decided_by"] = "verify"
        return verdict


def _close_earlier(state_dir, skip):
    """Armed: close the pending items an earlier plan pass stamped ``disagree``.
    Returns ``(closed, files written)``; files in ``skip`` (unreadable) are
    left alone."""
    closed, wrote = 0, []
    for name in proposals.names(state_dir):
        if name in skip:
            continue
        with proposals.transaction(state_dir, name) as doc:
            n = 0
            for item in (doc or {}).get("items", []):
                if (item.get("status") == "pending" and item.get("kind") == "expire"
                        and (item.get("verify") or {}).get("verdict") == "disagree"):
                    item["status"] = "rejected"
                    item["decided_by"] = "verify"
                    item["auto"] = False
                    n += 1
        if n:
            closed += n
            wrote.append(name)
    return closed, wrote


def _new_pass(night_):
    return {"night": night_, "requests": 0, "asked": [], "stale": [], "agree": 0,
            "disagree": 0, "merge": 0, "unclear": 0, "too_long": 0, "decided": 0,
            "closed": 0, "reasons": {}}


def _plural(n, word):
    return f"{n} {word}" + ("" if n == 1 else "s")


def run(ctx):
    """Give the proposed retirements their second look (``night.Result``).

    Changes no fact. ``ctx.state["pass"]`` keeps the pass's counts and the
    items it has asked about across a pause (``night.Paused``,
    ``Unavailable`` and ``OutOfTime`` go up with it saved); it belongs to one
    night and is dropped when the job returns.
    """
    sd = ctx.state_dir
    mode = ctx.config.get("night_consolidate_mode",
                          night_store.NIGHT_PARAMS["night_consolidate_mode"])
    armed = str(mode).strip().lower() == "armed"
    budget = int(ctx.config.get("night_verify_max_requests",
                                night_store.NIGHT_PARAMS["night_verify_max_requests"]))
    state = ctx.state
    p = state.get("pass")
    if not isinstance(p, dict) or p.get("night") != ctx.night:
        p = _new_pass(ctx.night)
        state["pass"] = p
    p.setdefault("reasons", {})
    wrote, notes = set(), []
    bad = proposals.corrupt(sd)
    if bad:
        notes.append(f"unreadable proposal files left alone: {', '.join(bad)}")
        ctx.log(f"WARNING verify: unreadable proposal files: {', '.join(bad)}")

    def ask(msgs, max_tokens):
        reply = ctx.ask(msgs, max_tokens=max_tokens)
        p["requests"] += 1          # once answered: a request cut off costs nothing
        return reply

    left = 0
    try:
        if armed:
            closed, files = _close_earlier(sd, set(bad))
            p["closed"] += closed
            wrote.update(files)
        for name, item in proposals.all_items(sd, status="pending", kind="expire"):
            item_id = item.get("id")
            if not wanted(item) or item_id in p["asked"]:
                continue
            if p["requests"] >= budget:
                left += 1
                continue
            dates = as_proposed(item)
            if dates is None:
                if item_id not in p["stale"]:
                    p["stale"].append(item_id)
                continue
            result = check(item, ask, dates=dates, now=ctx.now())
            p["asked"].append(item_id)
            done = _record(sd, name, item_id, result, armed)
            if done in ("decided", "gone"):
                p["decided"] += 1
                continue
            wrote.add(name)
            p[done] += 1
            if done == "agree":
                p["reasons"][result["reason"]] = p["reasons"].get(result["reason"], 0) + 1
            if result["why"] == TOO_LONG:
                p["too_long"] += 1
    except proposals.Corrupt as e:
        state.pop("pass", None)
        return night.Result(status=night.FAILED, summary=f"a proposal file cannot be read: {e}")
    state.pop("pass", None)

    parts = []
    if p["agree"]:
        parts.append(f"agreed on {p['agree']}")
    if p["disagree"]:
        parts.append(f"kept {p['disagree']} as they are")
    if p["merge"]:
        parts.append(f"merged {p['merge']}")
    report = ("second look: " + ", ".join(parts)) if parts else ""
    reasons = ", ".join(f"{n} {r}" for r, n in sorted(p["reasons"].items()))
    summary = (f"{_plural(p['requests'], 'request')}: agreed {p['agree']}"
               + (f" ({reasons})" if reasons else "")
               + f", disagreed {p['disagree']}"
               + (" (closed)" if armed else " (left for a person)")
               + f", merged {p['merge']}, unclear {p['unclear']}")
    if p["too_long"]:
        summary += f"; {_plural(p['too_long'], 'item')} too long to ask"
    if p["stale"]:
        summary += f"; {_plural(len(p['stale']), 'item')} no longer as proposed, skipped"
    if p["decided"]:
        summary += f"; {p['decided']} decided by a person meanwhile"
    if p["closed"]:
        summary += f"; closed {p['closed']} an earlier plan pass disagreed on"
    if left:
        summary += f"; budget spent, {_plural(left, 'item')} wait for the next pass"
    if notes:
        summary += "; " + "; ".join(notes)
    return night.Result(status=night.OK, summary=summary, report=report,
                        outputs=[str(proposals.directory(sd) / f"{n}.json")
                                 for n in sorted(wrote)],
                        partial=bool(left))
