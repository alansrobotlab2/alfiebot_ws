"""
consolidate — the night job that proposes which facts to retire.

No fact had ever been retired by 2026-12-17: someone's favourite dinosaur was on
file as "a Rontosaurus", "the Rontosaurus" and "the Brontosaurus" (the speech
recognizer heard it three ways; the last is right and newest), "Alfie's
cameras are broken" from October was still current long after they were
fixed, and "Alfie is located in the office" went stale within hours. The
per-turn prefetch offers three facts per person, so stale and repeated ones
crowd out the good ones.

This job only proposes (``night_jobs/proposals.py``); ``apply.py`` is the one
that changes facts. Per entity:

1. A model-less first pass: an older fact whose content words are all in a
   newer one that makes the same claim (``claims.subsumed``) is proposed as
   restated in favour of it, without asking.
2. The rest are grouped so likely repeats share a request (shared content
   words), at most ``MAX_FACTS`` facts and ``MAX_PROMPT_CHARS`` a request. A
   fact that shares no content word with any other fact of its entity is not
   sent: it cannot be restated or superseded by anything on file. Nor is a
   fact too long to fit a request with the prompt: alone it would be a
   request over the night's ceiling (``night.MAX_PROMPT_CHARS``), refused
   every night; the summary counts it.
3. The model names the facts it would not keep, one short line each
   (``F3 restated F7``); Python checks every line and decides. The model's
   answer is evidence, never a verdict: of a pair the model calls restated
   the one that says more stays (``claims.stands_for``), ``superseded``
   needs a newer fact, and chains resolve to one survivor.

Only the first pass's items are written ``auto`` (applied with nobody
involved when armed). Every item the model proposed is written ``auto:
false`` with ``basis: model``: the ``verify`` job gives it a second, narrow
look, and only an item both looks agree on is made automatic there
(``night_jobs/verify.py``). An item the second look closed holds only that
exact proposal: the judge may propose the same fact again for another reason
or another survivor, never the same one twice (``_open_items``).

The model is Qwen on the robot, one request at a time and shared with live
conversation, so a request stays under about 1,500 prompt tokens (the name
and MEMORY.md questions too: what does not fit is cut, or not asked) and its
answer is plain lines a regular expression checks (a 16-fact summary prompt
asking for JSON needed salvage code). Lines that do not parse are counted and
ignored.

After the facts, within the same budget: one question per candidate name in
``memory/entities.yaml`` (an ``alias`` item, and when facts are already filed
under the heard name a ``move_facts`` of them to the known name) and one over
``MEMORY.md`` (``memory_md`` items), all for a person to approve. An
unexpected error in either of these two is a note in the summary, not a
failed job: the fact proposals stand.

``ctx.state`` keeps the cursor: ``last_complete`` (when the last pass that got
through every touched entity started), ``consolidated`` (entity -> when it was
last judged through), ``progress`` (entity -> the facts judged so far this pass),
``names_asked`` and ``memory_hash``. Each request's items are appended to the
night's proposal file before the next request is sent.
"""
import hashlib
import math
import re
from collections import Counter
from datetime import datetime, timezone

from alfie_agent import claims, entities, night, night_store
from alfie_agent.night_jobs import proposals
from alfie_agent.tools import facts, memory_tools

# The model's answer when every fact stays.
NONE = "NONE"

# The consolidation prompt. It is the part most likely to need tuning against
# the real model (``judge_entity`` runs it without any files); each
# instruction says what it is there for.
CONSOLIDATE_PROMPT = (
    # The task, and that most facts stay: a short list invites the model to
    # find something wrong with every line.
    "You keep the memory of Alfie, a home robot, tidy. You get the facts Alfie "
    "has on file about one person or thing, oldest first. Each has a label "
    "(F1, F2, ...) and the date it was learned. Most facts should stay. Find "
    "only the facts Alfie should stop using. "
    # The three reasons, in the words the answer must use.
    "There are three reasons to retire a fact. "
    "restated: another fact says the same thing, perhaps in other words or "
    "with a name spelled differently by the speech recognizer; retire the one "
    "that says less. "
    "superseded: a newer fact shows it is no longer true. "
    "not_durable: it was only true for a moment and is not worth knowing next "
    "week, such as a greeting, where someone was standing, or a fault that was "
    "fixed at once. "
    # Newer wins: the dates are there for this, the model cannot know otherwise.
    "When two facts disagree, the newer one is right. "
    # Against over-retiring: a fact that adds a detail is not a repeat.
    "A fact that adds any detail the other lacks is not restated. When in "
    "doubt, keep the fact. "
    # The answer form a regular expression checks; the labels must be repeated
    # exactly because they are the only link back to the fact.
    "Write one line for each fact to retire, in one of these forms: "
    "'F3 restated F7', 'F3 superseded F9', 'F3 not_durable'. The first label "
    "is the fact to retire, the second the fact that replaces it. Use the "
    "labels exactly as given. Write nothing else: no reasons, no other text. "
    # The agreed word, so "everything stays" is a clear answer, not silence.
    f"If every fact should stay, reply with only the word {NONE}. /no_think"
)

# The question about one candidate name (``entities.yaml`` candidates).
NAME_PROMPT = (
    # Why the question exists: names reach the table through a speech
    # recognizer, so "Allen" may be Alan.
    "Alfie, a home robot, hears names through a speech recognizer that often "
    "mishears them. You get the names Alfie already knows, a name he heard "
    "that matched none of them, and what he filed under it. "
    # The three answers the job can act on.
    "Decide what the heard name is: a mishearing or another spelling of one "
    "of the known names, the name of someone or something new, or not a name "
    "at all (a misheard word or noise). "
    # One line a regular expression checks.
    "Reply with exactly one line: 'SAME <known name>', 'NEW' or 'NOISE'. "
    "/no_think"
)

# The question about MEMORY.md, read into every conversation's prompt.
MEMORY_PROMPT = (
    # What the list is and why it must stay short and right.
    "Alfie, a home robot, keeps a short list of notes that is read at the "
    "start of every conversation, so every entry must be true, durable and "
    "said once. Each entry has a label (M1, M2, ...) and ends with the date "
    "it was written. "
    # What may change: the same three faults as for facts.
    "Find entries that should go because they are no longer true, say again "
    "what another entry says, or are not worth reading in every "
    "conversation, and entries that should be shorter or corrected. Newer "
    "entries are right when two disagree. Most entries should stay as they "
    "are. "
    # The answer form.
    "Write one line per entry to change: 'M2 remove' or 'M3 replace: <the "
    "new entry, one plain sentence in the third person>'. Write nothing "
    "else. "
    f"If every entry should stay as it is, reply with only the word {NONE}. "
    "/no_think"
)

VERDICTS = ("restated", "superseded", "not_durable")
# Each request's prompt (system + user text) in characters, at 4 per token:
# 1,400 tokens, below the night's ceiling with room for the chat template (the
# server reads a prompt to its end whoever is waiting). 5,600: the packing the
# real-model runs of 2026-12-17 were measured with.
MAX_PROMPT_CHARS = night.MAX_PROMPT_CHARS - 400
MAX_FACTS = 30
# 30 lines of "F12 restated F17" are ~210 tokens.
_MAX_REPLY_TOKENS = 320
_NAME_REPLY_TOKENS = 32
_MEMORY_REPLY_TOKENS = 400
# A replacement MEMORY.md entry longer than this is not a tidy-up.
_MEMORY_ENTRY_MAX = 300
# Facts shown with a candidate name, and how much of each.
_NAME_FACTS, _NAME_FACT_CHARS = 3, 150
# A proposal item on a fact in one of these states holds the fact: it is not
# judged again until a person or apply settles it ("refused" and "applied"
# release it). One the second look rejected holds only itself (_open_items).
OPEN = ("pending", "approved", "rejected", "undo_requested", "undone")

_THINK_RE = re.compile(r"<think>.*?</think>", re.S)
_HANDLE = r"\[?(F\d{1,3})\]?"
_LINE_RE = re.compile(
    r"^(?:[-*\u2022>]+\s*|\d+[.)]\s+)?\**" + _HANDLE + r"\**\s*[:,\-\u2013\u2014]?\s*"
    r"(restated|superseded|not[\s_-]?durable)\b\**\s*"
    r"(?:(?:by|of|as|in\s+favou?r\s+of|->|[:,\-\u2013\u2014])\s*)?(?:" + _HANDLE + r")?",
    re.I)
_KEEP_RE = re.compile(r"^(?:[-*\u2022>]+\s*)?\**\[?F\d{1,3}\]?\**\s*[:,\-]?\s*keep\b", re.I)
_NONE_RE = re.compile(r"[*_`'\"]*" + NONE + r"[*_`'\".!]*", re.I)
_NAME_RE = re.compile(r"^\W*(?:(same)\b(?:\s+as)?\s*[:\-]?\s*(.+?)|(new)|(noise))\W*$", re.I)
_MEMORY_RE = re.compile(
    r"^(?:[-*\u2022>]+\s*|\d+[.)]\s+)?\**\[?(M\d{1,3})\]?\**\s*[:,\-]?\s*"
    r"(remove|replace)\b\s*[:\-\u2013\u2014]?\s*(.*)$", re.I)
_QUOTES = "\"'`\u201c\u201d\u2018\u2019 "


def _iso(t):
    return t.isoformat(timespec="seconds")


def _when(value):
    """An aware datetime from a fact's ``created_at``, else None."""
    if isinstance(value, datetime):
        dt = value
    else:
        try:
            dt = datetime.fromisoformat(str(value or ""))
        except ValueError:
            return None
    return dt if dt.tzinfo else dt.replace(tzinfo=timezone.utc)


def _strip_think(raw):
    text = _THINK_RE.sub("", raw or "")
    return None if "<think>" in text else text


# --- the facts of one entity ----------------------------------------------------

class _Fact:
    """One active fact, as this job sees it."""

    def __init__(self, row, index, drop):
        self.row = row
        self.category = facts.normalize_category(row.get("category"))
        self.id = str(row.get("id", ""))
        self.key = f"{self.category}/{self.id}"
        self.text = " ".join(str(row.get("fact") or "").split())
        self.when = _when(row.get("created_at"))
        # When it arrived in this entity: a copy made by move_facts keeps its
        # created_at and gets moved_at, and is new here all the same.
        stamps = [t for t in (self.when, _when(row.get("moved_at"))) if t is not None]
        self.arrived = max(stamps) if stamps else None
        # Age order: undated facts first (never "newer" than anything), then
        # by time, ties in file order.
        self.age = (self.when is not None,
                    self.when or datetime.min.replace(tzinfo=timezone.utc), index)
        self.claim = claims.claim_words(self.text)
        self.words = frozenset(claims.stem(w) for w in self.claim
                               if w not in claims.GLUE and w not in drop and not w.isdigit())

    def date(self):
        return self.when.date().isoformat() if self.when else "date unknown"


def _subsumed(gone, keep):
    """The model-less pass's rule (``claims.subsumed``) for two ``_Fact``s."""
    return claims.subsumed(gone.text, keep.text, keep.age > gone.age)


class _Unit:
    """One request's worth of facts (``send``), or none (the model-less pass's
    leftovers), plus the facts the first pass retires in favour of one of
    them (``riders``: key -> survivor key)."""

    def __init__(self, send, riders):
        self.send = sorted(send, key=lambda f: f.age)
        self.riders = dict(riders)

    def keys(self):
        return [f.key for f in self.send] + list(self.riders)


class _Entity:
    """Plans and checks the requests for one entity's active facts."""

    def __init__(self, entity, rows):
        self.entity = entity
        drop = {claims.stem(w) for w in claims.words(entity)}
        every = [_Fact(row, i, drop) for i, row in enumerate(rows or [])]
        times = Counter(f.key for f in every)
        # An id given twice in one category file cannot be addressed: leave both alone.
        self.facts = [f for f in every if f.id and f.text and times[f.key] == 1]
        self.by_key = {f.key: f for f in self.facts}
        self.retired = set()        # keys proposed for retirement so far
        self.unsent = 0
        self.too_long = 0           # facts left out: too long for one request

    # -- the plan --------------------------------------------------------------

    def _first_pass(self):
        """``{retired key: survivor key}`` from ``same_claim``, no model.

        Newest first, so each retired fact points straight at a survivor.
        Undated facts are left to the model.
        """
        ordered = sorted((f for f in self.facts if f.when), key=lambda f: f.age, reverse=True)
        riders, survivors = {}, []
        for f in ordered:
            hit = next((s for s in survivors if _subsumed(f, s)), None)
            if hit is not None:
                riders[f.key] = hit.key
            else:
                survivors.append(f)
        return riders

    def units(self, since=None):
        """The request units, model-less leftovers first.

        ``since`` (aware datetime or ISO): only groups holding a fact created
        after it are sent; the rest were judged on an earlier night.
        """
        since = _when(since) if since else None
        riders = self._first_pass()
        pool = [f for f in self.facts if f.key not in riders]
        n = len(pool)
        df = Counter(w for f in pool for w in f.words)
        # A word in more than a quarter of the facts links everything to
        # everything ("robot" in Alfie's); it is no sign of a repeat.
        cap = max(3, n // 4)
        idf = {w: math.log((n + 1) / c) for w, c in df.items() if 2 <= c <= cap}
        link = {f.key: frozenset(w for w in f.words if w in idf) for f in pool}

        def score(a, b):
            # Weighted Jaccard: rare shared words count most, and a long fact
            # does not pull everything towards itself.
            shared = sum(idf[w] for w in link[a.key] & link[b.key])
            return shared / sum(idf[w] for w in link[a.key] | link[b.key]) if shared else 0.0

        partnered = [f for f in pool if any(score(f, g) for g in pool if g is not f)]
        self.unsent = n - len(partnered)
        # A fact whose line alone overfills a request is never sent: it would
        # be a request over the ceiling, refused every night.
        room = self._room()
        fits = [f for f in partnered if self._line_chars(f) <= room]
        self.too_long = len(partnered) - len(fits)
        partnered = fits

        def new(f):
            return since is None or (f.arrived is not None and f.arrived > since)

        pieces = [p for p in _clusters(partnered, score, self._line_chars, self._room())
                  if any(new(f) for f in p)]
        groups = _pack(pieces, self._line_chars, self._room())
        sent = {f.key for g in groups for f in g}
        units = [_Unit(g, {k: v for k, v in riders.items() if v in {f.key for f in g}})
                 for g in groups]
        loose = {k: v for k, v in riders.items() if v not in sent}
        if loose:
            units.insert(0, _Unit([], loose))
        return units

    def _room(self):
        """Characters left for fact lines in one request."""
        return MAX_PROMPT_CHARS - len(CONSOLIDATE_PROMPT) - len(self._user([]))

    @staticmethod
    def _line_chars(f):
        return len(_fact_line("F30", f)) + 1

    def _user(self, lines):
        return (f"Facts about {self.entity}, oldest first:\n" + "\n".join(lines)
                + "\n\nWhich facts should Alfie stop using?")

    def messages(self, unit):
        """``(messages, {handle: fact})`` for one unit's request."""
        handles = {f"F{i}": f for i, f in enumerate(unit.send, 1)}
        user = self._user([_fact_line(h, f) for h, f in handles.items()])
        return ([{"role": "system", "content": CONSOLIDATE_PROMPT},
                 {"role": "user", "content": user}], handles)

    # -- judging one unit ------------------------------------------------------

    def judge(self, unit, ask, stats):
        """The proposal items for one unit; asks the model when it has facts."""
        verdicts = {}
        if unit.send:
            messages, handles = self.messages(unit)
            reply = ask(messages, max_tokens=_MAX_REPLY_TOKENS)
            # Counted once answered: a request cut off (``Paused``) costs nothing.
            stats["requests"] += 1
            stats["max_prompt_chars"] = max(stats.get("max_prompt_chars", 0),
                                            sum(len(m["content"]) for m in messages))
            stats["sent"] = stats.get("sent", 0) + len(unit.send)
            lines, unparsed = parse_reply(reply)
            stats["unparsed_lines"] += unparsed
            verdicts = self._check(lines, handles, messages[-1]["content"], stats)
        return self._items(unit.riders, verdicts, stats)

    def _check(self, lines, handles, sent, stats):
        """``{fact key: (verdict, other key or None)}`` from the answer lines
        that pass; the first line about a fact wins."""
        refused = stats["refused"]
        verdicts = {}
        for h, verdict, other in lines:
            f = handles.get(h)
            if f is None:
                refused.append(f"{h}: no such label")
                continue
            if _fact_line(h, f) not in sent.splitlines():
                refused.append(f"{h}: not as sent")       # a handle mix-up; never act on it
                continue
            if f.key in verdicts:
                refused.append(f"{h}: second verdict")
                continue
            if verdict == "not_durable":
                verdicts[f.key] = (verdict, None)
                continue
            o = handles.get(other) if other else None
            if o is None:
                refused.append(f"{h}: {verdict} without a known other fact")
                continue
            if o is f:
                refused.append(f"{h}: {verdict} by itself")
                continue
            if f.when is None or o.when is None:
                refused.append(f"{h}: {verdict} with an undated fact")
                continue
            if verdict == "superseded" and not o.when > f.when:
                refused.append(f"{h}: superseded by {other}, which is not newer")
                continue
            verdicts[f.key] = (verdict, o.key)
        return verdicts

    def _items(self, riders, verdicts, stats):
        """Decide who stays and turn the rest into items.

        Restatements (the first pass's and the model's) form groups; a
        group's survivor is the fullest fact (no other member's content
        words strictly contain its own), ties to the newest, and every other
        member is retired in favour of it, unless the survivor neither says
        more nor is newer than that member (``claims.stands_for``): then the member
        stays. ``superseded`` edges then chain to one survivor; a cycle is
        broken by keeping its newest fact. A fact whose survivor is itself
        proposed not durable goes the same way.
        """
        refused = stats["refused"]
        age = {k: self.by_key[k].age for k in self.by_key}
        transient = {k for k, (v, _) in verdicts.items() if v == "not_durable"}
        superseded = {k: o for k, (v, o) in verdicts.items() if v == "superseded"}
        pairs = list(riders.items()) + [(k, o) for k, (v, o) in verdicts.items()
                                        if v == "restated"]
        parent = {}

        def find(k):
            parent.setdefault(k, k)
            while parent[k] != k:
                k = parent[k]
            return k

        for a, b in pairs:
            parent[find(a)] = find(b)
        groups = {}
        for k in list(parent):
            groups.setdefault(find(k), []).append(k)

        target = {}                     # key -> (next key, reason, basis)
        for members in groups.values():
            fs = [self.by_key[k] for k in members]
            top = [f for f in fs if not any(f.claim < g.claim for g in fs)]
            keep = max(top, key=lambda f: f.age)
            for f in fs:
                if f is keep or f.key in transient:
                    continue            # a fact's own not_durable line stands
                if f.key in superseded:
                    refused.append(f"{f.key}: second verdict (restated in a group)")
                    del superseded[f.key]
                if not claims.stands_for(f.claim, keep.claim, keep.age > f.age):
                    refused.append(f"{f.key}: no fuller or newer fact to stand for it")
                    continue
                # The first pass's own pair keeps its basis (apply re-checks
                # it by that rule); a rider the model's answers moved to
                # another survivor was decided by the model's rule.
                basis = "same_claim" if riders.get(f.key) == keep.key else "model"
                target[f.key] = (keep.key, "restated", basis)
        for k, o in superseded.items():
            target[k] = (o, "superseded", "model")

        while True:                     # break cycles: the newest in one keeps
            cycle = _find_cycle(target)
            if not cycle:
                break
            newest = max(cycle, key=lambda k: age[k])
            refused.append(f"{newest}: in a cycle, kept as the newest")
            del target[newest]

        def resolve(k):
            hops = set()
            while k in target:
                hops.add(target[k][1])
                k = target[k][0]
            return k, "superseded" in hops

        def gone():
            return self.retired | set(target) | transient

        # Never propose the entity's last fact as not durable.
        while transient and len(self.facts) - len(gone()) < 1:
            newest = max(transient, key=lambda k: age[k])
            transient.discard(newest)
            refused.append(f"{newest}: the last fact of {self.entity}")
        items = []
        for key in sorted(set(target) | transient, key=lambda k: age[k]):
            f = self.by_key[key]
            if key in transient:
                items.append(self._item(f, "not_durable", None, "model"))
                continue
            root, via_superseded = resolve(key)
            _, reason, basis = target[key]
            if root in transient:
                # Not durable is the model's call, whatever paired the two:
                # the second look asks about it (it skips same_claim items).
                items.append(self._item(f, "not_durable", None, "model",
                                        note=f"same as {root}, proposed not durable"))
                continue
            r = self.by_key[root]
            if via_superseded and not (f.when and r.when and r.when > f.when):
                refused.append(f"{key}: its survivor {root} is not newer")
                continue
            items.append(self._item(f, reason, r, basis))
        self.retired |= {i["category"] + "/" + i["fact_id"] for i in items}
        return items

    def _item(self, f, reason, by, basis, note=""):
        # The model-less pass's own restatements run unattended as before;
        # anything the model proposed waits for the second look (verify).
        auto = basis == "same_claim" and reason == "restated"
        item = {"kind": "expire", "auto": auto, "entity": self.entity,
                "category": f.category, "fact_id": f.id, "fact": f.text, "reason": reason,
                "by": by.key if by else None, "by_fact": by.text if by else None,
                "basis": basis}
        if note:
            item["note"] = note
        return item


def _find_cycle(target):
    """The keys of one cycle in ``target`` (key -> (next, ...)), or []."""
    for start in target:
        path, k = [], start
        while k in target and k not in path:
            path.append(k)
            k = target[k][0]
        if k in path:
            return path[path.index(k):]
    return []


def _fact_line(handle, f):
    return f"{handle} ({f.date()}) {f.text}"


def _clusters(items, score, size, room):
    """``items`` in groups that each fit one request, most alike first.

    Single linkage with a size cap: the most alike pair is joined first, and
    two groups are joined only while the result fits ``MAX_FACTS`` facts and
    ``room`` characters, so a strong pair is never split by weak links that
    filled a request first (greedy growth left 7 of the vault's 43
    near-duplicate pairs in different requests on 2026-12-17).
    """
    pairs = sorted((s, i, j) for i in range(len(items)) for j in range(i + 1, len(items))
                   if (s := -score(items[i], items[j])) < 0)
    parent = list(range(len(items)))
    count = [1] * len(items)
    chars = [size(it) for it in items]

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for _, i, j in pairs:
        a, b = find(i), find(j)
        if a == b or count[a] + count[b] > MAX_FACTS or chars[a] + chars[b] > room:
            continue
        parent[a] = b
        count[b] += count[a]
        chars[b] += chars[a]
    groups = {}
    for i, it in enumerate(items):
        groups.setdefault(find(i), []).append(it)
    return list(groups.values())


def _pack(pieces, size, room):
    """Pieces into as few requests as fit, largest first (first fit)."""
    bins = []
    for piece in sorted(pieces, key=lambda p: -sum(size(f) for f in p)):
        chars = sum(size(f) for f in piece)
        for b in bins:
            if len(b[1]) + len(piece) <= MAX_FACTS and b[0] + chars <= room:
                b[0] += chars
                b[1].extend(piece)
                break
        else:
            bins.append([chars, list(piece)])
    return [b[1] for b in bins]


def parse_reply(raw):
    """``([(handle, verdict, other or None)], unparsed)`` from the model's reply.

    Tolerated: a bullet or number, bold, brackets round a label, "by" before
    the second label, "not durable" spelled with a space or dash, a trailing
    word or two, an empty think block, the ``NONE`` word. "F3 keep" lines
    are harmless and not counted. Anything else is an unparsed line.
    """
    text = _strip_think(raw)
    if text is None:
        return [], 1
    out, unparsed = [], 0
    for line in text.splitlines():
        s = line.strip().strip("`").strip()
        if not s or _NONE_RE.fullmatch(s):
            continue
        m = _LINE_RE.match(s)
        if m:
            verdict = m.group(2).lower()
            verdict = "not_durable" if verdict.startswith("not") else verdict
            other = m.group(3).upper() if m.group(3) else None
            out.append((m.group(1).upper(), verdict, other))
        elif not _KEEP_RE.match(s):
            unparsed += 1
    return out, unparsed


def _stats(n):
    return {"requests": 0, "facts": n, "sent": 0, "unsent": 0, "same_claim": 0,
            "unparsed_lines": 0, "refused": [], "max_prompt_chars": 0, "units_left": 0,
            "too_long": 0}


def judge_entity(entity, facts_rows, ask, *, max_requests=None, since=None):
    """Judge one entity's active facts; ``(items, stats)``. No file is read or written.

    ``facts_rows``: rows as ``facts.rows(entity, include_retired=False)``
    gives them. ``ask(messages, max_tokens=...) -> str``. Items are
    ``expire`` proposal items without ids. ``stats``: ``requests``,
    ``facts``, ``sent`` (facts that went to the model), ``unsent`` (facts
    with no partner, never sent), ``same_claim`` (items the model-less pass
    made), ``unparsed_lines``, ``refused`` (why each answer line was not
    used), ``max_prompt_chars``, ``units_left`` (requests not sent because
    of ``max_requests``), ``too_long`` (facts too long for one request, not
    sent).
    """
    ent = _Entity(entity, facts_rows)
    stats = _stats(len(ent.facts))
    units = ent.units(since)
    stats["unsent"] = ent.unsent
    stats["too_long"] = ent.too_long
    items = []
    for i, unit in enumerate(units):
        if unit.send and max_requests is not None and stats["requests"] >= max_requests:
            stats["units_left"] = sum(1 for u in units[i:] if u.send)
            break
        items += ent.judge(unit, ask, stats)
    stats["same_claim"] = sum(1 for it in items if it["basis"] == "same_claim")
    return items, stats


# --- candidate names --------------------------------------------------------------

def parse_name_reply(raw, known, name):
    """``("same", canonical)``, ``("new", "")``, ``("noise", "")`` or ``("bad", why)``.

    The known name must be one of ``known`` (any case; returned in its own
    spelling) and not the heard name itself.
    """
    text = _strip_think(raw)
    lines = [x.strip().strip(_QUOTES) for x in (text or "").splitlines() if x.strip()]
    if len(lines) != 1:
        return "bad", "not one line"
    m = _NAME_RE.match(lines[0])
    if not m:
        return "bad", "not an answer"
    if m.group(3):
        return "new", ""
    if m.group(4):
        return "noise", ""
    said = " ".join(m.group(2).strip(_QUOTES + "*.").split())
    hit = next((k for k in known if k.casefold() == said.casefold()), None)
    if hit is None:
        return "bad", "not a known name"
    if hit.casefold() == name.casefold():
        return "bad", "the heard name itself"
    return "same", hit


def name_messages(name, known, filed):
    user = ("Names Alfie knows: " + ", ".join(known) + "\n"
            f"Heard name: {name}\n"
            + ("Filed under it:\n" + "\n".join(f"- {t}" for t in filed) if filed
               else "Nothing is filed under it.")
            + "\n\nWhat is the heard name?")
    return [{"role": "system", "content": NAME_PROMPT}, {"role": "user", "content": user}]


def fit_name_messages(name, known, filed):
    """``(messages, known, cut)``: the name question within
    ``MAX_PROMPT_CHARS``, dropping what was filed under the name and then the
    last known names until it fits (``cut``: whether anything was dropped);
    ``(None, known, True)`` when even the bare question does not fit."""
    known, filed = list(known), list(filed)
    cut = False
    while True:
        messages = name_messages(name, known, filed)
        if night.prompt_chars(messages) <= MAX_PROMPT_CHARS:
            return messages, known, cut
        cut = True
        if filed:
            filed.pop()
        elif len(known) > 1:
            known.pop()
        else:
            return None, known, cut


# --- MEMORY.md -------------------------------------------------------------------

def parse_memory_reply(raw, entries):
    """``(items, unparsed, refused)`` for a reply about ``entries`` (M1 = entries[0])."""
    text = _strip_think(raw)
    if text is None:
        return [], 1, []
    items, unparsed, refused, done = [], 0, [], set()
    for line in text.splitlines():
        s = line.strip().strip("`").strip()
        if not s or _NONE_RE.fullmatch(s):
            continue
        m = _MEMORY_RE.match(s)
        if not m:
            unparsed += 1
            continue
        h, action, rest = m.group(1).upper(), m.group(2).lower(), m.group(3)
        i = int(h[1:]) - 1
        if not 0 <= i < len(entries):
            refused.append(f"{h}: no such label")
            continue
        if i in done:
            refused.append(f"{h}: second verdict")
            continue
        new = None
        if action == "replace":
            new = memory_tools.clean_entry(rest.strip(_QUOTES))
            if not new:
                refused.append(f"{h}: replace without text")
                continue
            if len(new) > _MEMORY_ENTRY_MAX:
                refused.append(f"{h}: replacement too long")
                continue
            if memory_tools.check_injection(new):
                refused.append(f"{h}: replacement reads like an instruction")
                continue
            if new == memory_tools.strip_date(entries[i]):
                continue
        done.add(i)
        items.append({"kind": "memory_md", "auto": False, "action": action,
                      "entry": entries[i], "replacement": new})
    return items, unparsed, refused


def memory_messages(entries):
    user = ("Alfie's notes:\n" + "\n".join(f"M{i} {e}" for i, e in enumerate(entries, 1))
            + "\n\nWhich entries should change?")
    return [{"role": "system", "content": MEMORY_PROMPT}, {"role": "user", "content": user}]


# --- the job ---------------------------------------------------------------------

def _fact_key(category, fact_id):
    return f"{facts.normalize_category(category)}/{fact_id}"


def _exact(entity, item):
    """An expire item as the one proposal it is: (entity, fact, reason, survivor)."""
    by = item.get("by")
    if by:
        cat, _, fid = str(by).partition("/")
        by = _fact_key(cat, fid)
    return (str(entity or "").casefold(), _fact_key(item.get("category"), item.get("fact_id")),
            item.get("reason"), by or None)


def _open_items(ctx):
    """What earlier proposals already hold: fact keys per entity, alias names,
    MEMORY.md entries, and the exact proposals the second look turned down.

    An item in an ``OPEN`` status holds its fact, but one the second look
    closed (rejected, ``decided_by: verify``) holds only that proposal
    (``exact``): the
    same fact may come back with another reason or survivor. A ``merge``
    item holds its two sources while it is open; applied or refused, it
    holds nothing (they are retired, or it no longer fits the vault).
    """
    held = {"facts": set(), "alias": set(), "memory": set(), "exact": set()}
    for _, item in proposals.all_items(ctx.state_dir):
        if item.get("status") not in OPEN:
            continue
        kind = item.get("kind")
        entity = str(item.get("entity", "")).casefold()
        if (kind == "expire" and item.get("status") == "rejected"
                and item.get("decided_by") == "verify"):
            held["exact"].add(_exact(entity, item))
        elif kind == "expire":
            held["facts"].add((entity, _fact_key(item.get("category"), item.get("fact_id"))))
        elif kind == "merge":
            for source in item.get("sources") or []:
                cat, _, fid = str((source or {}).get("handle") or "").partition("/")
                if cat and fid:
                    held["facts"].add((entity, _fact_key(cat, fid)))
        elif kind == "move_facts":
            src = str(item.get("src", "")).casefold()
            for k in item.get("fact_ids") or []:
                held["facts"].add((src, str(k)))
        elif kind == "alias":
            held["alias"].add(str(item.get("alias", "")).casefold())
        elif kind == "memory_md":
            held["memory"].add(str(item.get("entry", "")))
    return held


def _undone_since(ctx, since):
    """Entities that had a change undone after ``since`` (all when falsy):
    a restored fact keeps its old created_at, so it would never count as new."""
    after = _when(since) if since else None
    out = set()
    # apply's journal; a line that does not parse is skipped, as apply does.
    journal, _ = night_store.read_jsonl(ctx.state_dir / night_store.APPLIED_FILE)
    for row in journal:
        if row.get("op") != "undo" or not row.get("entity"):
            continue
        t = _when(row.get("t"))
        if after is None or (t is not None and t > after):
            out.add(str(row["entity"]))
    return out


def _queue(ctx, state):
    """Entities to judge: touched since the last complete pass first (a new
    or moved-in fact, or an undo), then those never judged through; each part
    oldest-judged first."""
    done = state.setdefault("consolidated", {})
    touched = facts.touched_since(state.get("last_complete"))
    known = {e.casefold(): e for e in facts.entities()}
    touched += [known[e.casefold()] for e in _undone_since(ctx, state.get("last_complete"))
                if e.casefold() in known and known[e.casefold()] not in touched]
    rest = [e for e in facts.entities() if e not in touched
            and (e not in done or e in state.get("progress", {}))]

    def order(e):
        return (done.get(e) or "", -len(facts.rows(e, include_retired=False)), e)
    return sorted(touched, key=order) + sorted(rest, key=order)


def _plural(n, word):
    return f"{n} {word}" + ("" if n == 1 else "s")


class _Pass:
    """One pass's bookkeeping, kept in ``ctx.state["pass"]``."""

    def __init__(self, ctx):
        self.ctx = ctx
        state = ctx.state
        p = state.get("pass")
        if not isinstance(p, dict) or p.get("night") != ctx.night or p.get("finished"):
            p = {"night": ctx.night, "started": _iso(ctx.now()), "requests": 0, "queue": None,
                 "names_done": False, "memory_done": False, "finished": False,
                 "proposed": 0, "refused": 0, "unparsed": 0, "same_claim": 0}
            state["pass"] = p
        self.p = p
        # Every night_* key is in the runner's config; a Ctx built by hand
        # (tests) gets the parameter's own default.
        self.budget = int(ctx.config.get("night_max_requests",
                                         night_store.NIGHT_PARAMS["night_max_requests"]))
        self.wrote = False
        self.notes = []

    def room(self):
        return self.p["requests"] < self.budget

    def append(self, items):
        if not items:
            return
        rows = proposals.append(self.ctx.state_dir, self.ctx.night, items)
        self.p["proposed"] += len(rows)
        self.wrote = True


def _do_facts(ctx, run, held):
    state, p = ctx.state, run.p
    if p["queue"] is None:
        p["queue"] = _queue(ctx, state)
        p["since_stamp"] = _iso(ctx.now())
    done = state.setdefault("consolidated", {})
    progress = state.setdefault("progress", {})
    while p["queue"]:
        entity = p["queue"][0]
        # Facts judged earlier in this pass (before a pause or the budget)
        # stay out: the items written then hold some of them, so the groups
        # would not form the same way again.
        judged = set(progress.setdefault(entity, []))
        rows = [r for r in facts.rows(entity, include_retired=False)
                if (key := f"{facts.normalize_category(r.get('category'))}/{r.get('id')}")
                not in judged and (entity.casefold(), key) not in held["facts"]]
        ent = _Entity(entity, rows)
        stats = _stats(len(ent.facts))
        since = done.get(entity)
        if since and any(e.casefold() == entity.casefold() for e in _undone_since(ctx, since)):
            since = None        # an undo restored facts: judge the entity whole again
        for unit in ent.units(since):
            if unit.send and not run.room():
                return False
            before = stats["requests"]
            items = ent.judge(unit, ctx.ask, stats)
            p["requests"] += stats["requests"] - before
            # The second look turned this very proposal down before: not again.
            items = [it for it in items if _exact(entity, it) not in held["exact"]]
            run.append(items)
            p["same_claim"] += sum(1 for it in items if it["basis"] == "same_claim")
            progress[entity].extend(unit.keys())
        p["refused"] += len(stats["refused"])
        p["unparsed"] += stats["unparsed_lines"]
        if ent.too_long:
            p["too_long"] = p.get("too_long", 0) + ent.too_long
            ctx.log(f"{entity}: {ent.too_long} fact(s) too long for one request left out")
        if stats["refused"]:
            ctx.log(f"{entity}: refused {len(stats['refused'])} answer lines: "
                    + "; ".join(stats["refused"][:10]))
        done[entity] = p["since_stamp"]
        progress.pop(entity, None)
        p["queue"].pop(0)
    state["last_complete"] = p["since_stamp"]
    return True


def _do_names(ctx, run, held):
    p = run.p
    if p["names_done"]:
        return True
    try:
        table = entities.load()
    except entities.Corrupt as e:
        run.notes.append(f"entity table unreadable, names not asked: {e}")
        p["names_done"] = True
        return True
    asked = ctx.state.setdefault("names_asked", {})
    tries = ctx.state.setdefault("names_tries", {})
    declared = {c.casefold() for c in table["entities"]}
    declared |= {a.casefold() for info in table["entities"].values() for a in info["aliases"]}
    known = entities.names_for_prompt()
    cands = sorted(table["candidates"].items(),
                   key=lambda kv: (str((kv[1] or {}).get("first_seen") or ""), kv[0]))
    for name, _ in cands:
        if (name in asked or name.casefold() in held["alias"]
                or name.casefold() in declared):
            continue
        others = [k for k in known if k.casefold() != name.casefold()]
        if not others:
            break
        if not run.room():
            return False
        active = facts.rows(name, include_retired=False)
        filed = [memory_tools.clean_entry(r.get("fact"))[:_NAME_FACT_CHARS]
                 for r in active[:_NAME_FACTS]]
        messages, shown, cut = fit_name_messages(name, others, filed)
        if messages is None:
            asked[name] = "too long to ask"
            run.notes.append(f"a candidate name too long to ask about ({len(name)} chars)")
            continue
        if cut:
            run.notes.append(f"the question about a candidate name was cut to fit "
                             f"({len(others) - len(shown)} known names left out)")
        raw = ctx.ask(messages, max_tokens=_NAME_REPLY_TOKENS)
        p["requests"] += 1                  # once answered, as in _do_facts
        verdict, what = parse_name_reply(raw, shown, name)
        if verdict == "bad":
            # Asked again on a later pass; a name that gets no usable answer
            # twice is given up, so it cannot take a request every night.
            p["unparsed"] += 1
            tries[name] = tries.get(name, 0) + 1
            if tries[name] >= 2:
                asked[name] = f"bad {what}"
            continue
        asked[name] = f"{verdict} {what}".strip()
        tries.pop(name, None)
        if verdict == "same":
            items = [{"kind": "alias", "auto": False, "alias": name, "canonical": what}]
            if active:
                # An alias renames the future only: a folder of that name is
                # found before any alias, so facts already filed under the
                # heard name would stay a separate entity. Their move follows
                # the alias in the file (apply runs it after), and is asked
                # once with it: ``names_asked`` keeps both from coming back.
                items.append({"kind": "move_facts", "auto": False,
                              "src": facts.folder(name) or name, "dst": what,
                              "fact_ids": None, "reason": "alias"})
            run.append(items)
    p["names_done"] = True
    return True


def _do_memory(ctx, run, held):
    p = run.p
    if p["memory_done"]:
        return True
    entries = memory_tools.read_entries()
    if not entries:
        # Missing or unreadable reads the same as empty here: nothing to tidy.
        p["memory_done"] = True
        return True
    digest = hashlib.sha1("\n".join(entries).encode()).hexdigest()[:16]
    if ctx.state.get("memory_hash") == digest:
        p["memory_done"] = True
        return True
    messages = memory_messages(entries)
    size = night.prompt_chars(messages)
    if size > MAX_PROMPT_CHARS:
        # A hand-edited MEMORY.md past its cap: one request cannot hold it.
        # Not asked, and asked again once it is shorter.
        run.notes.append(f"MEMORY.md not asked about: {size} characters do not fit one request")
        ctx.log(f"WARNING consolidate: MEMORY.md too long for one request ({size} chars)")
        p["memory_done"] = True
        return True
    if not run.room():
        return False
    raw = ctx.ask(messages, max_tokens=_MEMORY_REPLY_TOKENS)
    p["requests"] += 1                      # once answered, as in _do_facts
    items, unparsed, refused = parse_memory_reply(raw, entries)
    p["unparsed"] += unparsed
    p["refused"] += len(refused)
    run.append([it for it in items if it["entry"] not in held["memory"]])
    ctx.state["memory_hash"] = digest
    p["memory_done"] = True
    return True


def _step(ctx, run_, held, label, fn, done_key):
    """Run one of the later questions; an unexpected error skips it for this
    pass (a note and a WARNING) instead of failing the job after the facts
    were judged. The runner's own exceptions and an unreadable proposal file
    still go up."""
    try:
        return fn(ctx, run_, held)
    except (night.Paused, night.Unavailable, night.OutOfTime, proposals.Corrupt):
        raise
    except Exception as e:  # noqa: BLE001 - one question must not sink the others
        why = f"{type(e).__name__}: {e}"
        run_.notes.append(f"{label}: skipped, {why}")
        ctx.log(f"WARNING consolidate: {label} step skipped: {why}")
        run_.p[done_key] = True
        return True


def run(ctx):
    """Propose retirements, aliases and MEMORY.md changes (``night.Result``).

    Changes no fact. Raises the runner's ``Paused`` / ``Unavailable`` /
    ``OutOfTime`` with the cursor already saved in ``ctx.state``.
    """
    run_ = _Pass(ctx)
    p = run_.p
    try:
        held = _open_items(ctx)
        finished = (_do_facts(ctx, run_, held)
                    and _step(ctx, run_, held, "names", _do_names, "names_done")
                    and _step(ctx, run_, held, "MEMORY.md", _do_memory, "memory_done"))
    except proposals.Corrupt as e:
        return night.Result(status=night.FAILED,
                            summary=f"tonight's proposal file cannot be read: {e}")
    p["finished"] = finished
    left = len(p["queue"] or []) if not finished else 0
    summary = (f"{p['requests']} requests, proposed {p['proposed']} "
               f"({p['same_claim']} without the model), refused {p['refused']} answer lines, "
               f"{p['unparsed']} unparsed")
    if p.get("too_long"):
        summary += f"; {_plural(p['too_long'], 'fact')} too long for one request left out"
    if not finished:
        summary += f"; budget spent, {_plural(left, 'entity')} and the rest wait"
    if run_.notes:
        summary += "; " + "; ".join(run_.notes)
    # Ran: ok, with or without a file. The report counts the whole pass
    # (``p`` lives in ``ctx.state`` across a pause), so a resumed run that
    # adds nothing still reports what was proposed before the pause; only a
    # file this run wrote is an output (the runner refuses an older one).
    path = proposals.directory(ctx.state_dir) / f"{ctx.night}.json"
    return night.Result(status=night.OK, summary=summary,
                        outputs=[str(path)] if run_.wrote else [],
                        report=(f"proposed {_plural(p['proposed'], 'memory change')}"
                                if p["proposed"] else ""),
                        partial=not finished)
