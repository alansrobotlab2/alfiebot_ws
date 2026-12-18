"""
claims — when two facts make the same claim, and when one may stand for the other.

The rules about a pair of facts, in one place: the write gate
(``tools/facts.py``: a new fact that adds nothing is not filed), the night's
proposals (``night_jobs/consolidate.py``: which fact of a pair to retire),
the second look at them (``night_jobs/verify.py``) and the check before
anything changes (``night_jobs/apply.py``: what may run with nobody
involved) all ask here. A rule tuned in one of them
and not the others fails closed, silently: consolidate proposes an automatic
item that apply then refuses.

Pure: text in, booleans, word sets and reasons out. No file is read and
nothing else of the package is imported (``test/test_night_imports.py``).

Not here: ``night_jobs/measure.py``'s near-duplicate count keeps its own,
frozen word list, so the nightly series stays comparable.
"""
import re
from collections import Counter

# --- words -------------------------------------------------------------------------

# Function words a paraphrase may drop without dropping information, plus the
# modals; lloyd's _CONTAIN_STOP | _RESTATE_IGNORED
# (agent_mcp/fact_write_gate.py).
_RESTATE_IGNORED = frozenset(
    "a an the and or of to in on at for with by from as is are was were be been "
    "has have had its it this that into onto "
    "am do does did will would shall should can could may might must".split())
# Words whose presence on one side only changes the claim. lloyd's negations,
# plus what marks an update in the summarizer's English: "no longer", "again",
# "now", "until", a count spelled out. Checked on the raw words.
_MUST_AGREE = frozenset(
    "not no none never neither nor nobody nothing nowhere without "
    "now anymore again still longer yet formerly previously former used stopped "
    "quit until since ago today tonight tomorrow yesterday recently "
    "soon later next last "
    "one two three four five six seven eight nine ten eleven twelve twenty "
    "thirty forty fifty hundred thousand first second third".split())
# A hedge on one side only: "The user's name is Alan" is not a restatement of
# "The user's name is probably Alan" (three such pairs in the vault on
# 2026-12-17); refusing it would keep the guess and drop the certainty.
_HEDGES = frozenset(
    "likely unlikely probably possibly maybe perhaps uncertain unsure unclear "
    "believes believed thinks thought seems seemed apparently".split())
# The tense of the copula and auxiliaries, which _RESTATE_IGNORED drops:
# "Alfie's camera was broken" is not "Alfie's camera is broken". Compared only
# when both sides have one ("should be replayed" / "is to be replayed" agree).
_TENSE = {"is": "present", "are": "present", "am": "present", "has": "present",
          "have": "present", "do": "present", "does": "present",
          "was": "past", "were": "past", "had": "past", "did": "past",
          "will": "future", "shall": "future"}
# How many content words the new fact may add and still restate the old one
# (lloyd RESTATE_EXTRA: at two added words his hand labels turned).
RESTATE_EXTRA = 1
# Words that link nothing when two facts share them: pronouns and glue the
# same-claim rule keeps, and the possessive "s" its tokenizer splits off.
GLUE = frozenset(
    "s i me my he him his she her hers they them their theirs we our you your "
    "who what which there here also very about just currently now not no "
    "user users someone".split())
_ALNUM = re.compile(r"[a-z0-9]+")
_DIGIT = re.compile(r"^\d")
_WORDS_RE = re.compile(r"\w+")
# "<word>'s" and the plural "<word>s'", then what follows it.
_POSSESSIVE = re.compile(r"[a-z0-9](?:'s\b|s'(?=\s+[a-z0-9]))")
# Where the subject of a sentence ends (``_subject_heads``).
_VERBISH = frozenset(_TENSE) | frozenset(
    "be been would should can could may might must".split())


def _lower(text):
    text = (text or "").lower().replace("\u2019", "'")
    # "cannot" and "can't" are "can not": as one word the negation was no
    # word ``_MUST_AGREE`` knows, and "Alfie can walk." made the same claim as
    # "Alfie cannot walk." (so the fact store refused the one while it held
    # the other).
    text = re.sub(r"\bcan(?:not|'t)\b", "can not", text)
    # "isn't" must keep its negation: lloyd's tokenizer made it "isn", "t".
    return re.sub(r"n't\b", " not", text)


def words(text):
    """The raw words of ``text``: lower case, letters and digits, "n't" as "not"."""
    return frozenset(_ALNUM.findall(_lower(text)))


def claim_words(text):
    """A fact's content words, as ``same_claim`` compares them: ``words``
    less articles, the copula, the modals and the other glue it ignores."""
    return words(text) - _RESTATE_IGNORED


def normalized(text):
    """``text`` as one key: its words, lower case, single-spaced ('' for none)."""
    return " ".join(_WORDS_RE.findall((text or "").lower()))


def stem(word):
    """Plural to singular, crudely, so "cameras" meets "camera"."""
    if len(word) > 3 and word.endswith("s") and not word.endswith("ss"):
        return word[:-1]
    return word


def content_words(entity, text):
    """The content words of ``text``: ``claim_words`` less the entity's own
    name, pronouns and glue words (``GLUE``), plurals folded."""
    drop = {stem(w) for w in words(entity)}
    return {stem(w) for w in claim_words(text) if w not in GLUE} - drop


def _content_counts(entity, text):
    """How often each content word of ``text`` occurs (``content_words``)."""
    drop = {stem(w) for w in words(entity)}
    counts = Counter(stem(w) for w in _ALNUM.findall(_lower(text))
                     if w not in _RESTATE_IGNORED and w not in GLUE)
    return Counter({w: n for w, n in counts.items() if w not in drop})


def extra_words(entity, gone, keep):
    """The content words of ``gone`` that ``keep`` lacks: what would be lost
    if ``gone`` were retired for ``keep``."""
    return content_words(entity, gone) - content_words(entity, keep)


# --- the same claim (lloyd agent_mcp/fact_write_gate.py::same_claim) ---------------

def _subject_heads(text, own=frozenset()):
    """What a possessive in the subject of ``text`` is about.

    The subject is what comes before the first copula, auxiliary or modal
    (the whole text when it has none). For each "<word>'s" or "<words>'" in
    it, the head is the first word after it that ``same_claim`` does not
    ignore: "Alan's brother is a pilot." gives "brother", "The kids' teacher
    is tired." "teacher", and "Alan's a pilot." and "Alan's allergic to
    nuts." ('s for "is") give "pilot" and "allergic". A possessive later in
    the sentence ("... and Alfie recognizes Danny's face") is left out: four
    pairs of real facts (2026-12-18) add a clause like that to a fact that
    holds nothing else.

    A head in ``own`` ("favorite") is looked through: "Bob's favorite
    dinosaur ..." is still about Bob and gives nothing, "Bob's favorite uncle
    ..." gives "uncle" (the next word names someone: ``_SOMEONE``).
    """
    low = _lower(text)
    cut = next((m.start() for m in _ALNUM.finditer(low) if m.group() in _VERBISH), len(low))
    heads = set()
    for m in _POSSESSIVE.finditer(low, 0, cut):
        after = [w for w in _ALNUM.findall(low[m.end():]) if w not in _RESTATE_IGNORED]
        head = after[0] if after else None
        if head in own:
            head = after[1] if len(after) > 1 and stem(after[1]) in _SOMEONE else None
        if head is not None:
            heads.add(head)
    return heads


def subject_shift(gone, keep):
    """'' unless fact ``keep`` is about someone or something of the subject
    of fact ``gone``: "Alan's brother is a pilot." for "Alan is a pilot.",
    "Danny's friend Max ..." for "Danny ...". Else a note naming the heads.
    """
    heads = sorted(_subject_heads(keep) - words(gone))
    return f"its survivor is about another subject ({', '.join(heads)})" if heads else ""


def same_claim(a, b):
    """True when fact ``a`` (new) makes a claim fact ``b`` (held) already makes.

    lloyd's deterministic rule, no model: once articles, the copula and the
    modals are dropped, ``a``'s content words are all in ``b``'s, or ``b``'s
    are all in ``a``'s with at most ``RESTATE_EXTRA`` more; and the two agree
    on every number, negation and update word, on hedging and on the copula's
    tense. A swapped word is a different claim ("cameras are broken" /
    "cameras are fixed", "Rontosaurus" / "Brontosaurus"): which of those is
    current, or whether they are one misheard word, is the night job's
    question. Bag of words: "a back that can be calibrated, a head sensor"
    contains "a head that can be calibrated" (one such pair in the vault).

    A possessive in the subject changes who the sentence is about: "Alan's
    brother is a pilot." holds every word of "Alan is a pilot." and is not the
    same claim. So the word such a possessive of either text is about
    (``_subject_heads``) must also be in the other text; "Alan's allergic to
    nuts." and "Alan is allergic to nuts." still agree.
    """
    raw_a, raw_b = words(a), words(b)
    con_a = raw_a - _RESTATE_IGNORED
    con_b = raw_b - _RESTATE_IGNORED
    if not con_a or not con_b:
        return False
    if {w for w in raw_a if _DIGIT.match(w)} != {w for w in raw_b if _DIGIT.match(w)}:
        return False
    if raw_a & _MUST_AGREE != raw_b & _MUST_AGREE:
        return False
    if bool(raw_a & _HEDGES) != bool(raw_b & _HEDGES):
        return False
    tense_a = {_TENSE[w] for w in raw_a if w in _TENSE}
    tense_b = {_TENSE[w] for w in raw_b if w in _TENSE}
    if tense_a and tense_b and tense_a != tense_b:
        return False
    if not (con_a <= con_b or (con_b <= con_a and len(con_a - con_b) <= RESTATE_EXTRA)):
        return False
    return _subject_heads(a) <= raw_b and _subject_heads(b) <= raw_a


def adds_nothing(text, held_texts):
    """True when a held fact already says everything ``text`` says.

    Stricter than ``same_claim`` on purpose: a new fact one word fuller
    ("Alan is severely allergic to nuts" beside "Alan is allergic to nuts") is
    the same claim but that word is often the point, so it is filed and the
    thinner one is left for the night job to retire.
    """
    key = normalized(text)
    con = claim_words(text)
    return any(key == normalized(h) or (same_claim(text, h) and con <= claim_words(h))
               for h in held_texts)


def claim_differs(a, b):
    """'' unless texts ``a`` and ``b`` differ where ``same_claim`` says a
    claim changes: a number, a negation or update word, or a hedge on one side
    only ("allergic" / "not allergic", "6 years" / "7 years", "Alan" /
    "probably Alan"). The model calling such a pair restated is not enough to
    retire one with nobody involved."""
    raw_a, raw_b = words(a), words(b)
    both = raw_a ^ raw_b
    digits = sorted(w for w in both if _DIGIT.match(w))
    if digits:
        return f"the numbers differ ({', '.join(digits)})"
    differ = sorted(both & _MUST_AGREE)
    if differ:
        return f"only one says {', '.join(differ)}"
    if bool(raw_a & _HEDGES) != bool(raw_b & _HEDGES):
        hedge = sorted((raw_a | raw_b) & _HEDGES)
        return f"only one is hedged ({', '.join(hedge)})"
    return ""


# --- which of a pair stays ---------------------------------------------------------
# ``keep_newer``: the kept fact comes after the retired one in age order, the
# order consolidate judges in: created later, or created at the same moment
# and later in file order (the facts of an entity read as ``facts.rows`` gives
# them). Two facts filed by one summary share their ``created_at``; the later
# line of the file is the newer.

def stands_for(gone, keep, keep_newer):
    """True when the fact with claim words ``keep`` may stay in place of the
    one with ``gone``, a fact the model called its restatement.

    The one that says more stays: when one fact's content words are a strict
    superset of the other's it survives whatever the dates; otherwise the
    newer one does. "Newer wins" alone lost information in the hand-labelled
    gold set (171 real facts): a newer copy is often the thinner one (an
    older fact has "voice and face" where the newer has only "face").
    """
    if gone < keep:
        return True
    return not keep < gone and keep_newer


def subsumed(gone, keep, keep_newer):
    """True when the model-less pass may retire text ``gone`` for text
    ``keep``: the older goes, and only to a newer fact that holds all of its
    content words and makes the same claim.

    ``same_claim`` also accepts a pair where the kept fact drops one content
    word of the other; retired unattended, that word would be gone. And one
    extra word on an older fact ("currently", "general") is no sign that it
    says more: retiring the newer copy for it was wrong 3 times in 10 on the
    gold set, against 5 right of 5 for older-goes.
    """
    g = claim_words(gone)
    return bool(g) and g <= claim_words(keep) and keep_newer and same_claim(gone, keep)


# --- what may run with nobody involved ---------------------------------------------

# The model-less pass's items lose nothing by construction (``subsumed``);
# ``apply`` checks it all the same before it retires one: at most this many
# content words of the retired fact may be missing from its survivor
# (``extra_words``). The model's own "restated" once covered "Danny likes
# space, planets, and black holes." for "Danny likes space and robots.", and
# "knows a person named Lisa and plays cards with her" for "knows people
# named Danny and Lisa"; what the model proposes now goes through a second
# look (``agreed_why``) and no word count.
AUTO_MAX_EXTRA = 2


# A possessive with one of these heads is still about the person: "Bob's
# favorite dinosaur is the Brontosaurus." states Bob's own taste, as "Bob is a
# fan of the Brontosaurus." does. Only ``agreed_why`` makes the exception (the
# second look has said the two are one claim; on the first real run,
# 2026-12-18, the subject check turned down two true repeats of this kind and
# nothing else). The model-less ``same_claim`` stays strict. A favorite
# someone is still someone else: "Bob's favorite uncle is a pilot." is not
# about Bob (``_SOMEONE``, a list, so a relation it lacks gets through and
# only the second look's own answer stands in the way).
_OWN_HEADS = frozenset(("favorite", "favourite"))
_SOMEONE = frozenset(
    "uncle aunt brother sister cousin nephew niece son daughter child kid baby "
    "mother father mom mum dad parent grandma grandpa grandmother grandfather "
    "grandparent wife husband partner girlfriend boyfriend friend neighbor "
    "neighbour roommate colleague coworker boss teacher student doctor person "
    "people dog cat pet".split())


def _subject_why(gone, keep, own=frozenset()):
    """'' unless one of two facts is about someone or something of the
    other's subject, else a note naming the heads. Heads in ``own`` are
    looked through (``_subject_heads``).

    Either way round: a survivor about someone of the retired fact's subject
    would stand for a claim it does not make, and a retired fact about
    someone of the survivor's subject ("Danny's friend Max is in second
    grade." for "Danny is in second grade.") would be lost.
    """
    heads = sorted(_subject_heads(keep, own) - words(gone))
    if heads:
        return f"its survivor is about another subject ({', '.join(heads)})"
    back = sorted(_subject_heads(gone, own) - words(keep))
    if back:
        return f"it is about another subject than its survivor ({', '.join(back)})"
    return ""


def agreed_why(reason, gone, keep):
    """'' when the model's retirement of text ``gone`` (for text ``keep``,
    '' for none), which the second look (night_jobs/verify.py) agreed with,
    may run with nobody involved, else a note saying why not.

    Two agreeing answers from the model stand where word counts once did
    (at least two shared content words, at most two lost); the hard vetoes
    stay. All six wrong calls on the gold set (171
    real facts, 2026-12-17) named a survivor that did not say what the
    retired fact said: the second look asks exactly that, and a number, a
    negation, a hedge or a change of subject is checked here, not trusted to it
    (a person's own favorite is not a change of subject: ``_OWN_HEADS``).
    That the survivor of a superseded fact is the newer is ``apply``'s check,
    from the dates.
    """
    if reason == "not_durable":
        return ""
    if reason not in ("restated", "superseded"):
        return f"{reason}: a person decides"
    if not (keep or "").strip():
        return f"{reason} without the fact that takes over; a person decides"
    if reason == "superseded":
        return ""
    differs = claim_differs(gone, keep) or _subject_why(gone, keep, _OWN_HEADS)
    return f"{differs}; a person decides" if differs else ""


def too_much_extra(entity, gone, keep):
    """'' when retiring text ``gone`` for text ``keep`` loses at most
    ``AUTO_MAX_EXTRA`` content words, else a note naming them (as written)."""
    extra = extra_words(entity, gone, keep)
    if len(extra) <= AUTO_MAX_EXTRA:
        return ""
    written = {}
    for w in sorted(claim_words(gone)):
        written.setdefault(stem(w), w)
    shown = sorted(written.get(w, w) for w in extra)
    return (f"holds {len(extra)} words its survivor lacks ({', '.join(shown)});"
            " a person decides")


# --- one fact for two --------------------------------------------------------------

# A merged fact is one short sentence: longer, it is a paragraph the prefetch
# offers whole for any of its words.
MERGE_MAX_CHARS = 300
# Content words (``content_words``) the merged fact may hold that neither
# source has: anything it adds was made up.
MERGE_MAX_NEW = 0
# Content words of the two sources the merged fact may leave out. Written
# for ten real near-duplicate pairs (2026-12-18), the careful merges lost
# none, and four of the ten that dropped a detail lost exactly one word ("is
# the secondary user" became "is a user"): at 1 those four passed.
MERGE_MAX_LOST = 0


def _marks(text):
    """The words of ``text`` a claim turns on: numbers, negation and update
    words (``_MUST_AGREE``) and hedges."""
    raw = words(text)
    return {w for w in raw if _DIGIT.match(w)} | (raw & _MUST_AGREE) | (raw & _HEDGES)


def _written(stems, *texts):
    """``stems`` as the texts spell them, quoted, in order."""
    spelled = {}
    for text in texts:
        for w in sorted(claim_words(text)):
            spelled.setdefault(stem(w), w)
    return ", ".join(f"'{spelled.get(w, w)}'" for w in sorted(stems))


def merge_why(entity, a, b, merged):
    """'' when text ``merged`` may replace both fact ``a`` and fact ``b``
    (facts about ``entity``) with nobody involved, else a note saying why not.

    Every word that carries the claim is checked from the texts: the merged
    fact holds every content word of the two (at most ``MERGE_MAX_LOST``
    missing), adds none (``MERGE_MAX_NEW``), keeps every number, negation and
    hedge of each and adds none, and says more than either alone (else it is
    a restatement, not a merge). Two facts that disagree, or one about
    someone of the other's subject, are not merged.

    Holding every word is not enough: the model's merges on the real facts
    (2026-12-18) included "... notes in the ledgers that may contain
    information about the lighthouse, which may include information about the
    lighthouse." So no content word may occur more often in the merged fact
    than in the source that uses it most.
    """
    merged = merged or ""
    if not claim_words(merged):
        return "the merged fact is empty"
    if "\n" in merged.strip() or "\r" in merged:
        return "the merged fact is more than one line"
    if len(merged.strip()) > MERGE_MAX_CHARS:
        return f"the merged fact is {len(merged.strip())} characters (at most {MERGE_MAX_CHARS})"
    differs = claim_differs(a, b)
    if differs:
        return f"the two facts disagree: {differs}"
    heads = (_subject_heads(a) - words(b)) | (_subject_heads(b) - words(a))
    if heads:
        return f"one is about another subject ({', '.join(sorted(heads))})"
    need, have = _marks(a) | _marks(b), _marks(merged)
    digits = sorted(w for w in need ^ have if _DIGIT.match(w))
    if digits:
        return f"the numbers differ ({', '.join(digits)})"
    if need - have:
        return f"loses {_written(need - have, a, b)}"
    if have - need:
        return f"adds {_written(have - need, merged)}"
    cm, ca, cb = (content_words(entity, t) for t in (merged, a, b))
    new = cm - ca - cb
    if len(new) > MERGE_MAX_NEW:
        return f"adds {_written(new, merged)}"
    lost = (ca | cb) - cm
    if len(lost) > MERGE_MAX_LOST:
        return f"loses {_written(lost, a, b)}"
    na, nb, nm = (_content_counts(entity, t) for t in (a, b, merged))
    twice = {w for w, n in nm.items() if n > max(na[w], nb[w])}
    if twice:
        return (f"says {_written(twice, merged)} more often than either fact does: "
                "the two put end to end, not one sentence")
    if any(same_claim(merged, x) and cm <= cx for x, cx in ((a, ca), (b, cb))):
        return "it says no more than one of the two: that is restated, not a merge"
    return ""
