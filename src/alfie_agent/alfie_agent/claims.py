"""
claims — when two facts make the same claim, and when one may stand for the other.

The rules about a pair of facts, in one place: the write gate
(``tools/facts.py``: a new fact that adds nothing is not filed), the night's
proposals (``night_jobs/consolidate.py``: which fact of a pair to retire, and
whether that may run with nobody involved) and their check before anything
changes (``night_jobs/apply.py``) all ask here. A rule tuned in one of them
and not the others fails closed, silently: consolidate proposes an automatic
item that apply then refuses.

Pure: text in, booleans, word sets and reasons out. No file is read and
nothing else of the package is imported (``test/test_night_imports.py``).

Not here: ``night_jobs/measure.py``'s near-duplicate count keeps its own,
frozen word list, so the nightly series stays comparable.
"""
import re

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


def shared_words(entity, a, b):
    """The content words texts ``a`` and ``b`` share."""
    return content_words(entity, a) & content_words(entity, b)


def extra_words(entity, gone, keep):
    """The content words of ``gone`` that ``keep`` lacks: what would be lost
    if ``gone`` were retired for ``keep``."""
    return content_words(entity, gone) - content_words(entity, keep)


# --- the same claim (lloyd agent_mcp/fact_write_gate.py::same_claim) ---------------

def _subject_heads(text):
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
    """
    low = _lower(text)
    cut = next((m.start() for m in _ALNUM.finditer(low) if m.group() in _VERBISH), len(low))
    heads = set()
    for m in _POSSESSIVE.finditer(low, 0, cut):
        head = next((w for w in _ALNUM.findall(low[m.end():]) if w not in _RESTATE_IGNORED),
                    None)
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

# A model's restated answer is applied unattended only when the two facts
# share at least this many content words (``shared_words``). One wrong line
# from the model otherwise retired "Alan is allergic to penicillin." as
# restated by "Alan plays jazz piano." with nobody involved. Measured on the
# gold set (2026-12-17): 42 of its 46 restated pairs share 2 or more, against
# 14 % of the other pairs that share a request and 4 % of all other
# same-entity pairs. Below it the item is still proposed, for a person.
AUTO_MIN_SHARED = 2
# ... and only when the retired fact holds at most this many content words
# its survivor lacks (``extra_words``): "restated" by the model also covered
# "Danny likes space, planets, and black holes." for "Danny likes space and
# robots.", and "knows a person named Lisa and plays cards with her" for
# "knows people named Danny and Lisa". On the first real run's saved replies
# (2026-12-17) every such loss added 3 or more words; of the pairs adding 2
# or fewer, 9 of 10 were right (the miss kept the other copy of one pair).
AUTO_MAX_EXTRA = 2
# A superseded answer never runs unattended: that something stopped being
# true is for a person to judge, and sharing words is no evidence for it (only
# 6 of the gold set's 67 superseded pairs share two; the first real run's one
# wrong automatic item was "left hand is stuck in an open position" retired for
# a list of gestures that shared two words by accident).


def unattended_why(entity, reason, gone, keep):
    """'' when the model's ``reason`` for retiring text ``gone`` for text
    ``keep`` may run with nobody involved, else a note saying why not.

    Asked by ``consolidate`` (which sets ``auto``) and by ``apply`` (which
    checks again from the item's texts, whatever its ``auto`` says)."""
    if reason != "restated":
        return f"{reason}: a person decides"
    differs = claim_differs(gone, keep)
    if differs:
        return f"{differs}; a person decides"
    shared = shared_words(entity, gone, keep)
    if len(shared) < AUTO_MIN_SHARED:
        return (f"shares {len(shared)} content word{'' if len(shared) == 1 else 's'}"
                " with its survivor; a person decides")
    lost = too_much_extra(entity, gone, keep)
    if lost:
        return lost
    # Either way round: a survivor about someone of the retired fact's
    # subject would stand for a claim it does not make, and a retired fact
    # about someone of the survivor's subject ("Danny's friend Max is in
    # second grade." for "Danny is in second grade.") would be lost.
    shift = subject_shift(gone, keep)
    if shift:
        return f"{shift}; a person decides"
    back = _subject_heads(gone) - words(keep)
    if back:
        return (f"it is about another subject than its survivor "
                f"({', '.join(sorted(back))}); a person decides")
    return ""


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
