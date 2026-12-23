"""
conversation — the words a conversation is managed with, as opposed to the
words it is about.

Ported from lloyd (agent-services/voice/conversation.py) with Alfie's name, plus
the transcript-side wake helpers from lloyd's gate:

* **Backchannels are not turns.** "Yeah.", "Okay.", "Mm." while Alfie talks is
  the listener listening. Answering one cost lloyd 59 seconds of speech nobody
  asked for. The exception is an answer: after a question, "yeah" means yes, so
  only the pure acknowledgements ("mm", "I see") stay backchannels.
* **Closers end the conversation** and, if Alfie is talking, stop him. They
  come in kinds (``closer_kind``): thanks ("thanks", "thank you"), bye
  ("goodbye", "see you later"), night, done ("that's all", "I'm good", "no
  thanks"), quiet ("stop", "never mind") and dismiss ("I wasn't talking to
  you", "not you"). The polite kinds get a short spoken sign-off
  (``sign_off``); quiet and dismiss get silence.
* **The transcript can wake Alfie.** An utterance that *opens* with a wake
  phrase (one leading "uh"/"um"/"oh" allowed, never two — "so I told Alfie" is
  the name, not an address) wakes him even when openWakeWord missed it. In
  lloyd this path caught 40 of 48 wake phrases against 17-23 for the acoustic
  model, with no false accepts.
* **A mention is not a request.** "Did Alfie finish?" sounds like "hi Alfie" to
  the acoustic model; a transcript naming him mid-sentence is dropped, while the
  name first or last ("what time is it, Alfie?") is still an address.
* **Echo.** A transcript that is mostly the words Alfie is saying is his own
  voice leaking past the AEC, not the user.
* **Lost.** A reply in which Alfie says he cannot tell what was meant
  (``is_lost_reply``) marks speech that was probably not for him.
"""
from __future__ import annotations

import re

_WORD = re.compile(r"[a-z0-9']+")

NAME = "alfie"
#: How Parakeet tends to spell the name. Matched as whole words.
NAME_SPELLINGS = frozenset({"alfie", "alfy", "alfi", "alphie", "alphy", "elfie"})

#: Acknowledgements that answer nothing — never a turn, even after a question.
PURE_BACKCHANNELS = frozenset({
    "mm", "mmm", "mhm", "mmhmm", "hmm", "uhhuh", "uh huh",
    "huh", "ah", "oh", "i see", "gotcha", "got it", "cool", "nice", "wow",
    "interesting", "crazy", "ha", "haha", "right right",
    "makes sense", "fair enough", "good to know", "love it", "no worries",
    "no problem", "well done", "good job", "nice one", "good stuff",
})

#: Acknowledgements that ARE answers when Alfie just asked something.
ANSWERING_BACKCHANNELS = frozenset({
    "yeah", "yea", "yep", "yup", "okay", "ok", "right", "sure", "alright",
    "all right", "yeah okay", "okay cool", "yeah yeah", "okay okay",
    "great", "good", "perfect", "awesome", "excellent", "sweet", "fine",
    "sounds good", "all good", "very good", "very nice",
})

#: Words with no meaning of their own inside an acknowledgement: "yeah, that's
#: great" is "yeah great". Never "is" or "that" — "Is that right?" asks.
_ACK_FILLERS = frozenset({"that's", "thats", "so", "really", "very", "pretty",
                          "um", "uh", "well"}) | NAME_SPELLINGS

#: Said to end the conversation, by kind. Matched on the whole utterance (around
#: acknowledgements and the name), so "stop the music" is a request, not a closer.
CLOSERS = {
    "thanks": frozenset({
        "thanks", "thank you", "thanks a lot", "thanks so much", "thanks very much",
        "thank you so much", "thank you very much", "many thanks", "thanks a bunch",
        "cheers", "appreciate it", "i appreciate it", "much appreciated",
        "thanks for the help", "thanks for your help", "thank you for the help",
        "thank you for your help",
    }),
    "bye": frozenset({
        "goodbye", "good bye", "bye", "bye bye", "see you", "see you later",
        "see ya", "see ya later", "talk to you later", "catch you later",
        "have a good one", "take care", "so long",
    }),
    "night": frozenset({
        "good night", "goodnight", "night night", "nighty night", "sweet dreams",
    }),
    "done": frozenset({
        "that's all", "thats all", "that is all", "that's it", "thats it",
        "that's it for now", "that's all for now", "that's all i need",
        "that's all i needed", "that's everything", "nothing else",
        "i'm done", "im done", "we're done", "all done", "i'm finished",
        "we're finished", "i'm good", "we're good", "all set", "i'm all set",
        "we're all set", "that'll do", "that will do", "that's enough",
        "no thanks", "no thank you", "go to sleep", "you can go", "you can go now",
        "dismissed", "you're dismissed", "end conversation", "end the conversation",
    }),
    "quiet": frozenset({
        "stop", "stop it", "stop talking", "quiet", "be quiet", "shush", "hush",
        "shut up", "never mind", "nevermind", "stop listening",
    }),
    "dismiss": frozenset({
        "not you", "no not you", "go away", "leave us alone", "leave me alone",
        "ignore that", "ignore me", "ignore us", "ignore this",
    }),
}
_CLOSER_KIND = {phrase: kind for kind, phrases in CLOSERS.items() for phrase in phrases}

#: Telling Alfie the talk was never his, wherever it falls in the utterance:
#: "sorry Alfie, I wasn't talking to you", "nobody asked you".
_DISMISS_RE = re.compile(
    r"\b(?:not|wasn't|weren't|isn't|aren't|wasnt|werent) (?:talking|speaking) to you\b"
    r"|\b(?:nobody|no one|didn't|wasn't|weren't|not) ask(?:ed|ing)? you\b"
    r"|\b(?:none of|mind) your (?:own )?business\b"
    r"|\b(?:stay|keep) out of (?:it|this)\b"
    r"|\bbutt out\b"
    r"|\bstop (?:listening|eavesdropping)\b")

#: A closer is at most this long: past it, the words are about something.
MAX_CLOSER_WORDS = 8

#: Said back when a conversation is closed politely. Quiet and dismiss get none.
SIGN_OFFS = {
    "thanks": ("You're welcome.", "Anytime.", "No problem."),
    "bye": ("Bye!", "See you later.", "Talk to you later."),
    "night": ("Good night.", "Night!"),
    "done": ("Okay.", "Alright."),
}

#: The subset that also stops speech mid-reply.
STOPPERS = frozenset({
    "stop", "stop it", "stop talking", "quiet", "be quiet", "shush", "hush",
    "enough", "never mind", "nevermind", "wait", "hold on", "hang on",
    "alfie stop", "okay stop", "ok stop",
})

#: One leading disfluency allowed before a wake phrase.
_LEAD_FILLERS = frozenset({"uh", "um", "oh", "er", "hmm", "ah", "okay", "ok"})
_WAKE_HEADS = frozenset({"hey", "hi", "hello", "okay", "ok", "yo"})


def normalize(text: str) -> str:
    """Lower-case words only, single-spaced: 'Yeah, okay.' -> 'yeah okay'."""
    t = (text or "").lower().replace("mm-hmm", "mmhmm").replace("uh-huh", "uhhuh")
    t = t.replace("’", "'")
    return " ".join(_WORD.findall(t))


def words(text: str) -> list[str]:
    return normalize(text).split()


def _canon_name(ws: list[str]) -> list[str]:
    return [NAME if w in NAME_SPELLINGS else w for w in ws]


def _ack_phrases(ws: list[str], vocab: frozenset):
    """Split words into vocabulary phrases, longest first; None if any word
    belongs to none."""
    out = []
    i = 0
    while i < len(ws):
        for k in (3, 2, 1):
            cand = " ".join(ws[i:i + k])
            if len(ws[i:i + k]) == k and cand in vocab:
                out.append(cand)
                i += k
                break
        else:
            return None
    return out


def ends_with_question(text: str) -> bool:
    """Did this spoken text end by asking something?"""
    t = (text or "").rstrip().rstrip("\"'”’)")
    return t.endswith("?")


def is_backchannel(text: str, after_question: bool = False) -> bool:
    """A short acknowledgement rather than something to answer."""
    if ends_with_question(text):
        return False
    n = normalize(text)
    if not n:
        return False
    if n in PURE_BACKCHANNELS:
        return True
    if not after_question and n in ANSWERING_BACKCHANNELS:
        return True
    kept = [w for w in n.split() if w not in _ACK_FILLERS]
    if not kept or len(kept) > 3:
        return False
    phrases = _ack_phrases(kept, PURE_BACKCHANNELS | ANSWERING_BACKCHANNELS)
    if phrases is None:
        return False
    if after_question:
        return all(ph in PURE_BACKCHANNELS for ph in phrases)
    return True


#: Words allowed around a closer without changing it: "okay, well, thanks Alfie".
_CLOSER_FILLERS = _ACK_FILLERS | frozenset({"please", "oh", "hey", "then", "now",
                                            "and", "for now", "buddy", "no", "yes"})
_CLOSER_VOCAB = (frozenset(_CLOSER_KIND) | PURE_BACKCHANNELS | ANSWERING_BACKCHANNELS
                 | _CLOSER_FILLERS)
_LONGEST_CLOSER = max(len(p.split()) for p in _CLOSER_VOCAB)


def closer_kind(text: str, after_question: bool = False) -> str:
    """How this utterance ends the conversation: 'thanks', 'bye', 'night',
    'done', 'quiet' or 'dismiss'; '' when it does not.

    The whole utterance must be closers, acknowledgements and the name ("Okay
    great, thanks Alfie"); the last closer in it names the kind ("that's all,
    thanks" is thanks). A dismissal ("I wasn't talking to you") counts
    anywhere in the utterance.

    After Alfie asked something, thanks behind an answer is the answer ("Want
    me to save it?" "Yes, thank you"), so only a bare thanks closes then.
    """
    ws = _canon_name(words(text))
    if not ws:
        return ""
    if _DISMISS_RE.search(" ".join(ws)):
        return "dismiss"
    if len(ws) > MAX_CLOSER_WORDS:
        return ""
    kind, answered = "", False
    i = 0
    while i < len(ws):
        for k in range(min(_LONGEST_CLOSER, len(ws) - i), 0, -1):
            cand = " ".join(ws[i:i + k])
            if cand in _CLOSER_KIND:
                kind = _CLOSER_KIND[cand]
            elif cand in ANSWERING_BACKCHANNELS or cand in ("yes", "no", "please"):
                answered = True
            elif cand not in _CLOSER_VOCAB:
                continue
            i += k
            break
        else:
            return ""   # a word that is neither closer nor acknowledgement
    if kind == "thanks" and after_question and answered:
        return ""
    if ends_with_question(text):
        return ""       # "That's it?" asks
    return kind


def is_closer(text: str, after_question: bool = False) -> bool:
    return bool(closer_kind(text, after_question))


def sign_off(kind: str, pick=None) -> str:
    """The line said back for a closer of ``kind`` ('' = say nothing)."""
    import random
    lines = SIGN_OFFS.get(kind)
    return (pick or random.choice)(lines) if lines else ""


_MOTION_STOP_RE = re.compile(r"\b(stop|halt|freeze|abort|cancel|let go)\b", re.I)


def is_motion_stop(text: str) -> bool:
    """A transcript that should halt robot motion: any stopper, or "stop" /
    "halt" / "freeze" / "abort" / "cancel" / "let go" anywhere in it. Deliberately looser
    than ``is_stopper`` — a missed stop moves the arms, a false one only pauses."""
    return is_stopper(text) or bool(_MOTION_STOP_RE.search(text or ""))


# What the ASR makes of a "stop" now and then ("Alfie's top.", "Alfie, stopped.").
_STOP_ALIKE_RE = re.compile(r"\b(stop\w*|top|stomp|stock)\b", re.I)


def confirms_stop(text: str) -> bool:
    """The transcript that follows the "stop" word model firing says stop.
    Looser again than ``is_motion_stop``: two listeners agree on it."""
    return is_motion_stop(text) or bool(_STOP_ALIKE_RE.search(text or ""))


def is_stopper(text: str) -> bool:
    n = " ".join(_canon_name(words(text)))
    if n.startswith(NAME + " ") and n[len(NAME) + 1:] in STOPPERS:
        return True
    if n.endswith(" " + NAME) and n[:-len(NAME) - 1] in STOPPERS:
        return True
    return n in STOPPERS


def split_wake(text: str):
    """If ``text`` opens with a wake phrase, return the command after it
    (possibly ""); otherwise None.

    "Hey Alfie, what time is it?" -> "what time is it?"; "Um, Alfie." -> "";
    "So I told Alfie" -> None (two words before the name, not an address).
    """
    raw = (text or "").split()
    ws = _canon_name([re.sub(r"[^a-z0-9']", "", w.lower()) for w in raw])
    i = 0
    if i < len(ws) and ws[i] in _LEAD_FILLERS and not (
            ws[i] in _WAKE_HEADS and i + 1 < len(ws) and ws[i + 1] == NAME):
        i += 1
    if i < len(ws) and ws[i] in _WAKE_HEADS and i + 1 < len(ws) and ws[i + 1] == NAME:
        i += 1
    if i < len(ws) and ws[i] == NAME:
        return " ".join(raw[i + 1:]).lstrip(" ,.!?;:-").strip()
    return None


def greets(text: str) -> bool:
    """A short transcript that opens as a wake phrase does ("Hey, LPs.", "Hi
    Alpie"): after the wake word fired, it is that phrase as the ASR spelled
    it. "Top five." after a false wake is not."""
    ws = words(text)
    return bool(ws) and ws[0] in _WAKE_HEADS


def mentions_name_midsentence(text: str) -> bool:
    """True when the name appears, but neither first (after a wake head or one
    filler) nor last: "did Alfie finish?", "I told Alfie", "Alfie's battery"."""
    ws = _canon_name(words(text))
    raw = (text or "").lower()
    if re.search(r"\balfie's\b", raw) and split_wake(text) is None:
        return True
    if NAME not in ws:
        return False
    if split_wake(text) is not None:
        return False
    return ws[-1] != NAME


def echo_overlap(heard: str, spoken: str) -> float:
    """Fraction of the transcript's words found in what Alfie was saying.

    Own-voice leakage past the AEC comes back as a fragment of the reply, so
    a high overlap means echo. Short transcripts are judged leniently by the
    caller (one word overlapping proves nothing).
    """
    hw = words(heard)
    if not hw:
        return 0.0
    sw = set(words(spoken))
    if not sw:
        return 0.0
    return sum(1 for w in hw if w in sw) / len(hw)


def longest_shared_run(heard: str, spoken: str) -> int:
    """Length of the longest run of consecutive words the transcript shares
    with what Alfie said. Echo comes back as a contiguous fragment of the reply;
    a user reusing a few of its words ("what time is it" after "...once upon a
    time...") does not."""
    hw, sw = words(heard), words(spoken)
    best = 0
    prev = [0] * (len(sw) + 1)
    for i in range(1, len(hw) + 1):
        cur = [0] * (len(sw) + 1)
        for j in range(1, len(sw) + 1):
            if hw[i - 1] == sw[j - 1]:
                cur[j] = prev[j - 1] + 1
                best = max(best, cur[j])
        prev = cur
    return best


def is_echo(heard: str, spoken: str, min_overlap: float = 0.6) -> bool:
    """Is this transcript Alfie's own voice leaking past the AEC?

    Most of its words must be in the reply AND they must include a run of at
    least three consecutive reply words (or the whole transcript, if shorter).
    The words a listener uses to stop him, and a bare wake, are never echo.
    The polite closers can be: Alfie says "thanks" and "bye" himself, and his
    own "Thanks for the correction!" must not end the conversation.
    """
    n = len(words(heard))
    # A bare wake ("Alfie.") is never echo; "Alfie lived in a workshop" can be,
    # when the reply itself named him.
    if n == 0 or is_stopper(heard) or closer_kind(heard) in ("quiet", "dismiss") \
            or split_wake(heard) == "":
        return False
    return (echo_overlap(heard, spoken) >= min_overlap
            and longest_shared_run(heard, spoken) >= min(3, n))


#: Alfie saying he cannot tell what was meant: the sign of speech that was not
#: for him (a side conversation, half a sentence). Checked on his own reply.
_LOST_RE = re.compile(
    # "Flip what?", "They were absolutely what?" — echoing a fragment back
    r"^(?!guess )[^.!?]{0,40}\bwhat\?"
    r"|\b(?:not (?:quite |really |still |entirely )?sure|don't know|do not know) "
    r"(?:exactly )?(?:what|who) (?:you|we|that|this|[\"“']|\w+ (?:or \w+ )?you)"
    r"|\bnot (?:quite |really )?following\b"
    r"|\bnot (?:quite |really )?sure i (?:follow|understand|caught|got|heard)"
    r"|\b(?:don't|do not) (?:quite |really )?(?:follow|understand)\b"
    r"|\b(?:didn't|did not|couldn't|could not) (?:quite )?catch\b"
    r"|\bmissed the rest\b"
    r"|\b(?:need|give me|without) (?:a little |a bit |a bit of |some )?more "
    r"(?:to go on|context|detail)"
    r"|\b(?:don't|do not) (?:really )?have (?:enough |any )?context\b"
    r"|\b(?:could|can|would) you (?:please )?(?:clarify|rephrase|repeat|be more specific"
    r"|say (?:it|that) again|say (?:a bit |a little )?more|explain what you mean)"
    r"|\bwhat do you mean\b"
    r"|\bfill me in\b"
    r"|\bwere you talking to me\b"
    r"|\b(?:a bit |a little )?lost on\b"
    r"|\b(?:doesn't|does not) (?:quite |really )?make sense to me\b", re.I)


def is_lost_reply(text: str) -> bool:
    """Did Alfie's own reply say he could not tell what was meant?

    One such reply is a clarifying question. Two in a row mean the talk is
    not for him, and the agent leaves the conversation (``lost_limit``).
    """
    return bool(_LOST_RE.search((text or "").replace("’", "'")))


#: Words about what is in front of him. With a model that can see, the camera
#: picture then goes along with them (agent_node ``picture_with_question``),
#: and the answer needs no `look` call first. Kept narrow: a picture nobody
#: asked about costs about a second.
_VISUAL_RE = re.compile(
    r"\b(?:what|who)(?:'s| is| are| was)? (?:this|that|these|those)(?: thing| things)?"
    r"(?! (?:about|supposed|mean|for|noise|sound|song|smell))\b"
    r"|\b(?:what|who|how many \w+|how many) (?:do|can|did) you see\b"
    r"|\b(?:do|can|did) you see (?!what i mean|my point|the point|why|how)"
    r"|\bwhat am i (?:holding|wearing|doing|pointing at|showing you|carrying)\b"
    r"|\bwhat(?:'s| is) (?:in|on) my (?:hand|hands|shirt|head|face|lap)\b"
    r"|\bwhat(?:'s| is) (?:in front of|around|behind) (?:you|me)\b"
    r"|\bhow many fingers\b"
    r"|\b(?:take a )?look at (?:this|that|these|those|me|my|what)\b"
    r"|\b(?:can|could) you (?:read|see) (?:this|that|these|what|me|my)\b"
    r"|\bwhat colou?r (?:is|are) (?:this|that|these|those|my|the)\b"
    r"|\bhow do i look\b"
    r"|\bwhat does (?:this|that|it) (?:say|look like)\b"
    r"|\bwho(?:'s| is) (?:here|there|in the room|with me|in front of you)\b"
    r"|\bdescribe (?:what you see|this|that|the room|me)\b", re.I)


def is_visual(text: str) -> bool:
    """Are these words about what is in front of him right now?"""
    return bool(_VISUAL_RE.search((text or "").replace("’", "'")))


#: Said when a turn failed (the LLM server down or not answering), so that the
#: person is not left waiting for nothing; the second when it failed twice
#: running.
TURN_FAILED = "Sorry, something went wrong on my end. Could you say that again?"
TURN_FAILED_AGAIN = "My language model isn't answering right now, so I can't reply."

#: Told to the model when the utterance opened with his name: it is for him
#: (prompt_builder's <pass> rule).
NAMED_NOTE = "(They said your name.)"

#: Spoken before a slow tool runs, when the model said nothing first: what
#: Alfie is doing (contextual fillers raise rapport as well as perceived speed).
TOOL_FILLERS = {
    "look": "Let me take a look.",
    "identify_room": "Let me see where we are.",
    "learn_room": "Let me have a good look around.",
    "vault_search": "Let me check my notes.",
    "vault_read": "Let me check my notes.",
    "vault_write": "Let me write that down.",
    "learn_pet": "Let me get a good look.",
}
#: Any other wait: a thinking sound ("One moment." until 2026-12-21). Libra has no
#: tag for one, it reads the word; this spelling is the one that was heard to work.
GENERIC_FILLER = "Hmmmm."
PROGRESS_LINE = "Still working on it."


def greeting(name: str, hour: int | None = None, pick=None) -> str:
    """Say hello to a known face that just arrived (alfie_face ``faces/arrived``).

    The time of day picks the set; ``pick`` (default ``random.choice``) one line.
    """
    import random
    if hour is None:
        import datetime
        hour = datetime.datetime.now().hour
    if 5 <= hour < 12:
        lines = ["Good morning, {n}!", "Morning, {n}!", "Hi {n}, good morning."]
    elif 12 <= hour < 17:
        lines = ["Good afternoon, {n}!", "Hi {n}!", "Hey {n}."]
    elif 17 <= hour < 23:
        lines = ["Good evening, {n}!", "Hi {n}!", "Hey {n}, good evening."]
    else:
        lines = ["Hi {n}.", "Oh, hi {n}."]
    return (pick or random.choice)(lines).format(n=name)


def greeting_note(name: str, line: str) -> str:
    """Tell the next turn that Alfie said hello first (``line`` to ``name``).

    Without it the model never knew: "Good morning, Alfie" got "Good morning,
    Alan!" back, the same greeting twice, as if he had not spoken first.
    """
    return (f'You greeted {name} unprompted a moment ago, when they came into '
            f'view: "{line}". If they are greeting you back, the hello is done: '
            "don't greet them again; carry on from it as the one who spoke first.")


def pet_greeting(name: str, pick=None) -> str:
    """Say hello to a known pet that just turned up (alfie_face ``pets/arrived``)."""
    import random
    lines = ["Hi {n}!", "Hello, {n}!", "Hey {n}, good dog.", "There's {n}!"]
    return (pick or random.choice)(lines).format(n=name)
