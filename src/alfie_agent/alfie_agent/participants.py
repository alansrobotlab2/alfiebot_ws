"""
participants — who is in this conversation, and who said this turn.

Three things can name the speaker of an utterance, and each is wrong sometimes:

  * the **voice** (alfie_asr speaker ID): a name, `UNKNOWN_VOICE` when it was
    checked and matched nobody, '' when it was too short to check;
  * the **face the speech came from** (attention.Utterance): picked by the
    speech bearing (`doa`), or because it was the only face in view (`only`);
  * **who spoke last**, for a short follow-up nothing else can place.

`Roster.hear()` weighs them for one utterance and returns a `Speaker`:

  ==================  =========================  ============================
  voice               face                       result
  ==================  =========================  ============================
  a name              the same, or none          that name
  a name              another, by `doa`, and     the face (the voice's owner
                      the voice's owner is not   would have to be standing
                      in view                    exactly behind it)
  a name              another, otherwise         not identified: either one
  unknown / short     a known face by `doa`      the face
  unknown / short     the only face in view      probably that person
  short               none; nobody else around   probably whoever spoke last
  anything else                                  not identified
  ==================  =========================  ============================

Only a result with a `name` is safe to address by name. The model gets one
line per turn (`Speaker.line`) that says who is speaking and, when it is no
longer the person of the turn before, says that too; `Speaker.label` is the
shorter form kept with the turn in the history, so earlier turns stay
attributed to whoever said them (`render_history`).

The roster lasts one conversation (`reset()` when a new one starts).
"""
from dataclasses import dataclass

# Voice value for "speaker ID ran on enough audio and matched nobody".
UNKNOWN_VOICE = '?'


@dataclass
class Speaker:
    name: str = ''          # who said it; '' unless the evidence is good
    likely: str = ''        # best guess when there is no `name`
    basis: str = 'unknown'  # voice+face | voice | face | only-face |
                            # continuing | conflict | unknown
    maybe: tuple = ()       # candidates when not identified
    voice: str = ''         # what speaker ID said
    face: str = ''          # the known face the speech was matched to
    how: str = ''           # how that face was picked: doa | only | ''
    changed_from: str = ''  # the previous turn's speaker, when this is another
    line: str = ''          # for the model, on this turn
    label: str = ''         # for the model, on this turn once it is history

    @property
    def who(self):
        return self.name or self.likely

    @property
    def facts_for(self):
        """Whose facts answer "my ...": a name, '' (the primary user), or
        `UNKNOWN_VOICE` (nobody's: the speaker may be someone else)."""
        if self.who:
            return self.who
        if self.voice == UNKNOWN_VOICE or self.basis == 'conflict' or len(self.maybe) > 1:
            return UNKNOWN_VOICE
        return ''

    def describe(self):
        """One log line: the verdict and the evidence behind it."""
        if self.name:
            verdict = self.name
        elif self.likely:
            verdict = f'probably {self.likely}'
        elif self.maybe:
            verdict = f'not identified ({" or ".join(self.maybe)})'
        else:
            verdict = 'not identified'
        voice = {'': 'too short to tell', UNKNOWN_VOICE: 'not recognized'}.get(
            self.voice, self.voice)
        face = f'{self.face} by {self.how}' if self.face else 'none'
        was = f', was {self.changed_from}' if self.changed_from else ''
        return f'{verdict} [{self.basis}; voice: {voice}; face: {face}{was}]'


def _unique(names):
    out = []
    for n in names:
        if n and n not in out:
            out.append(n)
    return out


class Roster:

    def __init__(self, carry_s=45.0):
        # A short follow-up within this long of the last turn, with nobody else
        # around, is taken to be the same person going on.
        self.carry_s = carry_s
        self.reset()

    def reset(self):
        self._people = {}       # name -> turns spoken, in order of joining
        self._last = ''         # who the previous turn was put down to ('' = nobody)
        self._last_t = -1e9
        self._last_named = ''   # the most recent turn that had a name or a guess

    def names(self):
        """Everyone identified as a speaker in this conversation."""
        return sorted(self._people)

    def hear(self, voice, utt, now, in_view=()):
        """Who said this utterance? Nothing is recorded (see `record`).

        ``voice`` is the speaker ID result (see module docstring); ``utt`` the
        attention.Utterance for it, or None; ``in_view`` the known names seen
        around now; ``now`` a monotonic time.
        """
        tracks = list(utt.tracks) if utt is not None else []
        picked = utt.speaker if utt is not None else None
        face = picked.name if picked is not None else ''
        how = (utt.how if utt is not None else '') if face else ''
        seen = _unique([t.name for t in tracks])
        around = _unique(seen + list(in_view))
        strangers = any(not t.name for t in tracks)
        elsewhere = utt is not None and utt.off_camera and bool(tracks)
        recent = self._last if now - self._last_t <= self.carry_s else ''
        sp = Speaker(voice=voice, face=face, how=how)
        if voice not in ('', UNKNOWN_VOICE):
            if not face or face == voice:
                sp.name, sp.basis = voice, 'voice+face' if face else 'voice'
            elif how == 'doa' and voice not in around:
                sp.name, sp.basis = face, 'face'
            else:
                sp.basis, sp.maybe = 'conflict', (face, voice)
        elif face and how == 'doa':
            sp.name, sp.basis = face, 'face'
        elif face:
            sp.likely, sp.basis = face, 'only-face'
        elif (voice == '' and recent and not strangers and not elsewhere
              and set(around) <= {recent}):
            sp.likely, sp.basis = recent, 'continuing'
        else:
            # Nobody to name. Several known people about: say who it could be.
            maybe = _unique(around + [recent])
            sp.maybe = tuple(maybe) if len(maybe) > 1 else ()
        if sp.who and recent and sp.who != recent:
            sp.changed_from = recent
        sp.line, sp.label = self._line(sp), self._label(sp)
        return sp

    def record(self, sp, now):
        """``sp`` became a turn of the conversation."""
        if sp.name:
            self._people[sp.name] = self._people.get(sp.name, 0) + 1
        self._last, self._last_t = sp.who, now
        if sp.who:
            self._last_named = sp.who

    # --- what the model is told ---

    def _line(self, sp):
        if sp.who:
            text = f'Speaking: {"" if sp.name else "probably "}{sp.who}'
            if sp.changed_from:
                text += f' now, not {sp.changed_from}'
            if sp.basis == 'face':
                text += '; recognized by face' if sp.changed_from \
                    else ', recognized by face'
            return f'({text}{"." if sp.changed_from else ""})'
        if sp.maybe:
            return (f'(Speaker not identified: could be {" or ".join(sp.maybe)}. '
                    "Don't use a name.)")
        if sp.voice == UNKNOWN_VOICE:
            return "(Voice not recognized: don't assume who is speaking.)"
        if self._last_named:
            return (f"(Speaker not identified: don't assume it is "
                    f'{self._last_named}.)')
        return ''

    def _label(self, sp):
        if sp.name:
            return f'(Speaking: {sp.name})'
        if sp.likely:
            return f'(Speaking: probably {sp.likely})'
        # Worth saying only where a name could otherwise be read into it.
        if sp.maybe or sp.voice == UNKNOWN_VOICE or self._last_named:
            return '(Speaker not identified)'
        return ''


def user_turn(text, sp=None):
    """A user history entry for ``text``, attributed to ``sp`` (a Speaker)."""
    turn = {"role": "user", "content": text}
    if sp is not None:
        if sp.label:
            turn["speaker_line"] = sp.label
        if sp.name:
            turn["speaker"] = sp.name
        elif sp.likely:
            turn["speaker_guess"] = sp.likely
    return turn


def render_history(turns):
    """History as chat messages: each user turn under its speaker line."""
    out = []
    for t in turns:
        line = t.get("speaker_line")
        content = t.get("content", "")
        out.append({"role": t.get("role"),
                    "content": f'{line}\n{content}' if line else content})
    return out
