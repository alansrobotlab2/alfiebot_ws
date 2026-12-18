"""
gate — what to do with what was heard, and when Alfie is free to speak.

The decisions of agent_node, without its ROS, its threads and its clocks, so
that each can be read and tested on its own. agent_node gathers the facts and
carries out the verdict; nothing here changes anything.

  * ``State`` and its predicates answer "is he busy?" in one place. Five
    copies of that question had drifted apart in agent_node (the greeting, the
    senses, the announcements, the sign-off, a plan's next step): only two of
    them knew that a reply handed to the TTS but not yet audible is a reply
    under way, so a greeting could be spoken into the gap before an answer.
  * ``hear`` is the ladder a transcript goes down: stop word, an errand's
    answer, the GR00T quiet, a paused reply, the wake gate, the conversation
    words, and last a turn, or a hold when the speaker has gone on talking.
  * ``decide_pause`` is the same for the transcript that follows a paused
    reply.

``hear`` asks for its facts through a view (``Hearing``) and asks in the
ladder's order, each only when it gets that far: some cost a service call or a
string comparison, and a transcript dropped at the first rung needs none.
"""
from dataclasses import dataclass

from alfie_agent import conversation as convo

# A transcript arriving within this long of a wake may be the wake phrase
# itself, mis-heard: if it did not match a wake phrase and is this short, it
# is acknowledged rather than answered.
WAKE_UTTERANCE_SUPPRESS_S = 3.0
MAX_WAKE_UTTERANCE_WORDS = 2
# Room noise that never ends doesn't hold a plan's next step up for longer.
PLAN_VAD_WAIT_S = 10.0


@dataclass
class State:
    """What is going on at one moment, as agent_node knows it."""

    llm_ready: bool = True
    turn_running: bool = False      # a turn's worker is generating
    speaking: bool = False          # the TTS is playing audio
    audio_due: bool = False         # a reply's first clause is at the TTS, not yet audible
    held: bool = False              # a request waits for its speaker to finish (hold)
    paused: bool = False            # a reply is paused on a possible barge-in
    vad_speech: bool = False        # someone is talking
    announcements: bool = False     # something is queued to be said unprompted
    step_turn: bool = False         # a plan's step is being generated
    estopped: bool = False
    body_busy: bool = False         # a task, an errand or a plan (Body.busy)
    task_running: bool = False      # a task or an errand (Body.task_running)
    groot_active: bool = False      # a GR00T policy runs
    groot_quiet: bool = False       # ... and has the GPU: no LLM, no TTS
    quiet_period: bool = False      # ended by a closer: the wake word only

    def replying(self):
        """A reply is being written, is on its way to the speaker, or plays."""
        return self.turn_running or self.speaking or self.audio_due or self.held

    def may_sign_off(self):
        """Free to say the sign-off after a closer."""
        return not (self.groot_quiet or self.replying() or self.paused)

    def may_announce(self):
        """Free to say what is queued (timers, task ends, a plan's words).
        Not while a plan's step is thinking: its words come after it."""
        return self.may_sign_off() and not self.step_turn

    def free(self):
        """Nothing at all going on: he may start something unasked, such as a
        greeting. (A greeting during a closer's quiet period is dropped by its
        caller, not kept for later.)"""
        return self.llm_ready and not (
            self.replying() or self.paused or self.vad_speech or self.announcements
            or self.estopped or self.body_busy or self.groot_active)

    def free_for_senses(self):
        """As ``free``, and not just sent away: for reactions to a sound or a wave."""
        return self.free() and not self.quiet_period

    def plan_blocked(self, waited_s):
        """A plan's next step waits: someone is being answered or is talking,
        or the body is not the plan's yet. ``waited_s``: how long it has."""
        return (not self.llm_ready or self.replying() or self.paused
                or self.announcements or self.groot_quiet or self.task_running
                or (self.vad_speech and waited_s < PLAN_VAD_WAIT_S))


@dataclass
class Verdict:
    """What to do with a transcript. ``kind`` is one of the constants below."""

    kind: str
    command: str = ''       # the words to answer (turn, hold) or that were dropped
    why: str = ''           # for the log
    open: str = ''          # noqa: A003 - open the conversation first, for this reason
    closer: str = ''        # conversation.closer_kind, '' for a stopper
    busy: bool = False      # a reply was under way
    earlier: str = ''       # the running turn's request this one continues
    named: bool = False     # the utterance began with his name


MOTION_STOP = 'motion_stop'     # a stop word while something moves
ERRAND_ANSWER = 'errand_answer'  # the answer an errand is waiting for
GROOT_QUIET = 'groot_quiet'     # a GR00T run has the GPU: not answered
PAUSED = 'paused'               # a paused reply waits on this: decide_pause
EMPTY = 'empty'
NOT_READY = 'not_ready'         # the LLM is not up
ECHO = 'echo'                   # his own voice
NO_WAKE = 'no_wake'             # not said to him
WAKE_ACK = 'wake_ack'           # his name alone: listen
MENTION = 'mention'             # his name inside a sentence about him
WAKE_UTTERANCE = 'wake_utterance'   # the wake phrase itself, mis-heard
CLOSER = 'closer'               # an end word, or a stopper over a reply
BACKCHANNEL = 'backchannel'
TURN = 'turn'                   # answer ``command``
HOLD = 'hold'                   # keep ``command``: the speaker is still talking
RESUME = 'resume'               # decide_pause: go on with the paused reply


class Hearing:
    """The facts ``hear`` asks for. agent_node answers from its state; a test
    overrides what it needs. Each is asked at most once per transcript."""

    text_wake = True
    hold = True

    def moving(self):
        """Something moves that a stop word halts."""
        return False

    def wants_reply(self):
        """An errand asked someone a question and is waiting."""
        return False

    def is_echo(self):
        """The transcript is his own voice."""
        return False

    def groot_quiet(self):
        return False

    def paused(self):
        return False

    def llm_ready(self):
        return True

    def window_open(self):
        return False

    def attention(self):
        """(engaged, why): said to him without the wake word?"""
        return False, 'attention wake off'

    def wake_fresh(self):
        """The last wake started this conversation."""
        return False

    def since_wake(self):
        """Seconds since the last wake."""
        return 1e9

    def wake_during(self):
        """The last acoustic wake fired during this utterance."""
        return False

    def busy(self):
        """A reply is under way (State.replying, less a held request)."""
        return False

    def asked(self, busy):
        """What he said last ended with a question."""
        return False

    def unheard(self):
        """The running turn's request, when this utterance continues it."""
        return ''

    def held(self):
        """The request being held for its speaker to finish, '' for none."""
        return ''

    def speech_resumed(self):
        """Someone started talking again after this utterance ended."""
        return False


def hear(text, v):
    """The verdict on a transcript; ``v`` is a ``Hearing``."""
    # 0. Hard-wired stop: while the body is moving, a stop word halts it at
    #    once: no wake word, no LLM.
    if convo.is_motion_stop(text) and v.moving():
        return Verdict(MOTION_STOP, command=text)
    # 0b. An errand asked someone a question and is waiting for the answer (no
    #     wake word; his own question echoing back doesn't count).
    if text and v.wants_reply() and not v.is_echo():
        return Verdict(ERRAND_ANSWER, command=text)
    # 0c. A GR00T run has the GPU: only the stop above gets through. Not
    #     answered, not queued: by the time the run ends it is stale.
    if text and v.groot_quiet():
        return Verdict(GROOT_QUIET, command=text)
    # 1. A paused reply is waiting on exactly this decision.
    if v.paused():
        return Verdict(PAUSED, command=text)
    if not text:
        return Verdict(EMPTY)
    if not v.llm_ready():
        return Verdict(NOT_READY, command=text)
    # 2. His own voice leaking past the echo canceller.
    if v.is_echo():
        return Verdict(ECHO, command=text)

    # 3. Wake gating: the open window, or a transcript that opens with a wake
    #    phrase, or (when enabled) someone facing him and talking to him.
    after_wake = convo.split_wake(text)
    named = after_wake is not None
    opened = ''
    fresh, since_wake = None, None
    if not v.window_open():
        if v.text_wake and named:
            opened = 'transcript wake'
        else:
            engaged, why = v.attention()
            if not engaged:
                return Verdict(NO_WAKE, command=text, why=why)
            opened = f'attention wake ({why})'
        # Opening is a wake, and a fresh one: what follows sees it so.
        fresh, since_wake = True, 0.0
    else:
        fresh = bool(v.wake_fresh())
        if fresh and convo.mentions_name_midsentence(text) and \
                v.wake_during() and not convo.is_closer(text):
            # The acoustic wake fired on a *mention* ("did Alfie finish?").
            return Verdict(MENTION, command=text)

    command = after_wake if named else text
    if not command:
        # Bare wake phrase ("Hey Alfie"): acknowledge and keep listening.
        return Verdict(WAKE_ACK, open=opened, named=True)
    if not named and fresh and len(command.split()) <= MAX_WAKE_UTTERANCE_WORDS:
        if since_wake is None:
            since_wake = v.since_wake()
        if since_wake < WAKE_UTTERANCE_SUPPRESS_S and not convo.is_closer(command):
            # A short transcript right after a wake that did not match a wake
            # phrase is the (mis-heard) wake phrase itself. Keep listening.
            # (An end word is not that: "Hey Alfie... never mind.")
            return Verdict(WAKE_UTTERANCE, command=command, open=opened)

    # Busy also covers a short reply that is written but not yet audible:
    # without that, a new utterance in the gap got a second reply spoken after
    # the first instead of replacing it.
    busy = bool(v.busy())

    # 4. Conversation words.
    asked = v.asked(busy)
    closer = convo.closer_kind(command, after_question=asked)
    if closer or (busy and convo.is_stopper(command)):
        return Verdict(CLOSER, command=command, closer=closer, busy=busy, open=opened,
                       named=named)
    if convo.is_backchannel(command, after_question=asked):
        return Verdict(BACKCHANNEL, command=command, busy=busy, open=opened, named=named)

    # 5. A new request supersedes the running turn, speaking or silent, or
    #    continues it, if none of its reply has been heard yet.
    earlier = v.unheard() if busy else ''
    if earlier:
        command = f'{earlier} {command}'
    # ... and one that was being held for its speaker is this one's beginning.
    held = v.held()
    if held:
        command = f'{held} {command}'
    # The speaker is talking again already: what comes next belongs to this.
    kind = HOLD if v.hold and v.speech_resumed() else TURN
    return Verdict(kind, command=command, busy=busy, earlier=earlier, open=opened,
                   named=named)


def decide_pause(text, *, is_echo, asked):
    """The verdict on the transcript that follows a paused reply: RESUME (it
    was nothing), CLOSER (stop, and with ``closer`` end the conversation) or
    TURN (stop and answer ``command``). ``is_echo()`` -> bool, asked lazily;
    ``asked``: the reply under way ended what was heard of it with a question.
    """
    if not text:
        return Verdict(RESUME, why='empty transcript')
    if is_echo():
        return Verdict(RESUME, why=f'own echo: {text!r}')
    command = convo.split_wake(text)
    named = command is not None
    command = text if command is None else command
    if not command:
        return Verdict(RESUME, why='bare wake')
    closer = convo.closer_kind(command, after_question=asked)
    if not closer and convo.is_backchannel(command, after_question=asked):
        return Verdict(RESUME, why=f'backchannel: {command!r}')
    if closer or convo.is_stopper(command):
        return Verdict(CLOSER, command=command, closer=closer, busy=True)
    return Verdict(TURN, command=command, busy=True, named=named)


# --- what the model may answer with instead of words --------------------------------

PASS = '<pass>'


def is_pass(reply):
    """The reply is the model saying "that was not for me" (prompt_builder's
    rule): ``<pass>`` and nothing else worth saying."""
    rest = (reply or '').replace(PASS, '').strip(' \n\t.!,;:-—"\'')
    return PASS in (reply or '') and not rest
