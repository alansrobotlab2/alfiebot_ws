"""agent_node: what a transcript does, end to end through gate.hear, on a node
with no ROS; and how a turn ends (said nothing, failed, replaced)."""
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from alfie_agent import agent_node, conversation as convo, gate, tools
from alfie_agent.agent_node import AgentNode
from alfie_agent.participants import Roster, Speaker


class Body:
    def __init__(self):
        self.moving = self.groot = self.unsure = False
        self.stopped = 0
        self.replies = []

    def busy(self):
        return self.moving

    def task_running(self):
        return self.moving

    def groot_active(self):
        return self.groot

    def groot_maybe_active(self):
        return self.groot or self.unsure

    def head_moving(self):
        return False

    def wants_reply(self):
        return False

    def give_reply(self, text):
        self.replies.append(text)

    def stop_all(self, why=None):
        self.stopped += 1
        return ['task']

    def stop_gestures(self):
        pass


def node():
    """An AgentNode that never saw __init__: the state the transcript path
    reads, real methods, and mocks where ROS would be."""
    n = AgentNode.__new__(AgentNode)
    log = SimpleNamespace(lines=[])
    log.info = log.warn = log.error = lambda text, **kw: log.lines.append(text)
    n.get_logger = lambda: log
    n.log = log
    n.body = Body()
    n._lock = threading.Lock()
    n._turn = 100
    n.text_wake, n.quiet_during_groot, n.closer_ack = True, True, True
    n.followup_window_s, n.question_window_s, n.closed_quiet_s = 6.0, 10.0, 120.0
    n.merge_gap_s, n.hold_max_s, n.echo_overlap, n.lost_limit = 3.0, 4.0, 0.6, 2
    n.attention_wake = 'off'
    n.filler_after_s, n.progress_every_s = 2.5, 8.0
    n._llm_ready = True
    n._episode_turns, n._episode_model_groups, n._unprompted_notes = [], [], []
    n._interrupt_note = None
    n._active_turn, n._active_text, n._active_who = 0, '', None
    n._active_end, n._active_record, n._active_tools = 0.0, None, False
    n._held, n._failed_turns, n._lost = None, 0, 0
    n._filler_said, n._heard, n._reply_said, n._last_reply = [], [], [], ''
    n._audio_due, n._turn_running, n._step_turn = 0.0, False, 0
    n._timeline, n._timeline_logged = None, False
    n._said_any, n._in_tools, n._fillers = False, False, 0
    n._listen_until, n._wake_time, n._wake_fresh = 0.0, 0.0, False
    n._wake_word_t, n._active_named = -1e9, False
    n._closed, n._quiet_until, n._signoff, n._greet = False, 0.0, None, None
    n._speaking, n._speak_start, n._speak_end = False, 0.0, 0.0
    n._vad_speech, n._vad_change, n._paused, n._pause_time = False, 0.0, False, 0.0
    n._stop_at, n.stop_confirm_s, n.false_interruption_s = 0.0, 1.2, 2.0
    n._announcements, n._estopped, n._generating = [], False, False
    n._heard_speaker, n._heard_utt = '', None
    n.roster = Roster(carry_s=45.0)
    n.attention = MagicMock()
    n.attention.utterance.return_value = None
    n.convlog = MagicMock()
    for pub in ('tts_stop_pub', 'tts_pause_pub', 'detection_pub', 'generating_pub',
                'speech_pub', 'base_pause_pub'):
        setattr(n, pub, MagicMock())
    n._in_view = lambda: ([], 0)
    n.started = []       # (command, named) of each turn started
    n._run_turn = lambda command, turn, note, tl, who, named=False: \
        n.started.append((command, named))

    def open_conversation(why, signal=True, wake=True):
        now = time.monotonic()
        n.opened.append(why)
        n._listen_until = max(n._listen_until, now + n.followup_window_s)
        n._wake_time, n._wake_fresh, n._closed = now, True, False
    n.opened = []
    n._open_conversation = open_conversation
    return n


def hear(n, text, ago=0.0, duration=1.0):
    """A transcript whose speech ended ``ago`` seconds back."""
    AgentNode.on_asrresult(n, SimpleNamespace(
        asrresult=text, speaker='', speaker_score=0.0, speech_end=time.time() - ago,
        duration=duration, asr_seconds=0.0, reason='', turn_prob=0.0))
    time.sleep(0.02)        # the turn's thread


def listening(n):
    n._listen_until = time.monotonic() + 6.0
    return n


# --- the wake gate ---------------------------------------------------------------------

def test_nothing_happens_without_a_wake_word():
    n = node()
    hear(n, 'what time is it')
    assert n.started == [] and n.opened == []


def test_his_name_opens_the_conversation_and_the_rest_is_the_request():
    n = node()
    hear(n, 'Hey Alfie, what time is it?')
    assert n.opened == ['transcript wake']
    assert n.started == [('what time is it?', True)]
    assert n._turn_running and n._active_text == 'what time is it?'


def test_his_name_alone_opens_and_waits():
    n = node()
    hear(n, 'Hey Alfie.')
    assert n.opened == ['transcript wake'] and n.started == []


def test_in_an_open_window_no_name_is_needed():
    n = listening(node())
    hear(n, 'what time is it')
    assert n.started == [('what time is it', False)]


def test_what_follows_the_wake_phrase_is_for_him():
    """Two transcripts: "Hey Alfie.", then "is it going to rain today"."""
    n = node()
    AgentNode.on_wake(n, SimpleNamespace(data='hey alfie'))
    hear(n, 'Hey, Alfie.')
    assert n.started == [] and 'Wake acknowledged' in n.log.lines[-1]
    hear(n, 'is it going to rain today')
    assert n.started == [('is it going to rain today', True)]
    n._wake_word_t -= agent_node.WAKE_NAMED_S
    n._wake_time -= 10.0                # (the wake was a while ago by now)
    n._heard, n._said_any = ['No rain today.'], True        # the answer was heard
    hear(n, 'and tomorrow')
    assert n.started[-1] == ('and tomorrow', False)


def test_the_wake_phrase_as_the_asr_misspelled_it_counts_too():
    n = node()
    AgentNode.on_wake(n, SimpleNamespace(data='hey alfie'))
    hear(n, 'Hey, LPs.')
    assert n.started == [] and 'Ignoring wake utterance' in n.log.lines[-1]
    hear(n, 'What kinds of things can you do now?')
    assert n.started == [('What kinds of things can you do now?', True)]


def test_the_wake_word_model_firing_alone_names_nothing():
    """The bare-name model at 0.54 on two people talking (2026-12-17): what
    they said next went to the model as said to him, and had to be answered."""
    n = node()
    AgentNode.on_wake(n, SimpleNamespace(data='alfie'))
    n._wake_time -= 3.0
    hear(n, 'That was the one I left out.')
    assert n.started == [('That was the one I left out.', False)]
    # ... nor after a short scrap of their talk taken for the wake phrase.
    n = node()
    AgentNode.on_wake(n, SimpleNamespace(data='alfie'))
    hear(n, 'Top five.')
    assert n.started == []
    hear(n, 'What are they saying?')
    assert n.started == [('What are they saying?', False)]


def test_a_request_that_goes_on_keeps_its_name():
    n = node()
    hear(n, 'Alfie, turn on the light', ago=0.5)
    hear(n, 'in the kitchen', duration=0.4)
    assert n.started[-1] == ('turn on the light in the kitchen', True)


def test_an_end_word_closes_and_is_not_answered():
    n = listening(node())
    hear(n, 'thank you')
    assert n.started == [] and n._closed and n._signoff is not None
    assert n._window_open() is False


def test_a_backchannel_is_not_a_turn():
    n = listening(node())
    hear(n, 'okay')
    assert n.started == [] and not n._closed


# --- over a reply -------------------------------------------------------------------------

def test_a_request_over_a_spoken_reply_replaces_it():
    n = listening(node())
    hear(n, 'what time is it')
    n._heard, n._said_any = ['It is five.'], True        # some of the reply was heard
    hear(n, 'and what is the weather')
    assert n.started[-1] == ('and what is the weather', False)
    assert n.tts_stop_pub.publish.called
    assert 'They heard only this much' in (n._interrupt_note or '') or len(n.started) == 2


def test_a_request_that_goes_on_before_any_reply_was_heard_is_answered_as_one():
    n = listening(node())
    hear(n, 'turn on the light', ago=0.5)
    hear(n, 'in the kitchen', ago=0.0, duration=0.4)      # began right after the first
    assert n.started[-1] == ('turn on the light in the kitchen', False)


def test_the_stop_word_halts_motion_without_a_wake_word():
    n = node()
    n.body.moving = True
    hear(n, 'Alfie, stop!')
    assert n.body.stopped == 1 and n._announcements == ['Stopped.'] and n.started == []


def test_the_stop_word_works_when_the_groot_client_has_gone_silent():
    """Its last status said active and none has come since (Body.groot_maybe_active)."""
    n = node()
    n.body.unsure = True
    hear(n, 'stop')
    assert n.body.stopped == 1


def test_a_groot_run_is_not_talked_over():
    n = listening(node())
    n.body.groot = True
    hear(n, 'what time is it')
    assert n.started == [] and n.body.stopped == 0


# --- holding a request while its speaker goes on ---------------------------------------------

def speaking_again(n):
    """The VAD says someone started talking just now."""
    n._vad_speech, n._vad_change = True, time.monotonic()


def test_a_request_is_held_while_its_speaker_is_talking_again():
    n = listening(node())
    speaking_again(n)
    hear(n, 'turn on the', ago=0.3)
    assert n.started == [] and n._held.command == 'turn on the'
    assert n._window_open()                 # the conversation does not lapse meanwhile
    n._vad_speech = False
    hear(n, 'kitchen light please')
    assert n.started == [('turn on the kitchen light please', False)] and n._held is None


def test_speech_that_began_before_the_utterance_ended_does_not_hold_it():
    """A VAD that never dropped (room noise) must not delay every answer."""
    n = listening(node())
    n._vad_speech, n._vad_change = True, time.monotonic() - 5.0
    hear(n, 'what time is it', ago=0.3)
    assert n.started == [('what time is it', False)]


def test_hold_off_answers_at_once():
    n = listening(node())
    n.hold_max_s = 0.0
    speaking_again(n)
    hear(n, 'turn on the', ago=0.3)
    assert n.started == [('turn on the', False)]


def test_a_held_request_is_answered_when_no_more_words_come():
    n = listening(node())
    speaking_again(n)
    hear(n, 'what time is it', ago=0.3)
    assert n.started == []
    # ... it was a cough: the VAD drops, and no transcript follows.
    n._vad_speech, n._vad_change = False, time.monotonic() - agent_node.HOLD_QUIET_S - 0.1
    n._open_sent, n._open_sent_t, n.open_pub = True, time.monotonic(), MagicMock()
    n.barge_mode, n.senses = 'off', None
    AgentNode._on_tick(n)
    time.sleep(0.02)
    assert n.started == [('what time is it', False)] and n._held is None


def test_a_held_request_is_not_held_for_ever():
    n = listening(node())
    speaking_again(n)
    hear(n, 'what time is it', ago=0.3)
    n._held.since -= n.hold_max_s + 0.1
    n._open_sent, n._open_sent_t, n.open_pub = True, time.monotonic(), MagicMock()
    n.barge_mode, n.senses = 'off', None
    AgentNode._on_tick(n)
    time.sleep(0.02)
    assert n.started == [('what time is it', False)]


def test_an_empty_transcript_releases_what_was_held():
    n = listening(node())
    speaking_again(n)
    hear(n, 'what time is it', ago=0.3)
    hear(n, '')
    assert n.started == [('what time is it', False)]


def test_an_end_word_drops_what_was_held():
    n = listening(node())
    speaking_again(n)
    hear(n, 'turn on the', ago=0.3)
    hear(n, 'never mind')
    assert n.started == [] and n._held is None and n._closed


def test_a_held_request_counts_as_a_reply_under_way():
    n = listening(node())
    speaking_again(n)
    hear(n, 'what time is it', ago=0.3)
    state = AgentNode._state(n)
    assert state.held and state.replying() and not state.may_announce()


# --- how a turn ends ----------------------------------------------------------------------------

def turn_node(monkeypatch, reply=None, raises=None, said='', tainted=False):
    """A node about to run turn 7, with harness.run_turn scripted."""
    n = MagicMock()
    n._lock = threading.Lock()
    n._turn = n._active_turn = 7
    n._active_record, n._lost, n.lost_limit, n._failed_turns = None, 0, 2, 0
    n.faithful_history, n.prefetch_enabled, n.ambient_enabled = True, False, False
    n.side_talk_pass, n.llm_vision, n.picture_with_question = True, False, True
    n._episode_turns, n._episode_model_groups = [], []
    n._episode_untrusted = False
    n._in_view.return_value = n._pets_in_view.return_value = ([], False)
    n._seeing_line.return_value = ''
    n._gestures = ()
    n.active_token_budget = 1000
    n.seen = {}
    for name in ('_run_turn', '_record_turn', '_is_current'):
        setattr(n, name, getattr(AgentNode, name).__get__(n))

    def run_turn(text, history, *, on_text, transcript, **kw):
        n.seen.update(kw, text=text)
        if raises:
            raise raises
        if said:
            on_text(said)
        transcript['messages'] = [{'role': 'user', 'content': text},
                                  {'role': 'assistant', 'content': reply}]
        transcript['tainted'] = tainted
        return reply
    monkeypatch.setattr(agent_node.harness, 'run_turn', run_turn)
    return n


def run(n, text='what time is it', named=False):
    n._run_turn(text, 7, None, MagicMock(marks={}), Speaker(), named)


def test_a_pass_says_nothing_and_leaves_no_trace_in_the_history(monkeypatch):
    n = turn_node(monkeypatch, reply='<pass>')
    run(n, 'did you get the milk')
    n._say.assert_not_called()
    assert n._episode_turns == [] and n._lost == 1
    n._leave_lost.assert_not_called()
    assert n._turn_running is False


def test_a_second_pass_in_a_row_leaves_the_conversation(monkeypatch):
    n = turn_node(monkeypatch, reply='<pass>')
    n._lost = 1
    run(n, 'no, the other one')
    n._leave_lost.assert_called_once_with('passed')


def test_a_pass_with_the_rule_off_is_just_an_odd_reply(monkeypatch):
    n = turn_node(monkeypatch, reply='<pass>')
    n.side_talk_pass = False
    n._lost = 1
    run(n)
    assert n._lost == 1          # not counted, and he does not leave
    n._leave_lost.assert_not_called()


def test_a_turn_that_fails_says_so_instead_of_leaving_them_waiting(monkeypatch):
    n = turn_node(monkeypatch, raises=RuntimeError('Read timed out'))
    run(n)
    n._say.assert_called_once_with(convo.TURN_FAILED, 7)
    assert n._failed_turns == 1 and n._last_reply == convo.TURN_FAILED
    assert n._episode_turns == [] and n._turn_running is False
    run(n)
    assert n._say.call_args[0] == (convo.TURN_FAILED_AGAIN, 7) and n._failed_turns == 2


def test_a_turn_that_works_clears_the_failure_count(monkeypatch):
    n = turn_node(monkeypatch, reply='It is five.', said='It is five.')
    n._failed_turns = 2
    run(n)
    assert n._failed_turns == 0


def test_a_turn_that_ends_while_the_next_one_starts_leaves_its_flags_alone(monkeypatch):
    """The worker saw itself current, then the next turn started (as
    _start_turn does: id and flag under the lock) before it cleared the flag."""
    n = turn_node(monkeypatch, reply='It is five.', said='It is five.')
    current = n._is_current
    n._turn_running = True

    def then_the_next_turn_starts(turn):
        ok = current(turn)
        with n._lock:
            n._turn += 1
            n._turn_running = True
        return ok
    n._is_current = then_the_next_turn_starts
    run(n)
    assert n._turn_running is True
    n.publish_generating.assert_called_once_with(True)      # never False


def test_the_guard_and_the_name_go_to_the_model(monkeypatch):
    n = turn_node(monkeypatch, reply='It is five.', said='It is five.')
    run(n, named=True)
    assert n.seen['guard'] is tools.guard
    assert n.seen['text'].startswith(convo.NAMED_NOTE)
    assert n.seen['pictures'] is None
    n._look_picture.assert_not_called()


def test_words_about_what_is_in_front_of_him_take_the_picture_along(monkeypatch):
    n = turn_node(monkeypatch, reply='A red mug.', said='A red mug.')
    n.llm_vision = True
    n._look_picture.return_value = b'jpeg'
    run(n, 'what is this?')
    assert n.seen['pictures'] == [b'jpeg']
    n = turn_node(monkeypatch, reply='Five.', said='Five.')
    n.llm_vision = True
    run(n, 'what time is it?')
    assert n.seen['pictures'] is None


def test_an_episode_that_read_the_web_is_marked(monkeypatch):
    n = turn_node(monkeypatch, reply='It said so.', said='It said so.', tainted=True)
    run(n)
    assert n._episode_untrusted is True


@pytest.mark.parametrize('text, visual', [
    ('who do you see right now?', True), ('What am I holding?', True),
    ('what is this', True), ('can you read this', True), ('how many fingers', True),
    ('what colour is my shirt', True), ('do you see the dog', True),
    ('what time is it', False), ('what is that about', False),
    ('do you see what I mean', False), ('what is that noise', False),
    ('clean the room', False)])
def test_is_visual(text, visual):
    assert convo.is_visual(text) is visual


def test_gate_pass_marker_matches_the_harness():
    from alfie_agent import harness
    assert harness.SpokenFilter.PASS == gate.PASS
    f = harness.SpokenFilter()
    assert f.feed('<pa') + f.feed('ss>') + f.flush() == '' and f.passed
    f = harness.SpokenFilter()
    assert f.feed('a <pair> of shoes') + f.flush() == 'a <pair> of shoes'


def test_a_look_in_a_turn_that_has_the_picture_is_not_a_second_picture(monkeypatch):
    n = turn_node(monkeypatch, reply='A red mug.', said='A red mug.')
    n.llm_vision = True
    n._look_picture.return_value = b'jpeg'
    asked = []
    monkeypatch.setattr(tools.see, 'look_again', lambda a: asked.append(a) or {'seeing': True})
    monkeypatch.setattr(tools, 'call_tool', lambda name, a: {'called': name})
    run(n, 'what is this?')
    call = n.seen['call_tool']
    assert call('look', {'look_for': 'a mug'}) == {'seeing': True}
    assert asked == [{'look_for': 'a mug'}]
    assert call('current_datetime', {}) == {'called': 'current_datetime'}
    # ... without a picture in the turn, `look` is the usual one.
    n = turn_node(monkeypatch, reply='Five.', said='Five.')
    run(n, 'what time is it?')
    assert n.seen['call_tool']('look', {}) == {'called': 'look'}


def test_words_that_began_with_his_name_must_be_answered(monkeypatch):
    """The harness asks again when the model passes on them (harness.run_turn)."""
    n = turn_node(monkeypatch, reply='Yes?', said='Yes?')
    run(n, 'what do you think', named=True)
    assert n.seen['must_answer'] is True
    n = turn_node(monkeypatch, reply='Yes?', said='Yes?')
    run(n, 'what do you think')
    assert n.seen['must_answer'] is False


# --- a reply that starts over (the model's draft, then the answer again) -------------------------

HOLDING = ("<gasp>\n\nYou're holding a glass with a drink in it. Looks like you're relaxing "
           "on the couch with your laptop nearby.\n\n<point_forward>\n\nYou're holding a glass "
           "with a drink in it. Looks like you're relaxing on the couch with your laptop "
           "nearby.")


def streamed(monkeypatch, n, raw, step=7):
    """harness.run_turn giving ``raw`` a few characters at a time, and
    stopping as the real one does when the turn is no longer wanted."""
    sent = []

    def run_turn(text, history, *, on_text, is_current, **kw):
        for i in range(0, len(raw), step):
            if not is_current():
                return None
            sent.append(raw[i:i + step])
            on_text(raw[i:i + step])
        return raw
    monkeypatch.setattr(agent_node.harness, 'run_turn', run_turn)
    return sent


def test_a_reply_that_starts_over_is_said_once(monkeypatch):
    """Logged 2026-12-17, "What am I holding?" with the picture: both copies
    were spoken."""
    n = turn_node(monkeypatch)
    sent = streamed(monkeypatch, n, HOLDING)
    run(n, 'what am I holding?')
    said = [c.args[0] for c in n._say.call_args_list]
    assert said == ['<gasp>', "You're holding a glass with a drink in it.",
                    "Looks like you're relaxing on the couch with your laptop nearby."]
    assert len(''.join(sent)) < len(HOLDING)        # the generation was cut there
    assert n._episode_turns[-1] == {
        'role': 'assistant',
        'content': "You're holding a glass with a drink in it. Looks like you're relaxing "
                   "on the couch with your laptop nearby."}
    assert n._episode_model_groups[-1][-1] == n._episode_turns[-1]
    assert n._failed_turns == 0


def test_a_draft_in_a_think_gesture_block_is_not_followed_by_the_answer_again(monkeypatch):
    """The "think" gesture tag taken for a thinking block (three such replies
    that day): the draft is what gets said."""
    raw = ("<g:think>\n\nI'm looking at a room with a tall wooden bookshelf on the left "
           "side. The floor is dark hardwood.\n\n</g:think>\n\nI see a room with a tall "
           "wooden bookshelf on my left. The floor is dark hardwood throughout.")
    n = turn_node(monkeypatch)
    n._gestures = ('think',)
    streamed(monkeypatch, n, raw)
    run(n, 'what do you see?')
    said = [c.args[0] for c in n._say.call_args_list]
    assert said == ["I'm looking at a room with a tall wooden bookshelf on the left side.",
                    'The floor is dark hardwood.']


def test_a_reply_that_does_not_start_over_is_said_whole(monkeypatch):
    raw = ("The red one is on the left side of the table. The blue one is on the right "
           "side of the table. No. No. <g:shrug> I can't tell which is yours.")
    n = turn_node(monkeypatch)
    streamed(monkeypatch, n, raw)
    run(n, 'which is mine?')
    said = ' '.join(c.args[0] for c in n._say.call_args_list)
    assert said == ("The red one is on the left side of the table. The blue one is on the "
                    "right side of the table. No. No. I can't tell which is yours.")
