"""gate: what to do with a transcript, and when Alfie is free (pure decisions)."""
import pytest

from alfie_agent import gate
from alfie_agent.gate import Hearing, State, hear


class H(Hearing):
    """A Hearing whose answers are given as keywords; counts what was asked."""

    def __init__(self, **facts):
        self.facts = facts
        self.asked_for = []
        for name in ('text_wake', 'hold'):
            if name in facts:
                setattr(self, name, facts[name])

    def __getattribute__(self, name):
        facts = object.__getattribute__(self, 'facts') if name not in (
            'facts', 'asked_for') else {}
        if name in facts and name not in ('text_wake', 'hold'):
            object.__getattribute__(self, 'asked_for').append(name)
            value = facts[name]
            return (lambda *a: value)
        if name in ('moving', 'wants_reply', 'is_echo', 'groot_quiet', 'paused',
                    'llm_ready', 'window_open', 'attention', 'wake_fresh', 'since_wake',
                    'wake_during', 'busy', 'asked', 'unheard', 'held', 'speech_resumed'):
            object.__getattribute__(self, 'asked_for').append(name)
        return object.__getattribute__(self, name)


def kind(text, **facts):
    return hear(text, H(**facts)).kind


# --- the ladder, rung by rung ---------------------------------------------------------

def test_a_stop_word_stops_what_moves_before_anything_else():
    v = H(moving=True, groot_quiet=True, paused=True, llm_ready=False)
    assert hear('Alfie, stop!', v).kind == gate.MOTION_STOP
    assert v.asked_for == ['moving']


def test_a_stop_word_with_nothing_moving_is_an_ordinary_utterance():
    assert kind('stop', moving=False, window_open=True, busy=True) == gate.CLOSER
    assert kind('stop', moving=False, window_open=False) == gate.NO_WAKE


def test_an_errand_waiting_for_an_answer_gets_it_without_a_wake_word():
    assert kind('yes please', wants_reply=True) == gate.ERRAND_ANSWER
    assert kind('do you want it', wants_reply=True, is_echo=True, window_open=False) \
        == gate.ECHO


def test_a_groot_run_lets_only_the_stop_through_and_asks_nothing_more():
    v = H(groot_quiet=True)
    assert hear('Alfie, what is that?', v).kind == gate.GROOT_QUIET
    assert 'is_echo' not in v.asked_for and 'window_open' not in v.asked_for


def test_a_paused_reply_takes_the_transcript_even_an_empty_one():
    assert kind('', paused=True) == gate.PAUSED
    assert kind('wait what', paused=True, llm_ready=False) == gate.PAUSED


def test_empty_not_ready_and_echo():
    assert kind('') == gate.EMPTY
    assert kind('hello there', llm_ready=False) == gate.NOT_READY
    assert kind('the sun sets soon', is_echo=True, window_open=True) == gate.ECHO


def test_without_a_wake_word_and_a_closed_window_it_is_not_for_him():
    v = hear('what time is it', H(window_open=False))
    assert (v.kind, v.why) == (gate.NO_WAKE, 'attention wake off')


def test_a_transcript_that_opens_with_his_name_opens_the_conversation():
    v = hear('Hey Alfie, what time is it?', H(window_open=False))
    assert (v.kind, v.open, v.command, v.named) == \
        (gate.TURN, 'transcript wake', 'what time is it?', True)
    v = hear('Hey Alfie.', H(window_open=False))
    assert (v.kind, v.open) == (gate.WAKE_ACK, 'transcript wake')


def test_text_wake_off_leaves_it_to_attention():
    assert kind('Alfie, what time is it?', window_open=False, text_wake=False) == gate.NO_WAKE
    v = hear('what time is it now', H(window_open=False, attention=(True, 'facing you')))
    assert (v.kind, v.open) == (gate.TURN, 'attention wake (facing you)')


def test_his_name_inside_a_sentence_right_after_a_wake_is_a_mention():
    facts = {'window_open': True, 'wake_fresh': True, 'wake_during': True}
    assert kind('did Alfie finish the room', **facts) == gate.MENTION
    assert kind('did Alfie finish the room', **{**facts, 'wake_during': False}) == gate.TURN
    assert kind('did Alfie finish the room', **{**facts, 'wake_fresh': False}) == gate.TURN


def test_a_bare_name_in_an_open_window_is_acknowledged():
    v = hear('Alfie', H(window_open=True))
    assert (v.kind, v.open) == (gate.WAKE_ACK, '')


def test_two_words_right_after_a_wake_are_the_wake_phrase_misheard():
    facts = {'window_open': True, 'wake_fresh': True, 'since_wake': 1.0}
    assert kind('hey elf', **facts) == gate.WAKE_UTTERANCE
    assert kind('never mind', **facts) == gate.CLOSER              # an end word is not
    assert kind('what time is it', **facts) == gate.TURN           # nor a real request
    assert kind('hey elf', **{**facts, 'since_wake': 5.0}) == gate.TURN
    assert kind('hey elf', **{**facts, 'wake_fresh': False}) == gate.TURN


def test_an_attention_wake_counts_as_a_fresh_wake_for_what_follows():
    """As when the conversation was opened before the next rung was read."""
    v = hear('over here', H(window_open=False, attention=(True, 'x')))
    assert (v.kind, v.open) == (gate.WAKE_UTTERANCE, 'attention wake (x)')


def test_closers_and_stoppers():
    v = hear('okay, thank you', H(window_open=True))
    assert (v.kind, v.closer, v.busy) == (gate.CLOSER, 'thanks', False)
    v = hear('hold on', H(window_open=True, busy=True))
    assert (v.kind, v.closer, v.busy) == (gate.CLOSER, '', True)
    # A stopper with nothing to stop is a request like any other.
    assert kind('hold on', window_open=True, busy=False) == gate.TURN


def test_a_backchannel_is_not_a_turn_unless_it_answers_a_question():
    assert kind('yeah', window_open=True) == gate.BACKCHANNEL
    assert kind('yeah', window_open=True, asked=True) == gate.TURN


def test_a_new_request_over_a_reply_interrupts_or_continues_it():
    v = hear('and the weather', H(window_open=True, busy=True, unheard='what time is it'))
    assert (v.kind, v.command, v.earlier, v.busy) == \
        (gate.TURN, 'what time is it and the weather', 'what time is it', True)
    v = hear('what about tomorrow', H(window_open=True, busy=True, unheard=''))
    assert (v.kind, v.command, v.earlier) == (gate.TURN, 'what about tomorrow', '')
    # Not busy: the running-turn question is never asked.
    h = H(window_open=True, busy=False, unheard='x')
    assert hear('what about tomorrow', h).command == 'what about tomorrow'
    assert 'unheard' not in h.asked_for


# --- holding a request while its speaker goes on ---------------------------------------

def test_a_request_is_held_when_the_speaker_is_talking_again():
    v = hear('turn on the', H(window_open=True, speech_resumed=True))
    assert (v.kind, v.command) == (gate.HOLD, 'turn on the')


def test_the_rest_of_the_sentence_joins_what_was_held():
    v = hear('kitchen light please', H(window_open=True, held='turn on the'))
    assert (v.kind, v.command) == (gate.TURN, 'turn on the kitchen light please')
    v = hear('kitchen light', H(window_open=True, held='turn on the', speech_resumed=True))
    assert (v.kind, v.command) == (gate.HOLD, 'turn on the kitchen light')


def test_hold_off_never_holds():
    assert kind('turn on the', window_open=True, speech_resumed=True, hold=False) == gate.TURN


def test_an_end_word_is_never_held():
    assert kind('never mind', window_open=True, speech_resumed=True,
                held='turn on the') == gate.CLOSER


# --- the transcript after a paused reply -----------------------------------------------

def pause(text, echo=False, asked=False):
    return gate.decide_pause(text, is_echo=lambda: echo, asked=asked)


def test_a_paused_reply_resumes_on_nothing():
    assert pause('').kind == gate.RESUME
    assert pause('the sun sets soon', echo=True).kind == gate.RESUME
    assert pause('Hey Alfie').kind == gate.RESUME
    assert pause('uh huh').why == "backchannel: 'uh huh'"


def test_a_paused_reply_stops_on_an_end_word_or_a_stopper():
    v = pause('okay thanks')
    assert (v.kind, v.closer) == (gate.CLOSER, 'thanks')
    v = pause('hold on')
    assert (v.kind, v.closer) == (gate.CLOSER, '')


def test_a_paused_reply_gives_way_to_words():
    v = pause('Alfie, what about tomorrow')
    assert (v.kind, v.command, v.named) == (gate.TURN, 'what about tomorrow', True)
    # "yes" answers the question he was asking: a turn, not a backchannel.
    assert pause('yes', asked=True).kind == gate.TURN


# --- is he busy? -------------------------------------------------------------------------

def test_a_reply_on_its_way_to_the_speaker_is_a_reply_under_way():
    """The gap that only two of the five old checks knew about."""
    s = State(audio_due=True)
    assert s.replying()
    assert not s.may_sign_off() and not s.may_announce()
    assert not s.free() and not s.free_for_senses()
    assert s.plan_blocked(0.0)


@pytest.mark.parametrize('field', ['turn_running', 'speaking', 'audio_due', 'held'])
def test_replying(field):
    assert State(**{field: True}).replying()
    assert not State().replying()


def test_announcements_wait_for_a_plans_step_but_the_sign_off_does_not():
    s = State(step_turn=True)
    assert s.may_sign_off() and not s.may_announce()
    assert not State(groot_quiet=True).may_sign_off()
    assert not State(paused=True).may_announce()


@pytest.mark.parametrize('field', ['paused', 'vad_speech', 'announcements', 'estopped',
                                   'body_busy', 'groot_active'])
def test_free_means_nothing_going_on(field):
    assert State().free() and State().free_for_senses()
    assert not State(**{field: True}).free()
    assert not State(llm_ready=False).free()


def test_the_senses_also_wait_out_a_closers_quiet_period():
    s = State(quiet_period=True)
    assert s.free() and not s.free_for_senses()


def test_a_plan_waits_for_talk_but_not_for_noise_that_never_ends():
    s = State(vad_speech=True)
    assert s.plan_blocked(1.0) and not s.plan_blocked(gate.PLAN_VAD_WAIT_S)
    # The plan itself makes the body busy: that must not block its own step.
    assert not State(body_busy=True).plan_blocked(0.0)
    assert State(task_running=True).plan_blocked(0.0)
    assert State(groot_quiet=True).plan_blocked(0.0)


# --- <pass> ---------------------------------------------------------------------------------

@pytest.mark.parametrize('reply, passed', [
    ('<pass>', True), (' <pass>\n', True), ('<pass>.', True), ('"<pass>"', True),
    ('', False), ('Sure.', False), ('<pass> Sure, one moment.', False),
    ('I will pass on that.', False)])
def test_is_pass(reply, passed):
    assert gate.is_pass(reply) is passed
