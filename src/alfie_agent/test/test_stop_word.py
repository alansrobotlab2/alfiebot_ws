"""agent_node: the "stop" word model fires; he pauses, and the transcript decides."""
import time

from alfie_agent import conversation as convo
import pytest
from test_hearing import hear, node


def on_a_plan():
    """Between two steps of a plan, thinking, nobody talking."""
    n = node()
    n.body.moving = True
    n._active_turn, n._active_text, n._turn_running = 100, 'count the chairs', True
    n._vad_change = time.monotonic() - 60.0
    n.said = []
    n._announce = n.said.append
    return n


def paused(n):
    return [c.args[0].data for c in n.tts_pause_pub.publish.call_args_list]


def test_a_false_stop_pauses_him_and_he_goes_on():
    n = on_a_plan()
    n.on_stop_word(None)
    assert paused(n) == [True] and n.base_pause_pub.publish.call_count == 1
    t = n._stop_at
    n._check_stop(t + 1.0)
    assert n._paused and n.base_pause_pub.publish.call_count == 2
    n._check_stop(t + 1.3)
    assert paused(n) == [True, False] and not n._stop_at and not n._paused
    assert n.body.stopped == 0 and n._active_turn == 100


@pytest.mark.parametrize('text', ['Alfie, stop.', 'Stop!', "Alfie's top."])
def test_a_transcript_that_says_stop_ends_it(text):
    n = on_a_plan()
    n.on_stop_word(None)
    hear(n, text)
    assert n.body.stopped == 1 and n._active_turn == 0 and not n._stop_at
    assert n.tts_stop_pub.publish.called and n.said == ['Stopped.']


def test_other_words_do_not_end_it():
    n = on_a_plan()
    n._turn_running, n._active_turn = False, 0
    n.on_stop_word(None)
    hear(n, 'the match starts at nine')     # the TV: no wake word
    assert n.body.stopped == 0 and not n._stop_at and not n._paused and n.started == []


def test_an_empty_transcript_lets_him_go_on():
    n = on_a_plan()
    n.on_stop_word(None)
    hear(n, '')
    assert n.body.stopped == 0 and paused(n) == [True, False]


def test_he_waits_for_the_words_of_someone_who_was_talking():
    n = on_a_plan()
    n._vad_change = time.monotonic() - 0.2      # they just went quiet
    n.on_stop_word(None)
    n._check_stop(n._stop_at + 1.5)
    assert n._paused
    n._check_stop(n._vad_change + 2.1)
    assert not n._paused


def test_talk_that_never_ends_does_not_hold_him():
    n = on_a_plan()
    n._vad_speech = True
    n.on_stop_word(None)
    n._check_stop(n._stop_at + 5.0)
    assert n._paused
    n._check_stop(n._stop_at + 6.1)
    assert not n._paused


def test_an_utterance_from_before_the_stop_does_not_settle_it():
    n = on_a_plan()
    n._turn_running, n._active_turn = False, 0
    n.on_stop_word(None)
    hear(n, 'the match starts at nine', ago=4.0)
    assert n._stop_at and n._paused


def test_a_groot_run_is_stopped_at_once():
    n = on_a_plan()
    n.body.groot = True
    n.on_stop_word(None)
    assert n.body.stopped == 1 and not n._stop_at


def test_confirms_stop():
    assert convo.confirms_stop('OK stop') and convo.confirms_stop('Alfie stopped')
    assert not convo.confirms_stop('in the kitchen') and not convo.confirms_stop('')
