"""Test what a cut-off turn leaves in the history (agent_node).

A reply is written well before it has been spoken, so most cut-offs come after
the turn is in the history: it is cut down to what was heard, once, and a turn
joined to the next utterance is taken out of it.
"""
import threading
from unittest.mock import MagicMock

from alfie_agent import agent_node
from alfie_agent.agent_node import AgentNode
from alfie_agent.participants import Speaker

import pytest

SUN = 'The sun sets in about half an hour.'
FIVE = "It is five o'clock in the afternoon."
CALL = '<tool_call>\n<function=get_time>\n</function>\n</tool_call>'
TOOL = [{'role': 'assistant', 'content': 'Let me look. ' + CALL},
        {'role': 'tool', 'content': '{"time": "5 pm"}'}]


def node():
    """Mock AgentNode with the real history code, one earlier turn in it."""
    n = MagicMock()
    n._lock = threading.Lock()
    n._turn = n._active_turn = 7
    n._active_text, n._active_who = 'what time is it', None
    n._active_record = None
    n._said_any, n._turn_running = True, False
    n._heard, n._filler_said = [], []
    n._interrupt_note, n._last_reply = None, 'old'
    n.active_token_budget = 1000
    n.faithful_history = True
    n._episode_turns = [{'role': 'user', 'content': 'hi'},
                        {'role': 'assistant', 'content': 'Hello.'}]
    n._episode_model_groups = [[{'role': 'user', 'content': '(ctx)\nhi'},
                                {'role': 'assistant', 'content': '<g:wave> Hello.'}]]
    for name in ('_record_turn', '_replace_recorded', '_cut_recorded', '_cancel_active',
                 '_run_turn', '_is_current'):
        setattr(n, name, getattr(AgentNode, name).__get__(n))
    return n


def run(n, reply, messages, said, monkeypatch, tool=False, before_end=None):
    """Run the active turn to its end: the model says ``said``, then ``reply``."""
    def run_turn(text, history, *, on_text, on_tool, transcript, **_):
        if said:
            on_text(said)
        if tool:
            on_tool('get_time')
        on_text(reply)
        transcript['messages'] = [{'role': 'user', 'content': text}] + messages
        if before_end:
            before_end()
        return reply
    monkeypatch.setattr(agent_node.harness, 'run_turn', run_turn)
    n.prefetch_enabled = n.ambient_enabled = False
    n._in_view.return_value = n._pets_in_view.return_value = ([], False)
    n._seeing_line.return_value = ''
    n.lost_limit = 0
    n._lost = 0
    n._gestures = ()
    n._active_tools = False
    n._run_turn('what time is it', 7, None, MagicMock(marks={}), Speaker())


def finished(n, monkeypatch):
    """Finish a plain turn of three clauses."""
    reply = f"<g:wave> It is five o'clock. {SUN} Shall I turn on the light for you?"
    run(n, reply, [{'role': 'assistant', 'content': reply}], '', monkeypatch)
    assert len(n._episode_turns) == 4 and len(n._episode_model_groups) == 2


def finished_tool(n, monkeypatch):
    """Finish a turn that said something, called a tool and answered."""
    reply = f'{FIVE} {SUN}'
    run(n, reply, TOOL + [{'role': 'assistant', 'content': reply}], 'Let me look. ',
        monkeypatch, tool=True)
    assert len(n._episode_model_groups[-1]) == 4


def test_cut_off_reply_is_recorded_once_as_heard(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    n._heard = ["It is five o'clock."]
    n._cancel_active('new request')
    assert [t['content'] for t in n._episode_turns] == [
        'hi', 'Hello.', 'what time is it', "It is five o'clock.—"]
    assert len(n._episode_model_groups) == 2
    assert [m['content'] for m in n._episode_model_groups[-1]][-1] == "It is five o'clock.—"
    assert "It is five o'clock." in n._interrupt_note


def test_reply_heard_to_the_end_stays_as_it_was(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    turns, groups = list(n._episode_turns), list(n._episode_model_groups)
    n._heard = ['One moment.', "It is five o'clock.", SUN,
                'Shall I turn on the light for you?', 'An announcement after it.']
    n._cancel_active('barge-in')
    assert n._episode_turns == turns and n._episode_model_groups == groups


def test_unheard_reply_comes_out(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    n._cancel_active('new request')
    assert len(n._episode_turns) == 2 and len(n._episode_model_groups) == 1
    assert 'before hearing any' in n._interrupt_note


def test_merged_turn_comes_out_of_both_histories(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    n._cancel_active('continued', merged=True)
    assert len(n._episode_turns) == 2 and len(n._episode_model_groups) == 1
    assert n._interrupt_note is None and n._last_reply == ''


def test_only_a_filler_heard(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    n._heard = ['One moment.']
    n._cancel_active('barge-in')
    assert n._episode_turns[-1]['content'] == 'One moment.—'
    assert len(n._episode_model_groups) == 2


@pytest.mark.parametrize('heard, clean, last', [
    (['Let me look.', FIVE], f'Let me look. {FIVE}—', f'{FIVE}—'),
    (['Let me look.'], 'Let me look.—', 'Let me look.—'),
])
def test_tool_exchange_stays(monkeypatch, heard, clean, last):
    n = node()
    finished_tool(n, monkeypatch)
    n._heard = heard
    n._cancel_active('new request')
    assert n._episode_turns[-1]['content'] == clean
    group = n._episode_model_groups[-1]
    assert group[1:3] == TOOL and len(group) == 4 and group[-1]['content'] == last


def test_unheard_tool_turn_stays_whole(monkeypatch):
    n = node()
    finished_tool(n, monkeypatch)
    n._cancel_active('new request')
    assert n._episode_model_groups[-1][-1]['content'].endswith(SUN)


def test_cancel_just_before_the_turn_is_recorded(monkeypatch):
    n = node()
    current = n._is_current

    def cancel_after_check(turn):
        ok = current(turn)
        if ok and n._generated:
            n._generated = False
            n._heard = ["It is five o'clock."]
            n._cancel_active('new request')
        return ok
    n._generated = False
    n._is_current = cancel_after_check
    reply = "It is five o'clock. The sun sets soon."
    run(n, reply, [{'role': 'assistant', 'content': reply}], '', monkeypatch,
        before_end=lambda: setattr(n, '_generated', True))
    assert [t['content'] for t in n._episode_turns[2:]] == [
        'what time is it', "It is five o'clock.—"]
    assert len(n._episode_model_groups) == 2


def test_cut_while_generating_is_recorded_as_heard():
    n = node()
    n._heard, n._turn_running = ["It is five o'clock."], True
    n._cancel_active('new request')
    assert n._episode_turns[-1]['content'] == "It is five o'clock.—"
    assert len(n._episode_model_groups) == 2


def test_a_new_conversation_is_left_alone(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    n._episode_turns, n._episode_model_groups = [], []
    n._heard = ["It is five o'clock."]
    n._cancel_active('motion stop')
    assert n._episode_turns == [] and n._episode_model_groups == []


def test_the_sent_history_is_not_changed(monkeypatch):
    n = node()
    finished(n, monkeypatch)
    sent = [m for g in n._episode_model_groups for m in g]
    before = [dict(m) for m in sent]
    n._heard = ["It is five o'clock."]
    n._cancel_active('new request')
    assert sent == before
