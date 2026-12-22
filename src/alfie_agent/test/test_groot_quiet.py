"""Test quiet_during_groot in agent_node.

While a GR00T run has the GPU only the motion stop gets through to the agent;
transcripts, wakes and compaction wait.
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

from alfie_agent.agent_node import AgentNode


def node(groot=True, quiet=True):
    """Mock AgentNode, with a GR00T run in progress or not."""
    n = MagicMock()
    n.quiet_during_groot = quiet
    n.body.groot_active.return_value = groot
    n.body.task_running.return_value = False
    n.body.head_moving.return_value = False
    n.body.wants_reply.return_value = False
    n.body.stop_all.return_value = ['groot']
    n._groot_quiet = lambda: AgentNode._groot_quiet(n)
    n._act_on = lambda *a: AgentNode._act_on(n, *a)
    n._paused, n._stop_at = False, 0.0
    n._llm_ready = True
    return n


def heard(text):
    """Mock ASR result for ``text``."""
    return SimpleNamespace(asrresult=text, speaker='', speaker_score=0.0, speech_end=0.0,
                           duration=1.0, asr_seconds=0.0, reason='', turn_prob=0.0)


def test_stop_word_still_stops_the_run():
    n = node()
    AgentNode.on_asrresult(n, heard('Alfie, stop.'))
    n.body.stop_all.assert_called_once()


def test_other_speech_is_not_answered_during_a_run():
    n = node()
    AgentNode.on_asrresult(n, heard('Alfie, what is that?'))
    n.body.stop_all.assert_not_called()
    n._is_echo.assert_not_called()          # never got as far as the LLM path
    n._open_conversation.assert_not_called()


def test_speech_goes_through_without_a_run():
    n = node(groot=False)
    n._is_echo.return_value = True          # stop right after the gate
    AgentNode.on_asrresult(n, heard('Alfie, what is that?'))
    n._is_echo.assert_called()


def test_quiet_off_answers_during_a_run():
    n = node(quiet=False)
    n._is_echo.return_value = True
    AgentNode.on_asrresult(n, heard('Alfie, what is that?'))
    n._is_echo.assert_called()


def test_wake_does_not_open_a_conversation_during_a_run():
    n = node()
    AgentNode.on_wake(n, SimpleNamespace(data='hey alfie'))
    n._open_conversation.assert_not_called()
    n = node(groot=False)
    AgentNode.on_wake(n, SimpleNamespace(data='hey alfie'))
    n._open_conversation.assert_called_once()


def test_compaction_waits_for_the_run():
    n = node()
    AgentNode._on_idle_tick(n)
    n._window_open.assert_not_called()
    n._compact.assert_not_called()
