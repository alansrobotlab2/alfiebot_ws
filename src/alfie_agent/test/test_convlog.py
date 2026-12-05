"""convlog.py (the per-conversation record) and harness.run_turn's trace."""
import json
import os
import time

from alfie_agent import harness
from alfie_agent.convlog import ConvLog


def _read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_conversation_file_holds_everything_in_order(tmp_path):
    log = ConvLog(tmp_path / 'conv')
    log.open("wake 'hey alfie'", 'SYSTEM PROMPT', loaded=['memory'])
    path = log.path
    log.event('turn', turn=7, heard='read a.md', message='(Speaking: Alan)\nread a.md')

    class LLM:
        replies = ['<tool_call>{"name": "vault_read", "arguments": {"path": "a.md"}}'
                   '</tool_call>', 'It says hello.']

        def stream_completion(self, messages, *, is_current, max_tokens=None):
            return self.replies.pop(0)

    out = harness.run_turn('read a.md', [], system_prompt='S', llm=LLM(),
                           call_tool=lambda n, a: {'text': 'hello'},
                           is_current=lambda: True,
                           trace=lambda ev, **f: log.event(ev, turn=7, **f))
    assert out == 'It says hello.'
    log.event('reply', turn=7, spoken=[out])
    assert log.close('idle') == path and log.path is None
    log.write_to(path, 'summary', summary='Alan asked about a.md.', facts=[])

    recs = _read(path)
    assert [r['ev'] for r in recs] == ['open', 'turn', 'gen', 'tool', 'gen',
                                       'reply', 'close', 'summary']
    assert recs[0]['system_prompt'] == 'SYSTEM PROMPT' and recs[0]['loaded'] == ['memory']
    assert recs[2]['raw'].startswith('<tool_call>') and recs[2]['turn'] == 7
    assert recs[3]['name'] == 'vault_read' and recs[3]['args'] == {'path': 'a.md'}
    assert recs[3]['result'] == {'text': 'hello'}
    assert all('t' in r for r in recs)
    assert path.stat().st_mode & 0o777 == 0o600
    assert path.parent.stat().st_mode & 0o777 == 0o700


def test_refused_and_cancelled_are_traced():
    events = []

    class LLM:
        replies = ['<tool_call>{"name": "web_fetch", "arguments": {}}</tool_call>'
                   '<tool_call>{"name": "drive", "arguments": {"m": 1}}</tool_call>',
                   None]

        def stream_completion(self, messages, *, is_current, max_tokens=None):
            return self.replies.pop(0)

    out = harness.run_turn('x', [], system_prompt='S', llm=LLM(),
                           call_tool=lambda n, a: {'ok': True},
                           is_current=lambda: True, taint_tools={'web_fetch'},
                           motion_tools={'drive'},
                           trace=lambda ev, **f: events.append((ev, f)))
    assert out is None
    assert [e for e, _ in events] == ['gen', 'tool', 'refused', 'gen']
    assert events[2][1]['name'] == 'drive' and 'refused' in events[2][1]['result']['error']
    assert events[3][1]['cancelled'] is True


def test_a_broken_trace_never_breaks_a_turn():
    class LLM:
        def stream_completion(self, messages, *, is_current, max_tokens=None):
            return 'Hi.'

    def boom(ev, **f):
        raise RuntimeError('disk full')
    assert harness.run_turn('x', [], system_prompt='S', llm=LLM(),
                            call_tool=lambda n, a: {}, is_current=lambda: True,
                            trace=boom) == 'Hi.'


def test_new_conversation_closes_the_last_and_names_do_not_collide(tmp_path):
    log = ConvLog(tmp_path)
    log.open('wake', 'S1')
    first = log.path
    log.open('wake', 'S2')
    second = log.path
    assert first != second and first.parent == second.parent
    assert _read(first)[-1] == {**_read(first)[-1], 'ev': 'close', 'why': 'new conversation'}


def test_unprompted_speech_starts_its_own_file(tmp_path):
    log = ConvLog(tmp_path)
    log.event('say', text='Hi Danny, good morning.')
    recs = _read(log.path)
    assert recs[0]['ev'] == 'open' and recs[0]['why'] == 'unprompted'
    assert recs[1]['text'] == 'Hi Danny, good morning.'


def test_purge_keeps_thirty_days(tmp_path):
    old_day, new_day = tmp_path / '2026-10-01', tmp_path / '2026-12-04'
    old_day.mkdir()
    new_day.mkdir()
    (old_day / '100000.jsonl').write_text('{}\n')
    (new_day / '100000.jsonl').write_text('{}\n')
    now = time.time()
    os.utime(old_day / '100000.jsonl', (now - 31 * 86400,) * 2)
    os.utime(new_day / '100000.jsonl', (now - 29 * 86400,) * 2)
    log = ConvLog(tmp_path, keep_days=30)          # purges on start
    assert not old_day.exists() and (new_day / '100000.jsonl').exists()
    assert log.maybe_purge(now + 3600) == 0        # once a day at most
    os.utime(new_day / '100000.jsonl', (now - 31 * 86400,) * 2)
    assert log.maybe_purge(now + 86401) == 1 and not new_day.exists()


def test_disabled(tmp_path):
    log = ConvLog('')
    log.open('wake', 'S')
    log.event('turn', turn=1)
    assert log.path is None and not log.enabled
