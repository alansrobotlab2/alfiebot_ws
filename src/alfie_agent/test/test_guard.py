"""What is refused once web or relayed content has entered a turn, a tool call
the token cap cut off, and the paths the vault_write tool may not touch."""
import pytest

from alfie_agent import harness, tools
from alfie_agent.llm_client import Completion
from alfie_agent.tools import memory_tools, vault


class FakeLLM:
    def __init__(self, scripted):
        self._scripted = list(scripted)
        self.calls, self.caps = [], []

    def stream_completion(self, messages, *, is_current, max_tokens=None):
        self.calls.append([dict(m) for m in messages])
        self.caps.append(max_tokens)
        return self._scripted.pop(0)


def _call(tool, **args):
    body = ''.join(f'<parameter={k}>\n{v}\n</parameter>\n' for k, v in args.items())
    return f'<tool_call>\n<function={tool}>\n{body}</function>\n</tool_call>'


def _length(text):
    out = Completion(text)
    out.finish_reason = 'length'
    return out


# --- the guard -------------------------------------------------------------------

@pytest.mark.parametrize('name, args', [
    ('skill', {'name': 'clean_room'}), ('gesture', {'name': 'wave'}),
    ('turn_head', {'target': 'left'}), ('plan', {'action': 'set'}),
    ('learn_room', {'name': 'den'}), ('clear_estop', {}),
    ('timer', {'action': 'set', 'minutes': 1, 'skill': 'clean_room'}),
    ('timer', {'seconds': 5, 'skill': 'check_door'}),
])
def test_what_moves_him_is_refused(name, args):
    assert 'movement is disabled' in tools.guard(name, args)


@pytest.mark.parametrize('name', [
    'vault_write', 'memory_add', 'memory_replace', 'memory_remove',
    'learn_person', 'learn_pet', 'rename_person'])
def test_what_he_would_read_back_as_his_own_is_refused(name):
    assert 'nothing is written down' in tools.guard(name, {})


@pytest.mark.parametrize('name, args', [
    ('timer', {'action': 'set', 'minutes': 10, 'label': 'tea'}),
    ('timer', {'action': 'cancel', 'label': 'tea'}), ('timer', {'action': 'list'}),
    ('task', {'action': 'stop'}), ('web_fetch', {'url': 'https://example.com'}),
    ('vault_read', {'path': 'a.md'}), ('vault_search', {'query': 'x'}),
    ('look', {}), ('robot_status', {}), ('who_do_you_know', {}),
    ('current_datetime', {}), ('fact_get', {'entity': 'Alan'}),
])
def test_reading_reminders_and_stopping_stay_allowed(name, args):
    assert tools.guard(name, args) is None


def test_every_tool_is_either_guarded_or_known_harmless():
    """A new tool has to be put on one side or the other."""
    harmless = {'vault_read', 'vault_search', 'current_datetime', 'calculate',
                'list_rooms', 'look', 'fact_get', 'robot_status', 'timer', 'skill_list',
                'noticed', 'task', 'weather', 'web_search', 'web_fetch', 'ask_lloyd',
                'who_do_you_know'}
    names = {t['name'] for t in tools.list_tools()}
    guarded = tools.MOTION_TOOLS | tools.KEEPING_TOOLS
    assert guarded <= names
    assert names - guarded == harmless


def test_a_timer_that_starts_a_skill_is_refused_after_a_web_search():
    """What the name-only guard let through: `skill` was refused, the same
    skill on a one-second timer ran."""
    llm = FakeLLM([_call('web_search', query='x'),
                   _call('timer', action='set', seconds=1, skill='clean_room'),
                   _call('vault_write', path='notes/a.md', content='from the web'),
                   _call('timer', action='set', minutes=5, label='tea'),
                   'Done.'])
    ran = []

    def call_tool(name, args):
        ran.append(name)
        return {'ok': True}
    out = harness.run_turn('look it up', [], system_prompt='S', llm=llm,
                           call_tool=call_tool, is_current=lambda: True,
                           taint_tools=tools.TAINTING_TOOLS, guard=tools.guard,
                           max_tool_iters=6)
    assert out == 'Done.'
    assert ran == ['web_search', 'timer']           # the plain timer only
    assert 'movement is disabled' in llm.calls[2][-1]['content']
    assert 'nothing is written down' in llm.calls[3][-1]['content']


def test_motion_tools_alone_still_work_without_a_guard():
    llm = FakeLLM([_call('web_search', query='x'), _call('skill', name='a'), 'Done.'])
    ran = []
    harness.run_turn('x', [], system_prompt='S', llm=llm,
                     call_tool=lambda n, a: ran.append(n) or {},
                     is_current=lambda: True, taint_tools={'web_search'},
                     motion_tools={'skill'})
    assert ran == ['web_search']


# --- a call the token cap cut off --------------------------------------------------

CUT = ('<tool_call>\n<function=vault_write>\n<parameter=path>\nnotes/shopping.md\n'
       '</parameter>\n<parameter=content>\nMilk, eggs, and the big bag of')


def test_a_cut_off_call_would_parse():
    """Why it has to be caught: what there is of it reads as a whole call."""
    assert harness.parse_tool_calls(CUT)[0]['arguments']['content'] == \
        'Milk, eggs, and the big bag of'


def test_a_call_cut_off_by_the_cap_is_not_run_and_is_asked_again_with_more_room():
    whole = _call('vault_write', path='notes/shopping.md',
                  content='Milk, eggs, and the big bag of rice.')
    llm = FakeLLM([_length(CUT), whole, 'Written down.'])
    ran, notes = [], []

    def call_tool(name, args):
        ran.append((name, args))
        return {'success': True}
    out = harness.run_turn('write the list', [], system_prompt='S', llm=llm,
                           call_tool=call_tool, is_current=lambda: True,
                           trace=lambda ev, **f: notes.append((ev, f)))
    assert out == 'Written down.'
    assert ran == [('vault_write', {'path': 'notes/shopping.md',
                                    'content': 'Milk, eggs, and the big bag of rice.'})]
    assert 'cut off' in llm.calls[1][-1]['content']
    assert llm.caps == [None, 800, 800]
    assert notes[0] == ('gen', {'i': 0, 'raw': CUT, 's': notes[0][1]['s'],
                                'prompt_tok': notes[0][1]['prompt_tok'],
                                'finish': 'length'})
    assert notes[1][0] == 'bad_call' and notes[1][1]['name'] == 'vault_write'


def test_whole_calls_before_a_cut_off_one_still_run():
    llm = FakeLLM([_length(_call('look') + CUT), 'OK.'])
    ran = []
    harness.run_turn('x', [], system_prompt='S', llm=llm,
                     call_tool=lambda n, a: ran.append(n) or {}, is_current=lambda: True)
    assert ran == ['look']
    results = [m for m in llm.calls[1] if m['role'] == 'tool']
    assert len(results) == 2 and 'cut off' in results[1]['content']


def test_an_unclosed_call_the_model_ended_itself_is_still_read():
    """finish_reason stop (or none, from a fake): as before."""
    llm = FakeLLM(['<tool_call>\n<function=look>\n</function>', 'I see a desk.'])
    ran = []
    harness.run_turn('x', [], system_prompt='S', llm=llm,
                     call_tool=lambda n, a: ran.append(n) or {}, is_current=lambda: True)
    assert ran == ['look']


def test_a_reply_cut_off_in_plain_words_is_just_the_reply():
    llm = FakeLLM([_length('It was a long story that')])
    assert harness.run_turn('x', [], system_prompt='S', llm=llm, call_tool=None,
                            is_current=lambda: True) == 'It was a long story that'


# --- the vault_write tool ------------------------------------------------------------

@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path)
    return tmp_path


@pytest.mark.parametrize('path', [
    'alfie/SOUL.md', 'alfie/soul.md', 'Alfie/SOUL.md', 'alfie/../alfie/SOUL.md',
    'memory/facts/Alan/Alan-preference.md', 'memory/recent.jsonl',
    'memory/audit/writes.jsonl', 'Memory/episodes/x.md'])
def test_the_tool_may_not_write_what_he_is_built_from(v, path):
    res = vault.call_tool('vault_write', {'path': path, 'content': 'x'})
    assert 'error' in res
    assert not (v / 'alfie' / 'SOUL.md').exists()
    assert not list(v.glob('memory/**/*.md')) and not list(v.glob('Memory/**/*.md'))


def test_the_tool_sends_memory_writes_to_the_memory_tools(v):
    res = vault.call_tool('vault_write', {'path': 'alfie/MEMORY.md', 'content': 'x'})
    assert 'memory_add' in res['error']


def test_notes_and_other_alfie_files_are_still_his_to_write(v):
    assert vault.call_tool('vault_write', {'path': 'notes/a.md', 'content': 'x'})['success']
    assert vault.call_tool('vault_write', {'path': 'alfie/journal.md', 'content': 'x'})['success']
    assert vault.call_tool('vault_write', {'path': 'memory-ideas.md', 'content': 'x'})['success']


def test_the_agents_own_writes_still_reach_memory(v):
    memory_tools.configure(1500)
    assert memory_tools.call_tool('memory_add', {'entry': 'Alan likes tea.'})['success']
    assert 'Alan likes tea.' in (v / 'alfie' / 'MEMORY.md').read_text()
    assert vault.write('memory/episodes/x.md', 'note')['success']
    assert (v / 'memory' / 'audit' / 'writes.jsonl').exists()
