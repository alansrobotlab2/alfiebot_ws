"""Unit tests for the harness tool-call parser and markup stripping."""
from alfie_agent import harness


def test_parses_single_tool_call():
    text = ('sure\n<tool_call>\n{"name": "vault_read", '
            '"arguments": {"path": "notes/todo.md"}}\n</tool_call>')
    calls = harness.parse_tool_calls(text)
    assert len(calls) == 1
    assert calls[0]["name"] == "vault_read"
    assert calls[0]["arguments"] == {"path": "notes/todo.md"}
    assert "error" not in calls[0]


def test_parses_multiple_tool_calls():
    text = ('<tool_call>{"name": "a", "arguments": {"x": 1}}</tool_call>'
            '<tool_call>{"name": "b", "arguments": {}}</tool_call>')
    calls = harness.parse_tool_calls(text)
    assert [c["name"] for c in calls] == ["a", "b"]


def test_no_tool_call_returns_empty():
    assert harness.parse_tool_calls("just a normal spoken reply.") == []


def test_tolerates_trailing_junk_after_json():
    text = ('<tool_call>{"name": "vault_read", "arguments": {"path": "a.md"}} '
            'please\n</tool_call>')
    calls = harness.parse_tool_calls(text)
    assert calls[0]["name"] == "vault_read"
    assert calls[0]["arguments"]["path"] == "a.md"


def test_unterminated_tool_call_is_recovered():
    text = '<tool_call>\n{"name": "vault_read", "arguments": {"path": "a.md"}}'
    calls = harness.parse_tool_calls(text)
    assert len(calls) == 1
    assert calls[0]["name"] == "vault_read"


def test_malformed_tool_call_reports_error():
    text = '<tool_call>this is not json at all</tool_call>'
    calls = harness.parse_tool_calls(text)
    assert len(calls) == 1
    assert calls[0].get("error")
    assert calls[0]["name"] is None


def test_non_dict_arguments_coerced_to_empty():
    text = '<tool_call>{"name": "x", "arguments": "oops"}</tool_call>'
    calls = harness.parse_tool_calls(text)
    assert calls[0]["arguments"] == {}


def test_strip_markup_removes_think_and_tool_calls():
    text = ('<think>deciding</think>Here you go.'
            '<tool_call>{"name": "x", "arguments": {}}</tool_call>')
    assert harness.strip_markup(text) == "Here you go."


def test_strip_markup_handles_unterminated_think():
    assert harness.strip_markup("stuff</think>the answer") == "the answer"


def test_strip_markup_drops_dangling_tool_call():
    assert harness.strip_markup("hello <tool_call>{partial") == "hello"


def test_parses_qwen4_native_xml_tool_call():
    text = ('ok\n<tool_call>\n<function=vault_read>\n<parameter=path>\n'
            'notes/todo.md\n</parameter>\n<parameter=limit>\n5\n</parameter>\n'
            '</function>\n</tool_call>')
    calls = harness.parse_tool_calls(text)
    assert calls == [{"name": "vault_read",
                      "arguments": {"path": "notes/todo.md", "limit": 5}}]


def test_parses_qwen4_xml_call_without_parameters():
    text = '<tool_call>\n<function=look_around>\n</function>\n</tool_call>'
    calls = harness.parse_tool_calls(text)
    assert calls == [{"name": "look_around", "arguments": {}}]


SKILL_TYPES = {"skill": {"name": "string", "args": "object"},
               "timer": {"action": "string", "at": "string", "skill": "string",
                         "args": "object"}}


def _skill_call(args):
    return ('<tool_call>\n<function=skill>\n<parameter=name>\nlook_for\n</parameter>\n'
            f'<parameter=args>\n{args}\n</parameter>\n</function>\n</tool_call>')


def test_xml_call_with_an_object_parameter():
    """The inner args object was taken for the whole call, so no skill with
    arguments ever started (conversation logs, 2026-12-05 to 12-15)."""
    for types in (None, SKILL_TYPES):
        calls = harness.parse_tool_calls(
            _skill_call('{"who": "Gracie", "place": "kitchen"}'), types)
        assert calls == [{"name": "skill", "arguments": {
            "name": "look_for", "args": {"who": "Gracie", "place": "kitchen"}}}]


def test_xml_call_whose_object_parameter_has_a_name():
    """An inner "name" must not become the tool's name."""
    calls = harness.parse_tool_calls(_skill_call('{"name": "couch"}'), SKILL_TYPES)
    assert calls == [{"name": "skill",
                      "arguments": {"name": "look_for", "args": {"name": "couch"}}}]


def test_xml_timer_that_runs_a_skill_with_args():
    text = ('<tool_call>\n<function=timer>\n<parameter=action>\nset\n</parameter>\n'
            '<parameter=at>\n18:00\n</parameter>\n<parameter=skill>\ntell_everyone\n'
            '</parameter>\n<parameter=args>\n{"message": "dinner is ready"}\n</parameter>\n'
            '</function>\n</tool_call>')
    calls = harness.parse_tool_calls(text, SKILL_TYPES)
    assert calls == [{"name": "timer", "arguments": {
        "action": "set", "at": "18:00", "skill": "tell_everyone",
        "args": {"message": "dinner is ready"}}}]


def test_json_call_that_mentions_the_xml_form_stays_json():
    calls = harness.parse_tool_calls(
        '<tool_call>{"name": "vault_write", "arguments": {"text": "<function=x>"}}</tool_call>')
    assert calls == [{"name": "vault_write", "arguments": {"text": "<function=x>"}}]
