"""Integration tests for harness.run_turn with a fake LLM and fake tools."""
from alfie_agent import harness


class FakeLLM:
    """Return scripted completions in order; record the messages seen."""

    def __init__(self, scripted):
        self._scripted = list(scripted)
        self.calls = []

    def stream_completion(self, messages, *, is_current, max_tokens=None):
        self.calls.append([dict(m) for m in messages])
        return self._scripted.pop(0)


def _always_current():
    return True


def test_plain_reply_no_tools():
    llm = FakeLLM(["Hi there!"])
    out = harness.run_turn("hello", [], system_prompt="SYS", llm=llm,
                           call_tool=lambda n, a: {}, is_current=_always_current)
    assert out == "Hi there!"
    assert len(llm.calls) == 1


def test_tool_call_then_answer():
    llm = FakeLLM([
        '<tool_call>{"name": "vault_read", "arguments": {"path": "a.md"}}</tool_call>',
        "It says hello.",
    ])
    seen = {}

    def call_tool(name, args):
        seen["name"], seen["args"] = name, args
        return {"path": "a.md", "text": "hello"}

    out = harness.run_turn("read a.md", [], system_prompt="SYS", llm=llm,
                           call_tool=call_tool, is_current=_always_current)
    assert out == "It says hello."
    assert seen == {"name": "vault_read", "args": {"path": "a.md"}}
    # Second LLM call must carry the result as a Qwen4 `tool` message.
    second = llm.calls[1]
    assert second[-1]["role"] == "tool"
    assert "hello" in second[-1]["content"]
    assert "tool_call_id" not in second[-1]


def test_native_call_keeps_string_args_and_returns_results_in_order():
    llm = FakeLLM([
        "Checking.\n<tool_call>\n<function=vault_read>\n<parameter=path>\n2024\n"
        "</parameter>\n</function>\n</tool_call>\n<tool_call>\n<function=turn>\n"
        "<parameter=degrees>\n90\n</parameter>\n</function>\n</tool_call>\n",
        "Done.",
    ])
    seen = []

    def call_tool(name, args):
        seen.append((name, args))
        return {"n": len(seen)}

    specs = [
        {"name": "vault_read", "description": "d",
         "parameters": {"type": "object",
                        "properties": {"path": {"type": "string"}}}},
        {"name": "turn", "description": "d",
         "parameters": {"type": "object",
                        "properties": {"degrees": {"type": "number"}}}},
    ]
    out = harness.run_turn("go", [], system_prompt="SYS", llm=llm,
                           call_tool=call_tool, is_current=_always_current,
                           tools=specs)
    assert out == "Done."
    assert seen == [("vault_read", {"path": "2024"}), ("turn", {"degrees": 90})]
    second = llm.calls[1]
    assert second[-3]["role"] == "assistant"
    assert second[-3]["content"].endswith("</tool_call>")
    assert [m["role"] for m in second[-2:]] == ["tool", "tool"]
    assert second[-2]["content"] == '{"n": 1}'
    assert second[-1]["content"] == '{"n": 2}'


def test_cancelled_before_first_call_returns_none():
    llm = FakeLLM(["should not be used"])
    out = harness.run_turn("hi", [], system_prompt="SYS", llm=llm,
                           call_tool=lambda n, a: {}, is_current=lambda: False)
    assert out is None
    assert llm.calls == []


def test_cancel_mid_stream_returns_none():
    # stream_completion returning None models a mid-stream cancellation.
    class NoneLLM:
        def stream_completion(self, messages, *, is_current, max_tokens=None):
            return None

    out = harness.run_turn("hi", [], system_prompt="SYS", llm=NoneLLM(),
                           call_tool=lambda n, a: {}, is_current=_always_current)
    assert out is None


def test_max_iters_forces_final_answer():
    # LLM keeps emitting tool calls; after max_tool_iters it's asked to answer.
    tool_call = '<tool_call>{"name": "x", "arguments": {}}</tool_call>'
    llm = FakeLLM([tool_call, tool_call, "final answer"])
    out = harness.run_turn("go", [], system_prompt="SYS", llm=llm,
                           call_tool=lambda n, a: {"ok": True},
                           is_current=_always_current, max_tool_iters=2)
    assert out == "final answer"
    # Last call carries the "answer now" nudge.
    assert "without" in llm.calls[-1][-1]["content"].lower()


def test_tool_exception_is_fed_back_not_raised():
    llm = FakeLLM([
        '<tool_call>{"name": "boom", "arguments": {}}</tool_call>',
        "recovered.",
    ])

    def call_tool(name, args):
        raise RuntimeError("kaboom")

    out = harness.run_turn("go", [], system_prompt="SYS", llm=llm,
                           call_tool=call_tool, is_current=_always_current)
    assert out == "recovered."
    assert "kaboom" in llm.calls[1][-1]["content"]


def test_motion_tools_refused_after_tainting_tool():
    from alfie_agent import harness

    class LLM:
        def __init__(self):
            self.replies = iter([
                '<tool_call>{"name": "web_fetch", "arguments": {"url": "x"}}</tool_call>',
                '<tool_call>{"name": "task", "arguments": {"action": "start"}}</tool_call>',
                "done"])

        def stream_completion(self, messages, *, is_current, max_tokens=None, **kw):
            return next(self.replies)

    ran = []
    harness.run_turn("read this page", [], system_prompt="S", llm=LLM(),
                     call_tool=lambda n, a: ran.append(n) or {"ok": True},
                     is_current=lambda: True,
                     taint_tools=frozenset({"web_fetch"}),
                     motion_tools=frozenset({"task"}))
    assert ran == ["web_fetch"]


def test_trace_records_what_the_model_saw():
    raw_call = '<tool_call>{"name": "vault_read", "arguments": {"path": "a.md"}}</tool_call>'
    llm = FakeLLM([raw_call, "It says hello."])
    trace = {}
    harness.run_turn("read a.md", [{"role": "user", "content": "hi"},
                                   {"role": "assistant", "content": "Hello."}],
                     system_prompt="SYS", llm=llm,
                     call_tool=lambda n, a: {"text": "hello"},
                     is_current=_always_current, transcript=trace)
    msgs = trace["messages"]
    # Only what this turn added (the two history messages are not repeated),
    # so history + msgs is a strict extension of the last request.
    assert msgs[:-1] == llm.calls[-1][3:]
    assert [m["role"] for m in msgs] == ["user", "assistant", "tool", "assistant"]
    assert msgs[0]["content"] == "read a.md"
    assert msgs[1]["content"] == raw_call
    assert msgs[-1]["content"] == "It says hello."
    assert trace["tainted"] is False


def test_trace_flags_tainted_turns():
    llm = FakeLLM(['<tool_call>{"name": "web", "arguments": {}}</tool_call>', "Done."])
    trace = {}
    harness.run_turn("look it up", [], system_prompt="SYS", llm=llm,
                     call_tool=lambda n, a: {"text": "page"},
                     is_current=_always_current, taint_tools=frozenset({"web"}),
                     transcript=trace)
    assert trace["tainted"] is True


def test_budget_trim_groups_drops_whole_turns():
    big = "x" * 400  # ~100 tokens
    groups = [[{"role": "user", "content": big}, {"role": "assistant", "content": big},
               {"role": "user", "content": big}, {"role": "assistant", "content": big}],
              [{"role": "user", "content": big}, {"role": "assistant", "content": big}]]
    assert harness.budget_trim_groups(groups, 250) == groups[1:]
    assert harness.budget_trim_groups(groups, 10) == groups[1:]  # always keeps the last
    assert harness.budget_trim_groups(groups, 10000) == groups
