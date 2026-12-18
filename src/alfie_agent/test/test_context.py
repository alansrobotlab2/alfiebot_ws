"""Unit tests for harness context helpers: budget trim, summary parsing, injection."""
from alfie_agent import harness


def _pairs(n):
    """Build n user/assistant pairs, each ~40 chars (~10 approx tokens)."""
    turns = []
    for i in range(n):
        turns.append({"role": "user", "content": f"user message number {i:03d} ......"})
        turns.append({"role": "assistant", "content": f"assistant reply number {i:03d} ."})
    return turns


def test_budget_trim_keeps_last_pair_when_over_budget():
    turns = _pairs(10)
    trimmed = harness.budget_trim(turns, max_tokens=1)  # impossibly small
    assert len(trimmed) == 2                            # never drops below one pair
    assert trimmed == turns[-2:]                        # keeps the most recent


def test_budget_trim_noop_when_within_budget():
    turns = _pairs(3)
    trimmed = harness.budget_trim(turns, max_tokens=10_000)
    assert trimmed == turns


def test_budget_trim_drops_oldest_first_in_pairs():
    turns = _pairs(6)
    # Budget for ~roughly the last two pairs.
    total = sum(harness.approx_tokens(t["content"]) for t in turns)
    trimmed = harness.budget_trim(turns, max_tokens=total // 3)
    assert trimmed == turns[-len(trimmed):]            # a suffix of the original
    assert len(trimmed) % 2 == 0                       # pairs stay paired


def test_parse_summary_extracts_json():
    raw = ('<think>hmm</think>{"summary": "did a thing", "facts": ['
           '{"entity": "Alan", "category": "preference", "fact": "Alan likes tea."}, '
           '"a legacy string fact"]}')
    out = harness.parse_summary(raw)
    assert out == {"summary": "did a thing", "facts": [
        {"entity": "Alan", "category": "preference", "fact": "Alan likes tea."},
        {"entity": "User", "category": "general", "fact": "a legacy string fact"},
    ]}


def test_parse_summary_tolerates_non_list_facts():
    out = harness.parse_summary('{"summary": "x", "facts": "oops"}')
    assert out == {"summary": "x", "facts": []}


def test_parse_summary_falls_back_to_plain_text():
    out = harness.parse_summary("just some prose, no json here")
    assert out["summary"] == "just some prose, no json here"
    assert out["facts"] == []


def test_summarize_uses_llm_and_parses():
    class FakeLLM:
        def __init__(self):
            self.seen = None

        def stream_completion(self, messages, *, is_current, max_tokens=None):
            self.seen = messages
            return '{"summary": "greeted", "facts": ["likes tea"]}'

    llm = FakeLLM()
    out = harness.summarize([{"role": "user", "content": "hi"},
                             {"role": "assistant", "content": "hello"}], llm)
    assert out == {"summary": "greeted", "facts": [
        {"entity": "User", "category": "general", "fact": "likes tea"}]}
    # The conversation is rendered into the summarizer's user turn.
    assert "User: hi" in llm.seen[-1]["content"]
    assert "Alfie: hello" in llm.seen[-1]["content"]


def test_memory_sections_trail_the_cacheable_system_prompt():
    # MLC only accepts a system message at position 0, so recent memory and the
    # curated profile are folded into the system prompt *after* the static
    # sections — the pinned base prompt stays a byte-identical prefix.
    from alfie_agent import prompt_builder
    base = prompt_builder.build_system_prompt("SOUL")
    full = prompt_builder.build_system_prompt("SOUL", recent_memory="RECENT",
                                              profile="PROFILE")
    assert full.startswith(base)
    assert full.index("# Memory") < full.index("# Recent context")


def test_no_recent_memory_leaves_single_system_message():
    class FakeLLM:
        def __init__(self):
            self.calls = []

        def stream_completion(self, messages, *, is_current, max_tokens=None):
            self.calls.append([dict(m) for m in messages])
            return "ok"

    llm = FakeLLM()
    harness.run_turn("hello", [], system_prompt="SYS", llm=llm,
                     call_tool=lambda n, a: {}, is_current=lambda: True)
    msgs = llm.calls[0]
    assert [m["role"] for m in msgs] == ["system", "user"]


def test_summarize_names_recognized_speaker():
    class FakeLLM:
        seen = None

        def stream_completion(self, messages, *, is_current, max_tokens=None):
            FakeLLM.seen = messages
            return '{"summary": "x", "facts": []}'

    harness.summarize([{"role": "user", "content": "hi"}], FakeLLM(),
                      speakers=["Alan"])
    assert "The user in this conversation is Alan." in FakeLLM.seen[-1]["content"]


# --- replies that are almost the JSON asked for (5 of 186 logged summaries) --------

def test_parse_summary_reads_an_unquoted_summary():
    out = harness.parse_summary(
        '{"summary": Alan checked that the audio was working. Alfie said it was.", '
        '"facts": [{"entity": "Alan", "category": "state", "fact": "Alan uses a headset."}]}')
    assert out == {"summary": "Alan checked that the audio was working. Alfie said it was.",
                   "facts": [{"entity": "Alan", "category": "state",
                              "fact": "Alan uses a headset."}]}


def test_parse_summary_keeps_whole_sentences_of_a_summary_cut_short():
    out = harness.parse_summary(
        '{"summary": "They talked about a robot car. They also talked about a drone and said h')
    assert out == {"summary": "They talked about a robot car.", "facts": []}


def test_parse_summary_keeps_the_facts_that_are_whole_when_cut_in_the_facts():
    out = harness.parse_summary(
        '{"summary": "Alfie agreed the trade was worth it (131ms to 155ms).", "facts": ['
        '{"entity": "Alan", "category": "goal", "fact": "Alan wants more free memory."}, '
        '{"entity": "')
    assert out["summary"] == "Alfie agreed the trade was worth it (131ms to 155ms)."
    assert [f["fact"] for f in out["facts"]] == ["Alan wants more free memory."]


def test_parse_summary_never_stores_json_text_as_the_summary():
    assert harness.parse_summary('{"facts": [')["summary"] == ""
    assert harness.parse_summary('{"summary": "He said \\"hi\\" twice."')["summary"] == \
        'He said "hi" twice.'


def test_summarize_passes_priority_to_the_client_and_asks_for_room():
    seen = {}

    class LLM:
        def stream_completion(self, messages, *, is_current, max_tokens=None, **kw):
            seen.update(kw, max_tokens=max_tokens)
            return '{"summary": "s", "facts": []}'
    out = harness.summarize([{"role": "user", "content": "hi"}], LLM(),
                            priority=2, preemptible=True)
    assert out == {"summary": "s", "facts": []}
    assert seen == {"priority": 2, "preemptible": True, "max_tokens": 512}


def test_summarize_takes_another_system_prompt_and_nothing_else_changes():
    seen = []

    class LLM:
        def stream_completion(self, messages, *, is_current, max_tokens=None, **kw):
            seen.append(messages)
            return '{"summary": "s", "facts": []}'
    turns = [{"role": "user", "content": "hi"}, {"role": "assistant", "content": "hello"}]
    harness.summarize(turns, LLM(), names=["Maya"])
    harness.summarize(turns, LLM(), names=["Maya"], system="CANDIDATE /no_think")
    assert seen[0][0]["content"] == harness._SUMMARIZER_SYS
    assert seen[1][0]["content"] == "CANDIDATE /no_think"
    assert seen[0][1:] == seen[1][1:]
