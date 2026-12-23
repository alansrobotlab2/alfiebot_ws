"""Reasoning the model writes with thinking off is not said or kept (reasoning.py)."""
import pytest

from alfie_agent import harness
from alfie_agent.llm_client import Completion
from alfie_agent.reasoning import HOLD_CHARS, drop_reasoning

CALL = ("<tool_call>\n<function=skill>\n<parameter=name>\ncome_here\n</parameter>\n"
        "</function>\n</tool_call>")
# As logged 2026-12-22, "Come here."
ALOUD = ('The user is saying "Come here" - this is a request for me to come to them. I have a '
         '"come_here" skill that drives over to whoever is talking to me.\n\nLet me just respond '
         "naturally. Let me use the skill.")
LONG = "I see a tall shelf with many boxes on it. " * 8


def spoken(raw, size):
    f = harness.SpokenFilter()
    return "".join(f.feed(raw[i:i + size]) for i in range(0, len(raw), size)) + f.flush()


@pytest.mark.parametrize("raw, said", [
    (ALOUD + CALL, ""),
    (ALOUD, ""),
    ("Okay, so the user wants a joke.", ""),
    ("<style:calm> The user's asking for the time. I should answer.", ""),
    ("The user seems puzzled.</g:think> Oh, so someone was there?", "Oh, so someone was there?"),
    ("<thinking>\nWhy am I rolling? Be honest.\n</thinking>\n\nOh, am I rolling?",
     "Oh, am I rolling?"),
    ("<g:think>\n\nLet me check what I saw.</g:think>\n\nI saw no people.", "I saw no people."),
    ("<g:think>\nThe user wants it.\n" + CALL, ""),
    # the gesture, and a block that is itself the answer
    ("<g:think>\n\nOh nice, thanks!", "<g:think>\n\nOh nice, thanks!"),
    ("<g:think>\n\nLet me look." + CALL, "<g:think>\n\nLet me look."),
    ("<g:think>Hmm, I don't know.</g:think>", "<g:think>Hmm, I don't know."),
    ("<g:think>" + LONG + "</g:think> A shelf.", "<g:think>" + LONG + "</g:think> A shelf."),
    # answers
    ("The user manual is on the shelf.", "The user manual is on the shelf."),
    ("Maya is my secondary user. The user is always right.",
     "Maya is my secondary user. The user is always right."),
    ("Hmm, let me think... I like space.", "Hmm, let me think... I like space."),
    ("So the usual, then?", "So the usual, then?"),
    ("Now", "Now"), ("No.", "No."), ("<giggle>", "<giggle>"), ("", ""),
    ("<g:wave> Hi!", "<g:wave> Hi!"),
    ("<think>\nhm\n</think>\n\nIt is noon.", "It is noon."),
])
@pytest.mark.parametrize("size", [1, 3, 7, 10000])
def test_what_is_said(raw, said, size):
    assert spoken(raw, size) == said


def test_an_ordinary_reply_is_held_for_its_first_word_only():
    f = harness.SpokenFilter()
    assert f.feed("I") == "" and f.feed(" can") == "I can" and f.feed(" see") == " see"
    f = harness.SpokenFilter()
    assert f.feed("<g:think> " + "x" * HOLD_CHARS) == ""
    assert f.feed("y" * 30).startswith("<g:think> x")


def test_what_is_kept():
    assert drop_reasoning(ALOUD + CALL) == CALL
    assert drop_reasoning(ALOUD) == ""
    for raw in ("<pass>", CALL, "Hi there! " + CALL, "<g:think> Hm."):
        assert drop_reasoning(raw) is raw


class LLM:
    def __init__(self, *replies):
        self.replies, self.calls = list(replies), []

    def stream_completion(self, messages, *, is_current, max_tokens=None, on_delta=None):
        self.calls.append([dict(m) for m in messages])
        text = self.replies.pop(0)
        for i in range(0, len(text) if on_delta else 0, 4):
            on_delta(text[i:i + 4])
        return text


def turn(llm, **kw):
    said, ran, transcript = [], [], {}
    out = harness.run_turn(
        "Come here.", [], system_prompt="SYS", llm=llm, is_current=lambda: True,
        call_tool=lambda n, a: ran.append((n, a)) or {"ok": True},
        on_text=said.append, transcript=transcript, **kw)
    return out, "".join(said), ran, transcript


def test_the_call_runs_and_the_reasoning_is_neither_said_nor_kept():
    llm = LLM(ALOUD + CALL, "Here I am!")
    out, said, ran, transcript = turn(llm)
    assert out == said == "Here I am!"
    assert ran == [("skill", {"name": "come_here"})]
    assert llm.calls[1][2] == {"role": "assistant", "content": CALL}
    assert "The user" not in str(transcript)


def test_reasoning_alone_is_asked_for_an_answer_once_more():
    llm = LLM(ALOUD, "On my way.")
    out, said, _, transcript = turn(llm)
    assert out == said == "On my way."
    assert llm.calls[1][-1] == {"role": "user", "content": harness._REASONED_NOTE}
    assert "The user" not in str(transcript)


def test_he_is_never_left_silent():
    llm = LLM(ALOUD, ALOUD, ALOUD)
    out, said, _, _ = turn(llm)
    assert out == said == harness.LOST_THREAD
    assert len(llm.calls) == 3


def test_a_call_cut_off_after_reasoning_is_still_not_run():
    cut = Completion(ALOUD + "<tool_call>\n<function=skill>\n<parameter=name>\ncome")
    cut.finish_reason = "length"
    _, said, ran, _ = turn(LLM(cut, "Sorry."))
    assert ran == [] and said == "Sorry."
