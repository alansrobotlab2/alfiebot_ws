"""Tests for the second-look night job (no model: ``ask`` is a fake; a tmp
vault and state dir only; made-up people)."""
import hashlib
import json
import os
from datetime import datetime
from zoneinfo import ZoneInfo

import pytest

from alfie_agent import claims, entities, night
from alfie_agent.night_jobs import consolidate, proposals, verify
from alfie_agent.tools import facts, vault

LA = ZoneInfo("America/Los_Angeles")
NOW = datetime(2026, 12, 18, 2, 30, tzinfo=LA)

FACTS = {
    "general": [
        ("fact-001", "Bob owns a kayak.", "12-01"),
        ("fact-002", "Bob owns a red kayak.", "12-05"),
        ("fact-003", "Bob paddles his kayak on weekends.", "12-02"),
        ("fact-004", "Bob likes tea.", "12-01"),
        ("fact-005", "Bob likes coffee.", "12-06"),
        ("fact-006", "Bob plays the cello.", "12-03"),
        ("fact-007", "Bob has 2 cats.", "12-01"),
        ("fact-008", "Bob has cats.", "12-07"),
        ("fact-009", "Bob plays the cello in a city orchestra.", "12-10"),
        ("fact-010", "Bob collects old maps, stamps and coins.", "12-02"),
        ("fact-011", "Bob collects stamps and postcards.", "12-09"),
    ],
    "state": [
        ("stat-001", "Bob lives in Leeds.", "11-20"),
        ("stat-002", "Bob moved to York.", "12-08"),
        ("stat-003", "Bob greeted Alfie in the hall.", "12-09"),
        ("stat-004", "Bob was in the hall at noon.", "12-04"),
    ],
}
TEXT = {f"{cat}/{fid}": text for cat, rows in FACTS.items() for fid, text, _ in rows}
DAY = {f"{cat}/{fid}": f"2026-{d}T12:00:00+00:00" for cat, rows in FACTS.items()
       for fid, _, d in rows}


def expire(fid, reason, by=None, basis="model", **extra):
    cat = "state" if fid.startswith("stat") else "general"
    item = {"kind": "expire", "auto": False, "entity": "Bob", "category": cat,
            "fact_id": fid, "fact": TEXT[f"{cat}/{fid}"], "reason": reason, "by": by,
            "by_fact": TEXT[by] if by else None, "basis": basis}
    item.update(extra)
    return item


def dates(item):
    return (DAY[f"{item['category']}/{item['fact_id']}"], DAY.get(item.get("by") or ""))


MERGED_TEXT = "Bob owns and paddles his red kayak on weekends."
WRITTEN = "Bob collects old maps, stamps and coins and postcards."
SAME = expire("fact-001", "restated", "general/fact-002")
MERGE = expire("fact-003", "restated", "general/fact-002")
DIFFERENT = expire("fact-004", "restated", "general/fact-005")
NUMBERS = expire("fact-007", "restated", "general/fact-008")
FULLER = expire("fact-010", "restated", "general/fact-011")
REPLACED = expire("stat-001", "superseded", "state/stat-002")
MOMENT = expire("stat-004", "superseded", "state/stat-002")
PASSING = expire("stat-003", "not_durable")
LASTING = expire("fact-004", "not_durable")

# The prompts' system text, by question.
SYSTEM = {verify.SUPERSEDED_PROMPT: "superseded", verify.RESTATED_PROMPT: "restated",
          verify.NOT_DURABLE_PROMPT: "not_durable", verify.MERGE_WRITE_PROMPT: "write"}

# The fake model's replies per retired fact, by question.
ANSWERS = {
    "Bob owns a kayak.": {"superseded": "BOTH", "restated": "SAME",
                          "not_durable": "PASSING"},
    "Bob paddles his kayak on weekends.": {"superseded": "BOTH",
                                           "restated": f"MERGE: {MERGED_TEXT}",
                                           "not_durable": "LASTING"},
    "Bob likes tea.": {"restated": "DIFFERENT", "not_durable": "LASTING"},
    "Bob has 2 cats.": {"restated": "SAME", "not_durable": "LASTING"},
    "Bob collects old maps, stamps and coins.": {"superseded": "BOTH", "restated": "SAME",
                                                 "write": WRITTEN, "not_durable": "LASTING"},
    "Bob lives in Leeds.": {"superseded": "REPLACED", "not_durable": "LASTING"},
    "Bob was in the hall at noon.": {"superseded": "BOTH", "restated": "DIFFERENT",
                                     "not_durable": "PASSING"},
    "Bob greeted Alfie in the hall.": {"not_durable": "PASSING"},
}


def _gone(messages):
    """The retired fact A in a question's user text."""
    lines = messages[-1]["content"].split("\n")
    if messages[0]["content"] == verify.NOT_DURABLE_PROMPT:
        return lines[1]
    a = lines[1][2:]
    return a.split(") ", 1)[1] if a.startswith("(") else a


class FakeModel:
    """Answers from ``ANSWERS``, or in turn from ``replies``; keeps what it
    was sent. ``hook(messages)`` runs before each answer."""

    def __init__(self, *replies, hook=None):
        self.replies = list(replies)
        self.hook = hook
        self.sent = []

    def __call__(self, messages, max_tokens=512):
        self.sent.append((messages, max_tokens))
        if self.hook:
            self.hook(messages)
        if self.replies:
            return self.replies.pop(0)
        return ANSWERS[_gone(messages)][SYSTEM[messages[0]["content"]]]

    def kinds(self):
        return [SYSTEM[m[0]["content"]] for m, _ in self.sent]


def look(item, *replies):
    model = FakeModel(*replies)
    got = verify.check(item, model, dates=dates(item), now=NOW)
    return got, model


@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path)
    entities.configure(roster=None)
    for cat, rows in FACTS.items():
        keep = [{"id": i, "fact": t, "confidence": 0.8,
                 "created_at": f"2026-{d}T12:00:00+00:00", "provenance": "ALFIE_VOICE",
                 "expired_at": None, "invalid_at": None} for i, t, d in rows]
        assert "error" not in vault.write(
            facts._rel("Bob", cat),
            facts.render_fact_file("Bob", cat, keep, "2026-12-17T00:00:00+00:00"))
    yield tmp_path
    entities.configure(roster=None)


def make_ctx(root, model, state=None, night_="2026-12-18", **config):
    return night.Ctx(vault=root, state_dir=root / "state", night=night_, config=config,
                     state={} if state is None else state, ask=model, clock=lambda: NOW)


def propose(root, *items, name="2026-12-18"):
    return [r["id"] for r in proposals.append(root / "state", name, list(items))]


def items(root, name="2026-12-18"):
    doc = proposals.load(root / "state", name)
    return doc["items"] if doc else []


def by_id(root, name="2026-12-18"):
    return {i["id"]: i for i in items(root, name)}


def fact_bytes(root):
    return {p: p.read_bytes() for p in (root / "memory" / "facts").rglob("*.md")}


# --- the restored questions ------------------------------------------------------------

# Round 1's three questions (69a8190), measured on the real model: pinned.
PINNED = {
    "RESTATED_PROMPT": "5b903d785f4583db",
    "SUPERSEDED_PROMPT": "6c4d20a942e40266",
    "NOT_DURABLE_PROMPT": "00faf5fcf215177d",
}


def test_the_measured_questions_are_round_ones_word_for_word():
    for name, digest in PINNED.items():
        text = getattr(verify, name)
        assert hashlib.sha256(text.encode()).hexdigest()[:16] == digest, name
    assert verify.QUESTIONS["restated"][4] == 120
    assert verify.QUESTIONS["superseded"][4] == verify.QUESTIONS["not_durable"][4] == 16


def test_the_merge_writing_question():
    msgs, budget = verify.messages(FULLER, dates(FULLER), verify.WRITE)
    system, user = msgs[0]["content"], msgs[1]["content"]
    assert system == verify.MERGE_WRITE_PROMPT and budget == 120
    assert "'likes', not 'liked'" in system and "NONE" in system
    assert "do not say anything twice" in system and system.endswith("/no_think")
    assert user == ("Facts about Bob:\nA Bob collects old maps, stamps and coins.\n"
                    "B Bob collects stamps and postcards.\n\nWrite one sentence for both.")


def test_the_merge_example_in_the_prompt_passes_the_guard():
    assert claims.merge_why("Sam", "Sam likes tea and old maps.", "Sam likes tea and jazz.",
                            "Sam likes tea and old maps and jazz.") == ""
    assert "Sam likes tea and old maps and jazz." in verify.MERGE_WRITE_PROMPT


def test_each_question_is_small_and_says_what_it_is_about():
    for item, question, budget, prompt in (
            (SAME, None, 120, verify.RESTATED_PROMPT),
            (REPLACED, None, 16, verify.SUPERSEDED_PROMPT),
            (REPLACED, "restated", 120, verify.RESTATED_PROMPT),
            (SAME, "not_durable", 16, verify.NOT_DURABLE_PROMPT),
            (PASSING, None, 16, verify.NOT_DURABLE_PROMPT)):
        msgs, got_budget = verify.messages(item, dates(item), question)
        system, user = msgs[0]["content"], msgs[1]["content"]
        assert (system, got_budget) == (prompt, budget)
        assert night.prompt_chars(msgs) < 3000
        assert "home robot" in system and "speech recognizer" in system
        assert system.endswith("/no_think") and "Bob" in user and item["fact"] in user
        if (question or item["reason"]) != "not_durable":
            assert item["by_fact"] in user and user.index("\nA (") < user.index("\nB (")
        else:
            assert item["by_fact"] is None or item["by_fact"] not in user
    assert "date unknown" in verify.messages(PASSING)[0][1]["content"]
    with pytest.raises(ValueError):
        verify.messages(dict(SAME, reason="placeholder"))


# --- reading the replies ----------------------------------------------------------------

@pytest.mark.parametrize("raw,want", [
    ("SAME", ("SAME", None)), ("**different.**", ("DIFFERENT", None)),
    ("Answer: SAME", ("SAME", None)), ("<think>\n</think>\n'SAME'", ("SAME", None)),
    (f"MERGE: {MERGED_TEXT}", ("MERGE", MERGED_TEXT)),
    (f"merge - \"{MERGED_TEXT}\"", ("MERGE", MERGED_TEXT)),
    (f"MERGE:\n{MERGED_TEXT}", ("MERGE", MERGED_TEXT)),
    ("MERGE:", (None, None)), ("SAME or DIFFERENT", (None, None)), ("", (None, None)),
    ("REPLACED", (None, None)),
])
def test_restated_forms(raw, want):
    assert verify.parse_reply("restated", raw)[:2] == want


@pytest.mark.parametrize("question,raw,word", [
    ("superseded", "REPLACED", "REPLACED"), ("superseded", "both.", "BOTH"),
    ("superseded", "SAME", None), ("not_durable", "**PASSING**", "PASSING"),
    ("not_durable", "<think></think>\n'LASTING'", "LASTING"),
    ("not_durable", "PASSING moment", None), ("not_durable", "", None),
])
def test_one_word_forms(question, raw, word):
    assert verify.parse_reply(question, raw)[0] == word


@pytest.mark.parametrize("raw,want", [
    (WRITTEN, WRITTEN), (f"\"{WRITTEN}\"", WRITTEN), (f"Sentence: {WRITTEN}", WRITTEN),
    (f"MERGE: {WRITTEN}\nThat says both.", WRITTEN), ("NONE", None), ("none.", None),
    ("", ""), ("<think>\n</think>", ""),
])
def test_merge_writing_forms(raw, want):
    assert verify.parse_written(raw)[0] == want


# --- check: the flow ---------------------------------------------------------------------

def test_restated_same_agrees_with_one_request():
    got, model = look(SAME)
    assert (got["verdict"], got["reason"], got["why"]) == ("agree", "restated", "")
    assert model.kinds() == ["restated"] and "was_reason" not in got
    assert got["answer"] == "SAME" and got["said"] == "SAME"
    assert got["at"] == "2026-12-18T02:30:00-08:00" and got["tries"] == 1


def test_superseded_replaced_agrees_with_one_request():
    got, model = look(REPLACED)
    assert model.kinds() == ["superseded"]
    assert (got["verdict"], got["reason"], got["said"]) == ("agree", "superseded", "REPLACED")
    assert "was_reason" not in got


def test_superseded_both_then_same_agrees_as_restated():
    got, model = look(dict(SAME, reason="superseded"))
    assert model.kinds() == ["superseded", "restated"]
    assert (got["verdict"], got["reason"], got["was_reason"]) == ("agree", "restated",
                                                                  "superseded")
    assert "was_by" not in got and got["answer"] == "BOTH" and got["said"] == "BOTH / SAME"


def test_superseded_both_then_different_then_passing_takes_three_requests():
    got, model = look(MOMENT)
    assert model.kinds() == ["superseded", "restated", "not_durable"]
    assert (got["verdict"], got["reason"]) == ("agree", "not_durable")
    assert (got["was_reason"], got["was_by"]) == ("superseded", "state/stat-002")
    assert got["said"] == "BOTH / DIFFERENT / PASSING" and got["solo_answer"] == "PASSING"


def test_a_merge_the_guard_passes():
    got, model = look(MERGE)
    assert (got["verdict"], got["text"], got["why"]) == ("merge", MERGED_TEXT, "")
    assert model.kinds() == ["restated"]
    assert got["tried"] == [{"step": "restated", "text": MERGED_TEXT, "why": ""}]
    got, model = look(dict(MERGE, reason="superseded"))
    assert got["verdict"] == "merge" and model.kinds() == ["superseded", "restated"]


@pytest.mark.parametrize("sentence,why", [
    ("Bob owns and often paddles his red kayak on weekends.", "adds 'often'"),
    ("Bob owns a red kayak and paddles his kayak on weekends.", "more often than"),
    ("Bob owns a red kayak.", "loses"),
])
def test_a_merge_the_guard_refuses_goes_on_to_the_solo_question(sentence, why):
    got, model = look(MERGE, f"MERGE: {sentence}", "LASTING")
    assert model.kinds() == ["restated", "not_durable"] and got["verdict"] == "disagree"
    assert got["why"].startswith("the merge was refused: ") and why in got["why"]
    assert got["why"].endswith("; and A is worth knowing later")
    assert "text" not in got and got["tried"][0]["why"]


def test_different_then_lasting_keeps_both():
    got, model = look(DIFFERENT)
    assert model.kinds() == ["restated", "not_durable"]
    assert got["verdict"] == "disagree" and "different things" in got["why"]
    assert got["said"] == "DIFFERENT / LASTING" and got["solo_answer"] == "LASTING"


def test_different_then_passing_retires_it_as_a_moment():
    got, _ = look(DIFFERENT, "DIFFERENT", "PASSING")
    assert (got["verdict"], got["reason"], got["was_reason"]) == ("agree", "not_durable",
                                                                  "restated")
    assert got["was_by"] == "general/fact-005"


def test_an_agreement_the_hard_rules_veto_goes_on_to_the_solo_question():
    """SAME of "2 cats" and "cats": a number on one side only."""
    got, model = look(NUMBERS)
    assert model.kinds() == ["restated", "not_durable"] and got["verdict"] == "disagree"
    assert got["why"].startswith("SAME, but the numbers differ")
    got, _ = look(NUMBERS, "SAME", "PASSING")
    assert (got["verdict"], got["reason"]) == ("agree", "not_durable")


@pytest.mark.parametrize("gone,keep,kinds,verdict", [
    ("Bob is in second grade.", "Bob's friend Max is in second grade.",
     ["restated", "not_durable"], "disagree"),
    ("Bob's favorite kite is red.", "Bob is a fan of red kites.", ["restated"], "agree"),
])
def test_the_subject_rule_still_holds_but_a_favourite_is_ones_own(gone, keep, kinds, verdict):
    got, model = look(dict(SAME, fact=gone, by_fact=keep), "SAME", "LASTING")
    assert model.kinds() == kinds and got["verdict"] == verdict


def test_same_for_a_fact_that_says_more_than_its_survivor_keeps_both():
    # Two words more is under the lost-words limit, and they are the point.
    pair = dict(SAME, fact="Ann plays the cello in a city orchestra.",
                by_fact="Ann plays the cello.")
    got, model = look(pair, "SAME")
    assert model.kinds() == ["restated"]
    assert (got["verdict"], got["why"]) == ("disagree", verify.FULLER)
    # The other way round is the plain repeat it looks like.
    got, _ = look(dict(SAME, fact="Ann plays the cello.",
                       by_fact="Ann plays the cello in a city orchestra."), "SAME")
    assert got["verdict"] == "agree"


def test_same_that_would_lose_detail_asks_for_one_sentence():
    got, model = look(FULLER)
    assert model.kinds() == ["restated", "write"]
    assert (got["verdict"], got["text"], got["said"]) == ("merge", WRITTEN, "SAME / sentence")
    assert got["tried"] == [{"step": "write", "text": WRITTEN, "why": ""}]
    got, model = look(dict(FULLER, reason="superseded"))
    assert model.kinds() == ["superseded", "restated", "write"] and got["verdict"] == "merge"


@pytest.mark.parametrize("reply,why", [
    ("NONE", "the model wrote no sentence for both"),
    ("Bob collects old maps, stamps and coins and collects stamps and postcards.",
     "no sentence for both passed: says 'collects', 'stamps' more often"),
    ("Bob collects old maps, stamps and coins.", "no sentence for both passed: loses"),
])
def test_no_sentence_for_both_keeps_both_without_the_solo_question(reply, why):
    got, model = look(FULLER, "SAME", reply)
    assert model.kinds() == ["restated", "write"]
    assert got["verdict"] == "disagree" and "solo_answer" not in got
    assert got["why"].startswith("A holds 3 words B lacks (coins, maps, old); ")
    assert got["why"].endswith(why) or why in got["why"]


def test_a_fuller_a_with_nothing_of_b_extra_is_not_asked_for_a_sentence():
    """B says nothing A does not: any sentence for both would be A again."""
    item = dict(SAME, fact="Bob plays the cello in a city youth orchestra.",
                by_fact="Bob plays the cello.")
    got, model = look(item, "SAME", item["fact"])
    assert model.kinds() == ["restated"]
    assert (got["verdict"], got["why"]) == ("disagree", verify.FULLER)


def test_a_not_durable_item_asks_only_the_solo_question():
    got, model = look(PASSING)
    assert model.kinds() == ["not_durable"]
    assert (got["verdict"], got["reason"]) == ("agree", "not_durable")
    assert "was_reason" not in got and "solo_answer" not in got and got["answer"] == "PASSING"
    got, _ = look(LASTING)
    assert (got["verdict"], got["why"]) == ("disagree", verify.LASTING_WHY)


@pytest.mark.parametrize("item,replies,kinds", [
    (REPLACED, ["Maybe."], ["superseded"]),
    (SAME, ["SAME or DIFFERENT"], ["restated"]),
    (MOMENT, ["BOTH", "Hmm."], ["superseded", "restated"]),
    (FULLER, ["SAME", ""], ["restated", "write"]),
    (DIFFERENT, ["DIFFERENT", "lasting moment"], ["restated", "not_durable"]),
    (PASSING, ["passing?"], ["not_durable"]),
])
def test_a_reply_that_fits_nothing_at_any_step_is_unclear(item, replies, kinds):
    got, model = look(item, *replies)
    assert model.kinds() == kinds
    assert (got["verdict"], got["why"], got["tries"]) == ("unclear", verify.UNCLEAR, 1)
    assert "reason" not in got


def test_an_unclear_reply_counts_its_tries():
    got, _ = look(SAME, "I think so.")
    assert (got["verdict"], got["tries"]) == ("unclear", 1)
    assert verify.check(dict(SAME, verify=got), FakeModel("Hmm."), now=NOW)["tries"] == 2


def test_an_item_too_long_to_ask_is_not_asked():
    long_item = dict(SAME, fact="Bob owns a kayak " + "and more " * 700)
    got, model = look(long_item)
    assert model.sent == []
    assert (got["verdict"], got["why"], got["tries"]) == ("unclear", verify.TOO_LONG,
                                                          verify.MAX_TRIES)


def test_the_merge_item():
    item = dict(MERGE, id="2026-12-18-002", category="General")
    assert verify.merge_item(item, MERGED_TEXT) == {
        "kind": "merge", "auto": True, "entity": "Bob",
        "sources": [{"handle": "general/fact-003", "fact": MERGE["fact"]},
                    {"handle": "general/fact-002", "fact": MERGE["by_fact"]}],
        "category": "general", "text": MERGED_TEXT, "reason": "merged", "basis": "verify",
        "from_item": "2026-12-18-002", "note": ""}


# --- the job ---------------------------------------------------------------------------

def test_plan_mode_stamps_every_outcome_and_changes_no_fact(v):
    ids = propose(v, SAME, MERGE, DIFFERENT, REPLACED, FULLER, MOMENT, PASSING)
    before = fact_bytes(v)
    model = FakeModel()
    res = verify.run(make_ctx(v, model))
    assert res.status == night.OK and not res.partial
    assert len(model.sent) == 1 + 1 + 2 + 1 + 2 + 3 + 1
    assert res.report == "second look: agreed on 4, kept 1 as they are, merged 2"
    assert res.summary.startswith("11 requests: agreed 4 (2 not_durable, 1 restated, "
                                  "1 superseded), disagreed 1 (left for a person), "
                                  "merged 2, unclear 0")
    assert res.outputs == [str(v / "state" / "proposals" / "2026-12-18.json")]
    got = by_id(v)
    look_ = [got[i]["verify"]["verdict"] for i in ids]
    assert look_ == ["agree", "merge", "disagree", "agree", "merge", "agree", "agree"]
    assert [got[i]["auto"] for i in ids] == [True, False, False, True, False, True, True]
    assert [got[i]["status"] for i in ids] == ["pending", "rejected", "pending", "pending",
                                               "rejected", "pending", "pending"]
    # The moment: retired as not durable, the judge's reason and survivor kept.
    moment = got[ids[5]]
    assert (moment["reason"], moment["by"], moment["by_fact"]) == ("not_durable", None, None)
    assert moment["verify"] == {
        "verdict": "agree", "answer": "BOTH", "why": "", "at": "2026-12-18T02:30:00-08:00",
        "tries": 1, "said": "BOTH / DIFFERENT / PASSING", "reason": "not_durable",
        "was_reason": "superseded", "was_by": "state/stat-002", "solo_answer": "PASSING"}
    for i, text in ((ids[1], MERGED_TEXT), (ids[4], WRITTEN)):
        merge = got[got[i]["verify"]["merge_item"]]
        assert (merge["kind"], merge["text"], merge["from_item"]) == ("merge", text, i)
        assert merge["status"] == "pending" and merge["auto"] is True
    for i in ids:
        assert not {"text", "steps", "tried"} & set(got[i]["verify"])
    assert fact_bytes(v) == before


def test_armed_mode_closes_what_the_second_look_turns_down(v):
    ids = propose(v, SAME, DIFFERENT, LASTING)
    verify.run(make_ctx(v, FakeModel(), night_consolidate_mode="armed"))
    got = by_id(v)
    assert [(got[i]["status"], got[i].get("decided_by")) for i in ids] == [
        ("pending", None), ("rejected", "verify"), ("rejected", "verify")]


def test_armed_closes_an_earlier_plan_disagree_without_asking(v):
    ids = propose(v, DIFFERENT, SAME)
    verify.run(make_ctx(v, FakeModel()))
    assert items(v)[0]["status"] == "pending"
    model = FakeModel()
    res = verify.run(make_ctx(v, model, night_="2026-12-19", night_consolidate_mode="armed"))
    assert model.sent == []
    got = by_id(v)
    assert (got[ids[0]]["status"], got[ids[0]]["decided_by"]) == ("rejected", "verify")
    assert got[ids[1]]["status"] == "pending"
    assert "closed 1 an earlier plan pass disagreed on" in res.summary
    assert res.report == "" and res.outputs


def test_only_the_models_pending_retirements_are_asked(v):
    propose(v, dict(SAME, basis="same_claim", auto=True),
            dict(DIFFERENT, status="approved"),
            {"kind": "alias", "auto": False, "alias": "Bobby", "canonical": "Bob"},
            dict(LASTING, reason="placeholder"),
            dict(PASSING, verify={"verdict": "agree", "answer": "PASSING", "why": "",
                                  "at": "x", "tries": 1}),
            dict(REPLACED, verify={"verdict": "unclear", "answer": "?", "why": "",
                                   "at": "x", "tries": 2}))
    model = FakeModel()
    res = verify.run(make_ctx(v, model))
    assert model.sent == [] and res.status == night.OK
    assert res.report == "" and res.outputs == []


def test_a_stale_item_is_skipped_not_stamped(v):
    propose(v, dict(SAME, fact="Bob owns a boat."),
            dict(REPLACED, by_fact="Bob moved to Bath."),
            dict(MERGE, by="general/fact-099"),
            dict(DIFFERENT, by=None))
    facts.expire_fact("Bob", "state", "stat-003", reason="test")
    propose(v, PASSING)
    model = FakeModel()
    res = verify.run(make_ctx(v, model))
    assert model.sent == []
    assert all("verify" not in i for i in items(v))
    assert "5 items no longer as proposed, skipped" in res.summary


@pytest.mark.parametrize("item,step,requests", [
    (DIFFERENT, verify.NOT_DURABLE_PROMPT, 3), (MOMENT, verify.RESTATED_PROMPT, 4),
    (MOMENT, verify.NOT_DURABLE_PROMPT, 4), (FULLER, verify.MERGE_WRITE_PROMPT, 3),
], ids=["solo", "restated after BOTH", "solo third", "merge writing"])
def test_a_persons_decision_between_requests_wins(v, item, step, requests):
    ids = propose(v, item, SAME)

    def reject(messages):
        if messages[0]["content"] == step:
            proposals.set_status(v / "state", [ids[0]], "rejected", expect="pending")
    model = FakeModel(hook=reject)
    res = verify.run(make_ctx(v, model))
    got = by_id(v)
    assert got[ids[0]]["status"] == "rejected" and "verify" not in got[ids[0]]
    assert "decided_by" not in got[ids[0]]
    assert got[ids[1]]["verify"]["verdict"] == "agree"
    assert "1 decided by a person meanwhile" in res.summary
    assert res.summary.startswith(f"{requests} requests")
    assert len(got) == 2                            # no merge item either


def test_a_pause_between_requests_asks_again_from_the_first(v):
    propose(v, DIFFERENT, SAME)

    def pause(messages):
        if messages[0]["content"] == verify.NOT_DURABLE_PROMPT:
            raise night.Paused("a conversation opened")
    state = {}
    model = FakeModel(hook=pause)
    with pytest.raises(night.Paused):
        verify.run(make_ctx(v, model, state))
    assert model.kinds() == ["restated", "not_durable"]
    assert state["pass"]["requests"] == 1                 # the first was answered
    assert all("verify" not in i for i in items(v))       # nothing written
    model = FakeModel()
    res = verify.run(make_ctx(v, model, state))
    assert model.kinds() == ["restated", "not_durable", "restated"]   # from its first
    assert res.summary.startswith("4 requests")
    assert res.report == "second look: agreed on 1, kept 1 as they are"
    assert "pass" not in state


def test_an_unclear_item_is_asked_on_a_later_pass_then_left(v):
    propose(v, SAME)
    model = FakeModel("Perhaps.", "Perhaps.", "Perhaps.")
    state = {}
    verify.run(make_ctx(v, model, state))
    verify.run(make_ctx(v, model, state))
    verify.run(make_ctx(v, model, state, night_="2026-12-19"))
    assert len(model.sent) == 2
    [item] = items(v)
    assert item["verify"]["verdict"] == "unclear" and item["verify"]["tries"] == 2
    assert item["status"] == "pending" and item["auto"] is False


def test_the_budget_counts_every_request(v):
    propose(v, MOMENT, DIFFERENT, SAME, PASSING)
    model = FakeModel()
    # An item started within the budget takes its remaining requests beyond it.
    res = verify.run(make_ctx(v, model, night_verify_max_requests=1))
    assert len(model.sent) == 3 and res.partial
    assert "budget spent, 3 items wait" in res.summary and res.summary.startswith("3 req")
    res = verify.run(make_ctx(v, model, night_="2026-12-19", night_verify_max_requests=3))
    assert len(model.sent) == 3 + 2 + 1 and res.partial
    assert "budget spent, 1 item wait" in res.summary
    res = verify.run(make_ctx(v, model, night_="2026-12-20"))
    assert len(model.sent) == 7 and not res.partial
    assert verify.run(make_ctx(v, model, night_="2026-12-21")).report == ""


def test_the_default_budget_leaves_room_for_three_requests_an_item():
    from alfie_agent import night_store
    assert night_store.NIGHT_PARAMS["night_verify_max_requests"] == 300


def test_a_pass_from_another_night_starts_its_counts_again(v):
    propose(v, SAME)
    state = {"pass": dict(verify._new_pass("2026-12-17"), agree=9, requests=9)}
    res = verify.run(make_ctx(v, FakeModel(), state))
    assert res.report == "second look: agreed on 1"


def test_an_unreadable_file_is_left_alone_and_named(v):
    propose(v, SAME)
    bad = v / "state" / "proposals" / "2026-12-10.json"
    bad.write_text("{ not json")
    res = verify.run(make_ctx(v, FakeModel(), night_consolidate_mode="armed"))
    assert res.status == night.OK
    assert "unreadable proposal files left alone: 2026-12-10" in res.summary
    assert bad.read_text() == "{ not json"
    assert items(v)[0]["verify"]["verdict"] == "agree"


def test_files_are_taken_oldest_first(v):
    propose(v, DIFFERENT, name="2026-12-17")
    propose(v, SAME, name="2026-12-18")
    os.utime(v / "state" / "proposals" / "2026-12-17.json", (1, 1))
    model = FakeModel()
    verify.run(make_ctx(v, model))
    assert "Bob likes tea." in model.sent[0][0][-1]["content"]


@pytest.mark.parametrize("item", [MERGE, FULLER])
def test_a_merge_lands_with_its_item_in_one_write(v, monkeypatch, item):
    propose(v, item)
    writes = []
    real = proposals._write

    def counting(path, doc):
        writes.append(json.loads(json.dumps(doc)))
        real(path, doc)
    monkeypatch.setattr(proposals, "_write", counting)
    verify.run(make_ctx(v, FakeModel()))
    assert len(writes) == 1
    assert [(i["kind"], i["status"]) for i in writes[0]["items"]] == [
        ("expire", "rejected"), ("merge", "pending")]


def test_a_consolidate_item_goes_through_end_to_end(v):
    """consolidate writes the model's item auto: false; the second look merges it."""
    def judge(messages):
        if messages[0]["content"] != consolidate.CONSOLIDATE_PROMPT:
            return consolidate.NONE
        label = {text: line.split()[0] for line in messages[-1]["content"].splitlines()
                 for text in TEXT.values() if line.endswith(" " + text)}
        return f"{label[MERGE['fact']]} restated {label[MERGE['by_fact']]}"
    consolidate.run(make_ctx(v, _Judge(judge)))
    got = {i.get("fact_id"): i for i in items(v)}
    assert (got["fact-001"]["basis"], got["fact-001"]["auto"]) == ("same_claim", True)
    assert (got["fact-003"]["basis"], got["fact-003"]["auto"]) == ("model", False)
    model = FakeModel()
    verify.run(make_ctx(v, model))
    assert len(model.sent) == 1
    got = {i.get("fact_id") or i["kind"]: i for i in items(v)}
    assert got["fact-003"]["status"] == "rejected"
    assert got["merge"]["text"] == MERGED_TEXT and got["merge"]["status"] == "pending"
    assert got["fact-001"]["status"] == "pending" and "verify" not in got["fact-001"]


class _Judge:
    def __init__(self, answer):
        self.answer = answer

    def __call__(self, messages, max_tokens=512):
        return self.answer(messages)
