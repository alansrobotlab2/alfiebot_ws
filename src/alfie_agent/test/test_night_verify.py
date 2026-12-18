"""Tests for the second-look night job (no model: ``ask`` is a fake; a tmp
vault and state dir only; made-up people)."""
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
    ],
    "state": [
        ("stat-001", "Bob lives in Leeds.", "11-20"),
        ("stat-002", "Bob moved to York.", "12-08"),
        ("stat-003", "Bob greeted Alfie in the hall.", "12-09"),
    ],
}
TEXT = {f"{cat}/{fid}": text for cat, rows in FACTS.items() for fid, text, _ in rows}


def expire(fid, reason, by=None, basis="model", **extra):
    cat = "state" if fid.startswith("stat") else "general"
    item = {"kind": "expire", "auto": False, "entity": "Bob", "category": cat,
            "fact_id": fid, "fact": TEXT[f"{cat}/{fid}"], "reason": reason, "by": by,
            "by_fact": TEXT[by] if by else None, "basis": basis}
    item.update(extra)
    return item


SAME = expire("fact-001", "restated", "general/fact-002")
MERGE = expire("fact-003", "restated", "general/fact-002")
DIFFERENT = expire("fact-004", "restated", "general/fact-005")
NUMBERS = expire("fact-007", "restated", "general/fact-008")
REPLACED = expire("stat-001", "superseded", "state/stat-002")
PASSING = expire("stat-003", "not_durable")
LASTING = expire("fact-006", "not_durable")
MERGED_TEXT = "Bob owns a red kayak and paddles his kayak on weekends."

# The fake model's answer per retired fact.
ANSWERS = {
    "Bob owns a kayak.": "SAME",
    "Bob paddles his kayak on weekends.": f"MERGE: {MERGED_TEXT}",
    "Bob likes tea.": "DIFFERENT",
    "Bob has 2 cats.": "SAME",
    "Bob lives in Leeds.": "REPLACED",
    "Bob greeted Alfie in the hall.": "PASSING",
    "Bob plays the cello.": "LASTING",
}


class FakeModel:
    """Answers from ``ANSWERS`` (or ``answer``); keeps what it was sent."""

    def __init__(self, answer=None):
        self.answer = answer
        self.sent = []

    def __call__(self, messages, max_tokens=512):
        self.sent.append((messages, max_tokens))
        if self.answer is not None:
            return self.answer(messages) if callable(self.answer) else self.answer
        user = messages[-1]["content"]
        return next(a for gone, a in ANSWERS.items() if gone in user.split("\n")[1])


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


def by_fact(root, name="2026-12-18"):
    return {i.get("fact_id") or i["kind"]: i for i in items(root, name)}


def fact_bytes(root):
    return {p: p.read_bytes() for p in (root / "memory" / "facts").rglob("*.md")}


# --- the answer forms -----------------------------------------------------------------

@pytest.mark.parametrize("raw", [
    "SAME", "same", "Same.", "**SAME**", "'SAME'", "\"SAME\"", "<think>\n</think>\nSAME",
    "Answer: SAME", "SAME\nBecause B says it all.", "  SAME!  "])
def test_tolerated_word_answers(raw):
    assert verify.parse_reply("restated", raw)[:2] == ("SAME", None)


@pytest.mark.parametrize("raw", [
    f"MERGE: {MERGED_TEXT}", f"merge - {MERGED_TEXT}", f"**MERGE:** \"{MERGED_TEXT}\"",
    f"MERGE:\n{MERGED_TEXT}", f"<think></think>MERGE: {MERGED_TEXT}"])
def test_tolerated_merge_answers(raw):
    assert verify.parse_reply("restated", raw)[:2] == ("MERGE", MERGED_TEXT)


@pytest.mark.parametrize("reason,raw", [
    ("restated", "Yes"), ("restated", "REPLACED"), ("restated", "MERGE:"),
    ("restated", "SAME or DIFFERENT"), ("restated", "<think>SAME"), ("restated", ""),
    ("superseded", "SAME"), ("superseded", "MERGE: x"), ("not_durable", "PASSING moment"),
    ("not_durable", "F3 not_durable")])
def test_anything_else_is_no_answer(reason, raw):
    assert verify.parse_reply(reason, raw)[:2] == (None, None)


# --- check: the question and the hard rules ---------------------------------------------

@pytest.mark.parametrize("item,verdict,why", [
    (SAME, "agree", ""),
    (DIFFERENT, "disagree", "the second look: they are about different things"),
    (REPLACED, "agree", ""),
    (PASSING, "agree", ""),
    (LASTING, "disagree", "the second look: worth knowing later"),
])
def test_check_maps_each_answer(item, verdict, why):
    got = verify.check(item, FakeModel(), now=NOW)
    assert (got["verdict"], got["why"]) == (verdict, why)
    assert got["at"] == "2026-12-18T02:30:00-08:00" and got["tries"] == 1
    assert "text" not in got


def test_both_keeps_a_superseded_fact():
    got = verify.check(REPLACED, FakeModel("BOTH"), now=NOW)
    assert got["verdict"] == "disagree" and got["why"] == "the second look: both can be true"


def test_an_agreeing_answer_never_overrides_the_hard_rules():
    """The model says SAME of "2 cats" and "cats": a number on one side only."""
    got = verify.check(NUMBERS, FakeModel(), now=NOW)
    assert got["verdict"] == "disagree"
    assert got["why"] == claims.agreed_why("restated", NUMBERS["fact"], NUMBERS["by_fact"])
    assert "numbers differ" in got["why"]


def test_a_merge_the_guard_passes_carries_its_text():
    got = verify.check(MERGE, FakeModel(), now=NOW)
    assert got["verdict"] == "merge" and got["text"] == MERGED_TEXT and got["why"] == ""
    assert got["answer"] == f"MERGE: {MERGED_TEXT}"


@pytest.mark.parametrize("sentence,why", [
    ("Bob owns a red kayak and often paddles his kayak on weekends.", "adds 'often'"),
    ("Bob owns a red kayak and paddles it.", "loses"),
    ("Bob owns a red kayak.", "loses"),
])
def test_a_merge_the_guard_refuses_keeps_both(sentence, why):
    got = verify.check(MERGE, FakeModel(f"MERGE: {sentence}"), now=NOW)
    assert got["verdict"] == "disagree" and got["text"] == sentence
    assert got["why"].startswith("the merge was refused: ") and why in got["why"]


def test_an_unclear_reply_counts_its_tries():
    got = verify.check(SAME, FakeModel("I think so."), now=NOW)
    assert (got["verdict"], got["why"], got["tries"]) == ("unclear", verify.UNCLEAR, 1)
    again = dict(SAME, verify=got)
    assert verify.check(again, FakeModel("Hmm."), now=NOW)["tries"] == 2


def test_the_answer_kept_is_the_first_line_cut():
    got = verify.check(SAME, FakeModel("x" * 500 + "\nSAME"), now=NOW)
    assert got["verdict"] == "unclear" and got["answer"] == "x" * verify.ANSWER_CHARS


def test_each_question_is_small_and_says_what_it_is_about():
    dates = ("2026-12-01T12:00:00+00:00", "2026-12-05T12:00:00+00:00")
    for item, budget in ((SAME, 120), (REPLACED, 16), (PASSING, 16)):
        msgs, got_budget = verify.messages(item, dates)
        system, user = msgs[0]["content"], msgs[1]["content"]
        assert got_budget == budget
        assert night.prompt_chars(msgs) < 2500
        assert "home robot" in system and "speech recognizer" in system
        assert system.endswith("/no_think") and "Bob" in user
        assert "2026-12-01" in user and item["fact"] in user
        if item["by"]:
            assert "(2026-12-05)" in user and item["by_fact"] in user
            assert user.index("\nA (") < user.index("\nB (")
    assert "date unknown" in verify.messages(PASSING)[0][1]["content"]
    with pytest.raises(ValueError):
        verify.messages(dict(SAME, reason="placeholder"))


def test_an_item_too_long_to_ask_is_not_asked():
    long_item = dict(SAME, fact="Bob owns a kayak " + "and more " * 700)
    model = FakeModel()
    got = verify.check(long_item, model, now=NOW)
    assert model.sent == []
    assert (got["verdict"], got["why"], got["tries"]) == ("unclear", verify.TOO_LONG,
                                                          verify.MAX_TRIES)


def test_the_merge_item_names_both_sources():
    item = dict(MERGE, id="2026-12-18-002", category="General", by="General/fact-002")
    m = verify.merge_item(item, MERGED_TEXT)
    assert m == {"kind": "merge", "auto": True, "entity": "Bob",
                 "sources": [{"handle": "general/fact-003", "fact": MERGE["fact"]},
                             {"handle": "General/fact-002", "fact": MERGE["by_fact"]}],
                 "category": "general", "text": MERGED_TEXT, "reason": "merged",
                 "basis": "verify", "from_item": "2026-12-18-002", "note": ""}


# --- the job ---------------------------------------------------------------------------

def test_plan_mode_stamps_every_verdict_and_changes_no_fact(v):
    ids = propose(v, SAME, MERGE, DIFFERENT, REPLACED, PASSING, LASTING)
    before = fact_bytes(v)
    model = FakeModel()
    res = verify.run(make_ctx(v, model))
    assert res.status == night.OK and not res.partial
    assert res.report == "second look: agreed on 3, kept 2 as they are, merged 1"
    assert res.outputs == [str(v / "state" / "proposals" / "2026-12-18.json")]
    assert len(model.sent) == 6
    got = {i["id"]: i for i in items(v)}
    verdicts = {i: got[i]["verify"]["verdict"] for i in ids}
    assert list(verdicts.values()) == ["agree", "merge", "disagree", "agree", "agree",
                                       "disagree"]
    assert [got[i]["auto"] for i in ids] == [True, False, False, True, True, False]
    # Plan: a disagree waits for a person, who sees the verdict; a merge closes.
    assert [got[i]["status"] for i in ids] == ["pending", "rejected", "pending", "pending",
                                               "pending", "pending"]
    assert got[ids[1]]["decided_by"] == "verify" and "decided_by" not in got[ids[2]]
    merge = got[got[ids[1]]["verify"]["merge_item"]]
    assert merge["id"] == "2026-12-18-007" and merge["status"] == "pending"
    assert (merge["kind"], merge["text"], merge["from_item"]) == ("merge", MERGED_TEXT, ids[1])
    assert set(got[ids[0]]["verify"]) == {"verdict", "answer", "why", "at", "tries"}
    assert fact_bytes(v) == before


def test_armed_mode_closes_what_the_second_look_turns_down(v):
    ids = propose(v, SAME, DIFFERENT, LASTING)
    verify.run(make_ctx(v, FakeModel(), night_consolidate_mode="armed"))
    got = {i["id"]: i for i in items(v)}
    assert [(got[i]["status"], got[i].get("decided_by")) for i in ids] == [
        ("pending", None), ("rejected", "verify"), ("rejected", "verify")]


def test_armed_closes_an_earlier_plan_disagree_without_asking(v):
    ids = propose(v, DIFFERENT, SAME)
    verify.run(make_ctx(v, FakeModel()))
    assert items(v)[0]["status"] == "pending"
    model = FakeModel()
    res = verify.run(make_ctx(v, model, night_="2026-12-19", night_consolidate_mode="armed"))
    assert model.sent == []
    got = {i["id"]: i for i in items(v)}
    assert (got[ids[0]]["status"], got[ids[0]]["decided_by"]) == ("rejected", "verify")
    assert got[ids[1]]["status"] == "pending"            # agreed: apply's to carry out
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
    propose(v, dict(SAME, fact="Bob owns a boat."),                  # reworded since
            dict(REPLACED, by_fact="Bob moved to Bath."),            # its survivor changed
            dict(MERGE, by="general/fact-099"),                      # its survivor is gone
            dict(DIFFERENT, by=None))                                # no survivor named
    facts.expire_fact("Bob", "state", "stat-003", reason="test")
    propose(v, PASSING)                                              # retired since
    model = FakeModel()
    res = verify.run(make_ctx(v, model))
    assert model.sent == []
    assert all("verify" not in i for i in items(v))
    assert "5 items no longer as proposed, skipped" in res.summary


def test_a_persons_decision_meanwhile_wins(v):
    ids = propose(v, SAME, DIFFERENT)

    def answer(messages):
        # memory_review rejects the item while its question is out.
        proposals.set_status(v / "state", [ids[0]], "rejected", expect="pending")
        return "SAME"
    res = verify.run(make_ctx(v, FakeModel(answer)))
    got = {i["id"]: i for i in items(v)}
    assert got[ids[0]]["status"] == "rejected" and "verify" not in got[ids[0]]
    assert "decided_by" not in got[ids[0]]
    assert "1 decided by a person meanwhile" in res.summary


def test_an_unclear_item_is_asked_on_a_later_pass_then_left(v):
    propose(v, SAME)
    model = FakeModel("Perhaps.")
    state = {}
    verify.run(make_ctx(v, model, state))
    verify.run(make_ctx(v, model, state))           # the same night, a second pass
    verify.run(make_ctx(v, model, state, night_="2026-12-19"))
    assert len(model.sent) == 2
    [item] = items(v)
    assert item["verify"]["verdict"] == "unclear" and item["verify"]["tries"] == 2
    assert item["status"] == "pending" and item["auto"] is False


def test_the_budget_leaves_the_rest_for_the_next_pass(v):
    propose(v, SAME, DIFFERENT, PASSING)
    model = FakeModel()
    res = verify.run(make_ctx(v, model, night_verify_max_requests=2))
    assert len(model.sent) == 2 and res.partial
    assert "budget spent, 1 item wait" in res.summary
    res = verify.run(make_ctx(v, model, night_="2026-12-19", night_verify_max_requests=2))
    assert len(model.sent) == 3 and not res.partial
    assert res.report == "second look: agreed on 1"


def test_a_pause_keeps_the_pass_and_charges_nothing(v):
    propose(v, SAME, DIFFERENT, PASSING)
    calls = []

    def answer(messages):
        calls.append(messages)
        if len(calls) == 2:
            raise night.Paused("a conversation opened")
        return FakeModel()(messages)
    state = {}
    with pytest.raises(night.Paused):
        verify.run(make_ctx(v, FakeModel(answer), state))
    assert state["pass"]["requests"] == 1 and state["pass"]["agree"] == 1
    assert items(v)[0]["verify"]["verdict"] == "agree"          # written as it was reached
    res = verify.run(make_ctx(v, FakeModel(answer), state))
    assert len(calls) == 4                                       # SAME was not asked again
    assert res.report == "second look: agreed on 2, kept 1 as they are"
    assert res.summary.startswith("3 requests:")
    assert "pass" not in state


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


def test_a_merge_lands_with_the_closed_item_in_one_write(v, monkeypatch):
    """Both changes go through one transaction: never a closed item without
    its merge, or a merge beside a pending item."""
    propose(v, MERGE)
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
    consolidate.run(make_ctx(v, FakeModel(judge)))
    got = by_fact(v)
    assert (got["fact-001"]["basis"], got["fact-001"]["auto"]) == ("same_claim", True)
    assert (got["fact-003"]["basis"], got["fact-003"]["auto"]) == ("model", False)
    model = FakeModel()
    verify.run(make_ctx(v, model))
    assert len(model.sent) == 1                      # the same_claim item is not asked
    got = by_fact(v)
    assert got["fact-003"]["status"] == "rejected"
    assert got["merge"]["text"] == MERGED_TEXT and got["merge"]["status"] == "pending"
    assert got["fact-001"]["status"] == "pending" and "verify" not in got["fact-001"]
