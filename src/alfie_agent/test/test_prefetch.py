"""Unit tests for the per-turn context prefetch (qmd mocked, tmp vault)."""
import json
import time
from datetime import datetime, timedelta, timezone
from unittest import mock

import pytest

from alfie_agent import prefetch
from alfie_agent.tools import facts, qmd_search, vault


@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path)
    qmd_search.configure(None)       # vault leg errors out cleanly by default
    return tmp_path


def test_keywords_drop_stopwords():
    assert prefetch.keywords("Hey Alfie, what is my favorite soda?") == [
        "favorite", "soda"]


def test_short_message_skipped(v):
    block, st = prefetch.Prefetcher().build("stop")
    assert block == "" and st["skipped"]


def test_facts_leg_by_name_and_first_person(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    facts.add_facts("User", "general", ["The user has a dog named Sam."])
    p = prefetch.Prefetcher()
    block, st = p.build("what soda does alan like")
    assert "Alan (preference): Alan likes Diet Coke." in block
    assert "dog named Sam" not in block
    block, _ = p.build("what is my dog called again")
    assert "dog named Sam" in block


def test_focus_keeps_entity_in_play(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    p = prefetch.Prefetcher()
    p.build("tell me about alan please")
    block, _ = p.build("what does he drink these days")
    assert "Alan likes Diet Coke." in block


def test_vault_leg_filters_and_renders(v):
    qmd_search.configure("http://x/query")
    now = datetime.now(timezone.utc)
    fresh = (now - timedelta(minutes=5)).strftime("%Y-%m-%d-%H%M%S")
    res = {"results": [
        {"file": "notes/soda.md", "title": "Soda", "snippet": "cans are red"},
        {"file": "alfie/MEMORY.md", "title": "mem", "snippet": "dup"},
        {"file": f"memory/episodes/{fresh}.md", "title": "e", "snippet": "dup"},
    ], "meta": {"ms": 3}}
    with mock.patch.object(qmd_search, "query", return_value=res) as q:
        block, st = prefetch.Prefetcher().build("where is the red soda")
    sent = q.call_args.args[0]
    assert sent == [{"type": "lex", "query": "red soda"}]
    assert st["vault"] == 1
    assert "Soda (notes/soda.md): cans are red" in block
    assert "dup" not in block


def test_late_vault_leg_carries_to_next_turn(v):
    def slow(*a, **k):
        time.sleep(0.3)
        return {"results": [{"file": "notes/a.md", "title": "A",
                             "snippet": "garage slow hit"}]}
    p = prefetch.Prefetcher(budget_ms=50)
    with mock.patch.object(qmd_search, "query", side_effect=slow):
        block, st = p.build("tell me about the garage")
        assert "vault" in st["late"] and "slow hit" not in block
        time.sleep(0.4)
        block, st = p.build("and the workshop door")
    assert st["carried"] >= 1 and "garage slow hit" in block


def test_earlier_leg_only_on_temporal_cue(v):
    # Noon of yesterday's local date: "yesterday" is the local calendar day
    # before today (test_earlier_leg_yesterday_means_yesterday), so a fixed
    # "20 hours ago" was today after 20:00.
    now = datetime.now(timezone.utc).astimezone()
    old = (now - timedelta(days=1)).replace(hour=12, minute=0, second=0,
                                            microsecond=0).isoformat()
    (v / "memory").mkdir()
    (v / "memory/recent.jsonl").write_text(
        json.dumps({"ts": old, "summary": "We fixed the gripper."}) + "\n")
    p = prefetch.Prefetcher()
    block, _ = p.build("how is the gripper working")
    assert "fixed the gripper" not in block
    block, _ = p.build("what did we fix yesterday")
    assert "We fixed the gripper." in block


def test_render_caps_whole_rows():
    rows = {"facts": ["a" * 100, "b" * 100], "vault": ["c" * 100]}
    out = prefetch.render(rows, max_chars=330)
    assert len(out) <= 330
    assert "a" * 100 in out and "b" * 100 not in out
    assert prefetch.render({}, 500) == ""


def test_earlier_leg_yesterday_means_yesterday(v):
    now = datetime.now(timezone.utc).astimezone()
    two_days = (now - timedelta(days=2)).isoformat()
    yday = (now - timedelta(days=1)).isoformat()
    (v / "memory").mkdir()
    (v / "memory/recent.jsonl").write_text(
        json.dumps({"ts": two_days, "summary": "Two days ago thing."}) + "\n"
        + json.dumps({"ts": yday, "summary": "Yesterday thing."}) + "\n")
    block, _ = prefetch.Prefetcher().build("what did we talk about yesterday")
    assert "Yesterday thing." in block and "Two days ago" not in block
    block, _ = prefetch.Prefetcher().build("what did we talk about last time")
    assert "Two days ago thing." in block


def test_primary_user_answers_first_person(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    block, _ = prefetch.Prefetcher().build("what soda do I like best")
    assert "Diet Coke" not in block
    block, _ = prefetch.Prefetcher(primary_user="alan").build(
        "what soda do I like best")
    assert "Alan (preference): Alan likes Diet Coke." in block


def test_stem_matches_inflections():
    assert prefetch.stem("planning") == prefetch.stem("plan")
    assert prefetch.stem("batteries") == prefetch.stem("battery")
    assert prefetch.stem("trips") == "trip"


def test_second_person_loads_self_facts(v):
    facts.add_facts("Alfie", "hardware", ["Alfie's gripper has a silicone pad."])
    block, _ = prefetch.Prefetcher().build("what changed on your gripper")
    assert "silicone pad" in block


def test_recognized_speaker_overrides_primary_user(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    facts.add_facts("Maria", "preference", ["Maria likes root beer."])
    p = prefetch.Prefetcher(primary_user="Alan")
    block, _ = p.build("what soda do I like best", speaker="Maria")
    assert "root beer" in block and "Diet Coke" not in block


def test_unrecognized_voice_suppresses_primary_user(v):
    facts.add_facts("Alan", "preference", ["Alan likes Diet Coke."])
    p = prefetch.Prefetcher(primary_user="Alan")
    block, _ = p.build("what soda do I like best", speaker="?")
    assert "Diet Coke" not in block
    block, _ = p.build("what soda do I like best", speaker="")
    assert "Diet Coke" in block


# --- skills leg ---------------------------------------------------------------------

@pytest.fixture
def sp(v):
    from alfie_agent.skills import SkillRegistry
    return prefetch.Prefetcher(skills=SkillRegistry())


def test_skills_leg_injects_matching_skills_first(sp):
    facts.add_facts("Alan", "preference", ["Alan likes a clean room."])
    block, st = sp.build("alan wants you to clean the room")
    assert st["skills"] == 1 and st["facts"] == 1
    assert "only if asked to do it now" in block
    assert "- clean_room(rounds?:int) — Find soda cans" in block
    assert block.index("clean_room(") < block.index("Known facts:")


def test_skills_leg_runs_for_short_messages(sp):
    block, st = sp.build("clean up")
    assert st["skipped"] and st["skills"] == 1 and "clean_room(" in block
    sp.reset()
    block, st = sp.build("stop")
    assert block == "" and st["skills"] == 0


def test_skills_leg_no_match_and_no_registry(sp, v):
    block, st = sp.build("what is the capital of france")
    assert st["skills"] == 0 and "Skills you have" not in block
    block, st = prefetch.Prefetcher().build("clean the room please")
    assert st["skills"] == 0 and "clean_room" not in block


def test_skills_leg_follows_the_episode_focus(sp):
    sp.build("clean the room")
    block, st = sp.build("do that again")
    assert st["skills"] == 1 and "clean_room(" in block
    # A new subject with its own keywords does not drag the skill along.
    block, st = sp.build("what is the weather in portland tomorrow")
    assert st["skills"] == 0
    sp.reset()
    block, st = sp.build("do that again")
    assert st["skills"] == 0


def test_skills_leg_caps_at_three_and_survives_the_char_cap(v):
    class Many:
        def search(self, words, limit=3, text=""):
            return [{"name": f"s{i}", "params": {}, "description": "d" * 40}
                    for i in range(10)][:limit]
    p = prefetch.Prefetcher(skills=Many(), max_chars=400)
    facts.add_facts("Alan", "preference", ["Alan " + "x" * 300 + "."])
    block, st = p.build("what does alan like to juggle")
    assert st["skills"] == 3 and block.count("\n- s") == 3 and len(block) <= 400
    assert "Known facts:" not in block        # the fact row did not fit; skills did


# --- nothing twice in one conversation ------------------------------------------------

def test_a_row_the_model_already_has_is_not_sent_again(sp):
    facts.add_facts("Alan", "preference", ["Alan likes a clean room."])
    first, _ = sp.build("alan wants you to clean the room")
    history = [{"role": "user", "content": f"{first}\n\nalan wants you to clean the room"},
               {"role": "assistant", "content": "On it."}]
    block, st = sp.build("alan wants you to clean the room",
                         shown=prefetch.shown_in(history))
    assert st["repeats"] == 2
    assert "Known facts" not in block and "Find soda cans" not in block
    assert block == ("<context>\nSkills described above that fit this too: "
                     "clean_room(rounds?:int).\n</context>")
    assert len(block) < len(first) / 4


def test_rows_come_back_once_they_are_gone_from_the_history(sp):
    facts.add_facts("Alan", "preference", ["Alan likes a clean room."])
    first, _ = sp.build("alan wants you to clean the room")
    again, st = sp.build("alan wants you to clean the room", shown="")
    assert again == first and st["repeats"] == 0


def test_shown_in_reads_text_and_picture_messages_of_the_user_only():
    messages = [
        {"role": "system", "content": "- a row"},
        {"role": "user", "content": "one"},
        {"role": "assistant", "content": "- not this"},
        {"role": "tool", "content": "- nor this"},
        {"role": "user", "content": [{"type": "image_url", "image_url": {"url": "x"}},
                                     {"type": "text", "text": "two"}]}]
    assert prefetch.shown_in(messages) == "one\ntwo"
