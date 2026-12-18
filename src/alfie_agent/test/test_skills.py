"""Unit tests for the skill registry (real task registry, tmp skill files)."""
import os
import shutil

import pytest

from alfie_agent import skills
from alfie_agent.prefetch import stems

PROMPT_SKILL = """
name: house_tour
kind: prompt
description: Show a visitor around the house.
triggers: [tour, visitor]
params:
  rooms: {type: integer, default: 2, min: 1, max: 5}
  guest: {type: string}
instructions: |
  Greet the guest by name, then identify each room and say one thing about it.
"""


@pytest.fixture
def reg():
    return skills.SkillRegistry()


@pytest.fixture
def tmp_reg(tmp_path):
    shutil.copy(skills.SKILL_DIR / "clean_room.yaml", tmp_path)
    errors = []
    return skills.SkillRegistry(skill_dir=tmp_path, log=errors.append), tmp_path, errors


PACKAGED = ["allow_again", "ask_someone", "bring_soda", "bring_that", "calibrate_back",
            "check_door",
            "check_house", "clean_room", "come_here", "deliver_message", "find_object",
            "follow_me", "give_to_person", "go_and_look", "go_back", "go_there",
            "go_to_place", "hand_over", "hold_this", "keep_out", "let_go", "look_for",
            "move_a_little", "pick_up_soda_can", "put_soda_can_in_trash", "remember_place",
            "tell_everyone", "tell_me_when_seen"]


def test_packaged_skills_and_generated_task_skills(reg):
    assert reg.names() == PACKAGED
    assert reg.get("pick_up_soda_can")["steps"] == [{"task": "pick_up_soda_can"}]
    assert skills.signature(reg.get("clean_room")) == "clean_room(rounds?:int)"
    assert skills.line(reg.get("pick_up_soda_can")) == \
        "pick_up_soda_can() — Find a soda can and pick it up."


def test_resolve_builds_a_plan_from_the_task_registry(reg):
    plan = reg.resolve("clean_room")["plan"]
    assert plan["title"] == "clean the room" and plan["rounds"] == 3
    pick, trash = plan["steps"]
    assert pick["text"] == "find the can and pick it up" and pick["attempts"] == 2
    assert pick["holds_object"] and not trash["holds_object"]
    assert pick["pose"]["back"] == 0.34 and len(pick["pose"]["right_arm"]) == 6
    assert "can {round}" in pick["failed"] and plan["say"]["done"].startswith("Done.")
    assert reg.resolve("clean_room", {"rounds": 2})["plan"]["rounds"] == 2
    assert reg.resolve("clean_room", {"rounds": "4"})["plan"]["rounds"] == 4
    assert reg.resolve("clean_room", {"rounds": 5.0})["plan"]["rounds"] == 5
    single = reg.resolve("put_soda_can_in_trash")["plan"]
    assert single["rounds"] == 1
    assert [s["id"] for s in single["steps"]] == ["put_soda_can_in_trash"]


@pytest.mark.parametrize("args, error", [
    ({"rounds": 0}, "1 to 10"),
    ({"rounds": 11}, "1 to 10"),
    ({"rounds": 2.5}, "must be integer"),
    ({"rounds": "many"}, "must be integer"),
    ({"rounds": True}, "must be integer"),
    ({"cans": 2}, "takes ['rounds']"),
])
def test_resolve_rejects_bad_arguments(reg, args, error):
    assert error in reg.resolve("clean_room", args)["error"]


def test_resolve_unknown_skill_suggests_close_names(reg):
    res = reg.resolve("clean_the_room")
    assert "no skill named" in res["error"] and res["did_you_mean"][0] == "clean_room"
    assert "did_you_mean" not in reg.resolve("make me a sandwich")
    assert "error" in reg.resolve(None)


def test_search_ranks_by_shared_words(reg):
    def found(text):
        return [s["name"] for s in reg.search(stems(text))]
    assert found("clean the room") == ["clean_room"]
    assert found("clean up") == ["clean_room"]
    assert found("please tidy up in here") == ["clean_room"]
    assert found("how did the clean the room challenge go") == ["clean_room"]
    assert found("pick up the soda can")[0] == "pick_up_soda_can"     # the more specific one
    assert found("what time is it") == []
    assert len(reg.search(stems("pick up cans and put them in the trash"), limit=2)) == 2


@pytest.mark.parametrize("text, first", [
    ("go to the kitchen", "go_to_place"), ("take it to the lounge", "go_to_place"),
    ("Come back to the office.", "go_to_place"), ("come back here to the office", "go_to_place"),
    ("Come to the kitchen", "go_to_place"),
    ("tell Danny dinner is ready", "deliver_message"), ("ask Lisa if she's hungry", "ask_someone"),
    ("give it to Danny", "give_to_person"), ("Hold this for me.", "hold_this"),
    ("can you take this?", "hold_this")])
def test_a_match_pattern_puts_a_skill_first(reg, text, first):
    """Words like "go" and "this" say too little: a pattern offers the skill
    however many others share a word with the request."""
    assert reg.search(stems(text), text=text)[0]["name"] == first


@pytest.mark.parametrize("text", [
    "go see if the back door is closed", "check whether I left the stove on",
    "What's on the kitchen counter?", "did I leave the oven on?", "go look at the stove",
    "is the window open", "go check if the garage door is open",
    "go to the kitchen and see if the stove is on"])
def test_go_and_look_is_offered_for_a_question_about_a_place(reg, text):
    assert reg.search(stems(text), text=text)[0]["name"] == "go_and_look"


@pytest.mark.parametrize("text, wanted", [
    ("go see if Gracie is in the kitchen", "look_for"), ("go find Gracie", "look_for"),
    ("check whether Dani is in the family room", "look_for"),
    ("see if the dog is in the kitchen", "look_for"),
    ("go find my keys", "find_object"), ("where are my keys", "find_object"),
    ("I left my phone somewhere, find it", "find_object"),
    ("see who's at the door", "check_door"), ("check the house", "check_house")])
def test_go_and_look_does_not_crowd_out_people_and_things(reg, text, wanted):
    found = [s["name"] for s in reg.search(stems(text), text=text)]
    assert wanted in found and found[0] != "go_and_look", found


def test_go_and_look_plan(reg):
    plan = reg.resolve("go_and_look", {"place": "kitchen", "question": "Is the stove on?"})["plan"]
    assert plan["steps"] == [{"go": "{place}"}, {"see": "{question}"}, {"return": "start"}]
    assert plan["say"]["done"] == "{report}" and "{why}" in plan["say"]["failed"]
    assert "needs" in reg.resolve("go_and_look", {"place": "kitchen"})["error"]
    assert "timer" in reg.get("go_and_look")["description"]
    door = [next(iter(s)) for s in reg.resolve("check_door")["plan"]["steps"]]
    assert door == ["go", "spot", "glance", "notify"]


@pytest.mark.parametrize("text", ["Come back.", "go back", "come back here", "come to me"])
def test_come_back_without_a_room_is_no_place_to_go(reg, text):
    assert not reg.get("go_to_place")["match"].search(text)


def test_take_this_to_someone_is_not_holding_it(reg):
    found = reg.search(stems("take this to Mom"), text="take this to Mom")
    assert found[0]["name"] == "give_to_person"


def test_listing(reg):
    assert reg.listing()["total"] == len(PACKAGED)
    assert [s.split("(")[0] for s in reg.listing(limit=50)["skills"]] == PACKAGED
    assert [s.split("(")[0] for s in reg.listing("tidy")["skills"]] == ["clean_room"]
    assert reg.listing("juggling")["skills"] == []


def test_prompt_skill_returns_instructions(tmp_reg):
    reg, path, errors = tmp_reg
    (path / "house_tour.yaml").write_text(PROMPT_SKILL)
    assert "house_tour" in reg.names() and not errors       # picked up without a restart
    assert "needs guest" in reg.resolve("house_tour")["error"]
    res = reg.resolve("house_tour", {"guest": "Maria"})
    assert res["instructions"].startswith("Greet the guest")
    assert res["args"] == {"rooms": 2, "guest": "Maria"} and "plan" not in res
    assert [s["name"] for s in reg.search(stems("give our visitor a tour"))] == ["house_tour"]


def test_changed_and_removed_files_are_reloaded(tmp_reg):
    reg, path, _ = tmp_reg
    f = path / "clean_room.yaml"
    f.write_text(f.read_text().replace("default: 3", "default: 5"))
    os.utime(f, ns=(1, 1))               # same-tick edits still change the stamp
    assert reg.resolve("clean_room")["plan"]["rounds"] == 5
    f.unlink()
    assert reg.names() == ["pick_up_soda_can", "put_soda_can_in_trash"]


@pytest.mark.parametrize("bad", [
    "name: x\nkind: dance\ndescription: d\n",
    "name: x\nkind: sequence\ndescription: d\nsteps: [juggle]\n",
    "name: x\nkind: sequence\ndescription: d\n",
    "name: x\nkind: sequence\ndescription: d\nsteps: [pick_up_soda_can]\nrepeat: rounds\n",
    "name: x\nkind: sequence\nsteps: [pick_up_soda_can]\n",
    "name: x\nkind: prompt\ndescription: d\n",
    "name: x\nkind: prompt\ndescription: d\ninstructions: i\nparams: {n: {type: list}}\n",
    "name: x\nkind: prompt\ndescription: d\ninstructions: i\ncolour: red\n",
    "kind: prompt\ndescription: d\ninstructions: i\n",
    "name: [unclosed\n",
])
def test_a_bad_file_is_skipped_and_reported(tmp_reg, bad):
    reg, path, errors = tmp_reg
    (path / "bad.yaml").write_text(bad)
    assert reg.names() == ["clean_room", "pick_up_soda_can", "put_soda_can_in_trash"]
    assert len(errors) == 1 and "bad.yaml" in errors[0]


def test_broken_task_registry_keeps_the_previous_skills(tmp_path):
    tasks = tmp_path / "tasks.yaml"
    from alfie_gr00t import task_registry
    shutil.copy(task_registry.default_path(), tasks)
    errors = []
    reg = skills.SkillRegistry(tasks_path=tasks, log=errors.append)
    tasks.write_text("tasks: {x: {text: ''}}\n")
    assert reg.names() == PACKAGED
    assert len(errors) == 1 and "task registry" in errors[0]


def test_look_for_is_offered_first_for_a_name_no_description_holds(reg):
    """A name is in no description: "Go see if Danny is in the office" shares
    only "office" with one (go_to_place's). The shape of it is look_for's."""
    def offered(text):
        return [s["name"] for s in reg.search(stems(text), text=text)]
    for text in ("Go see if Danny is in the office.", "check if Alan is home",
                 "Go find Gracie", "see if the dog is in the yard"):
        assert offered(text)[0] == "look_for", text
    # ... and states are go_and_look's; a word of its examples is no cue.
    assert offered("Check whether the stove is on.")[0] == "go_and_look"
    assert "go_and_look" not in offered("Forget the garage.")
