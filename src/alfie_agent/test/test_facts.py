"""Unit tests for the lloyd-format fact store and fact_get on a tmp vault."""
import pytest

from alfie_agent.tools import facts, vault


@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path)
    return tmp_path


def test_add_writes_lloyd_shaped_file(v):
    n = facts.add_facts("Alan", "preferences", ["Alan likes Diet Coke."],
                        source_doc="memory/episodes/x.md")
    assert n == 1
    path = v / "memory/facts/Alan/Alan-preference.md"
    data = facts.parse_fact_file(path.read_text())
    assert data["type"] == "facts"
    assert data["entity"] == "Alan" and data["category"] == "preference"
    f = data["facts"][0]
    assert f["id"] == "pref-001"
    assert f["fact"] == "Alan likes Diet Coke."
    assert f["provenance"] == "ALFIE_VOICE"
    assert f["source_doc"] == "memory/episodes/x.md"
    assert f["expired_at"] is None and f["invalid_at"] is None
    assert "### pref-001" in path.read_text()


def test_ids_continue_and_duplicates_refused_across_categories(v):
    facts.add_facts("Alan", "preference", ["Alan likes tea."])
    facts.add_facts("Alan", "preference", ["Alan likes cake."])
    assert facts.add_facts("Alan", "general", ["alan likes TEA"]) == 0
    ids = [f["id"] for f in facts.all_facts("Alan")]
    assert ids == ["pref-001", "pref-002"]


def test_unknown_category_and_bad_entity(v):
    facts.add_facts("Al/an!", "nonsense", ["x is y"])
    assert facts.entities() == ["Alan"]
    assert facts.all_facts("Alan")[0]["category"] == "general"
    assert facts.add_facts("///", "general", ["dropped"]) == 0


def test_invalidated_facts_hidden(v):
    facts.add_facts("Alan", "state", ["Alan is in Denver."])
    path = v / "memory/facts/Alan/Alan-state.md"
    path.write_text(path.read_text().replace("invalid_at: null",
                                             "invalid_at: '2026-10-01'"))
    assert facts.all_facts("Alan") == []
    assert len(facts.all_facts("Alan", include_invalid=True)) == 1


def test_fact_get_tool(v):
    facts.add_facts("Alan", "preference", ["Alan likes tea."])
    r = facts.call_tool("fact_get", {"entity": "alan"})
    assert r == {"entity": "Alan",
                 "facts": [{"category": "preference", "fact": "Alan likes tea."}]}
    r = facts.call_tool("fact_get", {"entity": "Bob"})
    assert r["facts"] == [] and "Alan" in r["note"]


def test_fact_get_falls_back_when_guessed_category_misses(v):
    facts.add_facts("Maria", "relationship", ["Maria lives in Portland."])
    r = facts.call_tool("fact_get", {"entity": "Maria", "category": "location"})
    assert r["facts"] == [{"category": "relationship",
                           "fact": "Maria lives in Portland."}]


# --- one name per entity, no reworded repeats (2026-12-17) ----------------------

@pytest.fixture
def ent(v):
    from alfie_agent import entities
    entities.configure(roster=None)
    yield entities
    entities.configure(roster=None)


def test_add_files_under_the_existing_spelling(v, ent):
    facts.add_facts("Alan", "preference", ["Alan likes tea."])
    assert facts.add_facts("alan", "general", ["Alan has a dog."]) == 1
    assert facts.entities() == ["Alan"]
    assert len(facts.all_facts("Alan")) == 2


def test_add_files_under_an_alias(v, ent):
    ent.add_alias("Allen", "Alan", kind="person")
    facts.add_facts("Allen", "general", ["Alan has a dog."])
    assert facts.entities() == ["Alan"]


def test_placeholder_files_nothing(v, ent):
    assert facts.add_facts("he", "general", ["He was tired."]) == 0
    assert facts.entities() == []


def test_new_name_becomes_a_candidate_once(v, ent):
    facts.add_facts("Ronto", "general", ["Ronto is a toy dinosaur."])
    facts.add_facts("Ronto", "general", ["Ronto is green."])
    assert ent.load()["candidates"]["Ronto"]["seen"] == 1


def test_a_corrupt_entity_table_never_costs_the_fact(v, ent):
    facts.add_facts("Alan", "general", ["Alan has a dog."])
    table = v / ent.ENTITIES_PATH
    table.write_text("entities: [\n")
    assert facts.add_facts("alan", "preference", ["Alan likes tea."]) == 1
    assert facts.add_facts("Zed", "general", ["Zed is new."]) == 1
    assert facts.entities() == ["Alan", "Zed"]
    assert table.read_text() == "entities: [\n"


def test_reworded_repeats_refused(v, ent):
    facts.add_facts("Alfie", "hardware", ["Alfie's cameras are broken."])
    assert facts.add_facts("Alfie", "state", ["Alfie's cameras were broken."]) == 1
    assert facts.add_facts("Alfie", "state", ["The cameras of Alfie are broken."]) == 0
    assert facts.add_facts("Alfie", "state", ["Alfie's cameras are fixed."]) == 1


@pytest.mark.parametrize("a,b", [
    ("Alan likes Diet Coke.", "Alan really likes Diet Coke."),
    ("Alan likes Diet Coke a lot.", "Alan likes Diet Coke."),
    ("Danny is building a robot.", "Danny is building a robot"),
    ("The robot should be replayed.", "The robot is to be replayed."),
    ("Alan likes tea.", "Alan likes tea and cake."),
    ("Alfie is currently located in the office.", "Alfie is located in the office."),
])
def test_same_claim(a, b):
    assert facts.same_claim(a, b)


@pytest.mark.parametrize("a,b", [
    ("Alfie's cameras are broken.", "Alfie's cameras are fixed."),
    ("Danny's favorite dinosaur is a Rontosaurus.",
     "Danny's favorite dinosaur is the Brontosaurus."),
    ("The gripper is armed.", "The gripper is not armed."),
    ("Alan isn't tired.", "Alan is tired."),
    ("Alan is tired.", "Alan isn't tired."),
    ("Danny no longer likes dinosaurs.", "Danny likes dinosaurs."),
    ("Danny likes dinosaurs again.", "Danny likes dinosaurs."),
    ("Alan was in Denver.", "Alan is in Denver."),
    ("Danny has two dogs.", "Danny has dogs."),
    ("Fountains go off at 9:30 PM.", "Fountains go off at 9 PM."),
    ("Alan likes dark roast coffee beans.", "Alan likes coffee."),
    ("is the", "is the"),
    ("The user's name is Alan.", "The user's name is probably Alan."),
    ("Lisa is located in the media room.", "Lisa is likely in the media room."),
])
def test_not_same_claim(a, b):
    assert not facts.same_claim(a, b)


# --- lifecycle ------------------------------------------------------------------

def test_expire_and_restore(v, ent):
    facts.add_facts("Danny", "preference", ["Danny likes the Rontosaurus.",
                                            "Danny likes the Brontosaurus."])
    assert facts.expire_fact("Danny", "preference", "pref-001", reason="restated",
                             by="preference/pref-002")
    assert not facts.expire_fact("Danny", "preference", "pref-001", reason="again")
    assert not facts.expire_fact("Danny", "preference", "pref-009", reason="x")
    assert not facts.expire_fact("Nobody", "preference", "pref-001", reason="x")
    assert [f["id"] for f in facts.all_facts("Danny")] == ["pref-002"]
    gone = facts.rows("danny")[0]
    assert gone["expired_reason"] == "restated"
    assert gone["superseded_by"] == "preference/pref-002" and gone["expired_at"]
    assert [f["id"] for f in facts.rows("Danny", include_retired=False)] == ["pref-002"]
    text = (v / "memory/facts/Danny/Danny-preference.md").read_text()
    assert "**Status:** expired" in text and "**Status:** current" in text
    assert facts.restore_fact("Danny", "preference", "pref-001")
    assert not facts.restore_fact("Danny", "preference", "pref-001")
    back = facts.rows("Danny")[0]
    assert back["expired_at"] is None and "expired_reason" not in back
    assert "superseded_by" not in back


def test_invalid_status_rendered(v):
    facts.add_facts("Alan", "state", ["Alan is in Denver."])
    path = v / "memory/facts/Alan/Alan-state.md"
    data = facts.parse_fact_file(path.read_text())
    data["facts"][0]["invalid_at"] = "2026-10-01"
    path.write_text(facts.render_fact_file("Alan", "state", data["facts"], "now"))
    assert "**Status:** invalid" in path.read_text()
    assert not facts.expire_fact("Alan", "state", "stat-001", reason="x")


def test_an_unreadable_fact_file_is_not_overwritten(v):
    facts.add_facts("Alan", "state", ["Alan is in Denver."])
    path = v / "memory/facts/Alan/Alan-state.md"
    path.write_text("---\nfacts: [\n---\n")
    assert facts.add_facts("Alan", "state", ["Alan likes maps."]) == 0
    assert not facts.expire_fact("Alan", "state", "stat-001", reason="x")
    assert path.read_text() == "---\nfacts: [\n---\n"


def test_move_facts_all(v, ent):
    facts.add_facts("User", "general", ["The user has a dog named Sam.",
                                        "The user likes jazz."])
    facts.add_facts("User", "goal", ["The user wants a tidy desk."])
    facts.add_facts("Alan", "general", ["Alan has a cat.", "The user likes jazz music."])
    res = facts.move_facts("User", "Alan", now="2026-12-18T02:00:00+00:00")
    assert res == {"moved": 2, "skipped": 0, "held": 1}
    alan = facts.all_facts("Alan")
    copied = [f for f in alan if f.get("moved_from")]
    assert sorted(f["moved_from"] for f in copied) == ["User/general/fact-001",
                                                       "User/goal/goal-001"]
    dog = next(f for f in copied if "dog" in f["fact"])
    assert dog["id"] == "fact-003" and dog["category"] == "general"
    assert facts.all_facts("User") == []
    assert {f["expired_reason"] for f in facts.rows("User")} == {"moved to Alan"}
    assert (v / "memory/facts/User/.moved").read_text().strip() == "Alan"
    assert facts.entities() == ["Alan"]
    # Undo: a restored original makes the folder an entity again.
    assert facts.restore_fact("User", "general", "fact-001")
    assert facts.entities() == ["Alan", "User"]


def test_move_listed_facts(v, ent):
    facts.add_facts("UserAlan", "general", ["Fountains go off at 9:30 PM.",
                                            "There is a red door."])
    res = facts.move_facts("UserAlan", "Alan", ["general/fact-002", "general/fact-404"])
    assert res == {"moved": 1, "skipped": 1, "held": 0}
    assert [f["fact"] for f in facts.all_facts("UserAlan")] == ["Fountains go off at 9:30 PM."]
    assert not (v / "memory/facts/UserAlan/.moved").exists()
    assert facts.move_facts("Alan", "alan")["error"]
    assert facts.move_facts("Nobody", "Alan")["error"]


def test_a_fact_filed_after_a_move_is_not_hidden(v, ent):
    facts.add_facts("Bob", "general", ["Bob fixed the sink."])
    facts.move_facts("Bob", "Robert")
    assert facts.entities() == ["Robert"]
    facts.add_facts("Bob", "general", ["Bob painted the fence."])
    assert "Bob" in facts.entities()


def test_touched_since(v, ent):
    facts.add_facts("Alan", "general", ["Alan has a cat."])
    facts.add_facts("Danny", "general", ["Danny is six."])
    path = v / "memory/facts/Danny/Danny-general.md"
    data = facts.parse_fact_file(path.read_text())
    data["facts"][0]["created_at"] = "2026-01-01T00:00:00+00:00"
    path.write_text(facts.render_fact_file("Danny", "general", data["facts"], "now"))
    assert facts.touched_since(None) == ["Alan", "Danny"]
    assert facts.touched_since("2026-06-01T00:00:00+00:00") == ["Alan"]
    assert facts.touched_since("2025-06-01T00:00:00-07:00") == ["Alan", "Danny"]


# --- review fixes (2026-12-18) ----------------------------------------------------

@pytest.mark.parametrize("held,new", [
    ("Alan is allergic to nuts.", "Alan is severely allergic to nuts."),
    ("Lisa is located in the media room.", "Lisa is located in the upstairs media room."),
])
def test_a_fuller_fact_is_filed(v, ent, held, new):
    who = held.split()[0]
    facts.add_facts(who, "general", [held])
    assert facts.add_facts(who, "general", [new]) == 1
    assert [f["fact"] for f in facts.all_facts(who)] == [held, new]
    # The thinner one again adds nothing.
    assert facts.add_facts(who, "state", [held]) == 0


def test_move_copies_a_fuller_fact(v, ent):
    facts.add_facts("Danny", "preference", ["Danny likes cars."])
    facts.add_facts("Danni", "preference", ["Danny likes blue cars."])
    assert facts.move_facts("Danni", "Danny") == {"moved": 1, "skipped": 0, "held": 0}
    assert [f["fact"] for f in facts.all_facts("Danny")] == [
        "Danny likes cars.", "Danny likes blue cars."]
    # A thinner one adds nothing: retired without a copy.
    facts.add_facts("Danna", "general", ["Danny likes cars."])
    assert facts.move_facts("Danna", "Danny") == {"moved": 0, "skipped": 0, "held": 1}
    assert facts.all_facts("Danna") == []


def test_move_into_a_moved_folder_is_not_hidden(v, ent):
    facts.add_facts("Bob", "general", ["Bob fixed the sink."])
    facts.move_facts("Bob", "Robert")
    assert facts.entities() == ["Robert"]
    facts.add_facts("Bobby", "general", ["Bobby painted the fence."])
    assert facts.move_facts("Bobby", "Bob")["moved"] == 1
    assert "Bob" in facts.entities()
    assert facts.moved_to("Bob") == ""
