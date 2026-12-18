"""Unit tests for the lloyd-format fact store and fact_get on a tmp vault."""
import shutil
from datetime import datetime, timezone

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


@pytest.mark.parametrize("entity,a,b", [
    ("Alan", "Alan is a pilot.", "Alan's brother is a pilot."),
    ("Danny", "Danny is in second grade.", "Danny's friend Max is in second grade."),
])
def test_a_possessive_subject_is_filed(v, ent, entity, a, b):
    """A shorter fact about the entity is not dropped for a longer one about
    someone of theirs (code review 2026-12-18), in either order."""
    assert facts.add_facts(entity, "general", [b]) == 1
    assert facts.add_facts(entity, "general", [a]) == 1
    assert facts.add_facts(entity + "2", "general", [a]) == 1
    assert facts.add_facts(entity + "2", "general", [b]) == 1
    assert facts.add_facts(entity, "general", [a, b]) == 0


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


# --- the published reads: root, folder, path, get, read_tree ---------------------------

def test_root_folder_and_path(v):
    assert facts.root() == v / "memory/facts"
    assert vault.root() == v
    facts.add_facts("Alan", "preference", ["Alan likes tea."])
    assert facts.folder("alan") == "Alan" and facts.folder("Bob") is None
    assert facts.path("alan", "preferences") == v / "memory/facts/Alan/Alan-preference.md"
    assert facts.path("Bob", "goal") == v / "memory/facts/Bob/Bob-goal.md"
    assert facts.USER_NAMES == ("user", "the user")


def test_get_reads_the_file_expire_fact_edits(v):
    facts.add_facts("Danny", "preference", ["Danny likes the Brontosaurus."])
    facts.expire_fact("Danny", "preference", "pref-001", reason="x")
    got = facts.get("danny", "preferences", "pref-001")
    assert got["fact"] == "Danny likes the Brontosaurus." and got["category"] == "preference"
    assert got["expired_reason"] == "x"
    assert facts.get("Danny", "preference", "pref-009") is None
    assert facts.get("Danny", "goal", "goal-001") is None
    assert facts.get("Nobody", "preference", "pref-001") is None


def test_get_says_so_when_the_frontmatter_disagrees(v):
    facts.add_facts("Danny", "preference", ["Danny likes the Brontosaurus."])
    folder = v / "memory/facts/Danny"
    (folder / "Danny-preference.md").rename(folder / "Danny-prefs.md")
    # The read path still finds it, under the category its frontmatter names ...
    assert [f["category"] for f in facts.rows("Danny")] == ["preference"]
    # ... but a write would go to another file.
    with pytest.raises(facts.Unaddressable, match="in Danny-prefs.md, not Danny-preference.md"):
        facts.get("Danny", "preference", "pref-001")
    (folder / "Danny-preference.md").write_text((folder / "Danny-prefs.md").read_text())
    with pytest.raises(facts.Unaddressable, match="2 files in Danny hold preference facts"):
        facts.get("Danny", "preference", "pref-001")


def test_read_tree_reads_a_given_tree_whatever_is_configured(v, tmp_path_factory):
    other = tmp_path_factory.mktemp("snapshot") / "facts"
    (other / "Alan").mkdir(parents=True)
    (other / "Bob").mkdir()
    (other / "Alan" / "Alan-general.md").write_text(facts.render_fact_file(
        "Alan", "general", [{"id": "fact-001", "fact": "Alan likes tea.", "expired_at": None},
                            {"id": "fact-002", "fact": "Alan was in Denver.",
                             "expired_at": "2026-12-01"}], "now"))
    (other / "Alan" / "Alan-goal.md").write_text("---\nfacts: [\n---\n")
    (other / "Alan" / "Alan-state.md").write_text("---\ncategory: state\n---\n")
    (other / "Bob" / "Bob-general.md").write_text("---\nfacts: {a: 1}\n---\n")
    (other / "Bob" / ".moved").write_text("Alan\n")
    folders, bad = facts.read_tree(other)
    assert [f["id"] for f in folders["Alan"]["facts"]] == ["fact-001", "fact-002"]
    assert folders["Alan"]["moved"] is False and folders["Bob"] == {"facts": [], "moved": True}
    assert bad == ["Alan/Alan-goal.md", "Bob/Bob-general.md"]
    assert facts.root() == v / "memory/facts"          # the configured vault is untouched
    with pytest.raises(facts.TreeUnreadable, match="is missing"):
        facts.read_tree(other / "nothing")
    (other / "Empty").mkdir()
    with pytest.raises(facts.TreeUnreadable, match="holds no fact files"):
        facts.read_tree(other / "Empty")


# --- merge_facts: one fact for several ---------------------------------------------------

T1 = "2026-12-19T02:00:00+00:00"
T0 = "2026-12-01T02:00:00+00:00"


def _zoe(v):
    facts.add_facts("Zoe", "preference", ["Zoe likes space and black holes.",
                                          "Zoe likes kites."])
    facts.add_facts("Zoe", "general", ["Zoe likes space and robots."])
    path = v / "memory/facts/Zoe/Zoe-preference.md"
    data = facts.parse_fact_file(path.read_text())
    data["facts"][0]["confidence"] = 0.9
    path.write_text(facts.render_fact_file("Zoe", "preference", data["facts"], "now"))


def test_merge_files_one_fact_and_retires_its_sources(v, ent):
    _zoe(v)
    new = facts.merge_facts("zoe", ["preference/pref-001", "general/fact-001"], "preference",
                            "Zoe likes space, black holes  and robots.", now=T1)
    assert new == "preference/pref-003"
    merged = facts.get("Zoe", "preference", "pref-003")
    assert merged["fact"] == "Zoe likes space, black holes and robots."
    assert merged["provenance"] == "ALFIE_NIGHT"
    assert merged["merged_from"] == ["preference/pref-001", "general/fact-001"]
    assert merged["confidence"] == 0.9 and merged["created_at"] == T1
    for cat, fid in (("preference", "pref-001"), ("general", "fact-001")):
        gone = facts.get("Zoe", cat, fid)
        assert gone["expired_reason"] == "merged" and gone["superseded_by"] == new
        assert gone["expired_at"] == T1
    assert sorted(f["fact"] for f in facts.all_facts("Zoe")) == [
        "Zoe likes kites.", "Zoe likes space, black holes and robots."]
    text = (v / "memory/facts/Zoe/Zoe-preference.md").read_text()
    assert "**Merged from:** preference/pref-001, general/fact-001" in text
    assert "**Retired:** merged (by preference/pref-003)" in text


@pytest.mark.parametrize("sources,why", [
    (["preference/pref-001"], "two or more different facts"),
    (["preference/pref-001", "preferences/pref-001"], "two or more different facts"),
    (["preference/pref-001", "pref-002"], "not a <category>/<id> handle"),
    (["preference/pref-001", "general/fact-009"], "general/fact-009 is not on file"),
])
def test_merge_refuses_bad_sources(v, ent, sources, why):
    _zoe(v)
    before = facts.rows("Zoe")
    with pytest.raises(facts.Refused, match=why):
        facts.merge_facts("Zoe", sources, "preference", "Zoe likes space.", now=T1)
    assert facts.rows("Zoe") == before


def test_merge_refuses_a_retired_source_and_an_unknown_entity(v, ent):
    _zoe(v)
    facts.expire_fact("Zoe", "preference", "pref-002", reason="not_durable")
    with pytest.raises(facts.Refused, match="preference/pref-002 is not active"):
        facts.merge_facts("Zoe", ["preference/pref-001", "preference/pref-002"], "general",
                          "Zoe likes space, black holes and kites.", now=T1)
    with pytest.raises(facts.Refused, match="no facts on file for Nobody"):
        facts.merge_facts("Nobody", ["general/fact-001", "general/fact-002"], "general",
                          "x", now=T1)
    with pytest.raises(facts.Refused, match="empty"):
        facts.merge_facts("Zoe", ["preference/pref-001", "general/fact-001"], "general",
                          " the ", now=T1)


def test_merge_refuses_what_a_third_fact_already_says(v, ent):
    _zoe(v)
    facts.add_facts("Zoe", "goal", ["Zoe likes space, black holes, robots and kites."])
    before = facts.rows("Zoe")
    with pytest.raises(facts.Refused, match="goal/goal-001 already says it"):
        facts.merge_facts("Zoe", ["preference/pref-001", "general/fact-001"], "preference",
                          "Zoe likes space, black holes and robots.", now=T1)
    assert facts.rows("Zoe") == before


def test_merge_again_after_a_crash_finishes_it_once(v, ent, monkeypatch):
    _zoe(v)
    args = (["preference/pref-001", "general/fact-001"], "preference",
            "Zoe likes space, black holes and robots.")
    real = facts.expire_fact
    calls = []

    def crash_on_second(*a, **k):
        calls.append(a)
        return real(*a, **k) if len(calls) == 1 else False
    monkeypatch.setattr(facts, "expire_fact", crash_on_second)
    with pytest.raises(facts.Refused, match="general/fact-001 could not be retired"):
        facts.merge_facts("Zoe", *args, now=T1)
    monkeypatch.setattr(facts, "expire_fact", real)
    assert facts.merge_facts("Zoe", *args, now=T1) == "preference/pref-003"
    assert facts.merge_facts("Zoe", *args, now=T1) == "preference/pref-003"
    merged = [f for f in facts.rows("Zoe") if f.get("merged_from")]
    assert len(merged) == 1
    assert {f["expired_reason"] for f in facts.rows("Zoe") if facts.retired(f)} == {"merged"}


def test_merge_again_after_filing_before_any_retirement(v, ent, monkeypatch):
    _zoe(v)
    args = (["preference/pref-001", "general/fact-001"], "preference",
            "Zoe likes space, black holes and robots.")
    monkeypatch.setattr(facts, "expire_fact", lambda *a, **k: False)
    with pytest.raises(facts.Refused):
        facts.merge_facts("Zoe", *args, now=T1)
    monkeypatch.undo()
    # The merged fact on file is not "a third fact that already says it".
    assert facts.merge_facts("Zoe", *args, now=T1) == "preference/pref-003"
    assert len(facts.all_facts("Zoe")) == 2


def test_undo_a_merge(v, ent):
    _zoe(v)
    args = (["preference/pref-001", "general/fact-001"], "preference",
            "Zoe likes space, black holes and robots.")
    new = facts.merge_facts("Zoe", *args, now=T1)
    # The caller's composition: restore each source, retire the merged fact.
    assert facts.restore_fact("Zoe", "preference", "pref-001")
    assert facts.restore_fact("Zoe", "general", "fact-001")
    assert facts.expire_fact("Zoe", "preference", "pref-003", reason="undone")
    back = facts.get("Zoe", "general", "fact-001")
    assert back["expired_at"] is None
    assert "expired_reason" not in back and "superseded_by" not in back
    assert sorted(f["fact"] for f in facts.all_facts("Zoe")) == [
        "Zoe likes kites.", "Zoe likes space and black holes.", "Zoe likes space and robots."]
    assert facts.get("Zoe", "preference", "pref-003")["expired_reason"] == "undone"
    # The same merge again is not done twice over the undo.
    with pytest.raises(facts.Refused, match=f"{new}, filed by this merge, was retired since"):
        facts.merge_facts("Zoe", *args, now=T1)
    # A new decision (another time) may merge them again.
    assert facts.merge_facts("Zoe", *args, now="2026-12-20T02:00:00+00:00") == (
        "preference/pref-004")


# --- the file format: new keys round-trip, old files render as before ----------------------

def test_a_plain_fact_file_renders_as_before(v):
    plain = [{"id": "fact-001", "fact": "Zoe likes kites.", "confidence": 0.8,
              "created_at": "2026-12-01T00:00:00+00:00", "provenance": "ALFIE_VOICE",
              "expired_at": "2026-12-02T00:00:00+00:00", "invalid_at": None,
              "expired_reason": "restated", "superseded_by": "general/fact-002"}]
    assert facts.render_fact_file("Zoe", "general", plain, "now") == (
        "---\ntype: facts\nentity: Zoe\ncategory: general\nfacts:\n- id: fact-001\n"
        "  fact: Zoe likes kites.\n  confidence: 0.8\n"
        "  created_at: '2026-12-01T00:00:00+00:00'\n  provenance: ALFIE_VOICE\n"
        "  expired_at: '2026-12-02T00:00:00+00:00'\n  invalid_at: null\n"
        "  expired_reason: restated\n  superseded_by: general/fact-002\n"
        "last_extracted: now\nlast_updated: now\n---\n\n"
        "# Zoe - General\n\n**Entity:** Zoe\n**Category:** general\n"
        "**Fact Count:** 0 current, 1 total\n\n## Facts\n\n### fact-001\n\n"
        "**Fact:** Zoe likes kites.\n**Confidence:** 0.8\n**Status:** expired\n"
        "**Retired:** restated (by general/fact-002)\n")


def test_the_new_keys_round_trip(v):
    rows = [{"id": "fact-001", "fact": "Zoe likes kites.", "expired_at": T1,
             "expired_reason": "merged", "superseded_by": "general/fact-003",
             "returned_at": ["2026-12-20T01:00:00+00:00", "2026-12-21T01:00:00+00:00"],
             "returned_as": "general/fact-004"},
            {"id": "fact-003", "fact": "Zoe likes kites and boats.", "expired_at": None,
             "provenance": "ALFIE_NIGHT", "merged_from": ["general/fact-001", "general/fact-002"]}]
    text = facts.render_fact_file("Zoe", "general", rows, "now")
    assert facts.parse_fact_file(text)["facts"] == rows
    assert facts.render_fact_file("Zoe", "general", facts.parse_fact_file(text)["facts"],
                                  "now") == text
    assert "**Filed again:** 2026-12-21T01:00:00+00:00 (as general/fact-004)" in text
    assert "**Merged from:** general/fact-001, general/fact-002" in text


# --- a retired fact that comes back -------------------------------------------------------

def test_a_retired_claim_filed_again_is_stamped(v, ent):
    facts.add_facts("Zoe", "preference", ["Zoe likes green kites.", "Zoe likes kites a lot."])
    facts.expire_fact("Zoe", "preference", "pref-001", reason="restated",
                      by="preference/pref-002", now=T1)
    facts.expire_fact("Zoe", "preference", "pref-002", reason="moved to Zed", now=T1)
    assert facts.add_facts("Zoe", "general", ["Zoe likes green kites."]) == 1
    gone = facts.get("Zoe", "preference", "pref-001")
    assert gone["returned_as"] == "general/fact-001" and len(gone["returned_at"]) == 1
    assert facts.retired(gone)                      # only recorded, never restored
    # A reason the night did not give is no return.
    assert "returned_at" not in facts.get("Zoe", "preference", "pref-002")
    # A text an active fact already says is refused, and stamps nothing.
    assert facts.add_facts("Zoe", "state", ["Zoe likes green kites."]) == 0
    assert len(facts.get("Zoe", "preference", "pref-001")["returned_at"]) == 1


def test_a_return_in_the_same_file_and_the_newest_five(v, ent):
    facts.add_facts("Zoe", "general", ["Zoe waved at Alfie."])
    facts.expire_fact("Zoe", "general", "fact-001", reason="not_durable", now=T1)
    for i in range(7):
        assert facts.add_facts("Zoe", "general", ["Zoe waved at Alfie."]) == 1
        facts.expire_fact("Zoe", "general", f"fact-{i + 2:03d}", reason="undone", now=T1)
    first = facts.get("Zoe", "general", "fact-001")
    assert len(first["returned_at"]) == facts.RETURNS_KEPT
    assert first["returned_as"] == "general/fact-008"
    assert first["returned_at"] == sorted(first["returned_at"])


def test_returned(v, ent, tmp_path_factory):
    facts.add_facts("Zoe", "general", ["Zoe waved at Alfie.", "Zoe likes kites."])
    facts.add_facts("Bob", "general", ["Bob fixed the sink today."])
    facts.expire_fact("Zoe", "general", "fact-001", reason="not_durable", now=T0)
    facts.expire_fact("Zoe", "general", "fact-002", reason="merged", by="general/fact-009",
                      now=T0)
    facts.expire_fact("Bob", "general", "fact-001", reason="superseded", by="general/x",
                      now=T0)
    assert facts.returned() == []
    facts.add_facts("Zoe", "state", ["Zoe waved at Alfie."])
    facts.add_facts("Bob", "state", ["Bob fixed the sink today."])
    got = facts.returned()
    assert [(r["entity"], r["handle"], r["reason"], r["returned_as"]) for r in got] == [
        ("Bob", "general/fact-001", "superseded", "state/stat-001"),
        ("Zoe", "general/fact-001", "not_durable", "state/stat-001")]
    assert got[0]["returned_at"] >= got[1]["returned_at"]
    assert got[0]["expired_at"] == T0
    assert facts.returned(since="2999-01-01T00:00:00+00:00") == []
    assert len(facts.returned(since=datetime(2000, 1, 1, tzinfo=timezone.utc))) == 2
    # Another tree (a snapshot): a damaged file is skipped, not raised.
    snap = tmp_path_factory.mktemp("snap") / "facts"
    shutil.copytree(v / "memory/facts", snap)
    (snap / "Bob" / "Bob-general.md").write_text("---\nfacts: [\n---\n")
    assert [r["entity"] for r in facts.returned(tree=snap)] == ["Zoe"]
    assert facts.returned(tree=snap / "missing") == []
    # A return from before a later retirement does not count again.
    assert facts.restore_fact("Zoe", "general", "fact-001")
    assert facts.expire_fact("Zoe", "general", "fact-001", reason="not_durable",
                             now="2999-01-01T00:00:00+00:00")
    assert [r["entity"] for r in facts.returned()] == ["Bob"]


def test_a_return_is_noticed_when_the_stamp_carries_the_proposal(v, ent):
    """apply stamps "restated (<item id>)", not the bare word."""
    facts.add_facts("Zoe", "preference", ["Zoe likes green tea."])
    facts.expire_fact("Zoe", "preference", "pref-001", reason="restated (2026-12-18-004)",
                      by="preference/pref-009")
    assert facts.base_reason("restated (2026-12-18-004)") == "restated"
    assert facts.base_reason(None) == "" and facts.base_reason("merged") == "merged"
    facts.add_facts("Zoe", "general", ["Zoe likes green tea."])
    assert facts.get("Zoe", "preference", "pref-001")["returned_as"] == "general/fact-001"
    assert [r["reason"] for r in facts.returned()] == ["restated"]
