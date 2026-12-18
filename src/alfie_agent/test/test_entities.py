"""Unit tests for the entity table and name resolution on a tmp vault."""
import os
import threading
import time

import pytest

from alfie_agent import entities
from alfie_agent.tools import facts, vault


@pytest.fixture
def v(tmp_path):
    vault.configure(tmp_path)
    entities.configure(roster=None)
    yield tmp_path
    entities.configure(roster=None)


def _table_path(v):
    return v / entities.ENTITIES_PATH


def test_absent_table_is_a_fresh_start(v):
    assert entities.load() == {"entities": {}, "candidates": {}}
    assert entities.resolve("Danny") == ("Danny", "candidate")


def test_corrupt_table_raises_and_is_never_overwritten(v):
    path = _table_path(v)
    path.parent.mkdir(parents=True)
    for text in ("entities: [unclosed\n", "", "- just\n- a list\n",
                 "entities:\n  Alan: 3\n"):
        path.write_text(text)
        with pytest.raises(entities.Corrupt):
            entities.load()
        with pytest.raises(entities.Corrupt):
            entities.add_alias("Allen", "Alan")
        with pytest.raises(entities.Corrupt):
            entities.note_candidate("Bob")
        with pytest.raises(entities.Corrupt):
            entities.save({"entities": {}, "candidates": {}})
        assert path.read_text() == text


def test_hand_written_table_is_read_leniently(v):
    path = _table_path(v)
    path.parent.mkdir(parents=True)
    path.write_text("entities:\n  Alan:\n    kind: person\n    aliases: Allen\n"
                    "  Sam:\n")
    t = entities.load()
    assert t["entities"]["Alan"] == {"kind": "person", "aliases": ["Allen"]}
    assert t["entities"]["Sam"] == {"kind": "", "aliases": []}
    assert entities.resolve("allen") == ("Alan", "alias")


def test_resolve_order(v):
    facts.add_facts("Ronto", "general", ["Ronto is a toy."])
    facts.add_facts("Bob", "general", ["Bob fixed the sink."])
    entities.add_alias("Bobby", "Robert", kind="person")
    entities.configure(roster=lambda: ["Lisa", "Danny"])
    assert entities.resolve("he") == ("", "placeholder")
    assert entities.resolve("") == ("", "placeholder")
    assert entities.resolve("the user", ["Alan"]) == ("Alan", "user")
    assert entities.resolve("User", ["Alan", "Danny"]) == ("User", "user")
    assert entities.resolve("UserAlan", ["Alan"]) == ("Alan", "user")
    assert entities.resolve("UserLisa") == ("Lisa", "user")
    assert entities.resolve("bobby") == ("Robert", "alias")
    assert entities.resolve("ROBERT") == ("Robert", "declared")
    assert entities.resolve("lisa") == ("Lisa", "roster")
    assert entities.resolve("bob") == ("Bob", "existing")
    assert entities.resolve("Diet Coke!") == ("Diet Coke", "candidate")


def test_an_alias_wins_over_a_folder_of_that_name(v):
    facts.add_facts("Allen", "general", ["Allen came by."])
    assert entities.resolve("Allen") == ("Allen", "existing")
    assert entities.add_alias("Allen", "Alan")
    assert entities.resolve("Allen") == ("Alan", "alias")


def test_existing_needs_active_facts_and_prefers_the_exact_case(v):
    facts.add_facts("Bob", "general", ["Bob fixed the sink."])
    (v / "memory/facts/bob").mkdir()
    assert entities.resolve("bob") == ("Bob", "existing")
    facts.expire_fact("Bob", "general", "fact-001", reason="test")
    assert entities.resolve("bob") == ("bob", "candidate")


def test_roster_failure_is_no_roster(v):
    def broken():
        raise RuntimeError("people node down")
    entities.configure(roster=broken)
    assert entities.resolve("Lisa") == ("Lisa", "candidate")


def test_add_alias_refusals(v):
    assert entities.add_alias("Allen", "Alan", kind="person")
    assert entities.add_alias("Allen", "alan")  # already so, any case
    assert entities.add_alias("alan", "Alan")   # the name itself: nothing to store
    assert entities.load()["entities"] == {"Alan": {"kind": "person", "aliases": ["Allen"]}}
    assert not entities.add_alias("Allen", "Danny")   # someone else's alias
    assert not entities.add_alias("Alan", "Danny")    # a declared name
    assert not entities.add_alias("Bob", "Allen")     # an alias as canonical
    assert not entities.add_alias("he", "Alan")
    assert not entities.add_alias("", "Alan")


def test_candidates_are_noted_and_cleared_by_an_alias(v):
    entities.note_candidate("Ronto")
    entities.note_candidate("ronto")
    c = entities.load()["candidates"]
    assert list(c) == ["Ronto"] and c["Ronto"]["seen"] == 2
    entities.note_candidate("someone")
    assert list(entities.load()["candidates"]) == ["Ronto"]
    assert entities.add_alias("Ronto", "Brontosaurus", kind="thing")
    assert entities.load()["candidates"] == {}
    entities.note_candidate("ronto")  # now an alias: not a candidate
    assert entities.load()["candidates"] == {}


def test_save_keeps_unknown_keys_and_the_file_stays_readable(v):
    entities.save({"entities": {"Alan": {"kind": "person", "aliases": [],
                                         "note": "builder"}},
                   "candidates": {}, "version": 1})
    text = _table_path(v).read_text()
    assert text.startswith("#")
    t = entities.load()
    assert t["version"] == 1 and t["entities"]["Alan"]["note"] == "builder"


def test_load_is_cached_on_mtime(v, monkeypatch):
    entities.add_alias("Allen", "Alan")
    entities.load()
    calls = []
    real = entities._parse
    monkeypatch.setattr(entities, "_parse", lambda t: calls.append(1) or real(t))
    for _ in range(5):
        entities.resolve("Allen")
    assert calls == []
    path = _table_path(v)
    path.write_text(path.read_text().replace("Allen", "Alen"))
    st = path.stat()
    os.utime(path, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000))
    assert entities.resolve("Alen") == ("Alan", "alias")
    assert calls == [1]


def test_load_returns_a_copy(v):
    entities.add_alias("Allen", "Alan")
    entities.load()["entities"]["Alan"]["aliases"].append("Al")
    assert entities.load()["entities"]["Alan"]["aliases"] == ["Allen"]


def test_names_for_prompt(v):
    entities.add_alias("Allen", "Alan", kind="person")
    entities.configure(roster=lambda: ["Lisa", "alan"])
    facts.add_facts("Danny", "general", ["Danny likes dinosaurs.", "Danny is six."])
    facts.add_facts("Bob", "general", ["Bob fixed the sink."])
    facts.add_facts("User", "general", ["The user has a dog."])
    facts.add_facts("UserAlan", "general", ["Fountains at 9:30."])
    assert entities.names_for_prompt() == ["Alan", "Lisa", "Danny", "Bob"]
    assert entities.names_for_prompt(limit=2) == ["Alan", "Lisa"]


def test_names_for_prompt_survives_a_corrupt_table(v):
    path = _table_path(v)
    path.parent.mkdir(parents=True)
    path.write_text("entities: [\n")
    facts.add_facts("Danny", "general", ["Danny likes dinosaurs."])
    assert entities.names_for_prompt() == ["Danny"]


def test_remove_alias(v):
    entities.add_alias("Allen", "Alan", kind="person")
    entities.add_alias("Al", "Alan")
    assert entities.remove_alias("allen", "alan")
    assert entities.load()["entities"]["Alan"] == {"kind": "person", "aliases": ["Al"]}
    assert not entities.remove_alias("Allen", "Alan")
    assert not entities.remove_alias("Al", "Danny")
    assert entities.resolve("Allen") == ("Allen", "candidate")


def test_remove_alias_refuses_a_corrupt_table(v):
    path = _table_path(v)
    path.parent.mkdir(parents=True)
    path.write_text("entities: [\n")
    with pytest.raises(entities.Corrupt):
        entities.remove_alias("Allen", "Alan")
    assert path.read_text() == "entities: [\n"


# -- the cache of names known by voice, face or as a pet (RosterCache) --------

def test_roster_merges_the_stores_and_keeps_old_names_when_one_fails():
    state = {"voice": {"Alan": 3, "Danny": 1}, "face": {"alan": 2, "Lisa": 1},
             "pet": ["Biscuit"]}
    cache = entities.RosterCache({k: (lambda k=k: state[k]) for k in state})
    assert cache.names() == []
    assert cache.refresh() is True
    assert cache.names() == ["Alan", "Danny", "Lisa", "Biscuit"]   # Alan once, voice first
    state["voice"] = {"error": "voice recognition isn't running."}
    state["face"] = {"Lisa": 1}
    assert cache.refresh() is False
    assert cache.names() == ["Alan", "Danny", "Lisa", "Biscuit"]


def test_roster_names_never_wait_for_a_refresh():
    gate = threading.Event()

    def slow():
        gate.wait(5)
        return {"Alan": 1}
    cache = entities.RosterCache({"voice": slow})
    t = threading.Thread(target=cache.refresh)
    t.start()
    t0 = time.monotonic()
    assert cache.names() == []
    assert time.monotonic() - t0 < 0.1
    gate.set()
    t.join(2)
    assert cache.names() == ["Alan"]


def test_roster_refresh_is_due_when_never_done_or_old_and_not_retried_at_once():
    now = [1000.0]
    cache = entities.RosterCache({"voice": lambda: {"error": "down"}}, clock=lambda: now[0])
    assert cache.stale(3600)
    cache.refresh()
    assert not cache.stale(3600)            # tried a moment ago
    now[0] += 61
    assert cache.stale(3600)
    cache.sources = {"voice": lambda: {"Alan": 1}}
    cache.refresh()
    now[0] += 61
    assert not cache.stale(3600)
    now[0] += 3600
    assert cache.stale(3600)


def test_entities_get_the_cached_roster(v):
    cache = entities.RosterCache({"voice": lambda: {"Danny": 1}})
    cache.refresh()
    entities.configure(roster=cache.names)
    assert entities.resolve("danny") == ("Danny", "roster")


def test_restore_undoes_an_alias_and_puts_candidates_back(v):
    entities.note_candidate("Allen")
    before = entities.load()["candidates"]["Allen"]
    assert entities.add_alias("Allen", "Alan")
    undo = {"canonical": "Alan", "added": ["Allen"], "declared": True,
            "candidates": {"Allen": before}}
    entities.restore(undo)
    table = entities.load()
    assert "Alan" not in table["entities"] and table["candidates"]["Allen"] == before
    entities.restore(undo)                      # a repeat changes nothing
    assert entities.load() == table


def test_restore_keeps_a_declared_name_that_still_has_aliases(v):
    assert entities.add_alias("UserAlan", "Alan")
    assert entities.add_alias("Allen", "Alan")
    entities.restore({"canonical": "Alan", "added": ["Allen"], "declared": True,
                      "candidates": {}})
    assert entities.load()["entities"]["Alan"]["aliases"] == ["UserAlan"]
