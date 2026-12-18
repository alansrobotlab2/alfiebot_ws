"""measure: the nightly row of memory numbers, and what it refuses to write."""
import json
from datetime import datetime, timedelta, timezone

import pytest
import yaml

from alfie_agent import night, night_store
from alfie_agent.night_jobs import measure
from alfie_agent.tools import facts

PST = timezone(timedelta(hours=-8))
NOW = datetime(2026, 12, 18, 3, 0, tzinfo=PST)       # day measured: 2026-12-17


def _fact(i, text, retired=False):
    return {"id": f"fact-{i:03d}", "fact": text, "confidence": 0.8,
            "created_at": "2026-12-01T00:00:00+00:00", "provenance": "ALFIE_VOICE",
            "expired_at": "2026-12-10T00:00:00+00:00" if retired else None,
            "invalid_at": None}


def _fact_file(vault, entity, category, facts):
    d = vault / "memory" / "facts" / entity
    d.mkdir(parents=True, exist_ok=True)
    front = {"type": "facts", "entity": entity, "category": category, "facts": facts}
    (d / f"{entity}-{category}.md").write_text(
        "---\n" + yaml.safe_dump(front, sort_keys=False) + "---\n\n# body\n")


def _vault(tmp_path):
    vault = tmp_path / "vault"
    _fact_file(vault, "Alan", "preference", [
        _fact(1, "Alan likes Diet Coke."),
        _fact(2, "Alan likes Diet Coke a lot."),            # near duplicate of 1
        _fact(3, "Alan builds robots in the garage."),
        _fact(4, "Alan dislikes coffee.", retired=True),
    ])
    _fact_file(vault, "Alan", "general", [_fact(1, "Alan likes Diet Coke very much.")])
    _fact_file(vault, "Lisa", "general", [_fact(1, "Lisa is located in the media room.")])
    _fact_file(vault, "he", "general", [_fact(1, "He is tall.")])
    _fact_file(vault, "User", "general", [_fact(1, "The user is in the office.", retired=True)])
    _fact_file(vault, "Someone", "general", [_fact(1, "Someone waved.", retired=True)])
    moved = vault / "memory" / "facts" / "UserAlan"
    _fact_file(vault, "UserAlan", "general", [_fact(1, "Alan has a cat.")])
    (moved / ".moved").write_text("Alan\n")
    mem = vault / "alfie" / "MEMORY.md"
    mem.parent.mkdir(parents=True)
    mem.write_text("# Alfie's memory\n\n- Alan likes Diet Coke (2026-12-01)\n"
                   "- Lisa plays piano (2026-12-02)\n- \n")
    eps = vault / "memory" / "episodes"
    eps.mkdir(parents=True)
    for stamp in ("2026-12-17-070000",      # 23:00 on the 16th, local
                  "2026-12-17-090000",      # 01:00 on the 17th
                  "2026-12-18-075959",      # 23:59 on the 17th
                  "2026-12-18-090000"):     # 01:00 on the 18th
        (eps / f"{stamp}.md").write_text(f"---\nts: {stamp}\nkind: episode\n---\n")
    (eps / "odd-name.md").write_text(
        "---\nts: 2026-12-17T20:00:00+00:00\nkind: episode\n---\n")   # 12:00 on the 17th
    dig = vault / "memory" / "digests"
    dig.mkdir(parents=True)
    (dig / "2026-12-16.md").write_text("---\nkind: digest\n---\n")
    return vault


def _convlog(tmp_path):
    root = tmp_path / "conversations"
    day = root / "2026-12-17"
    day.mkdir(parents=True)

    def turn(pf):
        return {"ev": "turn", "t": 1.0, "heard": "hi", "prefetch": pf}
    conv1 = [{"ev": "open", "t": 0.0, "why": "wake"},
             turn({"facts": 2, "vault": 0, "skills": 1, "earlier": 0, "skipped": False}),
             {"ev": "tool", "name": "memory_add", "arguments": {}},
             {"ev": "tool", "name": "look", "arguments": {}},
             turn({"facts": 0, "vault": 3, "skills": 0, "earlier": 0, "skipped": False}),
             turn(None),
             {"ev": "close", "t": 2.0}]
    conv2 = [{"ev": "open", "why": "wake"},
             turn({"facts": 0, "vault": 0, "skills": 0, "earlier": 0, "skipped": True}),
             {"ev": "tool", "name": "fact_get", "arguments": {}}]
    unprompted = [{"ev": "open", "why": "unprompted"}, {"ev": "say", "text": "hello"}]
    for name, events in (("100000", conv1), ("110000", conv2), ("120000", unprompted)):
        lines = [json.dumps(e) for e in events]
        (day / f"{name}.jsonl").write_text("\n".join(lines) + "\n")
    # A line cut short by a live write is skipped, not fatal.
    with open(day / "110000.jsonl", "a") as f:
        f.write('{"ev": "turn", "prefe')
    other = root / "2026-12-16"
    other.mkdir()
    (other / "090000.jsonl").write_text(json.dumps(turn({"facts": 1})) + "\n")
    return root


def _ctx(tmp_path, vault, convlog=None, night_="2026-12-18", now=NOW):
    return night.Ctx(vault=vault, state_dir=tmp_path / "state", night=night_,
                     convlog_dir=convlog, clock=lambda: now)


def _rows(tmp_path):
    path = tmp_path / "state" / "measure.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_row_from_a_small_vault(tmp_path):
    vault = _vault(tmp_path)
    (tmp_path / "state" / "proposals").mkdir(parents=True)
    (tmp_path / "state" / "proposals" / "2026-12-17.json").write_text(json.dumps(
        {"items": [{"status": "pending"}, {"status": "applied"}, {"status": "pending"}]}))
    (tmp_path / "state" / "proposals" / "broken.json").write_text("{not json")
    (vault / "memory" / "entities.yaml").write_text(yaml.safe_dump(
        {"entities": {"Alan": {"kind": "person"}},
         "candidates": {"Allen": {}, "Gracy": {}}}))
    res = measure.run(_ctx(tmp_path, vault, _convlog(tmp_path)))
    assert res.status == night.OK, res.summary
    assert res.outputs == [str(tmp_path / "state" / "measure.jsonl")]
    assert res.report == ""
    assert "broken.json" in res.summary
    [row] = _rows(tmp_path)
    assert row["night"] == "2026-12-18" and row["day"] == "2026-12-17"
    assert row["facts_current"] == 7
    assert row["facts_retired"] == 3
    # Alan, Lisa; not "he" (placeholder), User/Someone (nothing current),
    # UserAlan (moved).
    assert row["entities"] == 2
    assert row["placeholder_folders"] == 1
    # Diet Coke: 1~2 and 1~general; "a lot" vs "very much" is below 0.6.
    assert row["near_duplicate_pairs"] == 2
    assert row["fact_files_unreadable"] == 0
    assert row["candidates"] == 2
    assert row["memory_md_bytes"] == len((vault / "alfie" / "MEMORY.md").read_bytes())
    assert row["memory_md_entries"] == 2
    assert row["episodes_total"] == 5
    assert row["episodes_day"] == 3
    assert row["digests"] == 1
    assert row["convs_day"] == 2
    assert row["turns_day"] == 4
    assert row["prefetch"] == {"facts": 0.25, "vault": 0.25, "skills": 0.25,
                               "earlier": 0.0, "skipped": 0.25}
    assert row["memory_tool_calls_day"] == 2
    assert row["proposals_pending"] == 2


def test_same_night_replaces_its_row(tmp_path):
    vault = _vault(tmp_path)
    measure.run(_ctx(tmp_path, vault, night_="2026-12-17"))
    measure.run(_ctx(tmp_path, vault))
    _fact_file(vault, "Lisa", "preference", [_fact(1, "Lisa likes tea.")])
    measure.run(_ctx(tmp_path, vault))
    rows = _rows(tmp_path)
    assert [r["night"] for r in rows] == ["2026-12-17", "2026-12-18"]
    assert rows[1]["facts_current"] == 8


def test_no_convlog_gives_nulls_not_zeros(tmp_path):
    res = measure.run(_ctx(tmp_path, _vault(tmp_path), convlog=None))
    assert res.status == night.OK
    [row] = _rows(tmp_path)
    for key in ("convs_day", "turns_day", "prefetch", "memory_tool_calls_day"):
        assert row[key] is None


def test_a_day_without_turns_has_no_prefetch_shares(tmp_path):
    root = tmp_path / "conversations"
    root.mkdir()
    measure.run(_ctx(tmp_path, _vault(tmp_path), convlog=root))
    [row] = _rows(tmp_path)
    assert row["turns_day"] == 0 and row["convs_day"] == 0
    assert row["prefetch"] is None


def test_missing_fact_tree_is_skipped_and_writes_nothing(tmp_path):
    """Nothing to measure yet is not a failure (three would turn the job off)."""
    vault = tmp_path / "vault"
    vault.mkdir()
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.SKIPPED
    assert "nothing to measure yet" in res.summary and "missing" in res.summary
    assert not (tmp_path / "state" / "measure.jsonl").exists()


def test_empty_fact_tree_is_not_a_row_of_zeros(tmp_path):
    vault = tmp_path / "vault"
    (vault / "memory" / "facts" / "Alan").mkdir(parents=True)
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.SKIPPED
    assert "holds no fact files" in res.summary
    assert not (tmp_path / "state" / "measure.jsonl").exists()


def test_fact_tree_that_cannot_be_listed_fails(tmp_path, monkeypatch):
    """A corrupt store is not an empty one."""
    vault = _vault(tmp_path)
    tree = vault / "memory" / "facts"
    real = type(tree).iterdir

    def iterdir(self):
        if self == tree:
            raise PermissionError("denied")
        return real(self)
    monkeypatch.setattr(type(tree), "iterdir", iterdir)
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.FAILED
    assert "cannot be read" in res.summary
    assert not (tmp_path / "state" / "measure.jsonl").exists()


def test_all_fact_files_corrupt_fails(tmp_path):
    vault = tmp_path / "vault"
    d = vault / "memory" / "facts" / "Alan"
    d.mkdir(parents=True)
    (d / "Alan-general.md").write_text("---\nfacts: [unclosed\n---\n")
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.FAILED
    assert not (tmp_path / "state" / "measure.jsonl").exists()


def test_one_corrupt_fact_file_is_counted_and_named(tmp_path):
    vault = _vault(tmp_path)
    (vault / "memory" / "facts" / "Lisa" / "Lisa-event.md").write_text("no frontmatter\n")
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.OK
    assert "Lisa-event.md" in res.summary
    [row] = _rows(tmp_path)
    assert row["fact_files_unreadable"] == 1
    assert row["facts_current"] == 7


def test_corrupt_series_is_left_alone(tmp_path):
    state = tmp_path / "state"
    state.mkdir()
    path = state / "measure.jsonl"
    text = '{"night": "2026-12-01", "facts_current": 400}\n{"night": "2026-12-02", "fa\n'
    path.write_text(text)
    res = measure.run(_ctx(tmp_path, _vault(tmp_path)))
    assert res.status == night.FAILED
    assert "line 2" in res.summary
    assert path.read_text() == text
    assert not list(state.glob(".*.tmp"))


def test_unparseable_entity_table_is_null_not_zero(tmp_path):
    vault = _vault(tmp_path)
    (vault / "memory" / "entities.yaml").write_text("entities: [unclosed\n")
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.OK
    assert "entities.yaml" in res.summary
    [row] = _rows(tmp_path)
    assert row["candidates"] is None


def test_absent_memory_md_is_null(tmp_path):
    vault = _vault(tmp_path)
    (vault / "alfie" / "MEMORY.md").unlink()
    measure.run(_ctx(tmp_path, vault))
    [row] = _rows(tmp_path)
    assert row["memory_md_bytes"] is None and row["memory_md_entries"] is None


def test_near_duplicate_rule():
    assert measure.near_duplicate_pairs(
        ["Lisa is located in the media room.",
         "Lisa is likely located in or associated with the media room.",
         "Lisa plays the piano."]) == 1
    assert measure.near_duplicate_pairs(["", "the a an"]) == 0
    assert measure.metric_words("The cat is on the mat.") == {"cat", "mat"}


def test_a_failed_rewrite_keeps_the_old_series(tmp_path, monkeypatch):
    state = tmp_path / "state"
    state.mkdir()
    path = state / "measure.jsonl"
    path.write_text('{"night": "a"}\n{"night": "b"}\n')

    def boom(*a, **k):
        raise OSError("disk full")
    monkeypatch.setattr(night_store.os, "replace", boom)
    with pytest.raises(OSError):
        measure.run(_ctx(tmp_path, _vault(tmp_path)))
    assert path.read_text() == '{"night": "a"}\n{"night": "b"}\n'
    assert [p.name for p in state.iterdir()] == ["measure.jsonl"]


def test_an_emptied_moved_marker_counts_the_folder_again(tmp_path):
    # facts.entities() hides a folder only while .moved names where its facts
    # went; a restore empties the marker and the folder is listed again.
    root = tmp_path / "memory" / "facts"
    for name in ("Alan", "Bob"):
        d = root / name
        d.mkdir(parents=True)
        (d / f"{name}-general.md").write_text(
            "---\nentity: " + name + "\ncategory: general\nfacts:\n"
            "- id: fact-001\n  fact: " + name + " likes tea.\n  expired_at: null\n---\n")
    (root / "Bob" / ".moved").write_text("Alan\n")
    folders, _ = facts.read_tree(root)
    assert folders["Bob"]["moved"] is True
    (root / "Bob" / ".moved").write_text("")
    folders, _ = facts.read_tree(root)
    assert folders["Bob"]["moved"] is False


# --- retired facts filed again ------------------------------------------------------------

def _gone(i, text, reason, returned):
    f = _fact(i, text, retired=True)
    f.update({"expired_reason": reason, "returned_at": returned, "returned_as": "state/stat-001"})
    return f


def test_returned_counts_by_kind_in_the_last_fourteen_days(tmp_path):
    vault = _vault(tmp_path)
    recent, old = ["2026-12-15T00:00:00+00:00"], ["2026-11-20T00:00:00+00:00"]
    _fact_file(vault, "Lisa", "state", [
        _gone(1, "Lisa is in the hall.", "restated", recent),
        _gone(2, "Lisa is in the den.", "superseded", ["2026-11-01T00:00:00+00:00"] + recent),
        _gone(3, "Lisa is in the yard.", "merged", recent),
        _gone(4, "Lisa waved.", "not_durable", recent),
        _gone(5, "Lisa sat down.", "not_durable", old),               # too long ago
        _gone(6, "Lisa is at the door.", "moved to Lise", recent),    # not the night's call
    ])
    res = measure.run(_ctx(tmp_path, vault))
    assert res.status == night.OK
    [row] = _rows(tmp_path)
    assert row["returned_covered"] == 3 and row["returned_passing"] == 1
    assert "3 retired as covered filed again in 14 days" in res.summary
    assert "1 retired as passing filed again in 14 days" in res.summary
    assert row["facts_retired"] == 9 and row["facts_current"] == 7     # nothing else moved


def test_no_returns_are_zeros_and_not_in_the_summary(tmp_path):
    res = measure.run(_ctx(tmp_path, _vault(tmp_path)))
    [row] = _rows(tmp_path)
    assert row["returned_covered"] == 0 and row["returned_passing"] == 0
    assert "filed again" not in res.summary


def test_returns_are_read_from_the_jobs_vault(tmp_path, monkeypatch):
    """Not from the vault the tools are configured on."""
    from alfie_agent.tools import vault as vault_tools
    elsewhere = _vault(tmp_path / "other")
    _fact_file(elsewhere, "Lisa", "state", [
        _gone(1, "Lisa waved.", "not_durable", ["2026-12-15T00:00:00+00:00"])])
    monkeypatch.setattr(vault_tools, "_VAULT", elsewhere)
    measure.run(_ctx(tmp_path, _vault(tmp_path)))
    [row] = _rows(tmp_path)
    assert row["returned_passing"] == 0


def test_near_duplicates_names_the_pairs():
    texts = ["Lisa is located in the media room.", "Lisa plays the piano.",
             "Lisa is likely located in or associated with the media room."]
    assert measure.near_duplicates(texts) == [(0, 2)]
    assert measure.near_duplicate_pairs(texts) == 1
