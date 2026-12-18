"""night_store: the state dir's names and the ways its files are read and written."""
import json
import os
import stat

import pytest

from alfie_agent import night_store as store


# --- write_atomic -------------------------------------------------------------------

def test_write_atomic_replaces_the_file_and_leaves_no_temp(tmp_path):
    path = tmp_path / "state.json"
    store.write_atomic(path, "one")
    store.write_atomic(path, "two")
    assert path.read_text() == "two"
    assert [p.name for p in tmp_path.iterdir()] == ["state.json"]


def test_a_failed_rename_keeps_the_old_file(tmp_path, monkeypatch):
    path = tmp_path / "measure.jsonl"
    path.write_text('{"night": "a"}\n')

    def boom(*a, **k):
        raise OSError("disk full")
    monkeypatch.setattr(store.os, "replace", boom)
    with pytest.raises(OSError):
        store.write_atomic(path, '{"night": "b"}\n')
    assert path.read_text() == '{"night": "a"}\n'
    assert [p.name for p in tmp_path.iterdir()] == ["measure.jsonl"]


def test_a_replaced_file_keeps_its_permissions_and_a_new_one_is_private(tmp_path):
    shared = tmp_path / "proposal.json"
    shared.write_text("{}")
    os.chmod(shared, 0o664)
    store.write_atomic(shared, "{}\n")
    assert stat.S_IMODE(shared.stat().st_mode) == 0o664
    new = tmp_path / "state.json"
    store.write_atomic(new, "{}")
    assert stat.S_IMODE(new.stat().st_mode) == 0o600


# --- JSONL --------------------------------------------------------------------------

def test_read_jsonl_gives_rows_and_the_lines_that_are_not_rows(tmp_path):
    path = tmp_path / "runs.jsonl"
    path.write_text('{"a": 1}\n\n[1, 2]\n{"b": 2}\n{"c": \n')
    rows, bad = store.read_jsonl(path)
    assert rows == [{"a": 1}, {"b": 2}]
    assert bad == [3, 5]


def test_read_jsonl_of_a_missing_file_is_empty(tmp_path):
    assert store.read_jsonl(tmp_path / "nothing.jsonl") == ([], [])


def test_read_jsonl_tail_reads_only_the_last_lines(tmp_path):
    path = tmp_path / "runs.jsonl"
    path.write_text("not json\n" + "".join(json.dumps({"n": i}) + "\n" for i in range(5)))
    rows, bad = store.read_jsonl(path, tail=3)
    assert rows == [{"n": 2}, {"n": 3}, {"n": 4}] and bad == []
    rows, bad = store.read_jsonl(path, tail=10)
    assert len(rows) == 5 and bad == [1]


def test_append_jsonl_does_not_join_a_torn_line(tmp_path):
    path = tmp_path / "sub" / "applied.jsonl"
    store.append_jsonl(path, {"n": 1})
    with open(path, "a") as f:
        f.write('{"n": ')                      # a power cut mid-row
    store.append_jsonl(path, {"n": "é"})
    rows, bad = store.read_jsonl(path)
    assert rows == [{"n": 1}, {"n": "é"}] and bad == [2]
    assert "é" in path.read_text(encoding="utf-8")


def test_rewrite_jsonl(tmp_path):
    path = tmp_path / "new" / "measure.jsonl"
    store.rewrite_jsonl(path, [{"a": 1}, {"b": "é"}])
    assert store.read_jsonl(path) == ([{"a": 1}, {"b": "é"}], [])


# --- snapshots ----------------------------------------------------------------------

def _snap(state, name, fact=True):
    d = state / "snapshots" / name
    (d / "facts" / "Alan").mkdir(parents=True)
    if fact:
        (d / "facts" / "Alan" / "Alan-general.md").write_text("---\n---\n")
    return d


def test_snapshots_are_this_scheme_only_oldest_first(tmp_path):
    for name in ("2026-12-18.0412", "2026-12-17", "2026-12-18", ".2026-12-18.tmp",
                 "2026-12-18.old", "notes"):
        _snap(tmp_path, name)
    assert [p.name for p in store.snapshots(tmp_path)] == [
        "2026-12-17", "2026-12-18", "2026-12-18.0412"]
    assert [p.name for p in store.snapshots(tmp_path, "2026-12-18")] == [
        "2026-12-18", "2026-12-18.0412"]
    assert store.snapshot_night("2026-12-18.0412") == "2026-12-18"
    assert store.snapshot_night("2026-12-18.old") is None


def test_night_snapshot_is_the_latest_with_fact_files(tmp_path):
    assert store.night_snapshot(tmp_path, "2026-12-18") is None
    _snap(tmp_path, "2026-12-17")
    assert store.night_snapshot(tmp_path, "2026-12-18") is None
    _snap(tmp_path, "2026-12-18")
    _snap(tmp_path, "2026-12-18.0300", fact=False)
    assert store.night_snapshot(tmp_path, "2026-12-18").name == "2026-12-18"
    _snap(tmp_path, "2026-12-18.0412")
    assert store.night_snapshot(tmp_path, "2026-12-18").name == "2026-12-18.0412"
    # A name outside the scheme is not this night's restore point.
    _snap(tmp_path, "2026-12-18.zzzz")
    assert store.night_snapshot(tmp_path, "2026-12-18").name == "2026-12-18.0412"


# --- the fact tree before it is read --------------------------------------------------

def test_no_facts_yet(tmp_path):
    tree = tmp_path / "memory" / "facts"
    assert "missing" in store.no_facts_yet(tree)
    (tree / "Alan").mkdir(parents=True)
    (tree / "notes.md").write_text("not a folder's file")
    assert "holds no fact files" in store.no_facts_yet(tree)
    (tree / "Alan" / "Alan-general.md").write_text("anything: a reader decides")
    assert store.no_facts_yet(tree) == ""


def test_a_tree_that_cannot_be_listed_is_not_empty(tmp_path, monkeypatch):
    tree = tmp_path / "facts"
    tree.mkdir()

    def denied(self):
        raise PermissionError("denied")
    monkeypatch.setattr(type(tree), "iterdir", denied)
    assert store.no_facts_yet(tree) == ""
    file_tree = tmp_path / "file"
    file_tree.write_text("x")
    assert store.no_facts_yet(file_tree) == ""


# --- turning a job back on ----------------------------------------------------------

def test_enable_requests(tmp_path):
    assert store.enable_requests(tmp_path / "none") == []
    path = store.request_enable(tmp_path, "digest")
    store.request_enable(tmp_path, "consolidate")
    assert path.name == "enable-digest"
    assert [j for j, _ in store.enable_requests(tmp_path)] == ["consolidate", "digest"]
    with pytest.raises(ValueError):
        store.request_enable(tmp_path, "../state.json")
    with pytest.raises(ValueError):
        store.request_enable(tmp_path, "")


def test_the_settings_and_the_default_state_dir_are_one():
    from alfie_agent import night_wiring, review
    assert night_wiring.NIGHT_PARAMS is store.NIGHT_PARAMS
    assert store.NIGHT_PARAMS["night_state_dir"] == store.DEFAULT_STATE_DIR
    assert review.DEFAULT_STATE_DIR == store.DEFAULT_STATE_DIR


def test_the_unattended_settings_are_declared_with_their_defaults():
    p = store.NIGHT_PARAMS
    assert p["night_verify_max_requests"] == 300
    assert (p["night_auto_per_entity"], p["night_auto_per_night"]) == (20, 60)
    assert p["night_auto_max_share"] == 0.5
    assert (p["night_regret_days"], p["night_regret_min"], p["night_regret_share"]) == (14, 3, 0.1)
    # agent_node declares each key from its default: a ROS type per value.
    assert all(isinstance(v, (bool, int, float, str)) for v in p.values())
