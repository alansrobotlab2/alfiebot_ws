"""Unit tests for the proposal files the night jobs and memory_review share."""
import json

import pytest

from alfie_agent.night_jobs import proposals


def _expire(fact_id="pref-001"):
    return {"kind": "expire", "auto": True, "entity": "Danny", "category": "preference",
            "fact_id": fact_id, "fact": "x", "reason": "restated", "by": "preference/pref-002"}


def test_append_assigns_ids_and_defaults(tmp_path):
    rows = proposals.append(tmp_path, "2026-12-18", [_expire(), _expire("pref-003")])
    assert [r["id"] for r in rows] == ["2026-12-18-001", "2026-12-18-002"]
    assert rows[0]["status"] == "pending" and rows[0]["applied_at"] is None
    more = proposals.append(tmp_path, "2026-12-18", [_expire("pref-004")])
    assert more[0]["id"] == "2026-12-18-003"
    doc = proposals.load(tmp_path, "2026-12-18")
    assert doc["source"] == "night" and len(doc["items"]) == 3


def test_append_nothing_writes_nothing(tmp_path):
    assert proposals.append(tmp_path, "2026-12-18", []) == []
    assert proposals.load(tmp_path, "2026-12-18") is None
    assert proposals.names(tmp_path) == []


def test_update_find_and_filters(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire(), _expire("pref-003")])
    proposals.append(tmp_path, "migrate-2026-12-18",
                     [{"kind": "alias", "auto": False, "alias": "Allen", "canonical": "Alan"}],
                     source="migrate")
    item = proposals.update(tmp_path, "2026-12-18-002", status="approved", note="ok")
    assert item["status"] == "approved"
    assert proposals.find(tmp_path, "2026-12-18-002")[1]["note"] == "ok"
    assert proposals.find(tmp_path, "migrate-2026-12-18-001")[0] == "migrate-2026-12-18"
    assert proposals.find(tmp_path, "2026-12-18-009") is None
    assert proposals.update(tmp_path, "2026-12-19-001", status="approved") is None
    pending = proposals.all_items(tmp_path, status="pending")
    assert {i["id"] for _, i in pending} == {"2026-12-18-001", "migrate-2026-12-18-001"}
    assert len(proposals.all_items(tmp_path, kind="alias")) == 1
    with pytest.raises(ValueError):
        proposals.update(tmp_path, "2026-12-18-001", status="done")


def test_corrupt_file_is_never_written_over(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire()])
    path = proposals.directory(tmp_path) / "2026-12-18.json"
    path.write_text("{ not json")
    with pytest.raises(proposals.Corrupt):
        proposals.append(tmp_path, "2026-12-18", [_expire("pref-005")])
    with pytest.raises(proposals.Corrupt):
        proposals.update(tmp_path, "2026-12-18-001", status="approved")
    assert path.read_text() == "{ not json"
    assert proposals.corrupt(tmp_path) == ["2026-12-18"]
    assert proposals.all_items(tmp_path) == []          # skipped, not raised


def test_file_is_plain_json(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire()])
    doc = json.loads((proposals.directory(tmp_path) / "2026-12-18.json").read_text())
    assert doc["name"] == "2026-12-18" and doc["items"][0]["kind"] == "expire"


def test_set_status_only_changes_items_still_as_expected(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire(), _expire("pref-003")])
    proposals.update(tmp_path, "2026-12-18-002", status="applied")
    changed, moved_on = proposals.set_status(
        tmp_path, ["2026-12-18-001", "2026-12-18-002", "2026-12-18-009", "2026-12-20-001"],
        "approved", "pending", reviewed_at="now")
    assert changed == ["2026-12-18-001"]
    assert moved_on == {"2026-12-18-002": "applied", "2026-12-18-009": "gone",
                        "2026-12-20-001": "gone"}
    assert proposals.find(tmp_path, "2026-12-18-001")[1]["reviewed_at"] == "now"
    assert proposals.find(tmp_path, "2026-12-18-002")[1]["status"] == "applied"


def test_transaction_writes_changes_and_holds_the_lock(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire()])
    with proposals.transaction(tmp_path, "2026-12-18") as doc:
        doc["items"][0]["status"] = "applied"
    assert proposals.find(tmp_path, "2026-12-18-001")[1]["status"] == "applied"
    with proposals.transaction(tmp_path, "2026-12-19") as doc:
        assert doc is None
    with pytest.raises(RuntimeError):
        with proposals.transaction(tmp_path, "2026-12-18") as doc:
            doc["items"][0]["status"] = "undone"
            raise RuntimeError("the change failed")
    assert proposals.find(tmp_path, "2026-12-18-001")[1]["status"] == "applied"


def test_add_items_inside_a_transaction_numbers_on(tmp_path):
    proposals.append(tmp_path, "2026-12-18", [_expire()])
    with proposals.transaction(tmp_path, "2026-12-18") as doc:
        doc["items"][0]["status"] = "rejected"
        new, = proposals.add_items(doc, "2026-12-18", [
            {"kind": "merge", "auto": True, "entity": "Danny", "text": "y"}])
    assert new["id"] == "2026-12-18-002" and new["status"] == "pending"
    doc = proposals.load(tmp_path, "2026-12-18")
    assert [(i["id"], i["status"]) for i in doc["items"]] == [
        ("2026-12-18-001", "rejected"), ("2026-12-18-002", "pending")]
    assert "merge" in proposals.KINDS
