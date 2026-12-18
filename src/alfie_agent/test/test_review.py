"""Unit tests for memory_review (alfie_agent/review.py): it reads the vault, never writes it."""
import hashlib
import json
import os
import re
import subprocess
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from alfie_agent import night, review
from alfie_agent.night_jobs import apply, proposals
from alfie_agent.tools import facts, vault

NOW = "2026-12-01T10:00:00+00:00"
PKG = Path(__file__).resolve().parents[1]


def _fact(fid, text, **extra):
    return {"id": fid, "fact": text, "confidence": 0.8, "created_at": NOW,
            "provenance": "ALFIE_VOICE", "expired_at": None, "invalid_at": None, **extra}


def _write(vault, entity, category, rows):
    d = vault / "memory" / "facts" / entity
    d.mkdir(parents=True, exist_ok=True)
    (d / f"{entity}-{category}.md").write_text(
        facts.render_fact_file(entity, category, rows, NOW), encoding="utf-8")


@pytest.fixture
def world(tmp_path, monkeypatch):
    """A small vault shaped like the real one on 2026-12-17, and an empty state dir."""
    monkeypatch.setenv("COLUMNS", "100")
    monkeypatch.delenv("NO_COLOR", raising=False)
    vault = tmp_path / "vault"
    _write(vault, "Alan", "preference", [_fact("pref-001", "Alan likes Diet Coke."),
                                         _fact("pref-002", "Alan likes robots.")])
    _write(vault, "UserAlan", "general", [_fact("fact-001", "Fountains go off at 9:30 PM.")])
    _write(vault, "User", "general", [_fact("fact-001", "The user built Alfie."),
                                      _fact("fact-002", "The user has a sister."),
                                      _fact("fact-003", "The user drinks tea.")])
    _write(vault, "he", "state", [_fact("stat-001", "He does not tumble.")])
    _write(vault, "Someone", "event", [_fact("evnt-001", "Someone said thirty heads.")])
    _write(vault, "Someone", "general", [_fact("fact-001", "Someone did not wash their stuff."),
                                         _fact("fact-002", "Already gone.",
                                               expired_at=NOW, expired_reason="test")])
    _write(vault, "Danny", "preference", [_fact("pref-001", "Danny likes dinosaurs."),
                                          _fact("pref-002", "Danny likes trains.")])
    _write(vault, "danny", "general", [_fact("fact-001", "Danny is seven.")])
    _write(vault, "Allen", "general", [_fact("fact-001", "Allen builds robots.")])
    _write(vault, "UserBob", "general", [_fact("fact-001", "Bob called.")])
    _write(vault, "Old", "general", [_fact("fact-001", "Moved away.", expired_at=NOW,
                                           expired_reason="moved to Alan")])
    (vault / "memory" / "facts" / "Old" / ".moved").write_text("Alan\n")
    (vault / "memory" / "entities.yaml").write_text(
        "entities:\n  Alan:\n    kind: person\n    aliases: [Allen]\n", encoding="utf-8")
    (vault / "alfie").mkdir()
    (vault / "alfie" / "MEMORY.md").write_text("- Alan likes Diet Coke.\n", encoding="utf-8")
    state = tmp_path / "state"
    state.mkdir()

    def run(*argv, answer=None):
        if answer is not None:
            monkeypatch.setattr(review, "_input", lambda prompt: answer)
        return review.main(["--vault", str(vault), "--state-dir", str(state), *argv])
    return {"vault": vault, "state": state, "run": run}


def _snapshot(root):
    """Every file under ``root`` with its bytes' hash and mtime."""
    out = {}
    for p in sorted(Path(root).rglob("*")):
        if p.is_file():
            out[str(p.relative_to(root))] = (hashlib.sha256(p.read_bytes()).hexdigest(),
                                             p.stat().st_mtime_ns)
    return out


def _today():
    return f"migrate-{datetime.now().astimezone().date().isoformat()}"


def _items(state, name=None):
    return [i for n, i in proposals.all_items(state) if name is None or n == name]


def _night_file(state, n=3, name="2026-12-18"):
    rows = [{"kind": "expire", "auto": True, "entity": "Danny", "category": "preference",
             "fact_id": "pref-001", "fact": "Danny likes dinosaurs.", "reason": "restated",
             "by": "preference/pref-002", "by_fact": "Danny likes trains."}
            for _ in range(n)]
    return proposals.append(state, name, rows)


# --- migrate -------------------------------------------------------------------

def test_migrate_dry_run_writes_nothing(world, capsys):
    assert world["run"]("migrate", "--dry-run") == 0
    out = capsys.readouterr().out
    assert "Dry run" in out and "nothing written" in out
    assert proposals.names(world["state"]) == []
    assert "User  3 facts" in out and "--user-to Alan" in out


def test_migrate_proposes_the_cleanup(world, capsys):
    assert world["run"]("migrate") == 0
    doc = proposals.load(world["state"], _today())
    assert doc["source"] == "migrate"
    items = doc["items"]
    assert all(i["auto"] is False and i["status"] == "pending" for i in items)
    expire = sorted((i["entity"], i["category"], i["fact_id"]) for i in items
                    if i["kind"] == "expire")
    # The retired Someone fact is not proposed again.
    assert expire == [("Someone", "event", "evnt-001"), ("Someone", "general", "fact-001"),
                      ("he", "state", "stat-001")]
    assert all(i["reason"] == "placeholder" for i in items if i["kind"] == "expire")
    moves = {i["src"]: (i["dst"], i["reason"], i["fact_ids"]) for i in items
             if i["kind"] == "move_facts"}
    assert moves == {"UserAlan": ("Alan", "user_folder", ["general/fact-001"]),
                     "Allen": ("Alan", "alias", ["general/fact-001"]),
                     "danny": ("Danny", "case", ["general/fact-001"])}
    out = capsys.readouterr().out
    assert "UserBob: no known entity" in out
    assert "Already moved, left alone: Old" in out


def test_migrate_refuses_a_second_file_while_one_is_pending(world, capsys):
    world["run"]("migrate")
    before = _snapshot(world["state"])
    assert world["run"]("migrate") == 1
    assert "still has 6 pending items" in capsys.readouterr().err
    assert _snapshot(world["state"]) == before


def test_user_to_adds_one_item_and_only_once(world, capsys):
    world["run"]("migrate")
    assert world["run"]("migrate", "--user-to", "alan") == 0
    added = _items(world["state"])[-1]
    assert added["kind"] == "move_facts" and added["src"] == "User" and added["dst"] == "Alan"
    assert added["auto"] is False and added["reason"] == "user_unsorted"
    assert added["fact_ids"] == ["general/fact-001", "general/fact-002", "general/fact-003"]
    assert world["run"]("migrate", "--user-to", "Alan") == 1
    assert "already proposed" in capsys.readouterr().err
    assert world["run"]("migrate", "--user-to", "Nobodyknown") == 1
    assert "Nobody called" in capsys.readouterr().err
    assert world["run"]("migrate", "--user-to", "he") == 1
    assert len(_items(world["state"])) == 7


def test_migrate_rerun_leaves_out_what_was_decided(world, capsys):
    world["run"]("migrate")
    assert world["run"]("reject", "--file", _today(), "--yes") == 0
    capsys.readouterr()
    assert world["run"]("migrate") == 0
    assert "Nothing to propose" in capsys.readouterr().out
    assert len(_items(world["state"])) == 6


def test_migrate_leaves_out_what_a_night_file_holds(world, capsys):
    """A night pass proposes the same retirements; a no there is a no here."""
    night = [{"kind": "expire", "auto": False, "entity": "Someone", "category": cat,
              "fact_id": fid, "fact": text, "reason": "not_durable"}
             for cat, fid, text in (("event", "evnt-001", "Someone said thirty heads."),
                                    ("general", "fact-001", "Someone did not wash their stuff."))]
    rows = proposals.append(world["state"], "2026-12-17", night)
    proposals.update(world["state"], rows[0]["id"], status="rejected")
    assert world["run"]("migrate") == 0
    out = capsys.readouterr().out
    assert "Left out, decided before: 1 item." in out
    assert "Left out, already waiting for you in a night pass's file: 1 item." in out
    mine = [i for i in _items(world["state"]) if i["id"].startswith("migrate-")]
    assert mine and not [i for i in mine if i.get("entity") == "Someone"]


def test_migrate_skips_folders_already_moved(world):
    world["run"]("migrate")
    assert not any(i.get("src") == "Old" or i.get("entity") == "Old"
                   for i in _items(world["state"]))


def test_migrate_refuses_when_a_migrate_file_is_corrupt(world, capsys):
    d = proposals.directory(world["state"])
    d.mkdir()
    (d / "migrate-2026-12-01.json").write_text("{not json")
    assert world["run"]("migrate") == 1
    assert "cannot be read" in capsys.readouterr().err
    assert (d / "migrate-2026-12-01.json").read_text() == "{not json"
    assert proposals.names(world["state"]) == ["migrate-2026-12-01"]


# --- list ----------------------------------------------------------------------

def test_list_groups_pending_and_counts(world, capsys):
    world["run"]("migrate")
    _night_file(world["state"], 2)
    proposals.update(world["state"], "2026-12-18-002", status="applied")
    capsys.readouterr()
    assert world["run"]("list", "--wide") == 0
    out = capsys.readouterr().out
    assert "2026-12-18-001  retire   Danny preference/pref-001" in out
    assert 'restated by pref-002 "…trains."' in out
    # As an item of its own: on 2026-12-18 the migrate file's ids hold the
    # same digits ("migrate-2026-12-18-002"), which made this fail that day.
    assert not re.search(r"(?m)^\s*2026-12-18-002\b", out)
    assert "UserAlan -> Alan" in out
    assert "By status: pending 7, applied 1" in out
    assert "memory_review show <id>" in out


def test_list_filters_and_all(world, capsys):
    world["run"]("migrate")
    _night_file(world["state"], 2)
    proposals.update(world["state"], "2026-12-18-002", status="applied")
    capsys.readouterr()
    assert world["run"]("list", "--kind", "move", "--entity", "alan") == 0
    out = capsys.readouterr().out
    assert "UserAlan -> Alan" in out and "Allen -> Alan" in out and "retire" not in out
    assert world["run"]("list", "--all", "--file", "2026-12-18") == 0
    out = capsys.readouterr().out
    assert "applied" in out and "2026-12-18-002" in out
    assert world["run"]("list", "--entity", "Nobody") == 1
    assert world["run"]("list", "--kind", "bogus") == 2


def test_list_with_no_proposals(world, capsys):
    assert world["run"]("list") == 1
    assert "No proposals yet" in capsys.readouterr().out


def test_list_stays_within_the_terminal_with_200_items(world, capsys, monkeypatch):
    monkeypatch.setenv("COLUMNS", "80")
    long = "Danny's favourite dinosaur is a Rontosaurus, which he saw in a big book " * 3
    rows = [{"kind": "expire", "auto": True, "entity": f"Person{i % 7}",
             "category": "preference", "fact_id": f"pref-{i:03d}", "fact": long,
             "reason": "restated", "by": "general/fact-001", "by_fact": long}
            for i in range(200)]
    proposals.append(world["state"], "2026-12-18", rows)
    assert world["run"]("list") == 0
    lines = capsys.readouterr().out.splitlines()
    item_lines = [ln for ln in lines if ln.startswith("  2026-12-18-")]
    assert len(item_lines) == 200
    assert max(len(ln) for ln in item_lines) <= 80
    assert all("…" in ln for ln in item_lines)
    # Grouped: each entity's items sit together.
    order = [ln.split()[2] for ln in item_lines]
    assert order == sorted(order, key=str.casefold)
    assert world["run"]("list", "--wide") == 0
    assert max(len(ln) for ln in capsys.readouterr().out.splitlines()) > 300


def test_no_colour_when_not_a_terminal(world, capsys):
    world["run"]("migrate")
    world["run"]("list")
    assert "\033[" not in capsys.readouterr().out


# --- show ----------------------------------------------------------------------

def test_show_an_item_still_as_proposed(world, capsys):
    world["run"]("migrate")
    capsys.readouterr()
    he = next(i for i in _items(world["state"]) if i.get("entity") == "he")
    assert world["run"]("show", he["id"]) == 0
    out = capsys.readouterr().out
    assert "He does not tumble." in out and "active, text unchanged" in out
    assert "Still as proposed." in out and f"approve {he['id']}" in out


def test_show_says_when_a_fact_went_stale(world, capsys):
    _night_file(world["state"], 1)
    _write(world["vault"], "Danny", "preference",
           [_fact("pref-001", "Danny likes big dinosaurs."),
            _fact("pref-002", "Danny likes trains.", expired_at=NOW, expired_reason="x")])
    assert world["run"]("show", "001") == 0
    out = capsys.readouterr().out
    assert 'text changed since: now "Danny likes big dinosaurs."' in out
    assert "pref-002 (the one kept): retired" in out
    assert "Gone stale" in out


def test_show_a_move_lists_its_facts(world, capsys):
    world["run"]("migrate", "--user-to", "Alan")
    capsys.readouterr()
    item = next(i for i in _items(world["state"]) if i.get("src") == "User")
    assert world["run"]("show", item["id"]) == 0
    out = capsys.readouterr().out
    assert "move 3 facts from User to Alan" in out
    assert '"The user has a sister."' in out and "Alan: exists, 2 active facts" in out


def test_show_unknown_and_ambiguous_ids(world, capsys):
    _night_file(world["state"], 1, "2026-12-18")
    _night_file(world["state"], 1, "2026-12-19")
    assert world["run"]("show", "001") == 2
    err = capsys.readouterr().err
    assert "ambiguous" in err and "2026-12-18-001" in err and "2026-12-19-001" in err
    assert world["run"]("show", "042") == 1
    assert world["run"]("show", "19-001") == 0


# --- approve / reject / undo ---------------------------------------------------

def test_approve_by_id_and_suffix(world, capsys):
    _night_file(world["state"], 3)
    assert world["run"]("approve", "2026-12-18-001", "-002") == 0
    out = capsys.readouterr().out
    assert "Approved 2 items." in out and review.RUN_NOW in out
    status = [i["status"] for i in _items(world["state"])]
    assert status == ["approved", "approved", "pending"]
    assert _items(world["state"])[0]["reviewed_at"]


def test_suffix_resolves_to_the_one_pending_file(world, capsys):
    _night_file(world["state"], 1, "2026-12-18")
    _night_file(world["state"], 1, "2026-12-19")
    proposals.update(world["state"], "2026-12-18-001", status="applied")
    assert world["run"]("approve", "001") == 0
    assert proposals.find(world["state"], "2026-12-19-001")[1]["status"] == "approved"


def test_ambiguous_id_changes_nothing(world, capsys):
    _night_file(world["state"], 1, "2026-12-18")
    _night_file(world["state"], 1, "2026-12-19")
    assert world["run"]("approve", "001") == 2
    assert "could be: 2026-12-18-001, 2026-12-19-001" in capsys.readouterr().err
    assert {i["status"] for i in _items(world["state"])} == {"pending"}


def test_a_bad_id_among_good_ones_changes_nothing(world, capsys):
    _night_file(world["state"], 2)
    assert world["run"]("approve", "001", "077") == 1
    assert {i["status"] for i in _items(world["state"])} == {"pending"}


def test_approve_skips_what_is_not_pending(world, capsys):
    _night_file(world["state"], 3)
    proposals.update(world["state"], "2026-12-18-002", status="applied")
    proposals.update(world["state"], "2026-12-18-003", status="rejected")
    assert world["run"]("approve", "--file", "2026-12-18", "--yes") == 0
    out = capsys.readouterr().out
    assert "Approved 1 item. Skipped 2: 1 applied, 1 rejected." in out
    assert [i["status"] for i in _items(world["state"])] == ["approved", "applied", "rejected"]
    assert world["run"]("approve", "002") == 1
    assert "Nothing to approve: 1 applied" in capsys.readouterr().out


def test_bulk_approve_asks_first(world, capsys):
    world["run"]("migrate")
    capsys.readouterr()
    assert world["run"]("approve", "--entity", "Someone", answer="n") == 1
    out = capsys.readouterr().out
    assert "This would approve 2 items" in out and "Nothing changed" in out
    assert {i["status"] for i in _items(world["state"])} == {"pending"}
    assert world["run"]("approve", "--entity", "Someone", answer="y") == 0
    assert sum(i["status"] == "approved" for i in _items(world["state"])) == 2


def test_bulk_approve_without_a_terminal_is_a_no(world, capsys, monkeypatch):
    world["run"]("migrate")

    def eof(prompt):
        raise EOFError
    monkeypatch.setattr(review, "_input", eof)
    assert world["run"]("approve", "--file", _today()) == 1
    assert {i["status"] for i in _items(world["state"])} == {"pending"}


def test_reject_narrowed_by_kind_and_reason(world, capsys):
    world["run"]("migrate")
    assert world["run"]("reject", "--file", _today(), "--kind", "retire",
                        "--reason", "placeholder", "--yes") == 0
    items = _items(world["state"])
    assert all(i["status"] == ("rejected" if i["kind"] == "expire" else "pending")
               for i in items)
    assert "vault is not touched" in capsys.readouterr().out


def test_status_set_only_when_still_as_read(world):
    """The apply job may have moved an item on between this command's read and write."""
    rows = _night_file(world["state"], 2)
    proposals.update(world["state"], rows[1]["id"], status="applied")
    changed, moved_on = review._set_status(
        world["state"], [("2026-12-18", r) for r in rows], "pending", "approved")
    assert changed == ["2026-12-18-001"] and moved_on == {"2026-12-18-002": "applied"}
    assert proposals.find(world["state"], "2026-12-18-002")[1]["status"] == "applied"


def test_undo_only_applied_items(world, capsys):
    _night_file(world["state"], 3)
    proposals.update(world["state"], "2026-12-18-001", status="applied")
    proposals.update(world["state"], "2026-12-18-002", status="applied")
    assert world["run"]("undo", "001", "003") == 0
    out = capsys.readouterr().out
    assert "Undo requested for 1 item. Skipped 1: 1 pending." in out and review.RUN_NOW in out
    assert [i["status"] for i in _items(world["state"])] == [
        "undo_requested", "applied", "pending"]
    assert world["run"]("undo", "--file", "2026-12-18", "--yes") == 0
    assert _items(world["state"])[1]["status"] == "undo_requested"


def test_usage_errors(world, capsys):
    assert world["run"]() == 2
    assert world["run"]("approve") == 2
    assert world["run"]("approve", "001", "--file", "x") == 2
    assert world["run"]("approve", "--entity", "Danny", "--kind", "nonsense") == 2
    assert world["run"]("undo", "--entity", "Danny") == 2


def test_corrupt_file_is_named_and_never_written(world, capsys):
    _night_file(world["state"], 2)
    bad = proposals.directory(world["state"]) / "2026-12-17.json"
    bad.write_text('{"items": [trunc')
    before = bad.read_bytes()
    assert world["run"]("list") == 1
    out = capsys.readouterr()
    assert "2026-12-18-001" in out.out and "2026-12-17.json cannot be read" in out.err
    assert world["run"]("approve", "--file", "2026-12-17", "--yes") == 1
    assert world["run"]("approve", "2026-12-17-001") == 1
    assert world["run"]("status") == 1
    assert bad.read_bytes() == before


# --- status --------------------------------------------------------------------

def test_status_before_any_pass(world, capsys):
    assert world["run"]("status") == 0
    out = capsys.readouterr().out
    assert "No night pass has run yet" in out and "Proposals: none yet." in out


def test_status_of_the_last_pass(world, capsys):
    state = world["state"]
    (state / "state.json").write_text(json.dumps({
        "pass": {"night": "2026-12-18", "started": "2026-12-18T01:20:00-08:00", "done": [],
                 "finished": True, "paused_at": None},
        "jobs": {"housekeeping": {"failures": 0, "disabled": False},
                 "consolidate": {"failures": 3, "disabled": True},
                 "digest": {"failures": 1, "disabled": False}}}))
    rows = [{"t": "x", "night": "2026-12-17", "job": "measure", "status": "failed",
             "summary": "old night", "error": ""},
            {"t": "x", "night": "2026-12-18", "job": "housekeeping", "status": "ok",
             "summary": "snapshot 2026-12-18; search answered", "error": ""},
            {"t": "x", "night": "2026-12-18", "job": "digest", "status": "failed",
             "summary": "", "error": "boom"}]
    (state / "runs.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows) + "{bad\n")
    (state / "overnight.json").write_text(json.dumps({"night": "2026-12-18",
                                                      "line": "retired 2 facts"}))
    _night_file(state, 2)
    before = _snapshot(state)
    assert world["run"]("status") == 0
    out = capsys.readouterr().out
    assert "Last night pass: 2026-12-18" in out and "finished" in out
    assert "housekeeping  ok" in out and "snapshot 2026-12-18" in out
    assert "digest        failed" in out and "boom" in out
    assert "old night" not in out
    assert "Disabled: consolidate" in out and "memory_review enable <job>" in out
    assert "digest: 1 failure in a row" in out
    assert "retired 2 facts" in out and "1 line did not parse" in out
    assert "Proposals: pending 2" in out
    assert _snapshot(state) == before


def test_status_leaves_a_corrupt_state_file_where_it_is(world, capsys):
    path = world["state"] / "state.json"
    path.write_text("{oops")
    assert world["run"]("status") == 1
    assert "state.json cannot be read" in capsys.readouterr().err
    assert path.read_text() == "{oops"
    assert [p.name for p in world["state"].iterdir()] == ["state.json"]


# --- the one rule --------------------------------------------------------------

def test_vault_is_byte_for_byte_unchanged_after_every_command(world, capsys):
    before = _snapshot(world["vault"])
    run = world["run"]
    run("migrate", "--dry-run")
    run("migrate")
    run("migrate", "--user-to", "Alan")
    _night_file(world["state"], 2)
    run("list")
    run("list", "--all", "--wide")
    for item in _items(world["state"]):
        run("show", item["id"])
    run("approve", "2026-12-18-001")
    run("approve", "--entity", "Someone", "--yes")
    run("reject", "2026-12-18-002")
    proposals.update(world["state"], "2026-12-18-001", status="applied")
    run("undo", "2026-12-18-001")
    run("undo", "--file", _today(), "--yes")
    run("status")
    run("enable", "consolidate")
    assert _snapshot(world["vault"]) == before
    assert not (world["vault"] / "memory" / "audit").exists()


def test_runs_from_a_plain_shell_without_ros(tmp_path):
    env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": str(tmp_path),
           "PYTHONPATH": str(PKG)}
    code = ("import sys, runpy; sys.argv = ['memory_review', '--state-dir', sys.argv[1], "
            "'status']\n"
            "try:\n    runpy.run_module('alfie_agent.review', run_name='__main__')\n"
            "except SystemExit as e:\n    rc = e.code\n"
            "ros = ('rclpy', 'rosidl_runtime_py')\n"
            "assert not [m for m in sys.modules if m.split('.')[0] in ros]\n"
            "sys.exit(rc)\n")
    res = subprocess.run([sys.executable, "-c", code, str(tmp_path / "state")], env=env,
                         capture_output=True, text=True, timeout=60)
    assert res.returncode == 0, res.stderr
    assert "No night pass has run yet" in res.stdout


def test_migrate_proposes_no_move_into_the_folder_itself(tmp_path, capsys):
    """Facts in danny/, Danny declared, no Danny/ folder: the folder lookup finds
    danny/ for "Danny", so a move danny -> Danny would be refused on every pass
    (code review 2026-12-18)."""
    vault = tmp_path / "vault"
    _write(vault, "danny", "general", [_fact("fact-001", "Danny is seven.")])
    (vault / "memory" / "entities.yaml").write_text(
        "entities:\n  Danny:\n    kind: person\n", encoding="utf-8")
    state = tmp_path / "state"
    assert review.main(["--vault", str(vault), "--state-dir", str(state), "migrate"]) == 0
    assert "Nothing to propose." in capsys.readouterr().out
    assert proposals.names(state) == []
    assert facts.move_facts("danny", "Danny")["error"] == "not a destination"


def test_show_says_when_apply_cannot_tell_the_file(world, capsys):
    _night_file(world["state"], 1)
    folder = world["vault"] / "memory" / "facts" / "Danny"
    (folder / "Danny-preference.md").rename(folder / "Danny-prefs.md")
    assert world["run"]("show", "001") == 0
    out = capsys.readouterr().out
    assert "cannot be read as the apply job reads it: preference facts are in " \
           "Danny-prefs.md, not Danny-preference.md" in out
    assert "Gone stale" in out


def test_show_gives_the_apply_jobs_own_reason(world, capsys):
    """A check of its own said "Still as proposed." for an item apply refuses:
    superseded by a fact that is not newer."""
    rows = [{"kind": "expire", "auto": False, "entity": "Danny", "category": "preference",
             "fact_id": "pref-001", "fact": "Danny likes dinosaurs.", "reason": "superseded",
             "by": "preference/pref-002", "by_fact": "Danny likes trains."}]
    proposals.append(world["state"], "2026-12-18", rows)
    assert world["run"]("show", "001") == 0
    out = capsys.readouterr().out
    assert "active, text unchanged" in out
    assert "Gone stale: the apply job would refuse it now: preference/pref-002 is not newer" in out
    assert "Still as proposed." not in out


def test_show_says_a_partly_stale_move_still_applies(world, capsys):
    world["run"]("migrate", "--user-to", "Alan")
    capsys.readouterr()
    item = next(i for i in _items(world["state"]) if i.get("src") == "User")
    _write(world["vault"], "User", "general", [
        _fact("fact-001", "The user built Alfie."),
        _fact("fact-002", "The user has a sister.", expired_at=NOW, expired_reason="x"),
        _fact("fact-003", "The user drinks tea.")])
    assert world["run"]("show", item["id"]) == 0
    out = capsys.readouterr().out
    assert "Changed since, but the apply job would still carry it out" in out


def test_without_vault_review_uses_the_one_the_agent_records(world, capsys):
    state = world["state"]
    (state / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {}, "vault": str(world["vault"])}))
    _night_file(state, 1)
    assert review.main(["--state-dir", str(state), "show", "001"]) == 0
    out = capsys.readouterr().out
    assert "pref-001: active, text unchanged" in out
    assert "not in the vault any more" not in out
    assert review._recorded_vault(state / "nowhere") == review.DEFAULT_VAULT


# --- enable --------------------------------------------------------------------

def test_enable_leaves_a_request_the_runner_carries_out(world, capsys):
    from alfie_agent import night
    state = world["state"]
    (state / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {"consolidate": {"failures": 3, "disabled": True}}}))
    before = (state / "state.json").read_text()
    assert world["run"]("enable", "consolidate") == 0
    assert "turned back on at the start of the next night pass" in capsys.readouterr().out
    assert (state / "state.json").read_text() == before        # the agent's file
    assert (state / "enable-consolidate").exists()
    assert world["run"]("status") == 0
    out = capsys.readouterr().out
    assert "Turned back on at the next pass (memory_review enable): consolidate." in out
    assert "Disabled:" not in out
    ran = []
    runner = night.Runner(state, [night.Job("consolidate", lambda ctx: ran.append(1)
                                            or night.Result())], vault=world["vault"])
    runner.run_pass(force=True)
    assert ran == [1] and not (state / "enable-consolidate").exists()
    assert runner.status()["jobs"]["consolidate"]["failures"] == 0


def test_enable_refuses_an_unknown_job_and_a_job_that_is_on(world, capsys):
    state = world["state"]
    assert world["run"]("enable", "nonesuch") == 2
    assert "one of: housekeeping, measure, consolidate, verify, apply, digest" in \
        capsys.readouterr().err
    (state / "state.json").write_text(json.dumps(
        {"pass": {}, "jobs": {"digest": {"failures": 0, "disabled": False}}}))
    assert world["run"]("enable", "digest") == 1
    assert "not turned off" in capsys.readouterr().out
    assert [p.name for p in state.iterdir()] == ["state.json"]


# --- merges, the second look and what ran with nobody involved -------------------------------

# A made-up person.
ZOE = [_fact("fact-001", "Zoe plays the violin.", created_at="2026-12-01T12:00:00+00:00"),
       _fact("fact-002", "Zoe plays in the school orchestra.",
             created_at="2026-12-02T12:00:00+00:00"),
       _fact("fact-003", "Zoe is in the school orchestra.",
             created_at="2026-12-01T12:00:00+00:00"),
       _fact("fact-004", "Zoe waved at Alfie this morning.",
             created_at="2026-12-03T12:00:00+00:00"),
       _fact("fact-005", "Zoe has 2 cats.", created_at="2026-12-01T12:00:00+00:00"),
       _fact("fact-006", "Zoe has 3 cats.", created_at="2026-12-05T12:00:00+00:00"),
       _fact("fact-007", "Zoe likes tea.", created_at="2026-12-01T12:00:00+00:00"),
       _fact("fact-008", "Zoe likes green tea.", created_at="2026-12-06T12:00:00+00:00")]
MERGED = "Zoe plays the violin in the school orchestra."


def _look(verdict, why="", **extra):
    return {"verdict": verdict, "answer": f"{verdict.upper()} {why}".strip(), "why": why,
            "at": datetime.now().astimezone().isoformat(timespec="seconds"), "tries": 1,
            **extra}


def _retire(fid, reason, by=None, verdict="agree", why="", **extra):
    text = next(f["fact"] for f in ZOE if f["id"] == fid)
    by_fact = next((f["fact"] for f in ZOE if by and f["id"] == by.split("/")[1]), None)
    row = {"kind": "expire", "auto": verdict == "agree", "entity": "Zoe",
           "category": "general", "fact_id": fid, "fact": text, "reason": reason, "by": by,
           "by_fact": by_fact, "basis": "model", **extra}
    if verdict:
        row["verify"] = _look(verdict, why)
    return row


def _merge(**extra):
    return {"kind": "merge", "auto": True, "entity": "Zoe",
            "sources": [{"handle": "general/fact-001", "fact": ZOE[0]["fact"]},
                        {"handle": "general/fact-002", "fact": ZOE[1]["fact"]}],
            "category": "general", "text": MERGED, "reason": "merged", "basis": "verify",
            "from_item": "2026-12-18-005", "note": "", **extra}


def _apply_pass(world, mode="armed"):
    """The agent's apply job, on the test vault (tonight's snapshot faked)."""
    tonight = datetime.now().astimezone().date().isoformat()
    snap = world["state"] / "snapshots" / tonight / "facts" / "Zoe"
    snap.mkdir(parents=True, exist_ok=True)
    (snap / "Zoe-general.md").write_text("---\n---\n")
    vault.configure(world["vault"])
    return apply.run(night.Ctx(vault=world["vault"], state_dir=world["state"], night=tonight,
                               config={"night_consolidate_mode": mode}))


@pytest.fixture
def armed_night(world):
    """An armed pass over: a merge, an agreed restated and not_durable, one the
    second look kept, one it turned into the merge, one with no look yet."""
    _write(world["vault"], "Zoe", "general", ZOE)
    rows = proposals.append(world["state"], "2026-12-18", [
        _merge(),
        _retire("fact-003", "restated", "general/fact-002"),
        _retire("fact-004", "not_durable"),
        _retire("fact-005", "restated", "general/fact-006", "disagree", "the numbers differ",
                status="rejected", decided_by="verify"),
        _retire("fact-001", "restated", "general/fact-002", "merge", status="rejected",
                decided_by="verify"),
        _retire("fact-007", "restated", "general/fact-008", verdict=None)])
    ids = [r["id"] for r in rows]
    proposals.update(world["state"], ids[4], verify=_look("merge", merge_item=ids[0]))
    res = _apply_pass(world)
    assert res.report == "retired 2 facts, merged 1; 1 waits for a second look"
    return {**world, "ids": ids}


def test_list_shows_the_second_look_and_merges(armed_night, capsys):
    ids = armed_night["ids"]
    assert armed_night["run"]("list", "--all", "--wide") == 0
    out = capsys.readouterr().out
    assert f'{ids[0]}  applied         merge    Zoe fact-001 + fact-002 -> "{MERGED}"' in out
    assert "[second look: agrees]" in out
    assert "[second look: keeps both (the numbers differ)]" in out
    assert f"[merged instead: {ids[0]}]" in out
    assert ("By status: pending 1, kept as they are by the second look 1, merged instead 1, "
            "applied 3") in out
    assert "memory_review log" in out


def test_show_a_merge_item(armed_night, capsys):
    ids = armed_night["ids"]
    assert armed_night["run"]("show", ids[0]) == 0
    out = capsys.readouterr().out
    assert "merge 2 facts of Zoe into one (general)" in out
    assert "Source 1:   general/fact-001 (the one the judge wanted retired)" in out
    assert '"Zoe plays in the school orchestra."' in out
    assert f'Merged:     "{MERGED}"' in out
    assert "general/fact-001: retired" in out and "merged (by general/fact-" in out
    assert "The merge guard now: passes it" in out
    assert f"memory_review undo {ids[0]}" in out


def test_show_the_second_looks_answer(armed_night, capsys):
    ids = armed_night["ids"]
    assert armed_night["run"]("show", ids[3]) == 0
    out = capsys.readouterr().out
    assert "Second look: keeps both (the numbers differ)" in out
    assert 'answered: "DISAGREE the numbers differ"' in out
    assert "Decided by: the second look, with nobody involved" in out
    assert armed_night["run"]("show", ids[5]) == 0
    assert "not yet: the second look asks the model" in capsys.readouterr().out


def test_show_a_reason_the_second_look_changed(world, capsys):
    # The second look agreed to retire the fact, but for another reason than
    # the judge's: here after its second question, about the fact alone.
    _write(world["vault"], "Zoe", "general", ZOE)
    rows = proposals.append(world["state"], "2026-12-18", [_retire("fact-004", "not_durable")])
    ids = [r["id"] for r in rows]
    proposals.update(world["state"], ids[0], verify=_look(
        "agree", reason="not_durable", was_reason="restated", was_by="general/fact-002",
        solo_answer="PASSING"))
    assert world["run"]("list", "--all", "--wide") == 0
    assert "[second look: agrees, as not_durable]" in capsys.readouterr().out
    assert world["run"]("show", ids[0]) == 0
    out = capsys.readouterr().out
    assert "Second look: agrees, as not_durable" in out
    assert 'then, asked whether the fact alone is a passing moment: "PASSING"' in out
    assert "the judge had said: restated for general/fact-002" in out


def test_show_a_pending_merge_the_guard_refuses(world, capsys):
    _write(world["vault"], "Zoe", "general", ZOE)
    proposals.append(world["state"], "2026-12-18",
                     [_merge(text="Zoe plays the violin in the big school orchestra.")])
    assert world["run"]("show", "001") == 0
    out = capsys.readouterr().out
    assert "general/fact-001: active, text unchanged" in out
    assert "The merge guard now: refuses it: adds 'big'" in out
    assert "Gone stale: the apply job would refuse it now: the merge guard refuses it" in out


def test_log_lists_what_ran_with_nobody_involved(armed_night, capsys):
    ids = armed_night["ids"]
    assert armed_night["run"]("log") == 0
    out = capsys.readouterr().out
    today = datetime.now().astimezone().date().isoformat()
    assert f"\n{today}\n  Retired:\n    {ids[1]}  Zoe general/fact-003" in out
    assert 'restated; kept general/fact-002 "Zoe plays in the school orchestra."' in out
    assert f"{ids[2]}  Zoe general/fact-004" in out and "not worth keeping" in out
    assert f"  Merged, one fact for two:\n    {ids[0]}  Zoe general/fact-001 + " in out
    assert f'-> "{MERGED}"' in out
    assert f"Kept as they are by the second look:\n    {ids[3]}  Zoe general/fact-005" in out
    assert "turned down: the numbers differ" in out
    assert "memory_review undo <id>" in out
    assert armed_night["run"]("log", "--days", "0") == 2


def test_log_leaves_out_what_is_older_than_the_window(armed_night, capsys):
    journal = armed_night["state"] / apply.APPLIED_FILE
    old = (datetime.now().astimezone() - timedelta(days=9)).isoformat(timespec="seconds")
    rows = [json.loads(ln) for ln in journal.read_text().splitlines()]
    journal.write_text("".join(json.dumps({**r, "t": old}) + "\n" for r in rows))
    for name, item in proposals.all_items(armed_night["state"]):
        if item.get("verify"):
            proposals.update(armed_night["state"], item["id"],
                             verify={**item["verify"], "at": old})
    assert armed_night["run"]("log") == 1
    assert "Nothing was decided" in capsys.readouterr().out
    assert armed_night["run"]("log", "--days", "10") == 0


def test_log_with_nothing_decided(world, capsys):
    assert world["run"]("log") == 1
    assert "Nothing was decided with nobody involved" in capsys.readouterr().out


def test_undo_of_an_applied_merge_end_to_end(armed_night, capsys):
    ids = armed_night["ids"]
    assert armed_night["run"]("undo", ids[0]) == 0
    res = _apply_pass(armed_night)
    assert res.report.startswith("undid 1 change")
    assert proposals.find(armed_night["state"], ids[0])[1]["status"] == "undone"
    active = {f["fact"] for f in facts.rows("Zoe", include_retired=False)}
    assert {ZOE[0]["fact"], ZOE[1]["fact"]} <= active and MERGED not in active
    capsys.readouterr()
    armed_night["run"]("log")
    out = capsys.readouterr().out
    assert f"{ids[0]}  Zoe general/fact-001 + general/fact-002 -> general/fact-" in out
    assert "(undone since)" in out


def test_approve_and_reject_work_on_merge_items(world, capsys):
    _write(world["vault"], "Zoe", "general", ZOE)
    proposals.append(world["state"], "2026-12-18", [_merge(auto=False), _merge()])
    assert world["run"]("approve", "001") == 0 and world["run"]("reject", "002") == 0
    assert world["run"]("list", "--kind", "merge", "--all") == 0
    assert [i["status"] for i in _items(world["state"])] == ["approved", "rejected"]
    assert "By status: approved 1, rejected 1" in capsys.readouterr().out
    _apply_pass(world, mode="plan")
    assert _items(world["state"])[0]["status"] == "applied"


def _came_back(world, n, reason="restated (2026-12-01-001)"):
    back = (datetime.now(timezone.utc) - timedelta(days=2)).isoformat()
    _write(world["vault"], "Omar", "general", [
        _fact(f"fact-{i:03d}", f"Omar owns kite number {i}.", expired_at=NOW,
              expired_reason=reason, superseded_by="general/fact-099", returned_at=[back],
              returned_as="general/fact-100") for i in range(1, n + 1)])


def test_log_returned_lists_retired_facts_filed_again(armed_night, capsys):
    ids = armed_night["ids"]
    facts.add_facts("Zoe", "general", ["Zoe waved at Alfie this morning."])
    _came_back(armed_night, 1)
    assert armed_night["run"]("log", "--returned") == 0
    out = capsys.readouterr().out
    assert f'Zoe general/fact-004 "Zoe waved at Alfie this morning."  ({ids[2]})' in out
    assert "(not_durable), filed again" in out
    assert 'Omar general/fact-001 "Omar owns kite number 1."  (2026-12-01-001)' in out
    assert out.count("counts toward the pause") == 1
    assert "paused" not in out


def test_status_says_when_automatic_changes_are_paused(world, capsys):
    _came_back(world, 3)
    assert world["run"]("status") == 0
    out = capsys.readouterr().out
    assert ("Automatic changes paused: 3 retired facts were filed again in the last 14 days. "
            "Approved items still run") in out
    assert world["run"]("log", "--returned") == 0
    assert "Automatic changes paused: 3" in capsys.readouterr().out


def test_status_shows_the_verify_job_like_the_others(world, capsys):
    state = world["state"]
    (state / "state.json").write_text(json.dumps({
        "pass": {"night": "2026-12-18", "finished": True}, "jobs": {}}))
    rows = [{"night": "2026-12-18", "job": j, "status": "ok", "summary": f"{j} said so"}
            for j in ("consolidate", "verify", "apply", "a_job_from_the_future")]
    (state / "runs.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert world["run"]("status") == 0
    out = capsys.readouterr().out
    assert "verify        ok          verify said so" in out
    assert "a_job_from_the_future" in out and "paused" not in out


def test_the_new_commands_leave_the_vault_byte_for_byte(armed_night, capsys):
    facts.add_facts("Zoe", "general", ["Zoe waved at Alfie this morning."])
    before = _snapshot(armed_night["vault"])
    run = armed_night["run"]
    for argv in (("log",), ("log", "--returned"), ("log", "--days", "30"), ("status",),
                 ("list", "--all"), *(("show", i) for i in armed_night["ids"])):
        run(*argv)
    assert _snapshot(armed_night["vault"]) == before
