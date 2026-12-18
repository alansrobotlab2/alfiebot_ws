"""housekeeping: the nightly snapshot, its pruning, the daemon check, run-log trimming."""
import http.server
import json
import os
import socket
import threading
from datetime import datetime, timedelta, timezone

import pytest
import yaml

from alfie_agent import night
from alfie_agent.night_jobs import housekeeping

PST = timezone(timedelta(hours=-8))
NOW = datetime(2026, 12, 18, 3, 0, tzinfo=PST)


def _closed_port_url():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return f"http://127.0.0.1:{port}/query"


def _fact_file(vault, entity, facts):
    d = vault / "memory" / "facts" / entity
    d.mkdir(parents=True, exist_ok=True)
    front = {"type": "facts", "entity": entity, "category": "general", "facts": facts}
    (d / f"{entity}-general.md").write_text(
        "---\n" + yaml.safe_dump(front, sort_keys=False) + "---\n\n# body\n")


def _vault(tmp_path):
    vault = tmp_path / "vault"
    _fact_file(vault, "Alan", [{"id": "fact-001", "fact": "Alan likes Diet Coke.",
                                "expired_at": None, "invalid_at": None}])
    _fact_file(vault, "Lisa", [{"id": "fact-001", "fact": "Lisa plays piano.",
                                "expired_at": None, "invalid_at": None}])
    (vault / "memory" / "entities.yaml").write_text("entities: {}\ncandidates: {}\n")
    (vault / "alfie").mkdir(parents=True)
    (vault / "alfie" / "MEMORY.md").write_text("# Alfie's memory\n\n- one (2026-12-01)\n")
    return vault


def _listing(root):
    return sorted((str(p.relative_to(root)), p.stat().st_mtime_ns, p.stat().st_size)
                  for p in root.rglob("*"))


def _ctx(tmp_path, vault, night_="2026-12-18", config=None, now=NOW):
    cfg = {"qmd_url": _closed_port_url()}
    cfg.update(config or {})
    return night.Ctx(vault=vault, state_dir=tmp_path / "state", night=night_,
                     config=cfg, clock=lambda: now)


def test_snapshot_copies_memory_and_leaves_the_vault_alone(tmp_path):
    vault = _vault(tmp_path)
    before = _listing(vault)
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.OK, res.summary
    snap = tmp_path / "state" / "snapshots" / "2026-12-18"
    assert res.outputs == [str(snap)]
    assert res.report == ""
    assert (snap / "facts" / "Alan" / "Alan-general.md").read_text() == \
        (vault / "memory" / "facts" / "Alan" / "Alan-general.md").read_text()
    assert (snap / "entities.yaml").exists() and (snap / "MEMORY.md").exists()
    manifest = json.loads((snap / "snapshot.json").read_text())
    assert manifest["facts"] == 2 and manifest["files"] == 4
    assert "snapshot 2026-12-18" in res.summary
    assert _listing(vault) == before
    assert not list((tmp_path / "state" / "snapshots").glob(".*"))


def test_second_pass_with_nothing_changed_takes_no_snapshot(tmp_path):
    vault = _vault(tmp_path)
    housekeeping.run(_ctx(tmp_path, vault))
    snap = tmp_path / "state" / "snapshots" / "2026-12-18"
    # A snapshot from before digests were recorded compares by its content.
    manifest = json.loads((snap / "snapshot.json").read_text())
    del manifest["digest"]
    (snap / "snapshot.json").write_text(json.dumps(manifest))
    res = housekeeping.run(_ctx(tmp_path, vault, now=NOW + timedelta(hours=5)))
    assert res.status == night.OK
    assert res.outputs == []
    assert "2026-12-18 is current" in res.summary
    assert [p.name for p in (tmp_path / "state" / "snapshots").iterdir()] == ["2026-12-18"]


def test_second_pass_after_a_change_takes_a_further_snapshot(tmp_path):
    vault = _vault(tmp_path)
    housekeeping.run(_ctx(tmp_path, vault))
    _fact_file(vault, "Gracie", [{"id": "fact-001", "fact": "Gracie is a dog.",
                                  "expired_at": None, "invalid_at": None}])
    later = NOW.replace(hour=14, minute=5)
    res = housekeeping.run(_ctx(tmp_path, vault, now=later))
    assert res.status == night.OK, res.summary
    root = tmp_path / "state" / "snapshots"
    snap = root / "2026-12-18.1405"
    assert res.outputs == [str(snap)]
    assert (snap / "facts" / "Gracie" / "Gracie-general.md").exists()
    assert not (root / "2026-12-18" / "facts" / "Gracie").exists()
    assert json.loads((snap / "snapshot.json").read_text())["facts"] == 3
    # Nothing changed since that one: no third.
    res = housekeeping.run(_ctx(tmp_path, vault, now=later + timedelta(hours=1)))
    assert res.outputs == [] and "2026-12-18.1405 is current" in res.summary
    # MEMORY.md is compared too; a name already taken this minute is left as it is.
    (vault / "alfie" / "MEMORY.md").write_text("# Alfie's memory\n\n- two (2026-12-18)\n")
    res = housekeeping.run(_ctx(tmp_path, vault, now=later))
    assert res.outputs == [] and "2026-12-18.1405 already there" in res.summary
    res = housekeeping.run(_ctx(tmp_path, vault, now=later + timedelta(minutes=1)))
    assert res.outputs == [str(root / "2026-12-18.1406")]
    assert (root / "2026-12-18.1406" / "MEMORY.md").read_text().endswith("- two (2026-12-18)\n")


def test_hand_made_snapshot_that_differs_is_kept_and_another_taken(tmp_path):
    vault = _vault(tmp_path)
    snap = tmp_path / "state" / "snapshots" / "2026-12-18"
    snap.mkdir(parents=True)
    (snap / "mine.txt").write_text("keep")
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.OK
    assert res.outputs == [str(snap.parent / "2026-12-18.0300")]
    assert [p.name for p in snap.iterdir()] == ["mine.txt"]


def test_half_made_copy_is_started_again(tmp_path):
    vault = _vault(tmp_path)
    tmp = tmp_path / "state" / "snapshots" / ".2026-12-18.tmp"
    (tmp / "facts").mkdir(parents=True)
    (tmp / "facts" / "partial").write_text("x")
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.OK
    snap = tmp_path / "state" / "snapshots" / "2026-12-18"
    assert not (snap / "facts" / "partial").exists()
    assert not tmp.exists()


def test_missing_fact_tree_is_skipped_not_failed(tmp_path):
    """A vault nobody has told anything yet: three failures would turn the
    job off, and no snapshot would ever be taken after the first fact."""
    vault = tmp_path / "vault"
    vault.mkdir()
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.SKIPPED
    assert "nothing to snapshot yet" in res.summary and "missing" in res.summary
    assert not (tmp_path / "state" / "snapshots" / "2026-12-18").exists()


def test_fact_tree_without_a_fact_file_is_skipped(tmp_path):
    vault = tmp_path / "vault"
    (vault / "memory" / "facts" / "Alan").mkdir(parents=True)
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.SKIPPED
    assert "holds no fact files" in res.summary


def test_fact_tree_without_facts_is_skipped(tmp_path):
    vault = tmp_path / "vault"
    _fact_file(vault, "Alan", [])
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.SKIPPED
    assert "no facts" in res.summary
    assert not (tmp_path / "state" / "snapshots" / "2026-12-18").exists()


def test_unreadable_fact_tree_still_fails(tmp_path):
    """A corrupt store is not an empty one: every fact file unparsable."""
    vault = tmp_path / "vault"
    d = vault / "memory" / "facts" / "Alan"
    d.mkdir(parents=True)
    (d / "Alan-general.md").write_text("---\nfacts: [unclosed\n---\n")
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.FAILED
    assert "refused" in res.summary
    assert not (tmp_path / "state" / "snapshots" / "2026-12-18").exists()


def test_fact_tree_that_cannot_be_listed_still_fails(tmp_path, monkeypatch):
    vault = _vault(tmp_path)
    tree = vault / "memory" / "facts"
    real = type(tree).iterdir

    def iterdir(self):
        if self == tree:
            raise PermissionError("denied")
        return real(self)
    monkeypatch.setattr(type(tree), "iterdir", iterdir)
    res = housekeeping.run(_ctx(tmp_path, vault))
    assert res.status == night.FAILED
    assert "cannot be read" in res.summary


def test_an_empty_vault_does_not_turn_the_job_off(tmp_path):
    vault = tmp_path / "vault"
    vault.mkdir()
    jobs = [night.Job("housekeeping", housekeeping.run)]
    cfg = {"qmd_url": _closed_port_url()}
    for day in range(4):
        now = NOW + timedelta(days=day)
        r = night.Runner(tmp_path / "state", jobs, vault=vault, clock=lambda now=now: now,
                         config=cfg)
        [row] = r.run_pass(force=True)
        assert row["status"] == night.SKIPPED
    entry = r.status()["jobs"]["housekeeping"]
    assert entry["failures"] == 0 and not entry["disabled"]


def _old_snapshot(state, name, facts):
    d = state / "snapshots" / name
    d.mkdir(parents=True)
    (d / "snapshot.json").write_text(json.dumps({"night": name, "facts": facts}))
    return d


def test_prune_keeps_the_newest(tmp_path):
    state = tmp_path / "state"
    for day in range(1, 6):
        _old_snapshot(state, f"2026-12-0{day}", 10)
    (state / "snapshots" / "notes").mkdir()      # not a night: not ours to remove
    removed = housekeeping.prune(state, 3)
    assert sorted(removed) == ["2026-12-01", "2026-12-02"]
    left = sorted(p.name for p in (state / "snapshots").iterdir())
    assert left == ["2026-12-03", "2026-12-04", "2026-12-05", "notes"]


def test_prune_never_removes_the_last_snapshot_with_facts(tmp_path):
    state = tmp_path / "state"
    _old_snapshot(state, "2026-12-01", 10)
    _old_snapshot(state, "2026-12-02", 12)
    _old_snapshot(state, "2026-12-03", 0)
    hand = state / "snapshots" / "2026-12-04"        # no manifest, empty facts tree
    (hand / "facts").mkdir(parents=True)
    removed = housekeeping.prune(state, 2)
    assert removed == ["2026-12-01"]
    assert (state / "snapshots" / "2026-12-02").exists()


def test_run_prunes_to_config(tmp_path):
    vault = _vault(tmp_path)
    state = tmp_path / "state"
    for day in range(1, 5):
        _old_snapshot(state, f"2026-12-0{day}", 10)
    res = housekeeping.run(_ctx(tmp_path, vault, config={"night_snapshots_keep": 2}))
    left = sorted(p.name for p in (state / "snapshots").iterdir())
    assert left == ["2026-12-04", "2026-12-18"]
    assert "pruned 3" in res.summary


def test_prune_counts_nights_not_folders(tmp_path):
    state = tmp_path / "state"
    for name in ("2026-12-01", "2026-12-01.1400", "2026-12-02", "2026-12-02.0915",
                 "2026-12-02.2200", "2026-12-03", "2026-12-03.1200"):
        _old_snapshot(state, name, 10)
    (state / "snapshots" / "2026-12-01.x").mkdir()          # neither form: left alone
    removed = housekeeping.prune(state, 2)
    assert sorted(removed) == ["2026-12-01", "2026-12-01.1400"]
    left = sorted(p.name for p in (state / "snapshots").iterdir())
    assert left == ["2026-12-01.x", "2026-12-02", "2026-12-02.0915", "2026-12-02.2200",
                    "2026-12-03", "2026-12-03.1200"]


def test_prune_keeps_the_last_snapshot_with_facts_across_nights(tmp_path):
    state = tmp_path / "state"
    _old_snapshot(state, "2026-12-01", 10)
    _old_snapshot(state, "2026-12-01.1200", 11)
    _old_snapshot(state, "2026-12-02", 0)
    _old_snapshot(state, "2026-12-02.1300", 0)
    removed = housekeeping.prune(state, 1)
    assert removed == ["2026-12-01"]
    assert (state / "snapshots" / "2026-12-01.1200").exists()


class _Health(http.server.BaseHTTPRequestHandler):
    def do_GET(self):     # noqa: N802 - the http.server name
        code = 200 if self.path == "/health" else 404
        self.send_response(code)
        self.end_headers()
        self.wfile.write(b'{"status": "ok"}')

    def log_message(self, *args):
        pass


@pytest.fixture
def daemon():
    srv = http.server.HTTPServer(("127.0.0.1", 0), _Health)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    yield f"http://127.0.0.1:{srv.server_address[1]}/query"
    srv.shutdown()
    srv.server_close()


def test_daemon_answering(tmp_path, daemon):
    res = housekeeping.run(_ctx(tmp_path, _vault(tmp_path), config={"qmd_url": daemon}))
    assert "search daemon ok" in res.summary


def test_daemon_down_is_reported_not_a_failure(tmp_path):
    res = housekeeping.run(_ctx(tmp_path, _vault(tmp_path)))
    assert res.status == night.OK
    assert "search daemon not answering" in res.summary


def test_health_url():
    assert housekeeping.health_url("http://localhost:8181/query") == \
        "http://localhost:8181/health"


def _runs(state, rows, raw_tail=""):
    state.mkdir(parents=True, exist_ok=True)
    path = state / "runs.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows) + raw_tail)
    return path


def test_trim_runs_drops_old_rows_only(tmp_path):
    state = tmp_path / "state"
    old = (NOW - timedelta(days=91)).isoformat()
    recent = (NOW - timedelta(days=5)).isoformat()
    rows = [{"t": old, "job": "measure"},
            {"t": (NOW - timedelta(days=200)).timestamp(), "job": "measure"},
            {"t": "not a time", "job": "measure"},
            {"t": recent, "job": "measure"}]
    path = _runs(state, rows)
    res = housekeeping.run(_ctx(tmp_path, _vault(tmp_path)))
    assert res.status == night.OK
    assert str(path) in res.outputs
    assert "trimmed 2" in res.summary
    kept = [json.loads(line) for line in path.read_text().splitlines()]
    assert kept == rows[2:]


def test_trim_runs_drops_unparseable_lines_and_trims_the_rest(tmp_path):
    """One torn line used to stop the trimming for good."""
    state = tmp_path / "state"
    old = (NOW - timedelta(days=200)).isoformat()
    recent = (NOW - timedelta(days=1)).isoformat()
    path = _runs(state, [{"t": old}, {"t": recent, "job": "measure"}],
                 raw_tail='[1, 2]\n{"t": "2026-')
    res = housekeeping.run(_ctx(tmp_path, _vault(tmp_path)))
    assert [json.loads(line) for line in path.read_text().splitlines()] == [
        {"t": recent, "job": "measure"}]
    assert "trimmed 1" in res.summary
    assert "dropped 2 run line(s) that did not parse" in res.summary
    assert str(path) in res.outputs


def test_trim_runs_drops_a_torn_line_even_when_no_row_is_old(tmp_path):
    state = tmp_path / "state"
    recent = (NOW - timedelta(days=1)).isoformat()
    path = _runs(state, [{"t": recent}], raw_tail='{"t": "2026-')
    dropped, torn, problem = housekeeping.trim_runs(state, NOW, 90)
    assert (dropped, torn, problem) == (0, 1, "")
    assert path.read_text() == json.dumps({"t": recent}) + "\n"


def test_trim_runs_does_not_rewrite_when_nothing_goes(tmp_path):
    state = tmp_path / "state"
    path = _runs(state, [{"t": (NOW - timedelta(days=1)).isoformat()}])
    os.utime(path, ns=(1, 1))
    res = housekeeping.run(_ctx(tmp_path, _vault(tmp_path)))
    assert path.stat().st_mtime_ns == 1
    assert str(path) not in res.outputs
