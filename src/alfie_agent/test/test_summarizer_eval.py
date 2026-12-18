"""eval/summarizer_eval.py: its self-check, and a ``--fake`` run on a made-up log.

The eval replays logged conversations through ``harness.summarize`` with
candidate prompts. Nothing here sends a request: ``--fake`` answers with a
canned stand-in. It runs in a subprocess because it points the vault tools at
its own (made-up) vault.
"""
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

from alfie_agent import harness

PKG = Path(__file__).resolve().parents[1]
SCRIPT = PKG / "eval" / "summarizer_eval.py"
FACT_FILE = """---
type: facts
entity: Maya
category: {category}
facts:
- id: {id}
  fact: {fact}
  confidence: 0.8
  created_at: '1970-01-01T00:01:52+00:00'
  provenance: ALFIE_VOICE
  expired_at: null
  invalid_at: null
  source_doc: memory/episodes/1970-01-01-000150.md
---
"""


def _module():
    spec = importlib.util.spec_from_file_location("summarizer_eval", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _run(*args):
    env = {**os.environ, "PYTHONPATH": f"{PKG}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
    return subprocess.run([sys.executable, str(SCRIPT), *map(str, args)], env=env,
                          capture_output=True, text=True, timeout=120)


def test_self_check():
    res = _run("--self-check")
    assert res.returncode == 0, res.stdout + res.stderr
    assert "self-check ok" in res.stdout


def _made_up(tmp_path):
    """A log, a vault and a gold set about made-up people."""
    logs = tmp_path / "logs" / "2026-12-01"
    logs.mkdir(parents=True)
    events = _module()._made_up_log()
    (logs / "101500.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    (logs / "103000.jsonl").write_text(json.dumps({"ev": "open", "t": 2.0}) + "\n")
    vault = tmp_path / "vault"
    folder = vault / "memory" / "facts" / "Maya"
    folder.mkdir(parents=True)
    (folder / "Maya-event.md").write_text(FACT_FILE.format(
        category="event", id="evnt-001", fact="Maya repaired the garden fence."))
    (folder / "Maya-general.md").write_text(FACT_FILE.format(
        category="general", id="fact-001", fact="Maya is in the kitchen."))
    gold = tmp_path / "gold.jsonl"
    gold.write_text("".join(json.dumps(r) + "\n" for r in [
        {"entity": "Maya", "handle": "event/evnt-001", "category": "event", "id": "evnt-001",
         "fact": "Maya repaired the garden fence.", "label": "keep"},
        {"entity": "Maya", "handle": "general/fact-001", "category": "general",
         "id": "fact-001", "fact": "Maya is in the kitchen.", "label": "not_durable"}]))
    return tmp_path / "logs", vault, gold


def test_a_fake_run_scores_each_prompt_and_can_be_scored_again(tmp_path):
    logs, vault, gold = _made_up(tmp_path)
    out = tmp_path / "out"
    common = ["--logs", logs, "--vault", vault, "--gold", gold, "--out", out]
    res = _run("--fake", "--prompt", "current", "rules", "-v", *common)
    assert res.returncode == 0, res.stdout + res.stderr
    requests = [json.loads(line) for line in (out / "requests.jsonl").read_text().splitlines()]
    # One conversation with turns (the other only opened), once per prompt.
    assert [(r["conversation"], r["prompt"]) for r in requests] == [
        ("2026-12-01/101500", "current"), ("2026-12-01/101500", "rules")]
    assert requests[0]["messages"][0]["content"] == harness._SUMMARIZER_SYS
    assert requests[1]["messages"][0]["content"].endswith("/no_think")
    assert requests[0]["temperature"] == 0.7
    assert "Maya" in requests[0]["messages"][1]["content"]      # the names on file
    scores = json.loads((out / "scores.json").read_text())
    assert scores["ties"]["tied_by_text"] == 2 and scores["ties"]["conversations"] == 1
    prompts = scores["prompts"]
    assert list(prompts) == ["logged", "current", "rules"]
    assert prompts["logged"]["durable_kept"]["share"] == 1.0
    assert prompts["logged"]["passing_filed"]["share"] == 1.0
    # The stand-in files Alfie's own recollection only under the shipped prompt.
    assert prompts["current"]["echo_facts"] >= 1 and prompts["rules"]["echo_facts"] == 0
    rows = [json.loads(line) for line in (out / "facts.jsonl").read_text().splitlines()]
    assert {r["prompt"] for r in rows} == {"logged", "current", "rules"}
    assert any(r["tied"] == ["event/evnt-001"] and r["label"] == ["keep"] for r in rows)
    report = (out / "report.txt").read_text()
    assert "== summaries, first 10 conversations" in report
    assert "== recall conversations, current" in report

    # The folder is scored again without the logs.
    for name in ("101500.jsonl", "103000.jsonl"):
        (logs / "2026-12-01" / name).unlink()
    res = _run("--rescore", out, "--vault", vault, "--gold", gold)
    assert res.returncode == 0, res.stdout + res.stderr
    assert json.loads((out / "scores.json").read_text())["prompts"] == prompts


def test_an_earlier_run_is_not_overwritten_and_resume_asks_nothing_twice(tmp_path):
    logs, vault, gold = _made_up(tmp_path)
    out = tmp_path / "out"
    common = ["--logs", logs, "--vault", vault, "--gold", gold, "--out", out]
    assert _run("--fake", *common).returncode == 0
    assert _run("--fake", *common).returncode == 2
    res = _run("--fake", "--resume", "--prompt", "current", "cap", *common)
    assert res.returncode == 0, res.stdout + res.stderr
    rows = [json.loads(line) for line in (out / "requests.jsonl").read_text().splitlines()]
    assert [r["prompt"] for r in rows] == ["current", "cap"]


def test_tied_only_replays_just_the_conversations_that_hold_labelled_facts(tmp_path):
    logs, vault, gold = _made_up(tmp_path)
    (logs / "2026-12-01" / "110000.jsonl").write_text("".join(json.dumps(e) + "\n" for e in [
        {"ev": "open", "t": 3000.0, "system_prompt": "BASE"},
        {"ev": "turn", "turn": 9, "heard": "good night", "speaker": {"name": "Maya"},
         "message": "good night", "history": [], "prefetch": {}},
        {"ev": "reply", "turn": 9, "spoken": ["Good night, Maya."], "reply": "x"}]))
    out = tmp_path / "out"
    common = ["--logs", logs, "--vault", vault, "--gold", gold, "--out", out]
    assert _run("--fake", "--tied-only", *common).returncode == 0
    rows = [json.loads(line) for line in (out / "requests.jsonl").read_text().splitlines()]
    assert [r["conversation"] for r in rows] == ["2026-12-01/101500"]
    assert _run("--fake", *common[:-1], tmp_path / "all").returncode == 0
    rows = [json.loads(line) for line in (tmp_path / "all/requests.jsonl").read_text()
            .splitlines()]
    assert [r["conversation"] for r in rows] == ["2026-12-01/101500", "2026-12-01/110000"]


def test_the_candidate_prompts_keep_the_output_contract():
    mod = _module()
    categories = "one of preference, relationship, goal, event, state, skill, general"
    assert categories in harness._SUMMARIZER_SYS
    names = sorted(p.stem for p in (PKG / "eval" / "summarizer_prompts").glob("*.txt"))
    assert len(names) >= 2
    for name in names:
        text = mod.load_prompt(name)
        assert "#" not in text and "\n" not in text, name
        for part in ('{"summary":', '"facts":', '{"entity":', '"category":', '"fact":',
                     categories, "[]"):
            assert part in text, (name, part)
        assert text.endswith(" /no_think"), name
        assert len(text.split()) <= 240, (name, len(text.split()))
