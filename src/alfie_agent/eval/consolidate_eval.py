#!/usr/bin/env python3
"""
consolidate_eval — would the night job retire the right facts?

Stop the agent first (``alfie stop agent``) and serve the model by hand: the
model has one working slot, and a second client beside the live agent took the
engine down on 2026-12-16 and 2026-12-17. Requests here are strictly
sequential. Start the agent again afterwards (``alfie start agent``).

The night consolidation (``night_jobs/consolidate.py``) runs in ``plan`` mode
until this says it may be armed: at least 90 % of its proposed retirements
right. It runs ``consolidate.judge_entity`` over a hand-labelled gold set cut
from the real vault (Danny, Lisa, and samples of Alfie and Alan), kept outside
the repository because the facts are about real people::

    ~/alfie_data/llm_eval/memory_gold/gold.jsonl   (README.md there says how it was made)

One line per active fact of those four entities, frozen when the set was
made, so later changes to the vault do not move the score. ``label`` is
``keep``, ``restated`` or ``superseded`` (with ``other``, the fact that should
survive, and ``also``, other acceptable survivors), ``not_durable``, ``unsure``
(not scored), or null: a fact outside the labelled sample, shown to the judge
as the night job would see it but not scored.

Scores (only labelled facts count; ``unsure`` and null are left out):

  precision   of the facts proposed for retirement, the share whose gold
              label is restated, superseded or not_durable. A ``keep`` fact
              proposed is the error that matters; any retire-able label counts.
  auto        the same, over the items whose ``auto`` is true: what an armed
              night applies with nobody involved (``apply.unattended_ok``
              checks each again before it does).
  by reason   the same, split by the proposed reason.
  by basis    the model's items apart from the model-less same_claim pass.
  recall      of the gold retire-able facts, the share proposed.
  survivor    for a restated or superseded proposal of a fact gold also
              retires that way: is the fact left standing one gold accepts
              (gold ``other`` or ``also``; for restated also any fact of the
              same restated group, which all say the same thing).
  cost        requests, prompt characters per request, wall time, reply
              lines that did not parse.

Everything is written to ``--out`` as it happens (every request and reply,
every proposal with its gold label, each entity's stats, the scores so far),
so a cut-off run keeps what it had; ``--resume`` carries on from it.

``--fake`` sends no request: ``--fake`` (``none``) runs the real
``judge_entity`` with a model that keeps everything, so only its model-less
same_claim pass proposes, and the request count and prompt sizes are the ones
the real run will have; ``--fake pairing`` uses a stand-in judge here (pairs
by ``facts.same_claim``, newest kept) and needs no consolidate module at all.
``--self-check`` checks the scoring on a made-up set with known answers.

    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py [--fake]
"""
import argparse
import json
import sys
import time
from collections import Counter
from datetime import date
from pathlib import Path

GOLD = Path.home() / "alfie_data/llm_eval/memory_gold/gold.jsonl"
LABELS = ("keep", "restated", "superseded", "not_durable", "unsure")
RETIRE = frozenset(("restated", "superseded", "not_durable"))
SCORED = RETIRE | {"keep"}
PAIRED = frozenset(("restated", "superseded"))     # reasons that name a survivor
MODEL = "dist/qwen4-35B-A3B-q4f16_1-dt"


# --- gold ----------------------------------------------------------------------

def load_gold(path):
    """``{entity: [record, ...]}`` in file order; raises ValueError on a bad set.

    A broken gold file must stop the run, not score against half of it.
    """
    gold = {}
    for n, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        rec = json.loads(line)
        if rec.get("label") is not None and rec["label"] not in LABELS:
            raise ValueError(f"line {n}: unknown label {rec['label']!r}")
        gold.setdefault(rec["entity"], []).append(rec)
    for entity, recs in gold.items():
        handles = Counter(r["handle"] for r in recs)
        twice = [h for h, c in handles.items() if c > 1]
        if twice:
            raise ValueError(f"{entity}: handle given twice: {twice}")
        for r in recs:
            for h in [r.get("other")] + list(r.get("also") or []):
                if h and h not in handles:
                    raise ValueError(f"{entity} {r['handle']}: {h} is not in the set")
    return gold


def rows_for(recs):
    """The judge's input: rows as ``facts.rows(entity, include_retired=False)`` gives them."""
    return [{"id": r["id"], "fact": r["fact"], "confidence": r.get("confidence", 0.8),
             "created_at": r.get("created_at") or None, "provenance": "ALFIE_VOICE",
             "expired_at": None, "invalid_at": None, "category": r["category"]}
            for r in recs]


def accepted(by_handle, rec):
    """The survivors gold accepts for a restated or superseded ``rec``."""
    ok = {rec["other"], *(rec.get("also") or [])}
    if rec["label"] == "restated":
        # A restated group all says one thing; any of it standing loses nothing.
        ok |= {h for h, r in by_handle.items()
               if r.get("label") == "restated" and r.get("other") == rec["other"]}
    ok.discard(rec["handle"])
    return ok


# --- judges --------------------------------------------------------------------

def pairing_judge(entity, rows, ask, *, max_requests=None):
    """Stand-in for ``consolidate.judge_entity`` with no model.

    The older of two facts goes when the newer makes the same claim by
    ``facts.same_claim`` (the write gate's own rule, so: what the gate would
    have refused had it existed), chains resolved to the newest survivor.
    """
    from alfie_agent.tools import facts

    ordered = sorted(rows, key=lambda r: str(r.get("created_at") or ""))
    by = {}
    for j, new in enumerate(ordered):
        for old in ordered[:j]:
            key = f"{old['category']}/{old['id']}"
            if key not in by and facts.same_claim(new["fact"], old["fact"]):
                by[key] = f"{new['category']}/{new['id']}"
    text = {f"{r['category']}/{r['id']}": r["fact"] for r in rows}
    items = []
    for key in sorted(by):
        top = by[key]
        while top in by:
            top = by[top]
        category, _, fact_id = key.partition("/")
        items.append({"kind": "expire", "auto": True, "entity": entity, "category": category,
                      "fact_id": fact_id, "fact": text[key], "reason": "restated",
                      "by": top, "by_fact": text[top], "basis": "same_claim"})
    return items, {"requests": 0, "facts": len(rows), "unparsed_lines": 0, "refused": []}


class Asker:
    """``ask(messages, max_tokens=...) -> str`` for the judge, writing each
    request and reply to ``requests.jsonl`` as it goes and timing it.

    ``reply``: a stand-in for the model (``--fake``), else the MLC server.
    The reply goes back raw, as ``night.Ctx.ask`` hands it to a job; an
    empty one raises ``night.Unavailable`` as there.
    """

    def __init__(self, out, *, llm=None, reply=None):
        self.out = out
        self.llm = llm
        self.reply = reply
        self.entity = ""
        self.sizes, self.times = [], []

    def __call__(self, messages, max_tokens=512):
        chars = sum(len(m.get("content") or "") for m in messages)
        t0 = time.monotonic()
        if self.reply is not None:
            text = self.reply(messages)
        else:
            text = self.llm.stream_completion(messages, is_current=lambda: True,
                                              max_tokens=max_tokens)
        dt = time.monotonic() - t0
        self.sizes.append(chars)
        self.times.append(dt)
        append(self.out / "requests.jsonl",
               {"t": time.time(), "entity": self.entity, "n": len(self.sizes),
                "prompt_chars": chars, "max_tokens": max_tokens, "s": round(dt, 2),
                "messages": messages, "reply": None if text is None else str(text)})
        print(f"  request {len(self.sizes):3} {self.entity:8} {chars:5} chars "
              f"{dt:5.1f}s {len(text or '')} chars back", flush=True)
        if text is None or not str(text).strip():
            from alfie_agent import night
            raise night.Unavailable("empty reply")
        return str(text)


def append(path, row):
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")
        f.flush()


# --- scoring -------------------------------------------------------------------

def _share(right, of):
    return {"right": right, "of": of, "share": round(right / of, 3) if of else None}


def score(gold, proposals, entity_rows=()):
    """The scores for ``proposals`` (``[(entity, item)]``) against ``gold``.

    ``entity_rows``: the per-entity records (``entities.jsonl``) for the cost
    figures. The first proposal of a fact counts; a repeat is counted apart.
    """
    by_entity = {e: {r["handle"]: r for r in recs} for e, recs in gold.items()}
    seen, rows = set(), []
    repeats = unknown = 0
    for entity, item in proposals:
        handle = f"{item.get('category')}/{item.get('fact_id')}"
        if (entity, handle) in seen:
            repeats += 1
            continue
        seen.add((entity, handle))
        rec = by_entity.get(entity, {}).get(handle)
        if rec is None:
            unknown += 1
            continue
        rows.append((entity, handle, item, rec))
    scored = [(e, h, i, r) for e, h, i, r in rows if r.get("label") in SCORED]

    def prec(sel):
        return _share(sum(1 for *_, r in sel if r["label"] in RETIRE), len(sel))

    reasons = sorted({i.get("reason") for _, _, i, _ in scored} - {None})
    bases = sorted({i.get("basis") for _, _, i, _ in scored} - {None})
    survivor = [(e, h, i, r) for e, h, i, r in scored
                if i.get("reason") in PAIRED and r["label"] in PAIRED]
    surv_ok = sum(1 for e, h, i, r in survivor if i.get("by") in accepted(by_entity[e], r))
    proposed = {(e, h) for e, h, _, _ in rows}
    gold_retire = [(e, r) for e, recs in gold.items() for r in recs
                   if r.get("label") in RETIRE]
    found = [(e, r) for e, r in gold_retire if (e, r["handle"]) in proposed]

    def text(entity, handle):
        rec = by_entity.get(entity, {}).get(handle)
        return rec["fact"] if rec else None

    per_entity = {}
    for entity in gold:
        mine = [x for x in scored if x[0] == entity]
        want = [r for e, r in gold_retire if e == entity]
        per_entity[entity] = {
            "precision": prec(mine),
            "recall": _share(sum(1 for r in want if (entity, r["handle"]) in proposed),
                             len(want))}
    sizes = [s for row in entity_rows for s in row.get("prompt_sizes", [])]
    return {
        "proposed": len(rows), "scored": len(scored),
        "not_scored": dict(Counter(r.get("label") or "unlabelled" for *_, r in rows
                                   if r.get("label") not in SCORED)),
        "repeats": repeats, "unknown_facts": unknown,
        "precision": prec(scored),
        "by_reason": {x: prec([s for s in scored if s[2].get("reason") == x]) for x in reasons},
        "auto": prec([s for s in scored if s[2].get("auto") is True]),
        "by_basis": {x: prec([s for s in scored if s[2].get("basis") == x]) for x in bases},
        "reason_as_gold": _share(sum(1 for *_, i, r in scored if i.get("reason") == r["label"]),
                                 len(scored)),
        "recall": _share(len(found), len(gold_retire)),
        "recall_by_label": {
            x: _share(sum(1 for _, r in found if r["label"] == x),
                      sum(1 for _, r in gold_retire if r["label"] == x))
            for x in sorted(RETIRE)},
        "survivor": _share(surv_ok, len(survivor)),
        "per_entity": per_entity,
        "requests": sum(row.get("stats", {}).get("requests", 0) for row in entity_rows),
        "prompt_chars": {"max": max(sizes, default=0),
                         "mean": round(sum(sizes) / len(sizes)) if sizes else 0},
        "wall_s": round(sum(row.get("s", 0) for row in entity_rows), 1),
        "unparsed_lines": sum(row.get("stats", {}).get("unparsed_lines", 0)
                              for row in entity_rows),
        "refused": sum(len(row.get("stats", {}).get("refused", [])) for row in entity_rows),
        "entity_errors": {row["entity"]: row["error"] for row in entity_rows if row.get("error")},
        "errors": [{"entity": e, "handle": h, "fact": r["fact"], "reason": i.get("reason"),
                    "by": i.get("by"), "by_fact": i.get("by_fact") or text(e, i.get("by")),
                    "basis": i.get("basis"), "gold_note": r.get("note", "")}
                   for e, h, i, r in scored if r["label"] == "keep"],
        "wrong_survivor": [{"entity": e, "handle": h, "fact": r["fact"], "by": i.get("by"),
                            "by_fact": i.get("by_fact") or text(e, i.get("by")),
                            "gold_other": r["other"], "gold_other_fact": text(e, r["other"])}
                           for e, h, i, r in survivor
                           if i.get("by") not in accepted(by_entity[e], r)],
        "missed": [{"entity": e, "handle": r["handle"], "label": r["label"], "fact": r["fact"]}
                   for e, r in gold_retire if (e, r["handle"]) not in proposed],
    }


def _pct(s):
    return f"{s['right']}/{s['of']} ({s['share']:.0%})" if s["of"] else "-"


def report(scores):
    """The summary as text, errors first: they are what the owner reads."""
    out = []
    for e in scores["errors"]:
        out += [f"ERROR {e['entity']} {e['handle']}: proposed {e['reason']}"
                + (f" by {e['by']}" if e["by"] else "") + f" ({e['basis']})",
                f"    retired: {e['fact']}"]
        if e["by"]:
            out.append(f"    kept:    {e['by_fact']}")
        if e["gold_note"]:
            out.append(f"    gold:    keep ({e['gold_note']})")
    if scores["errors"]:
        out.append("")
    for w in scores["wrong_survivor"]:
        out += [f"SURVIVOR {w['entity']} {w['handle']}: kept {w['by']}, gold {w['gold_other']}",
                f"    retired: {w['fact']}", f"    kept:    {w['by_fact']}",
                f"    gold:    {w['gold_other_fact']}"]
    if scores["wrong_survivor"]:
        out.append("")
    out += [f"proposed {scores['proposed']} (scored {scores['scored']}, not scored "
            f"{scores['not_scored'] or 0}, repeats {scores['repeats']}, "
            f"unknown {scores['unknown_facts']})",
            f"precision      {_pct(scores['precision'])}   <- arm at >= 90 %",
            f"auto precision {_pct(scores['auto'])}   (items marked auto: applied "
            "unattended when armed)"]
    out += [f"  {r:12} {_pct(s)}" for r, s in scores["by_reason"].items()]
    out += [f"  basis {b:6} {_pct(s)}" for b, s in scores["by_basis"].items()]
    out += [f"reason = gold   {_pct(scores['reason_as_gold'])}",
            f"recall         {_pct(scores['recall'])}"]
    out += [f"  {r:12} {_pct(s)}" for r, s in scores["recall_by_label"].items()]
    out += [f"survivor       {_pct(scores['survivor'])}"]
    out += [f"  {e:8} precision {_pct(s['precision'])}  recall {_pct(s['recall'])}"
            for e, s in scores["per_entity"].items()]
    out += [f"requests {scores['requests']}, prompt chars max {scores['prompt_chars']['max']} "
            f"mean {scores['prompt_chars']['mean']}, wall {scores['wall_s']} s, unparsed lines "
            f"{scores['unparsed_lines']}, refused answers {scores['refused']}"]
    for entity, err in scores["entity_errors"].items():
        out.append(f"entity {entity} FAILED: {err}")
    return "\n".join(out)


# --- run -----------------------------------------------------------------------

def _read_jsonl(path):
    if not path.exists():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass        # a line torn by a power cut
    return rows


def run(gold, judge, ask, out, *, max_requests=None, resume=False):
    """Judge every entity of ``gold`` in turn, writing as it goes; returns the scores."""
    done = {r["entity"]: r for r in _read_jsonl(out / "entities.jsonl")} if resume else {}
    entity_rows = [done[e] for e in gold if e in done and not done[e].get("error")]
    proposals = [(p["entity"], p["item"]) for p in _read_jsonl(out / "proposals.jsonl")
                 if p["entity"] in {r["entity"] for r in entity_rows}]
    for entity, recs in gold.items():
        if any(r["entity"] == entity for r in entity_rows):
            print(f"{entity}: done in an earlier run")
            continue
        by_handle = {r["handle"]: r for r in recs}
        ask.entity = entity
        first = len(ask.sizes)
        print(f"{entity}: {len(recs)} facts, {sum(1 for r in recs if r.get('label'))} labelled",
              flush=True)
        t0 = time.monotonic()
        row = {"entity": entity, "facts": len(recs)}
        try:
            items, stats = judge(entity, rows_for(recs), ask, max_requests=max_requests)
        except Exception as e:  # noqa: BLE001 - one entity's failure is reported, not fatal
            items, stats = [], {}
            row["error"] = f"{type(e).__name__}: {e}"
            print(f"  FAILED: {row['error']}", flush=True)
        for item in items:
            rec = by_handle.get(f"{item.get('category')}/{item.get('fact_id')}") or {}
            append(out / "proposals.jsonl",
                   {"entity": entity, "item": item, "gold": rec.get("label"),
                    "gold_other": rec.get("other"),
                    "right": (rec.get("label") in RETIRE) if rec.get("label") in SCORED
                    else None})
            proposals.append((entity, item))
        row.update(s=round(time.monotonic() - t0, 2), stats=stats,
                   prompt_sizes=ask.sizes[first:], items=len(items))
        append(out / "entities.jsonl", row)
        entity_rows.append(row)
        scores = score(gold, proposals, entity_rows)
        (out / "scores.json").write_text(json.dumps(scores, indent=2, ensure_ascii=False))
        print(f"  {len(items)} proposed in {row['s']} s; so far precision "
              f"{_pct(scores['precision'])}, recall {_pct(scores['recall'])}", flush=True)
    return score(gold, proposals, entity_rows)


def keep_everything(messages):
    """The ``--fake`` model: every fact kept."""
    return "NONE"


def self_check():
    """The scoring on a made-up set whose answers are known; raises AssertionError."""
    def rec(handle, label, other=None, also=()):
        cat, _, fid = handle.partition("/")
        return {"entity": "X", "handle": handle, "category": cat, "id": fid,
                "fact": f"fact {handle}", "created_at": "2026-12-01T00:00:00+00:00",
                "label": label, "other": other, "also": list(also), "note": ""}
    gold = {"X": [rec("general/a", "keep"), rec("general/b", "restated", "general/c"),
                  rec("general/c", "keep"), rec("general/d", "superseded", "general/e"),
                  rec("general/e", "keep"), rec("general/f", "not_durable"),
                  rec("general/g", "unsure"), rec("general/h", None),
                  rec("general/i", "restated", "general/c")]}

    def item(fid, reason, by=None, basis="model", auto=False):
        return ("X", {"kind": "expire", "category": "general", "fact_id": fid,
                      "reason": reason, "by": by and f"general/{by}", "basis": basis,
                      "auto": auto})
    proposals = [item("a", "restated", "c", auto=True),     # the error
                 item("b", "restated", "i", "same_claim", auto=True),  # right; i in b's group
                 item("d", "superseded", "b"),          # right, wrong survivor, not auto
                 item("f", "not_durable"), item("g", "not_durable"),
                 item("h", "restated", "c"), item("b", "restated", "c")]
    s = score(gold, proposals, [{"entity": "X", "s": 2.0, "prompt_sizes": [100, 300],
                                 "stats": {"requests": 2, "unparsed_lines": 1,
                                           "refused": ["F1: x"]}}])
    assert s["proposed"] == 6 and s["repeats"] == 1 and s["scored"] == 4, s
    assert s["not_scored"] == {"unsure": 1, "unlabelled": 1}, s["not_scored"]
    assert s["precision"] == {"right": 3, "of": 4, "share": 0.75}, s["precision"]
    assert s["auto"] == {"right": 1, "of": 2, "share": 0.5}, s["auto"]
    assert s["by_reason"]["not_durable"]["share"] == 1.0, s["by_reason"]
    assert s["by_basis"]["model"]["of"] == 3 and s["by_basis"]["same_claim"]["of"] == 1
    assert s["reason_as_gold"]["right"] == 3, s["reason_as_gold"]
    assert s["recall"] == {"right": 3, "of": 4, "share": 0.75}, s["recall"]
    assert s["recall_by_label"]["restated"]["of"] == 2, s["recall_by_label"]
    assert s["survivor"] == {"right": 1, "of": 2, "share": 0.5}, s["survivor"]
    assert [e["handle"] for e in s["errors"]] == ["general/a"], s["errors"]
    assert s["errors"][0]["by_fact"] == "fact general/c", s["errors"]
    assert [m["handle"] for m in s["missed"]] == ["general/i"], s["missed"]
    assert s["requests"] == 2 and s["prompt_chars"] == {"max": 300, "mean": 200}
    assert s["unparsed_lines"] == 1 and s["refused"] == 1
    assert "ERROR X general/a" in report(s).splitlines()[0]
    rows = [{"category": "general", "id": "fact-001", "fact": "Biscuit likes tennis balls.",
             "created_at": "2026-12-01T00:00:00+00:00"},
            {"category": "preference", "id": "pref-001",
             "fact": "Biscuit likes tennis balls a lot.",
             "created_at": "2026-12-02T00:00:00+00:00"},
            {"category": "general", "id": "fact-002", "fact": "Biscuit is afraid of the vacuum.",
             "created_at": "2026-12-03T00:00:00+00:00"}]
    items, stats = pairing_judge("Biscuit", rows, None)
    assert [(i["fact_id"], i["by"]) for i in items] == [("fact-001", "preference/pref-001")], items
    assert stats["requests"] == 0
    print("self-check ok")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    ap.add_argument("--gold", default=str(GOLD))
    ap.add_argument("--out", default=None,
                    help="results folder (default "
                         "~/alfie_data/llm_eval/<date>-consolidate[-fake-<how>])")
    ap.add_argument("--resume", action="store_true",
                    help="carry on in --out: entities finished there are not judged again")
    ap.add_argument("--entities", default="", help="only these, comma-separated")
    ap.add_argument("--max-requests", type=int, default=None,
                    help="per entity, as night_max_requests caps a pass (default: no cap)")
    ap.add_argument("--fake", nargs="?", const="none", choices=("none", "pairing"),
                    help="no model: 'none' = judge_entity with a model that keeps "
                         "everything; 'pairing' = the stand-in same_claim judge")
    ap.add_argument("--self-check", action="store_true")
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--temperature", type=float, default=0.0)
    args = ap.parse_args()
    if args.self_check:
        self_check()
        return 0
    gold = load_gold(args.gold)
    only = [e.strip() for e in args.entities.split(",") if e.strip()]
    if only:
        gold = {e: gold[e] for e in only}
    suffix = f"-fake-{args.fake}" if args.fake else ""
    out = Path(args.out or Path.home() / "alfie_data/llm_eval"
               / f"{date.today().isoformat()}-consolidate{suffix}").expanduser()
    out.mkdir(parents=True, exist_ok=True)
    if not args.resume and any((out / f).exists() for f in ("requests.jsonl", "proposals.jsonl",
                                                            "entities.jsonl")):
        print(f"{out} holds an earlier run: give another --out, or --resume", file=sys.stderr)
        return 2
    if args.fake == "pairing":
        judge, asker = pairing_judge, Asker(out, reply=keep_everything)
    else:
        from alfie_agent.night_jobs import consolidate
        judge = consolidate.judge_entity
        if args.fake:
            asker = Asker(out, reply=keep_everything)
        else:
            from alfie_agent.llm_client import LLMClient
            llm = LLMClient(args.llm, MODEL, timeout=(5, 120), temperature=args.temperature)
            asker = Asker(out, llm=llm)
    append(out / "runs.jsonl", {"t": time.time(), "gold": str(args.gold),
                                "entities": list(gold), "fake": args.fake,
                                "temperature": args.temperature,
                                "max_requests": args.max_requests, "resume": args.resume})
    scores = run(gold, judge, asker, out, max_requests=args.max_requests, resume=args.resume)
    (out / "scores.json").write_text(json.dumps(scores, indent=2, ensure_ascii=False))
    text = report(scores)
    (out / "report.txt").write_text(text + "\n")
    print("\n" + text + f"\n\nresults in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
