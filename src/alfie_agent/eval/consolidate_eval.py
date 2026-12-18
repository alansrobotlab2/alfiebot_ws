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

``--verify`` adds the second stage, the night's ``verify`` job: after the
judge, ``verify.check`` asks about every proposal the model made (the same
asker: its requests go to the same ``requests.jsonl``, its verdicts to
``verify.jsonl``) and both stages are scored. Per reason: the judge alone (as
above) and after the second look: how many it agreed on and how many of those
are right, how many of the judge's wrong proposals it caught (disagree or
merge), how many right ones it turned down (lost). Every merge the model wrote
is printed in full with the gold labels of its two facts. The headline:

  unattended precision  right / scored among what an armed night would apply
                        with nobody involved: the same_claim items, the
                        agreed items and the merges (a merge is right when
                        gold retires its first fact as restated or
                        superseded, and not scored otherwise)
  unattended share      that set / every proposal

``--replay DIR`` scores a saved run's replies (its ``requests.jsonl``)
without the model, both stages: a request the saved run does not hold is
counted and answered NONE (an unclear second look).

``--fake`` sends no request: ``--fake`` (``none``) runs the real
``judge_entity`` with a model that keeps everything, so only its model-less
same_claim pass proposes, and the request count and prompt sizes are the ones
the real run will have; ``--fake pairing`` uses a stand-in judge here (pairs
by ``claims.same_claim``, newest kept) and needs no consolidate module at all;
``--fake model`` runs the real judge and second look against a stand-in
model that answers from the texts in a fixed way (``fake_model``).
``--self-check`` checks the scoring on a made-up set with known answers.

    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py [--fake]
    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py --verify
    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py --replay DIR
"""
import argparse
import json
import re
import sys
import tempfile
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
    ``claims.same_claim`` (the write gate's own rule, so: what the gate would
    have refused had it existed), chains resolved to the newest survivor.
    """
    from alfie_agent import claims

    ordered = sorted(rows, key=lambda r: str(r.get("created_at") or ""))
    by = {}
    for j, new in enumerate(ordered):
        for old in ordered[:j]:
            key = f"{old['category']}/{old['id']}"
            if key not in by and claims.same_claim(new["fact"], old["fact"]):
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
        self.stage = "judge"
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
               {"t": time.time(), "stage": self.stage, "entity": self.entity,
                "n": len(self.sizes),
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


# --- the second look ---------------------------------------------------------------

def _first(gold, proposals):
    """``[(entity, handle, item, gold record or None)]``: each fact's first
    proposal, as ``score`` counts them."""
    by_entity = {e: {r["handle"]: r for r in recs} for e, recs in gold.items()}
    seen, rows = set(), []
    for entity, item in proposals:
        handle = f"{item.get('category')}/{item.get('fact_id')}"
        if (entity, handle) in seen:
            continue
        seen.add((entity, handle))
        rows.append((entity, handle, item, by_entity.get(entity, {}).get(handle)))
    return rows


def _looked_at(item):
    """True for a proposal the night's second look asks about."""
    from alfie_agent.night_jobs import verify
    return (item.get("kind", "expire") == "expire" and item.get("basis") != "same_claim"
            and item.get("reason") in verify.REASONS)


def verify_stage(gold, proposals, ask, out, *, resume=False):
    """``verify.check`` on each first proposal the model made, writing each
    verdict to ``verify.jsonl`` as it comes; returns the rows. With
    ``resume``, verdicts already there are not asked again."""
    from alfie_agent.night_jobs import verify
    by_entity = {e: {r["handle"]: r for r in recs} for e, recs in gold.items()}
    done = {}
    if resume:
        done = {(r["entity"], r["handle"]): r for r in _read_jsonl(out / "verify.jsonl")
                if r.get("result", {}).get("verdict") != "error"}
    ask.stage = "verify"
    rows = []
    for entity, handle, item, rec in _first(gold, proposals):
        if not _looked_at(item):
            continue
        if (entity, handle) in done:
            rows.append(done[(entity, handle)])
            continue
        by_rec = by_entity.get(entity, {}).get(item.get("by") or "") or {}
        ask.entity = entity
        first, t0 = len(ask.sizes), time.monotonic()
        try:
            result = verify.check(item, ask, dates=((rec or {}).get("created_at"),
                                                    by_rec.get("created_at")))
        except Exception as e:  # noqa: BLE001 - one item's failure is reported, not fatal
            result = {"verdict": "error", "answer": "", "why": f"{type(e).__name__}: {e}"}
        row = {"entity": entity, "handle": handle, "item": item, "result": result,
               "gold": (rec or {}).get("label"), "gold_by": by_rec.get("label"),
               "s": round(time.monotonic() - t0, 2), "prompt_sizes": ask.sizes[first:]}
        append(out / "verify.jsonl", row)
        rows.append(row)
    ask.stage = "judge"
    return rows


def score_verify(gold, proposals, vrows):
    """The second stage's scores (``verify_stage`` rows) beside the judge's."""
    looked = {(r["entity"], r["handle"]): r for r in vrows}
    first = _first(gold, proposals)

    def verdict(e, h):
        return looked.get((e, h), {}).get("result", {}).get("verdict")

    by_reason = {}
    for reason in sorted(RETIRE):
        sel = [(e, h, i, r) for e, h, i, r in first
               if _looked_at(i) and i.get("reason") == reason]
        scored = [(e, h, r) for e, h, _, r in sel if r and r.get("label") in SCORED]
        right = [(e, h) for e, h, r in scored if r["label"] in RETIRE]
        wrong = [(e, h) for e, h, r in scored if r["label"] == "keep"]
        agreed = [(e, h, r) for e, h, r in scored if verdict(e, h) == "agree"]
        by_reason[reason] = {
            "asked": sum(1 for e, h, _, _ in sel if (e, h) in looked),
            "judge": _share(len(right), len(scored)),
            "agreed": sum(1 for e, h, _, _ in sel if verdict(e, h) == "agree"),
            "agreed_right": _share(sum(1 for *_, r in agreed if r["label"] in RETIRE),
                                   len(agreed)),
            "caught": _share(sum(1 for x in wrong if verdict(*x) in ("disagree", "merge")),
                             len(wrong)),
            "lost": _share(sum(1 for x in right if verdict(*x) == "disagree"), len(right)),
            "merged": sum(1 for e, h, _, _ in sel if verdict(e, h) == "merge"),
            "unclear": sum(1 for e, h, _, _ in sel if verdict(e, h) in ("unclear", "error")),
        }
    # What an armed night would apply with nobody involved.
    unattended, not_scored, wrong_rows = [], [], []
    for e, h, i, r in first:
        v = verdict(e, h)
        if i.get("basis") == "same_claim" and i.get("auto") is True:
            kind = "same_claim"
        elif v == "agree":
            kind = "agreed"
        elif v == "merge":
            kind = "merged"
        else:
            continue
        label = (r or {}).get("label")
        if kind == "merged":
            # Nothing is lost by a merge the guard passed; it is right when
            # gold retires its first fact for another, and not scored otherwise.
            ok = True if label in PAIRED else None
        else:
            ok = (label in RETIRE) if label in SCORED else None
        unattended.append((kind, ok))
        if ok is None:
            not_scored.append({"entity": e, "handle": h, "kind": kind, "gold": label})
        elif not ok:
            wrong_rows.append({"entity": e, "handle": h, "kind": kind, "reason": i.get("reason"),
                               "fact": i.get("fact"), "by_fact": i.get("by_fact"),
                               "gold": label, "verify": looked.get((e, h), {}).get("result")})
    sc = [ok for _, ok in unattended if ok is not None]
    merges = [{"entity": r["entity"], "handle": r["handle"], "by": r["item"].get("by"),
               "a": r["item"].get("fact"), "b": r["item"].get("by_fact"),
               "text": r["result"]["text"], "passed": r["result"]["verdict"] == "merge",
               "why": r["result"].get("why", ""), "gold_a": r.get("gold"),
               "gold_b": r.get("gold_by")}
              for r in vrows if "text" in r.get("result", {})]
    sizes = [x for r in vrows for x in r.get("prompt_sizes", [])]
    return {
        "asked": len(vrows), "by_reason": by_reason,
        "verdicts": dict(Counter(r["result"].get("verdict") for r in vrows)),
        "unattended": _share(sum(sc), len(sc)),
        "unattended_count": dict(Counter(k for k, _ in unattended)),
        "unattended_share": _share(len(unattended), len(first)),
        "unattended_not_scored": not_scored, "unattended_wrong": wrong_rows,
        "merges": merges, "merges_passed": sum(1 for m in merges if m["passed"]),
        "requests": len(sizes), "prompt_chars": {"max": max(sizes, default=0)},
        "wall_s": round(sum(r.get("s", 0) for r in vrows), 1),
    }


def report_verify(v):
    """The second stage's lines, after the judge's."""
    out = ["", f"second look: {v['asked']} model proposals asked, verdicts {v['verdicts']}"]
    for reason, x in v["by_reason"].items():
        out.append(f"  {reason:12} judge {_pct(x['judge'])}  agreed {x['agreed']}, right "
                   f"{_pct(x['agreed_right'])}  caught {_pct(x['caught'])} wrong  lost "
                   f"{_pct(x['lost'])} right  merged {x['merged']}  unclear {x['unclear']}")
    out.append(f"merges: {len(v['merges'])} written by the model, {v['merges_passed']} passed "
               "claims.merge_why")
    for m in v["merges"]:
        out += [f"MERGE {m['entity']} {m['handle']} + {m['by']}: "
                + ("passed" if m["passed"] else f"refused ({m['why']})"),
                f"    A: {m['a']}   [gold {m['gold_a']}]",
                f"    B: {m['b']}   [gold {m['gold_b']}]",
                f"    merged: {m['text']}"]
    for w in v["unattended_wrong"]:
        out += [f"UNATTENDED WRONG {w['entity']} {w['handle']} ({w['kind']}, {w['reason']}): "
                f"gold {w['gold']}", f"    retired: {w['fact']}"]
        if w["by_fact"]:
            out.append(f"    kept:    {w['by_fact']}")
    counts = ", ".join(f"{k} {n}" for k, n in sorted(v["unattended_count"].items()))
    out += [f"unattended precision {_pct(v['unattended'])}   ({counts}; not scored "
            f"{len(v['unattended_not_scored'])})",
            f"unattended share     {_pct(v['unattended_share'])}   (of every proposal)",
            f"second look requests {v['requests']}, prompt chars max "
            f"{v['prompt_chars']['max']}, wall {v['wall_s']} s"]
    return "\n".join(out)


# --- stand-in models -----------------------------------------------------------------

_FACT_LINE = re.compile(r"^(F\d+) \(([^)]*)\) (.*)$")
_PAIR_LINE = re.compile(r"^([AB]) \(([^)]*)\) (.*)$")


def fake_model(messages):
    """``--fake model``: every question answered from the texts, the same way each time.

    The judge: the older of two facts that make the same claim
    (``claims.same_claim``) is restated by the newer. The second look: SAME
    when A's content words are all in B, a merge of the two sentences joined
    by "and" when they share two content words, DIFFERENT otherwise;
    REPLACED; PASSING.
    """
    from alfie_agent import claims
    from alfie_agent.night_jobs import consolidate, verify
    system, user = messages[0]["content"], messages[-1]["content"]
    if system == consolidate.CONSOLIDATE_PROMPT:
        lines = [m.groups() for m in map(_FACT_LINE.match, user.splitlines()) if m]
        out, gone = [], set()
        for i, (h, _, text) in enumerate(lines):
            for h2, _, text2 in lines[i + 1:]:
                if h not in gone and claims.same_claim(text, text2):
                    out.append(f"{h} restated {h2}")
                    gone.add(h)
        return "\n".join(out) or consolidate.NONE
    if system == verify.SUPERSEDED_PROMPT:
        return "REPLACED"
    if system == verify.NOT_DURABLE_PROMPT:
        return "PASSING"
    if system == verify.RESTATED_PROMPT:
        pair = {m.group(1): m.group(3) for m in map(_PAIR_LINE.match, user.splitlines()) if m}
        a, b = pair.get("A", ""), pair.get("B", "")
        if claims.claim_words(a) <= claims.claim_words(b):
            return "SAME"
        if len(claims.claim_words(a) & claims.claim_words(b)) >= 2:
            return f"MERGE: {a.rstrip('.')} and {b}"
        return "DIFFERENT"
    return "NONE"


class Replay:
    """``reply(messages)`` from a saved run's ``requests.jsonl``; a request it
    does not hold is counted (per ``Asker.stage``) and answered NONE."""

    def __init__(self, folder):
        self.table = {json.dumps(r["messages"], sort_keys=True): r.get("reply")
                      for r in _read_jsonl(Path(folder).expanduser() / "requests.jsonl")
                      if "messages" in r}
        self.missing = Counter()
        self.asker = None

    def __call__(self, messages):
        key = json.dumps(messages, sort_keys=True)
        if key in self.table and self.table[key] is not None:
            return self.table[key]
        self.missing[self.asker.stage if self.asker else "judge"] += 1
        return "NONE"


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
    _self_check_verify(rec)
    print("self-check ok")


def _self_check_verify(rec):
    """The second stage's scoring and stand-ins on a made-up set."""
    from alfie_agent.night_jobs import verify
    gold = {"X": [rec("general/a", "keep"), rec("general/b", "restated", "general/c"),
                  rec("general/c", "keep"), rec("general/d", "superseded", "general/e"),
                  rec("general/e", "keep"), rec("general/f", "not_durable"),
                  rec("general/g", "keep"), rec("general/h", "restated", "general/c"),
                  rec("general/i", "not_durable"), rec("general/j", "keep")]}

    def item(fid, reason, by=None, basis="model", auto=False):
        return ("X", {"kind": "expire", "category": "general", "fact_id": fid,
                      "fact": f"fact general/{fid}", "reason": reason,
                      "by": by and f"general/{by}", "by_fact": by and f"fact general/{by}",
                      "basis": basis, "auto": auto})
    proposals = [item("a", "restated", "c"),               # wrong: caught (disagree)
                 item("b", "restated", "c"),               # right: agreed
                 item("d", "superseded", "e"),             # right: lost (disagree)
                 item("f", "not_durable"),                 # right: agreed
                 item("g", "not_durable"),                 # wrong: agreed (gets through)
                 item("h", "restated", "c"),               # right: merged
                 item("j", "restated", "c"),               # wrong: merged (not scored)
                 item("i", "not_durable", basis="same_claim", auto=False),  # not asked
                 item("b", "restated", "a")]               # a repeat: not asked
    answers = {"a": "disagree", "b": "agree", "d": "disagree", "f": "agree", "g": "agree",
               "h": "merge", "j": "merge"}
    vrows = []
    for e, it in proposals[:7]:
        res = {"verdict": answers[it["fact_id"]], "why": ""}
        if res["verdict"] == "merge":
            res["text"] = "merged"
        vrows.append({"entity": e, "handle": f"general/{it['fact_id']}", "item": it,
                      "result": res, "gold": None, "gold_by": "keep", "s": 1.0,
                      "prompt_sizes": [500]})
    v = score_verify(gold, proposals, vrows)
    r = v["by_reason"]
    assert r["restated"]["judge"] == {"right": 2, "of": 4, "share": 0.5}, r["restated"]
    assert r["restated"]["agreed"] == 1 and r["restated"]["agreed_right"]["right"] == 1
    assert r["restated"]["caught"] == {"right": 2, "of": 2, "share": 1.0}, r["restated"]
    assert r["restated"]["merged"] == 2 and r["restated"]["lost"]["right"] == 0
    assert r["superseded"]["lost"] == {"right": 1, "of": 1, "share": 1.0}, r["superseded"]
    assert r["not_durable"]["agreed_right"] == {"right": 1, "of": 2, "share": 0.5}
    # Unattended: b, f, g (agreed) and h, j (merged); h right, j not scored.
    assert v["unattended"] == {"right": 3, "of": 4, "share": 0.75}, v["unattended"]
    assert v["unattended_share"] == {"right": 5, "of": 8, "share": 0.625}
    assert [x["handle"] for x in v["unattended_not_scored"]] == ["general/j"]
    assert [x["handle"] for x in v["unattended_wrong"]] == ["general/g"]
    assert len(v["merges"]) == 2 and v["merges_passed"] == 2 and v["requests"] == 7
    text = report_verify(v)
    assert "unattended precision 3/4 (75%)" in text and "MERGE X general/h" in text
    # The stand-in model and the real check, end to end on made-up facts.
    same = {"kind": "expire", "entity": "Sam", "category": "general", "fact_id": "fact-001",
            "fact": "Sam owns a kayak.", "reason": "restated", "by": "general/fact-002",
            "by_fact": "Sam owns a red kayak.", "basis": "model"}
    assert verify.check(same, lambda m, max_tokens: fake_model(m))["verdict"] == "agree"
    merge = dict(same, fact="Sam paddles a kayak on weekends.",
                 by_fact="Sam owns a kayak in the garage.")
    got = verify.check(merge, lambda m, max_tokens: fake_model(m))
    assert got["verdict"] == "merge", got
    other = dict(same, fact="Sam likes tea.", by_fact="Sam owns a red kayak.")
    assert verify.check(other, lambda m, max_tokens: fake_model(m))["verdict"] == "disagree"
    for reason in ("superseded", "not_durable"):
        assert verify.check(dict(same, reason=reason),
                            lambda m, max_tokens: fake_model(m))["verdict"] == "agree"
    # A replay answers what it holds and counts the rest.
    with tempfile.TemporaryDirectory() as d:
        msgs = verify.messages(same)[0]
        append(Path(d) / "requests.jsonl", {"messages": msgs, "reply": "SAME"})
        rp = Replay(d)
        assert rp(msgs) == "SAME" and rp([{"role": "user", "content": "x"}]) == "NONE"
        assert rp.missing == {"judge": 1}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    ap.add_argument("--gold", default=str(GOLD))
    ap.add_argument("--out", default=None,
                    help="results folder (default "
                         "~/alfie_data/llm_eval/<date>-consolidate[-fake-<how>]; "
                         "a new temporary folder with --replay)")
    ap.add_argument("--resume", action="store_true",
                    help="carry on in --out: entities finished there are not judged again")
    ap.add_argument("--entities", default="", help="only these, comma-separated")
    ap.add_argument("--max-requests", type=int, default=None,
                    help="per entity, as night_max_requests caps a pass (default: no cap)")
    ap.add_argument("--verify", action="store_true",
                    help="add the second stage: the night's second look at each model proposal")
    ap.add_argument("--replay", default=None, metavar="DIR",
                    help="no model: answer from DIR/requests.jsonl, a saved run (both stages)")
    ap.add_argument("--fake", nargs="?", const="none", choices=("none", "pairing", "model"),
                    help="no model: 'none' = judge_entity with a model that keeps "
                         "everything; 'pairing' = the stand-in same_claim judge; 'model' = "
                         "the real judge and second look with a stand-in model")
    ap.add_argument("--self-check", action="store_true")
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--temperature", type=float, default=0.0)
    args = ap.parse_args()
    if args.self_check:
        self_check()
        return 0
    if args.replay and args.fake:
        print("--replay and --fake are two ways of not asking the model: give one",
              file=sys.stderr)
        return 2
    gold = load_gold(args.gold)
    only = [e.strip() for e in args.entities.split(",") if e.strip()]
    if only:
        gold = {e: gold[e] for e in only}
    if args.replay:
        args.verify = True
        out = Path(args.out or tempfile.mkdtemp(prefix="consolidate-replay-")).expanduser()
    else:
        suffix = f"-fake-{args.fake}" if args.fake else ""
        out = Path(args.out or Path.home() / "alfie_data/llm_eval"
                   / f"{date.today().isoformat()}-consolidate{suffix}").expanduser()
    out.mkdir(parents=True, exist_ok=True)
    if not args.resume and any((out / f).exists() for f in ("requests.jsonl", "proposals.jsonl",
                                                            "entities.jsonl", "verify.jsonl")):
        print(f"{out} holds an earlier run: give another --out, or --resume", file=sys.stderr)
        return 2
    replay = None
    if args.fake == "pairing":
        judge, asker = pairing_judge, Asker(out, reply=keep_everything)
    else:
        from alfie_agent.night_jobs import consolidate
        judge = consolidate.judge_entity
        if args.replay:
            replay = Replay(args.replay)
            if not replay.table:
                print(f"{args.replay} holds no saved requests", file=sys.stderr)
                return 2
            asker = Asker(out, reply=replay)
            replay.asker = asker
        elif args.fake == "model":
            asker = Asker(out, reply=fake_model)
        elif args.fake:
            asker = Asker(out, reply=keep_everything)
        else:
            from alfie_agent.llm_client import LLMClient
            llm = LLMClient(args.llm, MODEL, timeout=(5, 120), temperature=args.temperature)
            asker = Asker(out, llm=llm)
    append(out / "runs.jsonl", {"t": time.time(), "gold": str(args.gold),
                                "entities": list(gold), "fake": args.fake,
                                "replay": args.replay, "verify": args.verify,
                                "temperature": args.temperature,
                                "max_requests": args.max_requests, "resume": args.resume})
    scores = run(gold, judge, asker, out, max_requests=args.max_requests, resume=args.resume)
    text = report(scores)
    if args.verify:
        proposals = [(p["entity"], p["item"]) for p in _read_jsonl(out / "proposals.jsonl")]
        vrows = verify_stage(gold, proposals, asker, out, resume=args.resume)
        scores["verify"] = score_verify(gold, proposals, vrows)
        text += "\n" + report_verify(scores["verify"])
    if replay is not None:
        text += (f"\nrequests not in the saved run: {sum(replay.missing.values())} (judge "
                 f"{replay.missing['judge']}, second look {replay.missing['verify']})")
    (out / "scores.json").write_text(json.dumps(scores, indent=2, ensure_ascii=False))
    (out / "report.txt").write_text(text + "\n")
    print("\n" + text + f"\n\nresults in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
