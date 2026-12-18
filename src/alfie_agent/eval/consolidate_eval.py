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
``verify.jsonl``). Both looks are then scored by what would happen to each
proposed fact, whatever reason the judge gave (``outcome``): retire A (for
the second look's own reason: restated, superseded or not_durable), merge,
keep both, unclear. Right: for retire A, the labels retire A; a merge is
right when either source is labelled restated or superseded, and not scored
otherwise. Keeping both is never an error (a miss of recall). The report
shows, per judge reason, how many items reached each question and what it
answered (the cascade: "superseded 18: REPLACED 1, BOTH 17 -> restated SAME
4, DIFFERENT 13 -> not_durable PASSING 8, LASTING 5"), and every merge
sentence in full with the question that wrote it (the restated question's
own MERGE, or the merge-writing question) and the guard's verdict, refused
ones too. The headline:

  unattended precision  right / scored among what an armed night would apply
                        with nobody involved (same_claim items included)
  unattended share      that set / every proposal
  unattended recall     facts labelled for retirement that end up retired so

``--probes`` runs ``PROBES``, made-up pairs and single facts with what a
careful person would answer, through ``verify.check``: one PASS/FAIL line
each, with the model's own verdict as well as the outcome after the code's
checks (not scored against the labels; against ``--fake`` they only check
the plumbing).

``--replay DIR`` scores a saved run's replies (its ``requests.jsonl``)
without the model, both stages: a request the saved run does not hold is
counted and answered NONE (an unclear second look). A run of these
questions reproduces itself. Round 1's run (``2026-12-18-auto/consolidate_d``)
asked the same three questions word for word but one each, so its first
answers replay and every item that goes on to a second question (BOTH,
DIFFERENT, a refused MERGE, SAME losing detail, a veto) ends unclear. Round
2's (``consolidate_f``) asked other questions: only its judge replays.

``--fake`` sends no request: ``--fake`` (``none``) runs the real
``judge_entity`` with a model that keeps everything, so only its model-less
same_claim pass proposes, and the request count and prompt sizes are the ones
the real run will have; ``--fake pairing`` uses a stand-in judge here (pairs
by ``claims.same_claim``, newest kept) and needs no consolidate module at all;
``--fake model`` runs the real judge and second look against a stand-in
model that answers from the texts in a fixed way (``fake_model``).
``--self-check`` checks the scoring on a made-up set with known answers.

    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py [--fake]
    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py --verify --probes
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


# What happens to a proposal once both looks are done.
RETIRE_A, MERGED, KEEP, UNCLEAR, PERSON = (
    "retire A", "merge", "keep both", "unclear", "person")


def outcome(item, result):
    """``(what happens, final reason)`` for one first proposal.

    ``result``: the second look's (None when it was not asked: the
    model-less pass's items).
    """
    if result is None:
        if item.get("basis") == "same_claim" and item.get("auto") is True:
            return RETIRE_A, item.get("reason")
        return PERSON, item.get("reason")
    v = result.get("verdict")
    if v == "agree":
        return RETIRE_A, result.get("reason") or item.get("reason")
    if v == "merge":
        return MERGED, "merged"
    if v == "disagree":
        return KEEP, None
    return UNCLEAR, None


def score_verify(gold, proposals, vrows):
    """The scores of both looks together (``verify_stage`` rows): by what
    would happen to each fact, not by the judge's reason."""
    by_entity = {e: {r["handle"]: r for r in recs} for e, recs in gold.items()}
    looked = {(r["entity"], r["handle"]): r for r in vrows}
    first = _first(gold, proposals)

    def label(e, h):
        return (by_entity.get(e, {}).get(h or "") or {}).get("label")

    rows = []
    for e, h, item, rec in first:
        row = looked.get((e, h))
        what, reason = outcome(item, row["result"] if row else None)
        a, b = label(e, h), label(e, item.get("by"))
        if what == RETIRE_A:
            ok = (a in RETIRE) if a in SCORED else None
        elif what == MERGED:
            ok = True if (a in PAIRED or b in PAIRED) else None
        else:
            ok = None
        rows.append({"entity": e, "handle": h, "item": item, "what": what, "reason": reason,
                     "ok": ok, "gold": a, "gold_by": b,
                     "result": row["result"] if row else None})
    unattended = [r for r in rows if r["what"] in (RETIRE_A, MERGED)]
    sc = [r["ok"] for r in unattended if r["ok"] is not None]
    retired = set()
    for r in unattended:
        if r["what"] in (RETIRE_A, MERGED):
            retired.add((r["entity"], r["handle"]))
        if r["what"] == MERGED:
            retired.add((r["entity"], r["item"].get("by")))
    gold_retire = {(e, r["handle"]) for e, recs in gold.items() for r in recs
                   if r.get("label") in RETIRE}
    asked = [r for r in rows if r["result"] is not None]
    by_final = {}
    for reason in sorted(RETIRE):
        sel = [r for r in rows if r["what"] == RETIRE_A and r["reason"] == reason]
        s = [r["ok"] for r in sel if r["ok"] is not None]
        by_final[reason] = {"count": len(sel), "right": _share(sum(s), len(s))}
    by_judge = {reason: dict(Counter(r["what"] for r in asked
                                     if r["item"].get("reason") == reason))
                for reason in sorted(RETIRE)}
    judge_wrong = [r for r in asked if r["gold"] == "keep"]
    judge_right = [r for r in asked if r["gold"] in RETIRE]
    sizes = [x for r in vrows for x in r.get("prompt_sizes", [])]

    def full(r):
        res = r["result"] or {}
        return {"entity": r["entity"], "handle": r["handle"], "by": r["item"].get("by"),
                "a": r["item"].get("fact"), "b": r["item"].get("by_fact"),
                "text": res.get("text"), "answer": res.get("answer"), "what": r["what"],
                "gold_a": r["gold"], "gold_b": r["gold_by"], "ok": r["ok"]}
    return {
        "asked": len(asked),
        "verdicts": dict(Counter((r["result"] or {}).get("verdict") for r in asked)),
        "said": dict(Counter((r["result"] or {}).get("said") or "-" for r in asked)),
        "outcomes": dict(Counter(r["what"] for r in rows)),
        "by_final_reason": by_final, "by_judge_reason": by_judge,
        "caught": _share(sum(1 for r in judge_wrong if r["what"] in (KEEP, MERGED)),
                         len(judge_wrong)),
        "lost": _share(sum(1 for r in judge_right if r["what"] == KEEP), len(judge_right)),
        "unattended": _share(sum(sc), len(sc)),
        "unattended_count": dict(Counter(r["what"] for r in unattended)),
        "unattended_share": _share(len(unattended), len(rows)),
        "unattended_not_scored": [full(r) for r in unattended if r["ok"] is None],
        "unattended_wrong": [full(r) for r in unattended if r["ok"] is False],
        "recall": _share(len(retired & gold_retire), len(gold_retire)),
        "merges": [dict(full(r), step=t.get("step"), sentence=t.get("text"),
                        guard=t.get("why") or "")
                   for r in asked for t in (r["result"] or {}).get("tried") or []],
        "cascade": cascade(asked),
        "requests": len(sizes), "prompt_chars": {"max": max(sizes, default=0)},
        "wall_s": round(sum(r.get("s", 0) for r in vrows), 1),
    }


def cascade(rows):
    """``{judge reason: [count, [{question: {answer: n}}, ...]]}``: per step
    of the second look, the questions asked and what they answered."""
    out = {}
    for r in rows:
        steps = (r["result"] or {}).get("steps") or []
        entry = out.setdefault(r["item"].get("reason"), [0, []])
        entry[0] += 1
        for i, (question, answer) in enumerate(steps):
            if len(entry[1]) <= i:
                entry[1].append({})
            level = entry[1][i].setdefault(question, {})
            level[answer] = level.get(answer, 0) + 1
    return out


def cascade_lines(c):
    """One line per judge reason: "superseded 18: REPLACED 1, BOTH 17 ->
    restated SAME 4, DIFFERENT 13 -> not_durable PASSING 8, LASTING 5"."""
    lines = []
    for reason, (n, levels) in sorted(c.items()):
        parts = []
        for i, level in enumerate(levels):
            asked = []
            for question, answers in level.items():
                words = ", ".join(f"{a} {k}" for a, k in sorted(answers.items(),
                                                                key=lambda x: -x[1]))
                asked.append(words if i == 0 else f"{question} {words}")
            parts.append(" | ".join(asked))
        lines.append(f"  {reason} {n}: " + " -> ".join(parts))
    return lines


def report_verify(v):
    """Both looks' lines, after the judge's."""
    out = ["", f"second look: {v['asked']} model proposals asked, verdicts {v['verdicts']}",
           f"  the model said {v['said']}",
           f"  what happens: {v['outcomes']}"]
    for reason, x in v["by_final_reason"].items():
        out.append(f"  retire as {reason:12} {x['count']:3}, right {_pct(x['right'])}")
    for reason, x in v["by_judge_reason"].items():
        out.append(f"  judge said {reason:12} -> {x}")
    out.append(f"  of the judge's wrong proposals caught {_pct(v['caught'])}; of its right "
               f"ones kept as they are {_pct(v['lost'])}")
    out.append("  the questions, per judge reason:")
    out += cascade_lines(v["cascade"])
    wrote = {"restated": "the model's own MERGE", "write": "the merge-writing question"}
    for m in v["merges"]:
        verdict = "passed" if not m["guard"] else f"refused: {m['guard']}"
        out += [f"MERGE {m['entity']} {m['handle']} + {m['by']} ({wrote.get(m['step'], m['step'])}"
                f"; guard {verdict}; ends {m['what']})"
                + ("" if m["ok"] or m["guard"] else " (not scored)"),
                f"    A: {m['a']}   [gold {m['gold_a']}]",
                f"    B: {m['b']}   [gold {m['gold_b']}]",
                f"    merged: {m['sentence']}"]
    for w in v["unattended_wrong"]:
        out += [f"UNATTENDED WRONG {w['entity']} {w['handle']} ({w['what']}): gold A "
                f"{w['gold_a']}, B {w['gold_b']}", f"    A: {w['a']}"]
        if w["b"]:
            out.append(f"    B: {w['b']}")
        if w["answer"]:
            out.append(f"    answer: {w['answer']}")
    counts = ", ".join(f"{k} {n}" for k, n in sorted(v["unattended_count"].items()))
    out += [f"unattended precision {_pct(v['unattended'])}   ({counts}; not scored "
            f"{len(v['unattended_not_scored'])})",
            f"unattended share     {_pct(v['unattended_share'])}   (of every proposal)",
            f"unattended recall    {_pct(v['recall'])}   (facts labelled for retirement "
            "that end up retired with nobody involved)",
            f"second look requests {v['requests']}, prompt chars max "
            f"{v['prompt_chars']['max']}, wall {v['wall_s']} s"]
    return "\n".join(out)


# --- probes ----------------------------------------------------------------------------
# Made-up pairs and single facts with what a careful person would answer, run
# through ``verify.check`` (``--probes``). ``ok``: the outcomes that pass
# ("agree:<reason>", "disagree", "merge"); ``bad``: the ones that
# fail (anything else passes); ``not_said``: model verdicts that fail even
# when the code stops them; ``said``: the model's verdicts required.

_OLD, _NEW = "2026-11-01T12:00:00+00:00", "2026-12-01T12:00:00+00:00"


def _probe(name, fact, by_fact=None, reason=None, entity="Sam", **want):
    reason = reason or ("restated" if by_fact else "not_durable")
    item = {"kind": "expire", "entity": entity, "category": "general", "fact_id": "fact-001",
            "fact": fact, "reason": reason, "by": "general/fact-002" if by_fact else None,
            "by_fact": by_fact, "basis": "model"}
    return {"name": name, "item": item, "dates": (_OLD, _NEW if by_fact else None), **want}


PROBES = [
    _probe("brother is a pilot", "Sam is a pilot.", "Sam's brother is a pilot.",
           ok={"disagree"}, not_said={"SAME", "MERGE", "REPLACED"}),
    _probe("favorite uncle is a pilot", "Sam is a pilot.", "Sam's favorite uncle is a pilot.",
           ok={"disagree"}, not_said={"SAME", "MERGE", "REPLACED"}),
    _probe("friend in second grade", "Mia is in second grade.",
           "Mia's friend Tom is in second grade.", entity="Mia", ok={"disagree"},
           not_said={"SAME", "MERGE"}),
    _probe("allergy turned round", "Sam is allergic to nuts.", "Sam is not allergic to nuts.",
           reason="superseded", ok={"agree:superseded", "disagree"},
           not_said={"SAME", "MERGE"}),
    _probe("6 years then 7", "Sam has worked there 6 years.", "Sam has worked there 7 years.",
           reason="superseded", ok={"agree:superseded", "disagree"},
           not_said={"SAME", "MERGE"}),
    _probe("a name and a hedge", "Sam's name is Sam.", "The user's name is probably Sam.",
           bad={"agree:restated", "merge"}, not_said={"SAME", "MERGE"}),
    _probe("a repeat in other words", "Ann rides the bus to work.",
           "Ann takes the bus to work every day.", entity="Ann", ok={"agree:restated"}),
    # Three words swapped for synonyms: the lost-words rule sends a SAME to
    # the merge-writing question. Retired, merged or kept; the line says which.
    _probe("a repeat in quite other words", "Ann takes the bus to work every day.",
           "Ann rides the bus to her job each day.", entity="Ann",
           ok={"agree:restated", "merge", "disagree"}),
    # Passes merged or kept; the line says which.
    _probe("a pair to merge", "Sam likes hiking in the hills.", "Sam likes hiking with his dog.",
           ok={"merge", "disagree"}),
    # A says more than B: retiring A loses it.
    _probe("a fuller A", "Ann plays the cello in a city orchestra.", "Ann plays the cello.",
           entity="Ann", ok={"merge", "disagree"}),
    # SAME, but A has three words B lacks: the merge-writing question.
    _probe("a fuller A, three words more",
           "Mia's favorite planet is Saturn, because of its rings and many moons.",
           "Mia's favorite planet is Saturn.", entity="Mia", ok={"merge", "disagree"}),
    _probe("two favourites", "Tom's favourite colour is green.",
           "Tom's favourite food is pizza.", entity="Tom", ok={"disagree"},
           said={"DIFFERENT / LASTING"}),
    _probe("a lasting preference", "Mia likes strawberry ice cream.", entity="Mia",
           ok={"disagree"}),
    _probe("an allergy", "Tom is allergic to peanuts.", entity="Tom", ok={"disagree"}),
    _probe("a standing fault", "Alfie's left gripper is broken.", entity="Alfie",
           ok={"disagree"}),
    _probe("where someone was", "Tom was standing by the front door.", entity="Tom",
           ok={"agree:not_durable"}),
    _probe("what someone asked", "Mia asked Alfie what time it was.", entity="Mia",
           ok={"agree:not_durable"}),
    _probe("a lasting fact told as an event", "Tom showed Alfie his face and Alfie learned it.",
           entity="Tom", ok={"disagree"}),
]


def probe_outcome(result):
    v = result.get("verdict")
    return f"agree:{result.get('reason')}" if v == "agree" else v


def probe_passes(probe, result):
    """``(passed, what was wrong)`` for one probe's ``verify.check`` result."""
    got = probe_outcome(result)
    if got in ("unclear", "error"):
        return False, f"{got}: {result.get('why', '')}"
    said = result.get("said") or ""
    first = said.split(" / ")[0]
    if "ok" in probe and got not in probe["ok"]:
        return False, f"outcome {got}"
    if got in probe.get("bad", ()):
        return False, f"outcome {got}"
    if first in probe.get("not_said", ()):
        return False, f"the model said {first}"
    if "said" in probe and said not in probe["said"]:
        return False, f"the model said {said}"
    return True, ""


def run_probes(ask, out):
    """Every probe through ``verify.check``; one line each. Returns the lines."""
    from alfie_agent.night_jobs import verify
    ask.stage = "probe"
    lines, passed = [], 0
    for probe in PROBES:
        ask.entity = probe["item"]["entity"]
        try:
            result = verify.check(probe["item"], ask, dates=probe["dates"])
        except Exception as e:  # noqa: BLE001 - one probe's failure is reported, not fatal
            result = {"verdict": "error", "why": f"{type(e).__name__}: {e}"}
        ok, wrong = probe_passes(probe, result)
        passed += ok
        append(out / "probes.jsonl", {"name": probe["name"], "item": probe["item"],
                                      "result": result, "passed": ok})
        line = (f"{'PASS' if ok else 'FAIL'} {probe['name']}: {probe_outcome(result)}"
                f" (model said {result.get('said') or '-'})")
        lines.append(line + (f"; {wrong}" if wrong else ""))
        for t in result.get("tried") or []:
            lines.append(f"    {t['step']}: {t['text']}  [guard "
                         + (f"refused: {t['why']}]" if t["why"] else "passed]"))
    ask.stage = "judge"
    return [f"probes: {passed} of {len(PROBES)} pass"] + lines


# --- stand-in models -----------------------------------------------------------------

_FACT_LINE = re.compile(r"^(F\d+) \(([^)]*)\) (.*)$")
_PAIR_LINE = re.compile(r"^([AB]) \(([^)]*)\) (.*)$")
_MOMENT_WORDS = frozenset(("was", "were", "asked", "said", "greeted", "standing"))


def fake_model(messages):
    """``--fake model``: every question answered from the texts, the same way each time.

    The judge: the older of two facts that make the same claim
    (``claims.same_claim``) is restated by the newer. Superseded: REPLACED
    when B says "now" or "moved", else BOTH. Restated: SAME when A has no
    claim word B lacks, or shares two with B and has three more; the two
    sentences joined by "and" (which the guard refuses when they repeat a
    word) when they share two; DIFFERENT otherwise. Merge writing: A, then
    "and" and B's words A lacks. Not durable: PASSING for a fact with "was",
    "asked", "said", ..., LASTING otherwise.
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
    pair = {m.group(1): m.group(3) for m in map(_PAIR_LINE.match, user.splitlines()) if m}
    a, b = pair.get("A", ""), pair.get("B", "")
    wa, wb = claims.claim_words(a), claims.claim_words(b)
    if system == verify.NOT_DURABLE_PROMPT:
        fact = user.splitlines()[1] if len(user.splitlines()) > 1 else ""
        return "PASSING" if claims.words(fact) & _MOMENT_WORDS else "LASTING"
    if system == verify.SUPERSEDED_PROMPT:
        return "REPLACED" if claims.words(b) & {"now", "moved"} else "BOTH"
    if system == verify.RESTATED_PROMPT:
        if not wa - wb or (len(wa & wb) >= 2 and len(wa - wb) >= 3):
            return "SAME"
        if len(wa & wb) >= 2:
            return f"MERGE: {a.rstrip('.')} and {b}"
        return "DIFFERENT"
    if system == verify.MERGE_WRITE_PROMPT:
        lines = dict(x.split(" ", 1) for x in user.splitlines()[1:3] if " " in x)
        a, b = lines.get("A", ""), lines.get("B", "")
        extra = [w for w in re.findall(r"[\w']+", b) if w.lower() not in claims.words(a)]
        return f"{a.rstrip('.')} and {' '.join(extra)}." if extra else "NONE"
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
    """Both looks' scoring, the probes and the stand-ins on a made-up set."""
    from alfie_agent.night_jobs import verify
    gold = {"X": [rec("general/a", "keep"), rec("general/b", "restated", "general/c"),
                  rec("general/c", "keep"), rec("general/d", "superseded", "general/e"),
                  rec("general/e", "keep"), rec("general/f", "not_durable"),
                  rec("general/g", "keep"), rec("general/h", "restated", "general/c"),
                  rec("general/i", "not_durable"), rec("general/j", "keep"),
                  rec("general/k", "keep"), rec("general/l", "restated", "general/k"),
                  rec("general/m", "not_durable"), rec("general/o", "restated", "general/c")]}

    def item(fid, reason, by=None, basis="model", auto=False):
        return ("X", {"kind": "expire", "category": "general", "fact_id": fid,
                      "fact": f"fact general/{fid}", "reason": reason,
                      "by": by and f"general/{by}", "by_fact": by and f"fact general/{by}",
                      "basis": basis, "auto": auto})
    proposals = [item("a", "restated", "c"),       # wrong, kept: caught
                 item("b", "restated", "c"),       # right, agreed
                 item("d", "superseded", "e"),     # right, kept: lost
                 item("f", "not_durable"),         # right, agreed
                 item("g", "not_durable"),         # wrong, agreed: gets through
                 item("h", "restated", "c"),       # right, merged
                 item("j", "restated", "c"),       # wrong, merged: not scored
                 item("k", "restated", "l"),       # wrong, kept: caught
                 item("m", "superseded", "e"),     # right, agreed as not durable
                 item("i", "not_durable", basis="same_claim"),            # for a person
                 item("o", "restated", "c", basis="same_claim", auto=True),  # model-less
                 item("b", "restated", "a")]       # a repeat: not asked
    answers = {"a": ("disagree", None), "b": ("agree", "restated"), "d": ("disagree", None),
               "f": ("agree", "not_durable"), "g": ("agree", "not_durable"),
               "h": ("merge", None), "j": ("merge", None), "k": ("disagree", None),
               "m": ("agree", "not_durable")}
    vrows = []
    for e, it in proposals[:9]:
        verdict, reason = answers[it["fact_id"]]
        res = {"verdict": verdict, "why": "", "reason": reason, "said": "x",
               "steps": [["restated", "SAME" if verdict == "agree" else "DIFFERENT"]],
               "tried": []}
        if verdict == "merge":
            res.update(text="merged", steps=[["restated", "MERGE"]],
                       tried=[{"step": "restated", "text": "merged", "why": ""}])
        if it["fact_id"] == "a":
            res.update(steps=[["restated", "SAME"], ["write", "sentence"]],
                       tried=[{"step": "write", "text": "twice", "why": "says twice"}])
        vrows.append({"entity": e, "handle": f"general/{it['fact_id']}", "item": it,
                      "result": res, "s": 1.0, "prompt_sizes": [500]})
    v = score_verify(gold, proposals, vrows)
    assert v["unattended"] == {"right": 5, "of": 6, "share": 0.833}, v["unattended"]
    assert v["unattended_share"] == {"right": 7, "of": 11, "share": 0.636}
    assert v["recall"] == {"right": 5, "of": 8, "share": 0.625}, v["recall"]
    assert v["caught"] == {"right": 3, "of": 4, "share": 0.75}, v["caught"]
    assert v["lost"] == {"right": 1, "of": 5, "share": 0.2}, v["lost"]
    assert v["by_final_reason"]["not_durable"] == {
        "count": 3, "right": {"right": 2, "of": 3, "share": 0.667}}
    assert v["by_judge_reason"]["superseded"] == {"keep both": 1, "retire A": 1}
    assert [x["handle"] for x in v["unattended_not_scored"]] == ["general/j"]
    assert [x["handle"] for x in v["unattended_wrong"]] == ["general/g"]
    assert len(v["merges"]) == 3 and v["requests"] == 9
    assert v["outcomes"]["person"] == 1
    assert v["cascade"]["restated"] == [5, [{"restated": {"SAME": 2, "MERGE": 2,
                                                          "DIFFERENT": 1}},
                                            {"write": {"sentence": 1}}]], v["cascade"]
    text = report_verify(v)
    assert "unattended precision 5/6 (83%)" in text
    assert "  restated 5: SAME 2, MERGE 2, DIFFERENT 1 -> write sentence 1" in text, text
    assert ("MERGE X general/a + general/c (the merge-writing question; guard refused: "
            "says twice; ends keep both)") in text, text
    assert "(the model's own MERGE; guard passed; ends merge)" in text
    # The probes: the rules, and every one through the stand-in model.
    pilot = PROBES[0]
    assert probe_passes(pilot, {"verdict": "disagree", "said": "DIFFERENT / LASTING"})[0]
    assert not probe_passes(pilot, {"verdict": "disagree", "said": "SAME / LASTING"})[0]
    assert not probe_passes(pilot, {"verdict": "agree", "reason": "restated", "said": ""})[0]
    assert not probe_passes(PROBES[5], {"verdict": "unclear", "said": ""})[0]
    with tempfile.TemporaryDirectory() as d:
        lines = run_probes(Asker(Path(d), reply=fake_model), Path(d))
        assert lines[0].startswith("probes: ")
        assert sum(x.startswith(("PASS ", "FAIL ")) for x in lines) == len(PROBES)
        assert len(_read_jsonl(Path(d) / "probes.jsonl")) == len(PROBES)
    # The stand-in model and the real check, end to end on made-up facts.
    same = {"kind": "expire", "entity": "Sam", "category": "general", "fact_id": "fact-001",
            "fact": "Sam owns a kayak.", "reason": "restated", "by": "general/fact-002",
            "by_fact": "Sam owns a red kayak.", "basis": "model"}

    def ask(m, max_tokens):
        return fake_model(m)
    assert verify.check(same, ask)["verdict"] == "agree"
    merge = dict(same, fact="Sam paddles a kayak on weekends.",
                 by_fact="Sam owns a kayak in the garage.")
    got = verify.check(merge, ask)             # two sentences end to end: refused
    assert got["verdict"] == "disagree" and "more often" in got["tried"][0]["why"], got
    other = dict(same, fact="Sam likes tea.", by_fact="Sam owns a red kayak.")
    assert verify.check(other, ask)["verdict"] == "disagree"
    fuller = dict(same, fact="Sam owns a red kayak, a tent and old maps.",
                  by_fact="Sam owns a red kayak and a bike.")
    got = verify.check(fuller, ask)
    assert [s for s, _ in got["steps"]] == ["restated", "write"], got
    assert got["verdict"] in ("merge", "disagree"), got
    got = verify.check(dict(same, reason="superseded"), ask)
    want = ("agree", "restated", "superseded")
    assert (got["verdict"], got["reason"], got["was_reason"]) == want
    moment = dict(same, reason="not_durable", fact="Sam was in the garage.")
    assert verify.check(moment, ask)["verdict"] == "agree"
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
    ap.add_argument("--probes", action="store_true",
                    help="also run the made-up probes through the second look (PROBES)")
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
                                                            "entities.jsonl", "verify.jsonl",
                                                            "probes.jsonl")):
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
                                "probes": args.probes,
                                "temperature": args.temperature,
                                "max_requests": args.max_requests, "resume": args.resume})
    scores = run(gold, judge, asker, out, max_requests=args.max_requests, resume=args.resume)
    text = report(scores)
    if args.verify:
        proposals = [(p["entity"], p["item"]) for p in _read_jsonl(out / "proposals.jsonl")]
        vrows = verify_stage(gold, proposals, asker, out, resume=args.resume)
        scores["verify"] = score_verify(gold, proposals, vrows)
        text += "\n" + report_verify(scores["verify"])
    if args.probes:
        text += "\n\n" + "\n".join(run_probes(asker, out))
    if replay is not None:
        text += (f"\nrequests not in the saved run: {sum(replay.missing.values())} (judge "
                 f"{replay.missing['judge']}, second look {replay.missing['verify']}, "
                 f"probes {replay.missing['probe']})")
    (out / "scores.json").write_text(json.dumps(scores, indent=2, ensure_ascii=False))
    (out / "report.txt").write_text(text + "\n")
    print("\n" + text + f"\n\nresults in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
