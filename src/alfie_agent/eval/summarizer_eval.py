#!/usr/bin/env python3
r"""
summarizer_eval — what facts would another summarizer prompt file?

Stop the agent first (``alfie stop agent``) and serve the model by hand: the
model has one working slot, and a second client beside the live agent took the
engine down on 2026-12-16 and 2026-12-17. Requests here are strictly
sequential, and none is pinned (the summarizer sends its own system prompt).
Start the agent again afterwards (``alfie start agent``).

After each conversation ``harness.summarize`` asks the model for a summary and
the facts to file. This replays the logged conversations
(``~/.alfie_agent/conversations/<date>/<time>.jsonl``, read only) through it
with the shipped system prompt (``current``) or a candidate
(``eval/summarizer_prompts/<name>.txt``), and reports what each would file.

What ``summarize`` was handed is rebuilt from the log as ``agent_node`` builds
it: a ``turn`` event's ``heard`` and ``speaker`` make the user turn, the
``reply`` event what was said (``take_style``, ``strip_voice_tags``, the
token-budget trim), a ``cancel`` event cuts a reply down to what was heard or
takes it out. The log does not hold the summarizer's input, only its output
(the ``summary`` event): that is scored as the pseudo-prompt ``logged``, at no
cost. Each rebuilt history is checked against the ``history`` the next turn
event recorded (``history agrees``, by date): all of 12-17 and 12-18 agree;
older logs come from a node that recorded a cut or merged reply another way,
and are rebuilt as today's node would hand them over. A conversation whose
turns were all cut off before a turn event (its words are not in the log) is
not replayed. The names the summarizer is told are today's
(``entities.names_for_prompt`` on ``--vault``, without the voice, face and
pet names the node adds from its cache).

Scores, per prompt:

  facts         filed per conversation, and how many conversations file none.
  durable kept  against the hand labels (``--gold``): a fact the shipped prompt
                filed is in the vault with ``source_doc`` naming its episode
                note, whose time ties it to its conversation (the log's
                ``summary`` event follows the note within seconds). Of the tied
                facts labelled ``keep``, ``restated`` or ``superseded`` (a
                durable kind of claim, whatever happened to it later), how
                many the prompt still files: ``claims.same_claim`` either way
                round, or 70 % of the labelled fact's content words.
  passing filed of the tied facts labelled ``not_durable``, how many it still
                files. A good prompt keeps the first high and drives this down.
  recall echo   conversations in which Alfie answered from memory (a
                ``vault_search``/``vault_read``/``fact_get`` call, the
                prefetch's earlier-conversations leg, or a reply sentence that
                restates the ``# Earlier days`` / ``# Recent context`` text),
                listed with the facts each prompt files for them; a fact is
                marked ECHO when most of its words are in what his memory
                showed him or what he said, and fewer in what the people
                said. The target is none.
  summary       mean length, empty ones; ``-v`` prints the logged summary and
                each prompt's side by side for the first 10 conversations.

Written to ``--out``: ``requests.jsonl`` (every request and reply, as it
happens), ``conversations.jsonl`` (what was rebuilt), ``facts.jsonl`` (one row
per conversation, prompt and fact, with its tie and label), ``scores.json``,
``report.txt``. ``--rescore <dir>`` scores such a folder again without the
model (and without the logs, which are deleted after 30 days); ``--resume``
carries on a cut-off run in ``--out``.

``--fake`` sends no request: a canned model files every long line, Alfie's own
too under ``first``, the prompt shipped until 2026-12-18 (the echo the others
should not have).
``--self-check`` checks the rebuild and the scoring on made-up conversations.

    PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/summarizer_eval.py \
        --prompt current first examples cap [--fake] [-v]
"""
import argparse
import json
import re
import sys
import time
from collections import Counter
from dataclasses import fields
from datetime import date, datetime, timedelta, timezone
from pathlib import Path

LOGS = Path.home() / ".alfie_agent/conversations"
GOLD = Path.home() / "alfie_data/llm_eval/memory_gold/gold.jsonl"
VAULT = Path.home() / "obsidian"
PROMPTS = Path(__file__).resolve().parent / "summarizer_prompts"
MODEL = "dist/qwen4-35B-A3B-q4f16_1-dt"
# agent_node's defaults, which the summary runs on: the client's temperature
# (summarize passes none of its own) and the episode's token budget.
TEMPERATURE = 0.7
ACTIVE_TOKEN_BUDGET = 2000
MAX_TOKENS = 512            # summarize's own default

DURABLE = frozenset(("keep", "restated", "superseded"))
PASSING = frozenset(("not_durable",))
RECALL_TOOLS = frozenset(("vault_search", "vault_read", "fact_get"))
LOGGED = "logged"           # the pseudo-prompt: what the shipped prompt filed back then
MATCH_SHARE = 0.7           # of the labelled fact's content words
ECHO_SHARE = 0.6            # of a fact's content words, in what memory showed him
# A reply sentence restates the earlier days when one line of them holds 70 %
# of its content words. Fewer than 5 words, or the whole section instead of
# one line, flagged "E-stop cleared, I can move again." beside a recent clear.
RESTATE_SHARE = 0.7
RESTATE_MIN_WORDS = 5
TIE_WINDOW_S = 900          # episode note -> the log's summary event
MEMORY_HEADERS = ("# Memory\n", "# Earlier days\n", "# Recent context\n")
DAYS_HEADERS = ("# Earlier days\n", "# Recent context\n")
_SENTENCE = re.compile(r"(?<=[.!?])\s+")
_CONTEXT = re.compile(r"<context>(.*?)</context>", re.DOTALL)


# --- the logs -------------------------------------------------------------------

def read_jsonl(path):
    if not Path(path).exists():
        return []
    rows = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass        # a line torn by a power cut
    return rows


def append(path, row):
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
        f.flush()


def _speaker(d):
    from alfie_agent.participants import Speaker
    if not isinstance(d, dict):
        return None
    known = {f.name for f in fields(Speaker)}
    return Speaker(**{k: (tuple(v) if isinstance(v, list) else v)
                      for k, v in d.items() if k in known})


def _agrees(history, turns):
    """Does a turn event's logged ``history`` hold the rebuilt ``turns``?

    The node logs the history as the model saw it (``faithful_history``: each
    turn's messages with the retrieved context, tool calls and results, trimmed
    by its own budget), or the plain turns. So: its final replies and the user
    messages that end with what was heard must match the rebuilt pairs from
    the end, one for one, and none may be left over.
    """
    from alfie_agent.speakable import strip_voice_tags, take_style

    def text(content):          # a turn with a picture carries a list of parts
        if isinstance(content, list):
            content = " ".join(p.get("text", "") for p in content if isinstance(p, dict))
        return " ".join(str(content or "").split())
    # One group per turn: it opens with the user's message and ends with the
    # final reply; a picture or a nudge between tool calls is a user message too.
    groups = []
    for m in history:
        final = groups and groups[-1][-1].get("role") == "assistant" and \
            "<tool_call>" not in str(groups[-1][-1].get("content"))
        if m.get("role") == "user" and (not groups or final):
            groups.append([])
        if groups:
            groups[-1].append(m)
    users = [text(g[0].get("content")) for g in groups]
    finals = [text(strip_voice_tags(take_style(str(g[-1].get("content") or ""))[1]))
              for g in groups]
    pairs = [(text(turns[i]["content"]), text(turns[i + 1]["content"]))
             for i in range(0, len(turns) - 1, 2)]
    if len(finals) > len(pairs) or (pairs and not finals):
        return False        # a budget trim keeps at least the last turn
    tail = pairs[len(pairs) - len(finals):] if finals else []
    users = users[len(users) - len(finals):] if finals else []
    return len(users) == len(finals) and all(
        u.endswith(heard) and said.endswith(final)
        for u, final, (heard, said) in zip(users, finals, tail))


def rebuild(events, budget=ACTIVE_TOKEN_BUDGET):
    """The turns ``agent_node`` hands ``summarize`` for one logged conversation.

    Returns ``{"turns", "speakers", "checked", "agreed", "lost"}``: the turns,
    the names identified as speakers (``Roster.names``), how many later turn
    events recorded a history and how many of those hold the rebuilt one
    (``_agrees``), and how many heard replies could not be put back (their
    words are not logged).
    """
    from alfie_agent import harness
    from alfie_agent.participants import user_turn
    from alfie_agent.speakable import strip_voice_tags, take_style

    turns, asked, recorded, tooled, names = [], {}, {}, set(), set()
    checked = agreed = lost = 0

    def take_out(pair):
        if turns and turns[-1] is pair[1]:
            del turns[-2:]

    def replace(pair, text):
        if turns and turns[-1] is pair[1]:
            turns[-1:] = [{"role": "assistant", "content": text}]

    for e in events:
        ev, tid = e.get("ev"), e.get("turn")
        if ev == "turn" and "heard" in e:
            if "history" in e:
                checked += 1
                agreed += _agrees(e["history"] or [], turns)
            sp = _speaker(e.get("speaker"))
            asked[tid] = user_turn(e["heard"], sp)
            if sp is not None and sp.name:
                names.add(sp.name)
        elif ev == "tool":
            tooled.add(tid)
        elif ev == "reply" and tid in asked:
            if e.get("superseded") or e.get("failed") or e.get("passed") or e.get("unsaid"):
                continue
            spoken = [c for c in e.get("spoken") or [] if c]
            raw = " ".join(spoken).strip() or (e.get("reply") or "").strip()
            said = strip_voice_tags(take_style(raw)[1])
            if said:
                pair = (asked[tid], {"role": "assistant", "content": said})
                turns[:] = harness.budget_trim(turns + list(pair), budget)
                recorded[tid] = (pair, [strip_voice_tags(c) for c in spoken])
        elif ev == "cancel":
            heard = (e.get("heard") or "").strip()
            if tid in recorded:
                pair, clauses = recorded.pop(tid)
                if e.get("merged"):
                    take_out(pair)
                    continue
                # _cut_recorded: the clauses heard, in order (fillers between).
                n, at = 0, 0
                for c in clauses:
                    i = heard.find(c, at)
                    if not c or i < 0:
                        break
                    n, at = n + 1, i + len(c)
                if n == len(clauses):
                    continue
                if n:
                    replace(pair, " ".join(clauses[:n]) + "—")
                elif heard:
                    replace(pair, heard + "—")
                elif tid not in tooled:
                    take_out(pair)
            elif heard and not e.get("merged"):
                if tid in asked:
                    turns += [asked[tid], {"role": "assistant", "content": heard + "—"}]
                else:
                    lost += 1
    return {"turns": turns, "speakers": sorted(names), "checked": checked,
            "agreed": agreed, "lost": lost}


def _sections(system_prompt, headers):
    """The memory sections that trail an episode's system prompt."""
    text = system_prompt or ""
    starts = [i for i in (text.find(h) for h in headers) if i >= 0]
    if not starts:
        return ""
    return text[min(starts):]


def _words(text):
    from alfie_agent import claims
    return claims.content_words("", text)


def _share(part, whole):
    return len(part & whole) / len(part) if part else 0.0


def recall_of(events, turns):
    """How Alfie answered from memory in a conversation: ``(reasons, memory)``.

    ``memory`` is everything his memory showed him there: the trailing memory
    sections of the system prompt, each turn's retrieved ``<context>`` block
    and the recall tools' results.
    """
    opened = next((e for e in events if e.get("ev") == "open"), {})
    prompt = opened.get("system_prompt") or ""
    days = _sections(prompt, DAYS_HEADERS)
    memory = [_sections(prompt, MEMORY_HEADERS)]
    reasons = []
    for e in events:
        if e.get("ev") == "turn":
            memory += _CONTEXT.findall(e.get("message") or "")
            if (e.get("prefetch") or {}).get("earlier"):
                reasons.append("earlier conversations retrieved")
                days += "\n" + "\n".join(_CONTEXT.findall(e.get("message") or ""))
        elif e.get("ev") == "tool" and e.get("name") in RECALL_TOOLS:
            reasons.append(f"called {e['name']}")
            memory.append(json.dumps(e.get("result"), ensure_ascii=False, default=str))
    lines = [_words(line) for line in days.splitlines() if line.strip()]
    for t in turns:
        if t.get("role") != "assistant":
            continue
        for sentence in _SENTENCE.split(t.get("content") or ""):
            w = _words(sentence)
            if len(w) >= RESTATE_MIN_WORDS and any(
                    _share(w, line) >= RESTATE_SHARE for line in lines):
                reasons.append("a reply restates earlier days or recent context")
                break
    return sorted(set(reasons)), "\n".join(m for m in memory if m)


def load_conversation(path, budget=ACTIVE_TOKEN_BUDGET):
    """One logged conversation as the eval needs it, or None with no turn and
    no summary. One with a summary but no turn whose words were logged is
    kept as ``skipped``: never replayed, but a fact it filed must not be tied
    to the conversation after it."""
    events = read_jsonl(path)
    built = rebuild(events, budget)
    summary = next((e for e in reversed(events) if e.get("ev") == "summary"), None)
    if not built["turns"] and summary is None:
        return None
    reasons, memory = recall_of(events, built["turns"])
    path = Path(path)
    return {"name": f"{path.parent.name}/{path.stem}", **built,
            "skipped": not built["turns"],
            "logged": None if summary is None else {
                "summary": summary.get("summary") or "",
                "facts": summary.get("facts") or []},
            "summary_t": None if summary is None else summary.get("t"),
            "recall": reasons, "memory": memory,
            "people_said": "\n".join(t.get("content") or "" for t in built["turns"]
                                     if t.get("role") == "user"),
            "alfie_said": "\n".join(t.get("content") or "" for t in built["turns"]
                                    if t.get("role") == "assistant")}


def choose(logs, *, since=None, days=None, limit=None, today=None):
    """The conversation files, oldest first: from ``since`` (a date), the last
    ``days`` local dates, and at most the newest ``limit``."""
    today = today or date.today()
    first = since
    if days:
        cut = today - timedelta(days=days - 1)
        first = max(first, cut) if first else cut
    files = []
    for day in sorted(p for p in Path(logs).expanduser().glob("*") if p.is_dir()):
        try:
            d = date.fromisoformat(day.name)
        except ValueError:
            continue
        if first is None or d >= first:
            files += sorted(day.glob("*.jsonl"))
    return files[-limit:] if limit else files


# --- the gold labels and the tie -----------------------------------------------

def _stamp(source_doc):
    """The UTC time of an episode note's name (``memory/episodes/<stamp>.md``)."""
    try:
        stamp = Path(str(source_doc)).stem
        return datetime.strptime(stamp, "%Y-%m-%d-%H%M%S").replace(
            tzinfo=timezone.utc).timestamp()
    except ValueError:
        return None


def tie_gold(gold, vault_facts, convs):
    """``{conversation name: [gold record + "tied_by"]}`` and the counts.

    ``vault_facts``: ``{(entity, category, id): source_doc}``. A labelled fact
    ties to the conversation whose logged summary followed its episode note
    within ``TIE_WINDOW_S``, the nearest; ``text`` says the fact's own text is
    among that summary's facts too.
    """
    timed = sorted((c["summary_t"], c["name"], c) for c in convs if c.get("summary_t"))
    ties, counts = {}, Counter()
    for rec in gold:
        if rec.get("label") is None:
            continue
        counts["labelled"] += 1
        source = vault_facts.get((rec["entity"], rec["category"], rec["id"]))
        stamp = _stamp(source) if source else None
        if stamp is None:
            counts["no_source"] += 1
            continue
        near = [(t - stamp, c) for t, _, c in timed if 0 <= t - stamp <= TIE_WINDOW_S]
        if not near:
            counts["no_conversation"] += 1
            continue
        conv = min(near, key=lambda x: x[0])[1]
        if conv.get("skipped"):
            counts["skipped_conversation"] += 1
            continue
        filed = (conv["logged"] or {}).get("facts") or []
        texts = {str(f.get("fact") or "").strip() for f in filed if isinstance(f, dict)}
        by = "text" if rec["fact"].strip() in texts else "time"
        counts[f"tied_by_{by}"] += 1
        ties.setdefault(conv["name"], []).append({**rec, "tied_by": by})
    counts["conversations"] = len(ties)
    return ties, dict(counts)


def vault_sources(vault_root, entities_wanted):
    """``{(entity, category, id): source_doc}`` for the entities named, read only."""
    from alfie_agent.tools import facts, vault
    vault.configure(vault_root)
    out = {}
    for entity in sorted(entities_wanted):
        for f in facts.all_facts(entity, include_invalid=True):
            out[(entity, f.get("category"), f.get("id"))] = f.get("source_doc")
    return out


# --- scoring --------------------------------------------------------------------

def same_fact(entity, labelled, filed):
    """Does ``filed`` make the claim the labelled fact made?"""
    from alfie_agent import claims
    if claims.same_claim(labelled, filed) or claims.same_claim(filed, labelled):
        return True
    want = claims.content_words(entity, labelled)
    got = claims.content_words(entity, filed)
    return bool(want) and len(want & got) >= MATCH_SHARE * len(want)


def is_echo(conv, fact):
    """In a conversation where he answered from memory: the fact's words are
    mostly in what his memory showed him or what he said, and fewer are in
    what the people said. His answer words a recollection his own way ("a big
    monitor" for the digest's "a large monitor"), so it counts as well."""
    from alfie_agent import claims
    w = claims.content_words(fact.get("entity") or "", fact.get("fact") or "")
    mem = _share(w, _words((conv.get("memory") or "") + "\n" + (conv.get("alfie_said") or "")))
    return mem >= ECHO_SHARE and mem > _share(w, _words(conv.get("people_said") or ""))


def _pct(right, of):
    return {"right": right, "of": of, "share": round(right / of, 3) if of else None}


def score(convs, results, ties):
    """The scores per prompt. ``results``: ``{prompt: {conversation name:
    {"summary", "facts"} or None (no answer)}}``; ``ties`` from ``tie_gold``.

    Also returns the fact rows (``facts.jsonl``)."""
    by_name = {c["name"]: c for c in convs}
    scores, rows = {}, []
    for prompt, res in results.items():
        answered = {n: r for n, r in res.items() if r is not None and n in by_name}
        n_facts = [len(r["facts"]) for r in answered.values()]
        lengths = [len(r["summary"]) for r in answered.values()]
        kept = Counter()
        unmatched, passing = [], []
        echo = []
        for name, r in answered.items():
            conv = by_name[name]
            matched = {}
            for rec in ties.get(name, []):
                hit = next((f["fact"] for f in r["facts"]
                            if same_fact(rec["entity"], rec["fact"], f["fact"])), None)
                label = rec["label"]
                kept[(label, hit is not None)] += 1
                if hit is not None:
                    matched.setdefault(hit, []).append(rec)
                if label in DURABLE and hit is None:
                    unmatched.append({"conversation": name, "handle": rec["handle"],
                                      "entity": rec["entity"], "label": label,
                                      "fact": rec["fact"], "tied_by": rec["tied_by"],
                                      "filed": [f["fact"] for f in r["facts"]]})
                if label in PASSING and hit is not None:
                    passing.append({"conversation": name, "handle": rec["handle"],
                                    "fact": rec["fact"], "filed": hit})
            flagged = []
            for f in r["facts"]:
                recs = matched.get(f["fact"], [])
                mark = bool(conv.get("recall")) and is_echo(conv, f)
                flagged.append(mark)
                rows.append({"conversation": name, "prompt": prompt, **f,
                             "tied": [x["handle"] for x in recs],
                             "label": [x["label"] for x in recs], "echo": mark,
                             "recall": bool(conv.get("recall"))})
            if conv.get("recall"):
                echo.append({"conversation": name, "why": conv["recall"],
                             "facts": [{**f, "echo": m} for f, m in zip(r["facts"], flagged)]})

        def share(labels):
            return _pct(sum(v for (lab, hit), v in kept.items() if lab in labels and hit),
                        sum(v for (lab, _), v in kept.items() if lab in labels))
        scores[prompt] = {
            "conversations": len(answered),
            "no_answer": sum(1 for r in res.values() if r is None),
            "facts": sum(n_facts),
            "facts_mean": round(sum(n_facts) / len(n_facts), 2) if n_facts else None,
            "none_filed": sum(1 for n in n_facts if n == 0),
            "summary_chars_mean": round(sum(lengths) / len(lengths)) if lengths else None,
            "empty_summaries": sum(1 for n in lengths if n == 0),
            "durable_kept": share(DURABLE),
            "passing_filed": share(PASSING),
            "unsure_filed": share({"unsure"}),
            "unmatched_durable": unmatched,
            "matched_passing": passing,
            "recall_conversations": len(echo),
            "echo_facts": sum(1 for e in echo for f in e["facts"] if f["echo"]),
            "recall_facts": sum(len(e["facts"]) for e in echo),
            "recall": echo,
        }
    return scores, rows


def _p(s):
    return f"{s['right']}/{s['of']} ({s['share']:.0%})" if s["of"] else "-"


def report(scores, convs, tie_counts, results, verbose=False):
    """The scores as text: the table of prompts first, then what a person checks."""
    out = []
    checked = sum(c["checked"] for c in convs)
    agreed = sum(c["agreed"] for c in convs)
    out.append(f"{len(convs)} conversations; rebuilt history agrees with the logged one on "
               f"{agreed}/{checked} later turns; {sum(c['lost'] for c in convs)} heard "
               "replies not in the log")
    days = {}
    for c in convs:
        day = days.setdefault(c["name"].split("/")[0], [0, 0])
        day[0], day[1] = day[0] + c["agreed"], day[1] + c["checked"]
    # Older logs come from a node that recorded a cut or merged reply another way.
    out.append("  by date: " + ", ".join(f"{d[5:]} {a}/{n}" for d, (a, n) in sorted(days.items())
                                         if n))
    if tie_counts:
        out.append(f"gold: {tie_counts.get('labelled', 0)} labelled facts, tied "
                   f"{tie_counts.get('tied_by_text', 0) + tie_counts.get('tied_by_time', 0)} "
                   f"({tie_counts.get('tied_by_text', 0)} confirmed by their text) to "
                   f"{tie_counts.get('conversations', 0)} conversations; "
                   f"{tie_counts.get('no_conversation', 0)} from before the logs, "
                   f"{tie_counts.get('skipped_conversation', 0)} from conversations not "
                   "replayed, "
                   f"{tie_counts.get('no_source', 0)} not found in the vault")
    out.append("")
    out.append(f"{'prompt':12} {'convs':>5} {'facts':>5} {'mean':>5} {'none':>5} "
               f"{'durable kept':>14} {'passing filed':>14} {'echo':>7} {'summary':>8}")
    for prompt, s in scores.items():
        out.append(f"{prompt:12} {s['conversations']:5} {s['facts']:5} "
                   f"{s['facts_mean'] if s['facts_mean'] is not None else '-':>5} "
                   f"{s['none_filed']:5} {_p(s['durable_kept']):>14} "
                   f"{_p(s['passing_filed']):>14} "
                   f"{s['echo_facts']:>3}/{s['recall_facts']:<3} "
                   f"{s['summary_chars_mean'] or 0:>8}"
                   + (f"  ({s['no_answer']} unanswered)" if s["no_answer"] else "")
                   + (f"  ({s['empty_summaries']} empty summaries)"
                      if s["empty_summaries"] else ""))
    out.append("  durable kept: of the tied keep/restated/superseded facts, still filed. "
               "passing filed: of the tied not_durable, still filed (lower is better). "
               "echo: facts taken from his own recollection / all facts filed in "
               "conversations where he answered from memory.")
    for prompt, s in scores.items():
        if s["recall"]:
            out += ["", f"== recall conversations, {prompt}"]
            for e in s["recall"]:
                out.append(f"  {e['conversation']} ({'; '.join(e['why'])}):"
                           + ("" if e["facts"] else " no facts"))
                out += [f"    {'ECHO ' if f['echo'] else '     '}{f['entity']}: {f['fact']}"
                        for f in e["facts"]]
    for prompt, s in scores.items():
        if s["unmatched_durable"]:
            out += ["", f"== durable facts {prompt} did not file (check the matcher)"]
            for u in s["unmatched_durable"]:
                out.append(f"  {u['conversation']} {u['entity']} {u['handle']} [{u['label']}, "
                           f"tied by {u['tied_by']}]: {u['fact']}")
                out += [f"      filed: {f}" for f in u["filed"]] or ["      filed: nothing"]
        if s["matched_passing"] and prompt != LOGGED:
            out += ["", f"== passing facts {prompt} still filed"]
            out += [f"  {m['conversation']} {m['handle']}: {m['fact']}\n      as: {m['filed']}"
                    for m in s["matched_passing"]]
    if verbose:
        out += ["", "== summaries, first 10 conversations"]
        for conv in convs[:10]:
            out.append(f"  {conv['name']}")
            for prompt, res in results.items():
                r = res.get(conv["name"])
                out.append(f"    {prompt:10} {r['summary'] if r else '(no answer)'}")
    return "\n".join(out)


# --- the model ------------------------------------------------------------------

def load_prompt(name):
    """``current`` (``harness._SUMMARIZER_SYS``) or ``summarizer_prompts/<name>.txt``.

    In a prompt file a line starting with ``#`` is a comment (why the next
    sentence is there); the other lines are joined with single spaces into
    one line, as the shipped prompt is.
    """
    if name == "current":
        from alfie_agent import harness
        return harness._SUMMARIZER_SYS
    path = Path(name) if name.endswith(".txt") else PROMPTS / f"{name}.txt"
    lines = [ln.strip() for ln in path.read_text(encoding="utf-8").splitlines()]
    return " ".join(ln for ln in lines if ln and not ln.startswith("#"))


class Recorder:
    """The ``llm`` handed to ``harness.summarize``: sends to the model (or the
    ``--fake`` stand-in) and writes each request and reply to ``requests.jsonl``."""

    def __init__(self, out, *, llm=None, reply=None, temperature=TEMPERATURE):
        self.out, self.llm, self.reply, self.temperature = out, llm, reply, temperature
        self.conv = self.prompt = ""
        self.n = 0

    def stream_completion(self, messages, *, is_current, max_tokens=None, **kw):
        chars = sum(len(m.get("content") or "") for m in messages)
        t0 = time.monotonic()
        error = None
        try:
            if self.reply is not None:
                text = self.reply(messages)
            else:
                text = self.llm.stream_completion(messages, is_current=is_current,
                                                  max_tokens=max_tokens, **kw)
        except Exception as e:  # noqa: BLE001 - written down, then raised
            text, error = None, f"{type(e).__name__}: {e}"
        dt = time.monotonic() - t0
        self.n += 1
        append(self.out / "requests.jsonl",
               {"t": time.time(), "conversation": self.conv, "prompt": self.prompt,
                "n": self.n, "prompt_chars": chars, "max_tokens": max_tokens,
                "temperature": self.temperature, "s": round(dt, 2), "messages": messages,
                "reply": None if text is None else str(text), "error": error})
        print(f"  {self.n:4} {self.conv:18} {self.prompt:10} {chars:6} chars {dt:5.1f}s "
              f"{len(text or '')} back" + (f" ERROR {error}" if error else ""), flush=True)
        if error:
            raise RuntimeError(error)
        return None if text is None else str(text)


def fake_reply(messages):
    """The ``--fake`` model: files every line of four words or more, Alfie's
    own too unless the prompt says to take facts only from what people said
    (the echo the first prompt had: ``summarizer_prompts/first.txt``)."""
    own = "only from what people said" not in messages[0]["content"]
    convo = messages[-1]["content"].split("\n\n")[0]
    facts = []
    for line in convo.splitlines():
        who, _, said = line.partition(": ")
        who = who.replace(" (probably)", "")
        if len(said.split()) < 4 or (who == "Alfie" and not own):
            continue
        facts.append({"entity": who if who not in ("User", "Someone") else "User",
                      "category": "general", "fact": f"{who} said: {said}"})
    return json.dumps({"summary": f"A conversation of {len(convo.splitlines())} lines.",
                       "facts": facts})


def run(convs, prompts, llm, *, names, max_tokens=MAX_TOKENS, done=frozenset()):
    """Each conversation once per prompt, in order; three failures in a row stop it."""
    from alfie_agent import harness
    failures = 0
    for conv in convs:
        for name, text in prompts.items():
            if (conv["name"], name) in done:
                continue
            llm.conv, llm.prompt = conv["name"], name
            try:
                harness.summarize(conv["turns"], llm, speakers=conv["speakers"], names=names,
                                  max_tokens=max_tokens, system=text)
                failures = 0
            except RuntimeError:
                failures += 1
                if failures >= 3:
                    print("three requests in a row failed: stopping", file=sys.stderr)
                    return False
    return True


def results_from(out, convs):
    """``{prompt: {conversation: parsed reply or None}}`` from ``requests.jsonl``,
    with the logged summaries as ``logged``; the last reply of a pair counts."""
    from alfie_agent import harness
    names = {c["name"] for c in convs}
    results = {LOGGED: {c["name"]: c["logged"] for c in convs if c.get("logged")}}
    for row in read_jsonl(out / "requests.jsonl"):
        if row.get("conversation") not in names:
            continue
        got = results.setdefault(row["prompt"], {})
        got[row["conversation"]] = (None if row.get("reply") is None
                                    else harness.parse_summary(row["reply"]))
    for res in results[LOGGED].values():
        res["facts"] = [f for f in map(harness._parse_fact, res.get("facts") or []) if f]
    return results


# --- self-check -----------------------------------------------------------------

def _made_up_log():
    """A made-up conversation: a reply cut by a barge-in, a merged request, a
    turn whose words were never logged, and a recall from the earlier days."""
    def sp(name):
        return {"name": name, "label": f"(Speaking: {name})"}
    prompt = ("BASE PROMPT\n\n# Memory\n\nMaya keeps bees.\n\n# Earlier days\n\n"
              "- Tuesday: Maya repaired the garden fence and planted tulips by the shed.")
    return [
        {"ev": "open", "t": 1.0, "system_prompt": prompt},
        {"ev": "turn", "turn": 1, "heard": "hello Alfie", "speaker": sp("Maya"),
         "message": "hello Alfie", "history": [], "prefetch": {"earlier": 0}},
        {"ev": "reply", "turn": 1, "spoken": ["Hello Maya!"], "reply": "Hello Maya!"},
        {"ev": "turn", "turn": 2, "heard": "what did I do on Tuesday", "speaker": sp("Maya"),
         "message": "what did I do on Tuesday",
         "history": [{"role": "user", "content": "(Speaking: Maya)\nhello Alfie"},
                     {"role": "assistant", "content": "Hello Maya!"}],
         "prefetch": {"earlier": 0}},
        {"ev": "reply", "turn": 2, "spoken": [
            "On Tuesday you repaired the garden fence and planted tulips by the shed.",
            "Busy day!"], "reply": "x"},
        {"ev": "cancel", "turn": 2, "why": "barge-in", "merged": False,
         "heard": "On Tuesday you repaired the garden fence and planted tulips by the shed."},
        {"ev": "turn", "turn": 3, "heard": "and my sister Ines loves sailing",
         "speaker": sp("Maya"), "message": "x",
         "history": [{"role": "user", "content": "(Speaking: Maya)\nhello Alfie"},
                     {"role": "assistant", "content": "Hello Maya!"},
                     {"role": "user", "content": "(Speaking: Maya)\nwhat did I do on Tuesday"},
                     {"role": "assistant", "content": "On Tuesday you repaired the garden "
                      "fence and planted tulips by the shed.—"}],
         "prefetch": {"earlier": 0}},
        {"ev": "reply", "turn": 3, "spoken": ["<style:warm>Lovely."], "reply": "Lovely."},
        {"ev": "turn", "turn": 4, "heard": "wait", "speaker": {}, "message": "x",
         "history": [], "prefetch": {}},
        {"ev": "reply", "turn": 4, "spoken": ["Yes?"], "reply": "Yes?"},
        {"ev": "cancel", "turn": 4, "why": "merged", "merged": True, "heard": ""},
        {"ev": "cancel", "turn": 5, "why": "barge-in", "merged": False, "heard": "Sure"},
        {"ev": "close", "t": 50.0, "why": "idle"},
        {"ev": "summary", "t": 1000.0, "summary": "Maya asked about Tuesday.",
         "facts": [{"entity": "Maya", "category": "event",
                    "fact": "Maya repaired the garden fence."},
                   {"entity": "Maya", "category": "general", "fact": "Maya is in the kitchen."},
                   {"entity": "Maya", "category": "relationship",
                    "fact": "Maya's sister Ines loves sailing."}]},
    ]


def self_check(tmp=None):
    """The rebuild, the tie and the scoring on made-up conversations; raises AssertionError."""
    import tempfile
    events = _made_up_log()
    built = rebuild(events)
    contents = [t["content"] for t in built["turns"]]
    assert contents == ["hello Alfie", "Hello Maya!", "what did I do on Tuesday",
                        "On Tuesday you repaired the garden fence and planted tulips by "
                        "the shed.—", "and my sister Ines loves sailing", "Lovely."], contents
    assert built["turns"][0]["speaker"] == "Maya" and built["speakers"] == ["Maya"]
    # Turn 4's history is not the rebuilt one (made wrong on purpose): 3 of 4 agree.
    assert (built["checked"], built["agreed"], built["lost"]) == (4, 3, 1), built
    with tempfile.TemporaryDirectory() as d:
        path = Path(tmp or d) / "2026-12-01" / "101500.jsonl"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("".join(json.dumps(e) + "\n" for e in events))
        (path.parent / "101900.jsonl").write_text(json.dumps({"ev": "open", "t": 2}) + "\n")
        assert choose(path.parent.parent, days=1, today=date(2026, 12, 1)) == [
            path, path.parent / "101900.jsonl"]
        assert choose(path.parent.parent, days=1, today=date(2026, 12, 3)) == []
        conv = load_conversation(path)
        assert load_conversation(path.parent / "101900.jsonl") is None
    assert conv["name"] == "2026-12-01/101500"
    assert conv["recall"] == ["a reply restates earlier days or recent context"], \
        conv["recall"]
    assert "Maya keeps bees." in conv["memory"]
    plain = {**conv, "name": "2026-12-01/120000", "recall": [], "summary_t": 5000.0,
             "logged": {"summary": "Maya said hello.", "facts": []}}
    convs = [conv, plain]

    def g(handle, fact, label):
        cat, _, fid = handle.partition("/")
        return {"entity": "Maya", "handle": handle, "category": cat, "id": fid,
                "fact": fact, "label": label}
    gold = [g("event/e1", "Maya repaired the garden fence.", "keep"),
            g("general/g1", "Maya is in the kitchen.", "not_durable"),
            g("relationship/r1", "Maya's sister Ines loves sailing.", "restated"),
            g("general/g2", "Maya waved at Alfie.", "not_durable"),
            g("general/g3", "Maya owns a kayak.", "keep"),
            g("general/g4", "Maya likes jam.", None)]
    sources = {("Maya", "event", "e1"): "memory/episodes/1970-01-01-000150.md",   # t=110
               ("Maya", "general", "g1"): "memory/episodes/1970-01-01-000150.md",
               ("Maya", "relationship", "r1"): "memory/episodes/1970-01-01-000150.md",
               ("Maya", "general", "g2"): "memory/episodes/1970-01-01-012000.md",  # t=4800
               ("Maya", "general", "g3"): "memory/episodes/1970-01-01-000000.md"}  # t=0
    ties, counts = tie_gold(gold, sources, convs)
    assert counts == {"labelled": 5, "tied_by_text": 3, "tied_by_time": 1,
                      "no_conversation": 1, "conversations": 2}, counts
    assert [r["handle"] for r in ties[conv["name"]]] == [
        "event/e1", "general/g1", "relationship/r1"]

    def facts(*texts):
        return {"summary": "s" * 10, "facts": [
            {"entity": "Maya", "category": "general", "fact": t} for t in texts]}
    results = {
        "current": {conv["name"]: facts("Maya repaired the garden fence on Tuesday.",
                                        "Maya is in the kitchen.",
                                        "Maya planted tulips by the shed."),
                    plain["name"]: facts("Maya waved at Alfie.")},
        "rules": {conv["name"]: facts("Maya's sister Ines loves sailing."),
                  plain["name"]: None},
    }
    s, rows = score(convs, results, ties)
    cur, rules = s["current"], s["rules"]
    assert cur["durable_kept"] == {"right": 1, "of": 2, "share": 0.5}, cur["durable_kept"]
    assert cur["passing_filed"] == {"right": 2, "of": 2, "share": 1.0}, cur["passing_filed"]
    assert [u["handle"] for u in cur["unmatched_durable"]] == ["relationship/r1"]
    assert (cur["facts"], cur["facts_mean"], cur["none_filed"]) == (4, 2.0, 0)
    assert (cur["recall_conversations"], cur["recall_facts"], cur["echo_facts"]) == (1, 3, 2)
    assert [f["echo"] for f in cur["recall"][0]["facts"]] == [True, False, True]
    assert rules["durable_kept"] == {"right": 1, "of": 2, "share": 0.5}
    assert rules["passing_filed"] == {"right": 0, "of": 1, "share": 0.0}
    assert rules["no_answer"] == 1 and rules["echo_facts"] == 0
    assert len(rows) == 5 and rows[0]["tied"] == ["event/e1"] and rows[0]["echo"] is True
    assert same_fact("Maya", "Maya repaired the old wooden garden fence.",
                     "Maya fixed the old wooden garden fence.")      # 4 of 5 words
    assert not same_fact("Maya", "Maya owns a kayak.", "Maya's sister owns a canoe.")
    text = report(s, convs, counts, results, verbose=True)
    assert "ECHO Maya: Maya planted tulips by the shed." in text, text
    print("self-check ok")


# --- main -----------------------------------------------------------------------

def _date(text):
    return date.fromisoformat(text)


def gold_ties(args, logged):
    """``tie_gold`` on ``--gold`` and ``--vault``; nothing tied without them."""
    gold_path = Path(args.gold).expanduser()
    vault_root = Path(args.vault).expanduser()
    if not gold_path.exists() or not (vault_root / "memory/facts").is_dir():
        print(f"no gold set or vault ({gold_path}, {vault_root}): durable and passing "
              "are not scored", flush=True)
        return {}, {}
    gold = read_jsonl(gold_path)
    return tie_gold(gold, vault_sources(vault_root, {r["entity"] for r in gold}), logged)


def score_folder(out, logged, args):
    """Score what ``out`` holds and write ``facts.jsonl``, ``scores.json``, ``report.txt``.

    ``logged``: every conversation loaded, the skipped ones too (for the tie).
    """
    convs = [c for c in logged if not c.get("skipped")]
    results = results_from(out, convs)
    ties, counts = gold_ties(args, logged)
    order = [LOGGED] + [p for p in results if p != LOGGED]
    results = {p: results[p] for p in order}
    scores, rows = score(convs, results, ties)
    (out / "facts.jsonl").write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    (out / "scores.json").write_text(
        json.dumps({"ties": counts, "prompts": scores}, indent=2, ensure_ascii=False))
    text = report(scores, convs, counts, results, verbose=args.verbose)
    (out / "report.txt").write_text(text + "\n", encoding="utf-8")
    print("\n" + text + f"\n\nresults in {out}")
    return scores


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    ap.add_argument("--prompt", nargs="+", default=["current"],
                    help="current, or names in eval/summarizer_prompts/ (each conversation "
                         "is run once per prompt)")
    ap.add_argument("--logs", default=str(LOGS))
    ap.add_argument("--since", type=_date, default=None, help="first local date, YYYY-MM-DD")
    ap.add_argument("--days", type=int, default=None, help="the last N local dates")
    ap.add_argument("--limit", type=int, default=None, help="the newest N conversations")
    ap.add_argument("--tied-only", action="store_true",
                    help="replay only the conversations that hold labelled facts or in "
                         "which he answered from memory (fewer requests; the facts-per-"
                         "conversation figures are then of that sample)")
    ap.add_argument("--gold", default=str(GOLD))
    ap.add_argument("--vault", default=str(VAULT), help="read only: names and fact sources")
    ap.add_argument("--out", default=None, help="results folder (default "
                    "~/alfie_data/llm_eval/<date>-summarizer[-fake])")
    ap.add_argument("--resume", action="store_true",
                    help="carry on in --out: pairs already answered there are not asked again")
    ap.add_argument("--rescore", default=None, metavar="DIR",
                    help="score a finished folder again, without the model or the logs")
    ap.add_argument("--fake", action="store_true", help="no model: a canned stand-in")
    ap.add_argument("--self-check", action="store_true")
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--temperature", type=float, default=TEMPERATURE)
    ap.add_argument("--max-tokens", type=int, default=MAX_TOKENS)
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="old and new summaries side by side, first 10 conversations")
    args = ap.parse_args(argv)
    if args.self_check:
        self_check()
        return 0
    if args.rescore:
        out = Path(args.rescore).expanduser()
        score_folder(out, read_jsonl(out / "conversations.jsonl"), args)
        return 0
    prompts = {name: load_prompt(name) for name in args.prompt}
    out = Path(args.out or Path.home() / "alfie_data/llm_eval"
               / f"{date.today().isoformat()}-summarizer{'-fake' if args.fake else ''}"
               ).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    if not args.resume and (out / "requests.jsonl").exists():
        print(f"{out} holds an earlier run: give another --out, or --resume", file=sys.stderr)
        return 2
    files = choose(args.logs, since=args.since, days=args.days, limit=args.limit)
    logged = [c for c in map(load_conversation, files) if c is not None]
    if args.tied_only:
        ties, _ = gold_ties(args, logged)
        for c in logged:
            c["skipped"] = c["skipped"] or not (c["name"] in ties or c["recall"])
    convs = [c for c in logged if not c["skipped"]]
    print(f"{len(files)} logged conversations, {len(convs)} with turns; "
          f"{len(convs) * len(prompts)} requests", flush=True)
    (out / "conversations.jsonl").write_text(
        "".join(json.dumps(c, ensure_ascii=False, default=str) + "\n" for c in logged),
        encoding="utf-8")
    names = []
    if (Path(args.vault).expanduser() / "memory").is_dir():
        from alfie_agent import entities
        from alfie_agent.tools import vault
        vault.configure(Path(args.vault).expanduser())
        names = entities.names_for_prompt()
    done = {(r["conversation"], r["prompt"]) for r in read_jsonl(out / "requests.jsonl")
            if r.get("reply") is not None} if args.resume else set()
    append(out / "runs.jsonl", {"t": time.time(), "prompts": prompts, "fake": args.fake,
                                "temperature": args.temperature, "max_tokens": args.max_tokens,
                                "conversations": len(convs), "names": names,
                                "since": args.since, "days": args.days, "limit": args.limit,
                                "tied_only": args.tied_only})
    if args.fake:
        llm = Recorder(out, reply=fake_reply, temperature=args.temperature)
    else:
        from alfie_agent.llm_client import LLMClient
        client = LLMClient(args.llm, MODEL, timeout=(5, 120), temperature=args.temperature)
        llm = Recorder(out, llm=client, temperature=args.temperature)
    t0 = time.monotonic()
    finished = run(convs, prompts, llm, names=names, max_tokens=args.max_tokens, done=done)
    print(f"{llm.n} requests in {time.monotonic() - t0:.0f} s", flush=True)
    score_folder(out, logged, args)
    return 0 if finished else 1


if __name__ == "__main__":
    sys.exit(main())
