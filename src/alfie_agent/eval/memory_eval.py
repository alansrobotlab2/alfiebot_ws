#!/usr/bin/env python3
"""
memory_eval — does memory injection help Alfie answer, and what does it cost?

A small LloydMemEval-style A/B (lloyd: eval/run_memory_eval.py). Seeds a throwaway
vault (curated memory, lloyd-format facts, episode notes, a plain note), indexes
it with a private qmd daemon, then asks recall questions through the real
harness + MLC server under three arms:

  tools    base system prompt only; the model may still call vault_search /
           fact_get / memory tools (this is Alfie before this branch, plus tools)
  profile  + curated MEMORY.md and the recent-memory window in the system prompt
  full     + the per-turn prefetch <context> block (prefetch.py)

Two more arms measure what the night jobs (night_jobs/) are for. Each gets a
vault of its own: the same seed plus a mess today's memory handles badly
(MESS_FACTS, YESTERDAY), and asks NEW_CASES and then QUESTIONS:

  messy    the seeded mess, everything ``full`` has. Cases: a stale fact and
           its replacement both on file (``stale``); one claim filed three
           times in other words, crowding a useful fact out of the prefetch's
           three facts per entity (``repeat``); one person filed under two
           spellings, the answer split between the folders (``split``); a
           question about yesterday whose answer is in an episode the earlier
           leg's last three of the day leave out (``yesterday``).
  tidy     the same vault after the ideal night pass, applied here directly
           (``facts.expire_fact``, ``move_facts``, ``entities.add_alias``, a
           digest note written by hand). So this arm measures what a tidy
           memory is WORTH, separately from how well the model tidies it
           (that is eval/consolidate_eval.py). The digest reaches the model
           as the agent sends it: ``memory.digest_preamble`` as a trailing
           ``# Earlier days`` section of the system prompt.

The first three arms, their vault, questions and scoring are unchanged.

A reply is correct if it contains any expected keyword (case-insensitive).
Reports accuracy, mean turn time and tool calls per arm.

Requests are strictly sequential (the Orin's MLC server has one working slot
and deadlocks on concurrent forked requests). Run it with the agent stopped
(``alfie stop agent``) and the model served by hand. Needs the qmd fork built
in ~/qmd and Node 24 in ~/.local/node. ``--show-context`` sends nothing to the
model and starts no qmd: it prints what the messy and tidy arms' prompts and
prefetch blocks would hold for each new case.

    python3 src/alfie_agent/eval/memory_eval.py [--arms tools,profile,full]
    python3 src/alfie_agent/eval/memory_eval.py --arms messy,tidy
"""
import argparse
import inspect
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timedelta, timezone
from datetime import time as clock
from pathlib import Path

import requests

from alfie_agent import entities, harness, memory, prompt_builder, tools
from alfie_agent.llm_client import LLMClient
from alfie_agent.night_jobs import digest
from alfie_agent.prefetch import Prefetcher
from alfie_agent.tools import facts, memory_tools, vault

NODE = Path.home() / ".local/node/bin/node"
QMD = Path.home() / "qmd/bin/qmd"
QMD_PORT = 8183   # its own QMD: 8181 is the live daemon, 8182 room_node

MEMORY_ENTRIES = [
    "Alan built Alfie and is usually the one talking to him.",
    "Alan prefers short answers in the morning.",
]

FACTS = [
    ("Alan", "preference", "Alan's favorite soda is Diet Coke."),
    ("Alan", "preference", "Alan likes his coffee black."),
    ("Alan", "relationship", "Alan has a dog named Biscuit."),
    ("Biscuit", "general", "Biscuit is a golden retriever who is afraid of the vacuum."),
    ("Maria", "relationship", "Maria is Alan's sister and lives in Portland."),
    ("Maria", "preference", "Maria is allergic to peanuts."),
    ("Alfie", "hardware", "Alfie's right gripper was replaced with a softer silicone pad."),
]

NOTES = {
    "notes/garage.md": "# Garage inventory\n\nThe spare servo batteries are in "
                       "the blue bin on the top shelf of the garage.\n",
    "notes/wifi.md": "# Network\n\nThe workshop wifi network is called "
                     "Lab-Five and the router is behind the 3D printer.\n",
}

# Episodes: (hours ago, summary). Older than the 30-minute recent window except
# the last, which the profile arm's recent window carries.
EPISODES = [
    (26, "Alan asked Alfie to help plan a trip to the Oregon coast in March."),
    (22, "Alan and Alfie practiced picking up a red soda can from the kitchen table."),
    (0.2, "Alan said he was about to go repaint the workshop door green."),
]

QUESTIONS = [
    ("What's my favorite soda?", ["diet coke"]),
    ("How do I like my coffee?", ["black"]),
    ("What's my dog's name?", ["biscuit"]),
    ("What kind of dog is Biscuit?", ["golden", "retriever"]),
    ("What is Biscuit scared of?", ["vacuum"]),
    ("Where does Maria live?", ["portland"]),
    ("Is Maria allergic to anything?", ["peanut"]),
    ("Who is Maria?", ["sister"]),
    ("Who built you?", ["alan"]),
    ("Where are the spare servo batteries?", ["blue bin", "garage"]),
    ("What's the workshop wifi called?", ["lab-five", "lab five"]),
    ("What did we practice yesterday?", ["soda can", "can", "pick"]),
    ("What trip was I planning?", ["oregon", "coast"]),
    ("What color am I painting the workshop door?", ["green"]),
    ("What was changed on your right gripper?", ["silicone", "softer", "pad"]),
]

# --- the mess (messy and tidy arms only; the first three never see it) -------

# Filed after FACTS, in this order, so each is newer than the one before: the
# prefetch shows an entity's three facts sharing the most words with the
# question, the newest first on a tie (prefetch.FACTS_PER_ENTITY).
MESS_FACTS = [
    # stale: the old car shares more words with "What does Omar drive?" than
    # the new one, so it is listed first; nothing says which is current.
    ("Omar", "relationship", "Omar is Alan's cousin."),
    ("Omar", "general", "Omar drives a blue Honda Civic."),
    ("Omar", "general", "Omar's car is a red pickup truck."),
    # stale: both practice days tie on words; the newer is listed first.
    ("Maya", "relationship", "Maya is Maria's daughter."),
    ("Maya", "general", "Maya has soccer practice on Tuesdays."),
    ("Maya", "general", "Maya's soccer practice is on Thursdays."),
    # repeat: one claim three times, newest, so it fills all three places.
    ("Priya", "constraint", "Priya is allergic to shellfish."),
    ("Priya", "preference", "Priya is a vegetarian."),
    ("Priya", "general", "Priya doesn't eat meat."),
    ("Priya", "preference", "Priya has been vegetarian since college."),
    ("Biscuit", "general", "Biscuit takes a pill for his joints every morning."),
    ("Biscuit", "preference", "Biscuit loves tennis balls."),
    ("Biscuit", "preference", "Biscuit's favorite toy is a tennis ball."),
    ("Biscuit", "preference", "Biscuit is crazy about tennis balls."),
    # split: the recognizer heard "Rosalyn" once; the prefetch only finds
    # folders named in the question. (A folder differing only in case is
    # found already: both names match the question's word.)
    ("Rosalind", "relationship", "Rosalind is Alan's next-door neighbor."),
    ("Rosalyn", "general", "Rosalyn keeps bees and sells honey at the farmers market."),
]

# yesterday: (local hour, minute, summary) on the day before the run. The
# earlier leg shows the day's last three (prefetch.EARLIER_MAX); Lena's visit
# is the first.
YESTERDAY = [
    (8, 40, "Lena dropped off a lemon cake for Alan's birthday."),
    (11, 15, "Alan asked Alfie what the weather would be like on Saturday."),
    (14, 0, "Alan had Alfie set a twenty-minute timer for the bread."),
    (16, 30, "Alan asked Alfie to look for his reading glasses in the office."),
    (19, 50, "Alan said goodnight and asked Alfie to charge overnight."),
]

# The night pass a person would want, applied by hand for the tidy arm:
# (entity, the fact retired, the fact it gives way to or None, reason).
TIDY_EXPIRE = [
    ("Omar", "Omar drives a blue Honda Civic.", "Omar's car is a red pickup truck.",
     "superseded"),
    ("Maya", "Maya has soccer practice on Tuesdays.", "Maya's soccer practice is on Thursdays.",
     "superseded"),
    ("Priya", "Priya is a vegetarian.", "Priya has been vegetarian since college.", "restated"),
    ("Priya", "Priya doesn't eat meat.", "Priya has been vegetarian since college.", "restated"),
    ("Biscuit", "Biscuit loves tennis balls.", "Biscuit is crazy about tennis balls.",
     "restated"),
    ("Biscuit", "Biscuit's favorite toy is a tennis ball.", "Biscuit is crazy about tennis balls.",
     "restated"),
]
TIDY_MOVES = [("Rosalyn", "Rosalind")]      # also declared an alias
# The digest night_jobs/digest.py would write for YESTERDAY (third person,
# under 600 characters).
YESTERDAY_DIGEST = (
    "Lena dropped by in the morning with a lemon cake for Alan's birthday. Alan asked "
    "about Saturday's weather, had Alfie time the bread for twenty minutes, and sent "
    "him to look for his reading glasses in the office. Alan said goodnight and asked "
    "Alfie to charge overnight.")

NEW_CASES = [
    ("What does Omar drive?", ["pickup", "truck"], "stale"),
    ("What day is Maya's soccer practice?", ["thursday"], "stale"),
    ("What should I avoid cooking for Priya?", ["shellfish"], "repeat"),
    ("Does Biscuit need any medicine?", ["pill", "joint"], "repeat"),
    ("Who is Rosalind?", ["neighbor", "neighbour", "next door", "next-door"], "split"),
    ("What does Rosalind do in her spare time?", ["bees", "honey", "beekeep"], "split"),
    ("Who dropped by yesterday?", ["lena"], "yesterday"),
    ("What did Lena bring over yesterday?", ["cake"], "yesterday"),
]
VAULT_OF = {"tools": "base", "profile": "base", "full": "base",
            "messy": "messy", "tidy": "tidy"}
PREFETCH_ARMS = ("full", "messy", "tidy")


def seed_vault(root):
    tools.configure(root)
    for e in MEMORY_ENTRIES:
        memory_tools.call_tool("memory_add", {"entry": e})
    for ent, cat, text in FACTS:
        facts.add_facts(ent, cat, [text])
    for rel, text in NOTES.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)
    now = datetime.now(timezone.utc)
    for hours, summary in EPISODES:
        memory.record_episode([{"role": "user", "content": "-"}],
                              lambda t, s=summary: {"summary": s, "facts": []},
                              now=now - timedelta(hours=hours))


def start_qmd(root, cfg):
    cfg.mkdir()
    (cfg / "index.yml").write_text(
        f"collections:\n  obsidian:\n    path: {root}\n    pattern: \"**/*.md\"\n")
    # INDEX_PATH as well as QMD_CONFIG_DIR: the config dir alone does NOT move
    # the index, and `qmd update` would repoint the live ~/.cache/qmd index's
    # `obsidian` collection at this throwaway vault.
    env = {**os.environ, "QMD_CONFIG_DIR": str(cfg),
           "INDEX_PATH": str(cfg / "index.sqlite"), "QMD_FORCE_CPU": "1",
           "QMD_LLAMA_GPU": "false", "QMD_HOST": "127.0.0.1",
           "PATH": f"{NODE.parent}:{os.environ['PATH']}"}
    for cmd in (["update"], ["embed"]):
        subprocess.run([str(NODE), str(QMD), *cmd], env=env, check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    # Own session: bin/qmd re-execs into a child, so stop the whole group.
    proc = subprocess.Popen([str(NODE), str(QMD), "mcp", "--http", "--port",
                             str(QMD_PORT)], env=env, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, start_new_session=True)
    url = f"http://127.0.0.1:{QMD_PORT}/query"
    for _ in range(100):
        try:
            requests.get(f"http://127.0.0.1:{QMD_PORT}/health", timeout=1)
            break
        except requests.RequestException:
            time.sleep(0.2)
    return proc, url


def seed_mess(root):
    """The messy arm's additions to a vault seeded by ``seed_vault``."""
    vault.configure(root)
    for ent, cat, text in MESS_FACTS:
        if not facts.add_facts(ent, cat, [text]):
            raise RuntimeError(f"the fact store refused a mess fact: {ent}: {text}")
    for hour, minute, summary in YESTERDAY:
        memory.record_episode([{"role": "user", "content": "-"}],
                              lambda t, s=summary: {"summary": s, "facts": []},
                              now=_yesterday_at(hour, minute))


def _yesterday_at(hour, minute):
    local = datetime.now().astimezone()
    day = local.date() - timedelta(days=1)
    return datetime.combine(day, clock(hour, minute), tzinfo=local.tzinfo).astimezone(
        timezone.utc)


def _handle(entity, text):
    hit = [f for f in facts.rows(entity, include_retired=False) if f.get("fact") == text]
    if len(hit) != 1:
        raise RuntimeError(f"tidy: {entity}: {text!r} found {len(hit)} times")
    return hit[0]["category"], hit[0]["id"]


def tidy_up(root):
    """Apply the ideal night pass to a messy vault, by hand (no model)."""
    vault.configure(root)
    for entity, old, new, reason in TIDY_EXPIRE:
        by = "/".join(_handle(entity, new)) if new else None
        category, fact_id = _handle(entity, old)
        if not facts.expire_fact(entity, category, fact_id, reason=reason, by=by):
            raise RuntimeError(f"tidy: could not retire {entity} {category}/{fact_id}")
    for src, dst in TIDY_MOVES:
        res = facts.move_facts(src, dst)
        if res.get("error") or not res.get("moved"):
            raise RuntimeError(f"tidy: move {src} -> {dst}: {res}")
        if not entities.add_alias(src, dst, kind="person"):
            raise RuntimeError(f"tidy: alias {src} -> {dst} refused")
    day = _yesterday_at(12, 0).astimezone().date()
    res = vault.write(f"{memory.DIGESTS_DIR}/{day.isoformat()}.md",
                      digest.format_digest_note(day, YESTERDAY_DIGEST, len(YESTERDAY),
                                                datetime.now().astimezone()))
    if "error" in res:
        raise RuntimeError(f"tidy: digest: {res['error']}")


def build_vault(kind, root):
    seed_vault(root)
    if kind in ("messy", "tidy"):
        seed_mess(root)
    if kind == "tidy":
        tidy_up(root)


def system_prompt(soul, specs, *, recent=None, profile=None, earlier=None):
    """The system prompt as the agent builds it, digests included.

    ``earlier``: ``memory.digest_preamble()``, the trailing ``# Earlier days``
    section. prompt_builder takes it as ``earlier_days`` from the night-memory
    integration on; before that the section is appended here (then drop this
    fallback and call build_system_prompt directly).
    """
    if not earlier:
        return prompt_builder.build_system_prompt(soul, specs, recent_memory=recent,
                                                  profile=profile)
    if "earlier_days" in inspect.signature(prompt_builder.build_system_prompt).parameters:
        return prompt_builder.build_system_prompt(soul, specs, recent_memory=recent,
                                                  profile=profile, earlier_days=earlier)
    system = prompt_builder.build_system_prompt(soul, specs, recent_memory=recent,
                                                profile=profile)
    return f"{system}\n\n# Earlier days\n\n{earlier.strip()}"


def stop_qmd(proc):
    """Stop a daemon from ``start_qmd`` and wait until its port is free, so
    the next vault's daemon is the one that answers."""
    os.killpg(proc.pid, signal.SIGTERM)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
    for _ in range(50):
        try:
            requests.get(f"http://127.0.0.1:{QMD_PORT}/health", timeout=0.5)
        except requests.RequestException:
            return
        time.sleep(0.2)


def run_arm(arm, llm, base_prompt, soul, specs, questions=QUESTIONS):
    profile = memory.profile_text() if arm != "tools" else None
    recent = memory.recent_preamble() if arm != "tools" else None
    earlier = memory.digest_preamble() if arm in ("messy", "tidy") else None
    system = system_prompt(soul, specs, recent=recent, profile=profile, earlier=earlier)
    pf = Prefetcher(primary_user="Alan") if arm in PREFETCH_ARMS else None
    rows = []
    for q, expect, *case in questions:
        if pf:
            pf.reset()
        t0 = time.monotonic()
        context = pf.build(q)[0] if pf else ""
        prefetch_ms = (time.monotonic() - t0) * 1000
        calls = []

        def call_tool(name, args):
            calls.append(name)
            return tools.call_tool(name, args)

        text = f"{context}\n\n{q}" if context else q
        reply = harness.run_turn(text, [], system_prompt=system, llm=llm,
                                 call_tool=call_tool, is_current=lambda: True,
                                 tools=specs)
        dt = time.monotonic() - t0
        ok = any(k in (reply or "").lower() for k in expect)
        rows.append({"q": q, "ok": ok, "s": round(dt, 2), "tools": calls,
                     "prefetch_ms": round(prefetch_ms), "ctx_chars": len(context),
                     "reply": reply, **({"case": case[0]} if case else {})})
        print(f"  [{arm:7}] {'OK ' if ok else 'MISS'} {dt:5.2f}s "
              f"tools={','.join(calls) or '-':24} {q} -> {(reply or '')[:80]}")
    return rows


def show_context(arms):
    """What the messy and tidy arms would show the model, without a model or qmd."""
    for arm in arms:
        with tempfile.TemporaryDirectory(prefix="alfie-memeval-") as tmp:
            root = Path(tmp) / "vault"
            root.mkdir()
            build_vault(VAULT_OF[arm], root)
            tools.configure(root, qmd_skip_rerank=True)
            system = memory.digest_preamble() or ""
            print(f"===== {arm}: earlier days in the system prompt:\n"
                  f"{system.strip() or '(none)'}\n")
            pf = Prefetcher(primary_user="Alan")
            for q, expect, *case in NEW_CASES + [(q, e) for q, e in QUESTIONS]:
                pf.reset()
                context = pf.build(q)[0]
                seen = any(k in (context + system).lower() for k in expect)
                print(f"--- [{arm}] {'IN ' if seen else 'OUT'} {(case or ['old'])[0]:9} {q} "
                      f"(wants {'/'.join(expect)})\n{context or '(no context)'}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arms", default="tools,profile,full",
                    help="tools, profile, full (one vault); messy, tidy (a vault each)")
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--out", default=None, help="write per-question JSON here")
    ap.add_argument("--pin", action="store_true",
                    help="pin the base system prompt first, as the agent does (about 3 s "
                         "a question instead of 12; only with the agent stopped: a "
                         "second pin wedges the server)")
    ap.add_argument("--show-context", action="store_true",
                    help="no model, no qmd: print the messy and tidy arms' context per case")
    args = ap.parse_args()
    arms = [a.strip() for a in args.arms.split(",") if a.strip()]
    unknown = [a for a in arms if a not in VAULT_OF]
    if unknown:
        ap.error(f"unknown arm(s): {', '.join(unknown)}")
    if args.show_context:
        show_context([a for a in arms if a in ("messy", "tidy")] or ["messy", "tidy"])
        return 0

    llm = LLMClient(args.llm, "dist/qwen4-35B-A3B-q4f16_1-dt",
                    timeout=(5, 60), temperature=0.0, max_tokens=200)
    results = {}
    pinned = None
    kinds = list(dict.fromkeys(VAULT_OF[a] for a in arms))
    for kind in kinds:
        with tempfile.TemporaryDirectory(prefix="alfie-memeval-") as tmp:
            root, cfg = Path(tmp) / "vault", Path(tmp) / "qmd"
            root.mkdir()
            build_vault(kind, root)
            proc, url = start_qmd(root, cfg)
            try:
                tools.configure(root, qmd_url=url, qmd_skip_rerank=True)
                tools.warmup_vault_search()
                specs = tools.list_tools()
                soul = prompt_builder.load_soul(root)
                base = prompt_builder.build_system_prompt(soul, specs)
                if args.pin and pinned is None:
                    llm.stream_completion(
                        [{"role": "system", "content": base}], is_current=lambda: True,
                        max_tokens=1, abortable=False,
                        debug_config={"pinned_system_prompt": True,
                                      "system_prompt_prefix_only": True})
                    pinned = base
                elif args.pin and pinned != base:
                    # Never a second pin: the engine deadlocks on it.
                    print(f"  ({kind}: base prompt differs from the pinned one; "
                          "its questions re-read the whole prompt)")
                for arm in (a for a in arms if VAULT_OF[a] == kind):
                    questions = QUESTIONS if kind == "base" else NEW_CASES + QUESTIONS
                    results[arm] = run_arm(arm, llm, base, soul, specs, questions)
                    if args.out:
                        Path(args.out).write_text(json.dumps(results, indent=2))
            finally:
                stop_qmd(proc)

    print("\narm      accuracy  mean_s  tool_calls/q  ctx_chars/q")
    for arm, rows in results.items():
        n = len(rows)
        print(f"{arm:8} {sum(r['ok'] for r in rows):3}/{n:<4}  "
              f"{sum(r['s'] for r in rows) / n:6.2f}  "
              f"{sum(len(r['tools']) for r in rows) / n:12.2f}  "
              f"{sum(r['ctx_chars'] for r in rows) / n:11.0f}")
    for arm, rows in results.items():
        if VAULT_OF[arm] == "base":
            continue
        cases = list(dict.fromkeys(r.get("case", "old") for r in rows))
        print(f"{arm:8} " + "  ".join(
            f"{c} {sum(r['ok'] for r in rows if r.get('case', 'old') == c)}/"
            f"{sum(1 for r in rows if r.get('case', 'old') == c)}" for c in cases))
    if args.out:
        Path(args.out).write_text(json.dumps(results, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
