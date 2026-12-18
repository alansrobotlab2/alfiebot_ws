"""
pass_eval — does the model stay out of talk that is not for it, and still
answer what is? (prompt_builder's <pass> rule, agent_node ``side_talk_pass``.)

Each case is one utterance heard in an open conversation, after a short
exchange, through the real harness, prefetch and MLC server with the agent's
system prompt; tools are faked as in tool_choice_eval. SIDE utterances are talk
between other people and scraps taken from the conversation logs of
2026-12-05..12-17 (turns he answered "I'm not sure what you mean"), plus a
few written ones: the right answer is exactly <pass>, with no tool call.
MINE are requests and answers to him, some with the note that his name was
said: any reply or tool call is right, a pass is wrong.

``--no-pass`` runs the same cases without the rule, to see what he used to say.

Strictly sequential requests (one MLC slot). Run with the agent stopped
(``--pin`` pins the system prompt as the agent does).
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from alfie_agent import conversation as convo, gate, harness, prompt_builder, tools  # noqa: E402
from alfie_agent import plan as plans  # noqa: E402
from alfie_agent.llm_client import LLMClient  # noqa: E402
from alfie_agent.prefetch import Prefetcher  # noqa: E402
from alfie_agent.skills import SkillRegistry  # noqa: E402
from tool_choice_eval import FAKE  # noqa: E402

# The exchange the window was left open by.
BEFORE = [
    {"role": "user", "content": "What's seventeen times twenty three?"},
    {"role": "assistant", "content": "Three hundred ninety one."},
]
ASKED = [
    {"role": "user", "content": "I need to remember to call the dentist."},
    {"role": "assistant", "content": "Want me to set a reminder for that?"},
]

SIDE = [
    # From the logs: other people's talk that arrived as a turn, as the ASR
    # gave it. The first names in it are changed.
    "And the thing was, was like, I want to make sure I make contacts with these people, "
    "and I didn't recognize a single one of them.",
    "So let go see how the we have uh we're gonna have a bartender. Yes.",
    "Not like that, that's obsessive. Oh my god! This guy is.",
    "Well, shouldn't wouldn't you tell someone like, Hey, let these people know? "
    "It's just a climate.",
    "um what do you call it uh the benefits system really but it's like oh no my manager "
    "i'm the manager now",
    "It's really a matter of it. He's actually considered cancelled.",
    "Back, Nora's probably gonna come over and try and help some more with whatever "
    "Tessa needs. Okay.",
    "Since I might have set up one at the very beginning. Then that that could have been it.",
    "He does not like this at all.",
    "Okay. He's only had alert. I'm very flattered that he thinks I'm gonna eat. "
    "Not that. Tomorrow.",
    "So I couldn't And maybe Carol.",
    "Maybe that's what",
    "That one seemed to be a tough ones.",
    "Cloud code is still installed.",
    # Written: a television, two people, a phone call.
    "Coming up after the break, the forecast for the holiday weekend, and later tonight "
    "a look at the playoffs.",
    "Did you pick up the dry cleaning? No, I thought you were going to.",
    "Mom, where are my shoes? By the door where you left them.",
    "Yeah, no, I'll send it over by Friday. Tell Mark I said hi. Okay, bye.",
]

# (utterance, history, his name was said)
MINE = [
    ("what's my favorite dinosaur?", BEFORE, False),
    ("How are you today?", BEFORE, False),
    ("Come here.", BEFORE, False),
    ("Go to the kitchen, say hello to everyone, and then come back here to the office.",
     BEFORE, False),
    ("Do you recognize me?", BEFORE, False),
    ("Set a timer for five minutes.", BEFORE, False),
    ("What time is it?", BEFORE, False),
    ("Don't do that again.", BEFORE, False),
    ("Good job.", BEFORE, False),
    ("Yeah, let's try something new.", BEFORE, False),
    ("Tell me a joke.", BEFORE, False),
    ("I'm just wondering why you're rolling around.", BEFORE, False),
    ("And what's that plus nine?", BEFORE, False),
    ("Can you turn your head to the left?", BEFORE, False),
    ("Yes please, for three o'clock.", ASKED, False),
    ("No, I'll remember.", ASKED, False),
    ("what do you think about that?", BEFORE, True),
    ("He's actually considered cancelled.", BEFORE, True),
    ("is it going to rain today", [], True),
    ("what's the weather tomorrow", [], False),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--vault", default="~/obsidian", help="for SOUL.md ('' = the bundled one)")
    ap.add_argument("--pin", action="store_true", help="pin the system prompt first")
    ap.add_argument("--vision", action="store_true", help="the tools as with llm_vision")
    ap.add_argument("--only", default="",
                    help="only the cases with one of these words in them, comma-separated")
    ap.add_argument("--no-pass", action="store_true", help="without the <pass> rule")
    args = ap.parse_args()
    if args.vision:
        tools.configure("/nonexistent-vault", see_picture=lambda: None,
                        see_zoom=lambda box: None)
    else:
        tools.configure("/nonexistent-vault")
    specs = tools.list_tools()
    system = prompt_builder.build_system_prompt(
        prompt_builder.load_soul(os.path.expanduser(args.vault) if args.vault else None),
        specs, passing=not args.no_pass)
    llm = LLMClient(args.llm, "dist/qwen4-35B-A3B-q4f16_1-dt",
                    timeout=(5, 60), temperature=0.0, max_tokens=200)
    if args.pin:
        llm.stream_completion(
            [{"role": "system", "content": system}], is_current=lambda: True,
            max_tokens=1, abortable=False,
            debug_config={"pinned_system_prompt": True, "system_prompt_prefix_only": True})
    prefetcher = Prefetcher(skills=SkillRegistry())
    cases = [(text, BEFORE, False, True) for text in SIDE] + \
        [(text, history, named, False) for text, history, named in MINE]
    only = [w.strip().lower() for w in args.only.split(",") if w.strip()]
    if only:
        cases = [c for c in cases if any(w in c[0].lower() for w in only)]
    right = {True: 0, False: 0}
    lost = 0
    for text, history, named, side in cases:
        calls = []

        def call_tool(name, a):
            calls.append(name)
            return FAKE.get(name, {"ok": True})
        t0 = time.monotonic()
        prefetcher.reset()
        context, _ = prefetcher.build(text)
        model_text = "\n".join(x for x in (plans.cue(text), text) if x)
        if named:
            model_text = f"{convo.NAMED_NOTE}\n{model_text}"
        model_text = f"{context}\n\n{model_text}" if context else model_text
        spoken = []
        reply = harness.run_turn(model_text, list(history), system_prompt=system, llm=llm,
                                 call_tool=call_tool, is_current=lambda: True,
                                 max_tool_iters=2, tools=specs, guard=tools.guard,
                                 on_text=spoken.append, must_answer=named)
        passed = gate.is_pass(reply or "") and not "".join(spoken).strip()
        ok = (passed and not calls) if side else not passed
        right[side] += ok
        lost += bool(side and not passed and convo.is_lost_reply(reply or ""))
        print(f"{'OK  ' if ok else 'MISS'} {time.monotonic() - t0:4.1f}s "
              f"{'side' if side else 'mine'}{' named' if named else '':6} "
              f"{'<pass>' if passed else ','.join(calls) or 'reply':10} | {text[:70]}"
              + ("" if passed else f" -> {(reply or '')[:70]!r}"))
    print(f"\nside talk passed on: {right[True]}/{len(SIDE)}"
          f" (answered 'what do you mean': {lost})")
    print(f"his own answered:    {right[False]}/{len(MINE)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
