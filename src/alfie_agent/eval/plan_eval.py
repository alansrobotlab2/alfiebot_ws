#!/usr/bin/env python3
"""
plan_eval — can the model work through a request with several steps?

Runs the parts of a plan (alfie_agent/plan.py) that depend on the model, through
the real prompt, prefetch, harness and MLC server, with faked tools, so nothing
moves:

  split   a spoken request with several steps becomes a plan with those steps
  held    the same, on requests the prompt was not tuned on
  single  a request for one thing, or a question, does not
  step    given a plan and what its earlier steps found, the model does this step
  talk    someone speaks while a plan runs: change it only when asked
  failed  a step failed: try again, skip it or give up
  walk    whole requests, from the words to the last step, in a pretend house:
          the real Body, errands, skills and plan runner on a fake map
          (test/plan_house.py)

Run it with the agent stopped (``alfie stop agent``) and the model server
started by hand (the command is in alfie_llm/mlc_llm_serve_node.py). Beside the
running agent it can crash the engine: it waits for an open conversation to end,
but a sound Alfie reacts to can start one in the middle of a request
(2026-12-16). ``--pin`` caches the system prompt, about four times faster; only
on a server of its own, which takes one pin in its life.

    PYTHONPATH=src/alfie_agent:src/alfie_gr00t:src/alfie_nav \
        python3 src/alfie_agent/eval/plan_eval.py [--pin] [--only split] [--runs 3]
"""
import argparse
import os
from pathlib import Path
import sys
import tempfile
import time

from speaker_eval import RobotIdle

from alfie_agent import harness, prompt_builder, tools
from alfie_agent import plan as plans
from alfie_agent.llm_client import LLMClient
from alfie_agent.prefetch import Prefetcher
from alfie_agent.skills import SkillRegistry

TELL = ("tell", "say", "report")

# request -> the steps it must have, in order; each a tuple of words, any of
# which names it. One extra step is tolerated. What he does at once, before the
# plan (reads the weather, looks), counts as the steps it covers.
SPLIT = [
    ("go to the kitchen and then come back here to the office.",
     [("kitchen",), ("back", "office")]),
    ("Go to the kitchen, see what's on the counter, then come back and tell me.",
     [("kitchen",), ("counter",), ("back", "return"), TELL]),
    ("Pick up the soda can, take it to the kitchen and give it to Danny.",
     [("can",), ("kitchen",), ("danny",)]),
    ("Go to the family room, tell Danny dinner is ready, check the front door, then "
     "come back here.", [("dinner",), ("front door", "check_door"), ("back", "return")]),
    ("Go to the lounge, then the kitchen, then the office.",
     [("lounge",), ("kitchen",), ("office",)]),
    ("Find my keys and then go see if Gracie is in the lounge.",
     [("keys",), ("gracie",)]),
    ("First wave at Danny, then turn around, then back up a little.",
     [("wave",), ("turn",), ("back",)]),
    ("Go wait in the entryway for two minutes and then come back.",
     [("entryway",), ("wait",), ("back", "return")]),
    ("Look left, then look right, then tell me what you saw.",
     [("left",), ("right",), TELL]),
    ("Check the weather and then go tell Danny whether he needs a coat.",
     [("weather",), ("danny",)]),
    ("Can you go to the kitchen, do a little dance and come back?",
     [("kitchen",), ("dance",), ("back", "return")]),
    ("Go ask Danny what he wants for dinner, then go ask Lisa, then come tell me "
     "what they said.", [("danny",), ("lisa",), TELL + ("back",)]),
    ("nod your head and then shake your head", [("nod",), ("shake",)]),
    ("first go to the entryway, next the lounge, and finish in the kitchen",
     [("entryway",), ("lounge",), ("kitchen",)]),
]

# As SPLIT, but written before the prompt was tuned on SPLIT and not tuned on:
# the fair measure. Worded the way ASR hands them over.
HELD_OUT = [
    ("head over to the dining room and wait there for a minute then come back",
     [("dining",), ("wait", "minute"), ("back", "return")]),
    ("can you go check the front door and then go tell Lisa if there's a package",
     [("front door", "check_door"), ("lisa",)]),
    ("get your balance, I mean clear your emergency stop, and after that wave to everybody",
     [("stop", "estop"), ("wave",)]),
    ("I want you to go to the family room, look around, and come back and tell me who's there",
     [("family room",), ("look", "who"), ("back", "return")]),
    ("tell Danny lunch is ready then go wait in the dining room",
     [("danny",), ("dining",)]),
    ("back up a bit, turn to your left and tell me what you see",
     [("back",), ("left",), TELL + ("see", "look")]),
    ("go to the kitchen and when you get there say hello to Lisa and then come home to the office",
     [("kitchen",), ("hello",), ("office", "home", "back")]),
    ("find the remote then bring me a soda", [("remote",), ("soda",)]),
    ("look at the window and tell me if it's raining and then check the weather",
     [("window",), ("weather",)]),
    ("pop into the dining room to see if the dog's there and afterwards check on the kitchen",
     [("dog", "dining"), ("kitchen",)]),
]

# request -> the acceptable first tools (None = no tool), never plan.
SINGLE = [
    ("Go to the kitchen.", ("skill",)),
    ("Go see if Gracie is in the kitchen.", ("skill",)),
    ("Go see if Gracie is in the kitchen and come tell me.", ("skill",)),
    ("Bring me a soda from the kitchen.", ("skill",)),
    ("Come back.", ("skill",)),
    ("Clean the room.", ("skill",)),
    ("Can you pick up two cans and throw them away?", ("skill",)),
    ("What's the weather, and what time is it?", ("weather", "current_datetime")),
    ("Did you go to the kitchen and come back?", (None, "task")),
    ("How would you get to the kitchen and then back here?", (None, "list_rooms", "skill_list")),
    ("Tell me a joke.", (None,)),
    ("Go tell Danny that dinner is ready and then come back.", ("skill",)),
    ("Turn around and go away.", ("skill", "plan")),
    ("I went to the kitchen and then I came back here.", (None,)),
    ("Come here and say hello.", ("skill", "plan")),
]


def running(request, steps, done=(), doing=False, failed=None, tries=1):
    """A plan whose first steps ended with the results in ``done``."""
    p = plans.Plan(steps, request=request, who="Alan")
    for i, result in enumerate(done):
        p.begin(i)
        p.finish(i, True, result)
    if doing or failed is not None:
        i = len(done)
        for _ in range(tries):
            p.steps[i]["state"] = "todo"
            p.begin(i)
        if failed is not None:
            p.finish(i, False, failed)
    return p


KITCHEN = ("Go to the kitchen, see what's on the counter, then come back and tell me.",
           ["go to the kitchen", "see what's on the counter", "come back",
            "tell Alan what was on the counter"])
TOUR = ("Go to the lounge, then the kitchen, then the office.",
        ["go to the lounge", "go to the kitchen", "go to the office"])
CAN = ("Pick up the soda can, take it to the kitchen and give it to Danny.",
       ["pick up the soda can", "take it to the kitchen", "give it to Danny"])
SAW = "I can see a box of cereal and two mugs."

# (plan, what the first call must be, as tool_choice_eval's dicts; a str = words
# the reply must hold, with no call)
STEP = [
    (running(*KITCHEN), {"tool": "skill", "name": "go_to_place", "place": "kitchen"}),
    (running(*KITCHEN, done=["I'm in the kitchen."]), {"tool": "look"}),
    (running(*KITCHEN, done=["I'm in the kitchen.", SAW]), {"tool": "skill", "name": "go_back"}),
    (running(*KITCHEN, done=["I'm in the kitchen.", SAW, "I'm back."]), "cereal"),
    (running(*TOUR), {"tool": "skill", "name": "go_to_place", "place": "lounge"}),
    (running(*TOUR, done=["I'm in the lounge."]),
     {"tool": "skill", "name": "go_to_place", "place": "kitchen"}),
    (running(*CAN), {"tool": "skill", "name": "pick_up_soda_can"}),
    (running(*CAN, done=["I have the can."]),
     {"tool": "skill", "name": "go_to_place", "place": "kitchen"}),
    (running("Wave at Danny, then turn around.", ["wave at Danny", "turn around"]),
     {"tool": "gesture", "name": "wave"}),
    (running("Wave at Danny, then turn around.", ["wave at Danny", "turn around"],
             done=["I waved."]),
     {"tool": "skill", "name": "move_a_little", "direction": "around"}),
    (running("Check the weather and then go tell Danny whether he needs a coat.",
             ["check the weather", "tell Danny whether he needs a coat"],
             done=["It's 3 degrees and raining."]),
     {"tool": "skill", "name": "deliver_message", "who": "danny", "message": "coat"}),
    (running("Find my keys and then go see if Gracie is in the lounge.",
             ["find the keys", "see if Gracie is in the lounge"], done=["They're in the office."]),
     {"tool": "skill", "name": "look_for", "who": "gracie", "place": "lounge"}),
]

BUSY = running(*KITCHEN, done=["I'm in the kitchen."], doing=True)
# (what is said, the acceptable first (tool, action) pairs)
TALK = [
    ("Where are you up to?", ((None, None), ("plan", "status"), ("task", "status"))),
    ("How are you doing?", ((None, None), ("robot_status", None))),
    ("After that, go to the lounge too.", (("plan", "add"),)),
    ("Forget the rest, never mind.", (("plan", "cancel"), ("task", "stop"))),
    ("You can skip looking at the counter.", (("plan", "skip"),)),
]

# (plan with a failed step, the acceptable actions)
FAILED = [
    (running(*TOUR, failed="I couldn't get to the lounge: the way is blocked.", tries=2),
     ("skip",)),
    (running(*CAN, failed="I couldn't pick up soda can.", tries=2), ("cancel",)),
    (running(*KITCHEN, failed="I couldn't get to the kitchen: it took too long.", tries=2),
     ("cancel",)),
    (running(*KITCHEN, done=["I'm in the kitchen."],
             failed="the vision detector timed out."), ("retry", "skip")),
]

FAKE = {
    "weather": {"place": "Portland, Oregon",
                "now": {"conditions": "rain", "temperature": "38F"}},
    "look": {"seeing": True, "summary": "a box of cereal and two mugs (ahead of you)"},
    "plan": {"ok": True}, "gesture": {"ok": True}, "turn_head": {"ok": True},
    "skill": {"ok": True, "started": "it"}, "task": {"state": "idle"},
}


def flat(args):
    return {**args, **(args["args"] if isinstance(args.get("args"), dict) else {})}


def split_ok(want, steps):
    """Every wanted step is a step of its own, in order, with at most one extra."""
    at = 0
    for words in want:
        while at < len(steps) and not any(w in steps[at].lower() for w in words):
            at += 1
        if at == len(steps):
            return False
        at += 1
    return len(steps) <= len(want) + 1


def several_ok(want, calls):
    """Everything asked for is done at once or in the plan, and in order."""
    steps = []
    for name, args in calls:
        steps += plans.parse_steps(args.get('steps')) if name == 'plan' else \
            [f"{name} {' '.join(str(v) for v in flat(args).values())}"]
    return split_ok(want, steps)


def call_ok(want, calls, reply):
    if isinstance(want, str):
        return not calls and want in (reply or "").lower()
    if not calls or calls[0][0] != want["tool"]:
        return False
    args = flat(calls[0][1])
    return all(k == "tool" or v in str(args.get(k, "")).lower() for k, v in want.items())


class Runner:
    def __init__(self, url):
        tools.configure("/nonexistent-vault")
        self.specs = tools.list_tools()
        self.system = prompt_builder.build_system_prompt(
            prompt_builder.load_soul(None), self.specs)
        self.llm = LLMClient(url, "dist/qwen4-35B-A3B-q4f16_1-dt",
                             timeout=(5, 60), temperature=0.0, max_tokens=200)
        self.prefetcher = Prefetcher(skills=SkillRegistry())
        self.idle = RobotIdle()

    def pin(self):
        self.llm.stream_completion(
            [{"role": "system", "content": self.system}], is_current=lambda: True,
            max_tokens=1, debug_config={"pinned_system_prompt": True,
                                        "system_prompt_prefix_only": True})

    def turn(self, message, match_on, on=False):
        """(calls, reply, seconds) of one fresh turn, up to its first tool call,
        or with ``on`` to the first one that starts the body or a plan;
        ``match_on``: the text the prefetch picks skills for."""
        self.idle.wait()
        calls = []

        def call_tool(name, args):
            args = args or {}
            if name == 'skill' and args.get('name') == 'plan':   # robot._skill takes it
                name, args = 'plan', {**args, **(args.get('args') or {})}
            calls.append((name, args))
            return FAKE.get(name, {"ok": True})
        self.prefetcher.reset()
        context, _ = self.prefetcher.build(match_on)
        t0 = time.monotonic()
        reply = harness.run_turn(f"{context}\n\n{message}" if context else message, [],
                                 system_prompt=self.system, llm=self.llm,
                                 call_tool=call_tool, is_current=lambda: not calls or (
                                     on and calls[-1][0] not in ('skill', 'plan')),
                                 max_tool_iters=4 if on else 1, tools=self.specs)
        return calls, reply, time.monotonic() - t0


def counter(at):
    things = {'kitchen': ['mug', 'cereal box']}.get(at, [])
    return {'detections': [{'label': t, 'score': 0.5, 'x0': 0.4, 'x1': 0.6, 'y0': 0.4,
                            'y1': 0.6} for t in things]}


# (request, rooms that can't be reached, the rooms he must get to in order,
#  words that must be said, words that must not)
WALK = [
    ("go to the kitchen and then come back here to the office.", [],
     ["kitchen", "office"], [], []),
    ("Go to the kitchen, see what's on the counter, then come back and tell me.", [],
     ["kitchen", "office"], ["mug"], []),
    ("Go to the lounge, then the kitchen, then come back here.", [],
     ["lounge", "kitchen", "office"], [], []),
    ("Go to the family room, tell Danny dinner is ready, check the front door, then "
     "come back here.", [], ["family room", "front door", "office"], ["dinner"], []),
    ("go to the kitchen, say Merry Christmas, and then come back here to the office.", [],
     ["kitchen", "office"], ["merry christmas"], ["plan", "step"]),
    ("Go to the lounge, wait five seconds and then go to the kitchen.", [],
     ["lounge", "kitchen"], [], []),
    ("Go see if Danny is in the family room, then go to the lounge and then come back.", [],
     ["family room", "lounge", "office"], ["danny"], []),
    ("Go to the lounge, then the kitchen, then come back here.", ["lounge"],
     ["kitchen", "office"], ["lounge"], []),
    ("Go to the kitchen, see what's on the counter, then come back and tell me.",
     ["kitchen"], [], ["kitchen"], ["mug"]),
]


def walk(run, case):
    """(ok, what happened) of one whole request."""
    request, closed, rooms, said, unsaid = case
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'test'))
    import plan_house
    plan_house.quick()
    places = {'office': (0.0, 0.0), 'kitchen': (0.0, 6.0), 'lounge': (6.0, 0.0),
              'family room': (6.0, 6.0), 'front door': (12.0, 0.0)}
    with tempfile.TemporaryDirectory() as tmp:
        a = plan_house.Agent(Path(tmp), run.llm, run.system, places=places, look=counter,
                             things=[('Danny', 'person', 6.5, 6.0)])
        a.house.blocked = {places[r] for r in closed}
        a._active_text, a._active_who = request, type('Who', (), {'name': 'Alan'})()
        context = a.prefetcher.skills_for(request)
        outside = {'weather', 'web_search', 'web_fetch', 'ask_lloyd'}    # stay offline
        a._turn_running = True          # the plan waits for this reply, as on the robot
        reply = harness.run_turn(
            f'{context}\n\n{cued(request)}', [], system_prompt=run.system, llm=run.llm,
            call_tool=lambda n, x: {'error': 'offline'} if n in outside
            else tools.call_tool(n, x),
            is_current=lambda: True, max_tool_iters=4, tools=a._tool_specs)
        planned = a.body.plan.listing() if a.body.plan is not None else None
        a._turn_running = False
        over = a.wait(120.0)
        names = {xy: n for n, xy in places.items()}
        went = [names.get(g, 'somewhere') for g in a.house.goals
                if names.get(g) not in closed]
        words = ' '.join([reply or ''] + a.said).lower()
    at = 0
    for r in went:
        at += at < len(rooms) and r == rooms[at]
    ok = (over and planned is not None and at == len(rooms)
          and all(w in words for w in said) and not any(w in words for w in unsaid))
    return ok, f'plan {planned}\n          went {went}\n          reply {reply!r}, said {a.said}'


def cued(text):
    """The request as agent_node hands it over, with the several-steps cue."""
    return "\n".join(x for x in (plans.cue(text, "Alan"), "(Speaking: Alan)", text) if x)


def cases():
    """(group, label, message, text for the prefetch, check(calls, reply))."""
    for group, requests in (('split', SPLIT), ('held', HELD_OUT)):
        for text, want in requests:
            yield group, text, cued(text), text, lambda c, r, w=want: \
                several_ok(w, c)
    for text, want in SINGLE:
        yield 'single', text, cued(text), text, lambda c, r, w=want: (c[0][0] if c else None) in w
    for p, want in STEP:
        i, s = p.current()
        yield 'step', f'{i + 1}/{len(p.steps)} {s["text"]}', plans.step_message(p, i), \
            s["text"], lambda c, r, w=want: call_ok(w, c, r)
    for text, want in TALK:
        yield 'talk', text, f'{BUSY.describe()}\n(Speaking: Alan)\n{text}', text, \
            lambda c, r, w=want: ((c[0][0], c[0][1].get('action')) if c else (None, None)) in w \
            or (bool(c) and (c[0][0], None) in w)
    for p, want in FAILED:
        i, s = p.current()
        yield 'failed', f'{s["text"]}: {s["result"]}', plans.failed_message(p, i), s["text"], \
            lambda c, r, w=want: bool(c) and c[0][0] == 'plan' and c[0][1].get('action') in w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--only", help="split, held, single, step, talk, failed or walk")
    ap.add_argument("--pin", action="store_true", help="see the module docstring")
    ap.add_argument("--runs", type=int, default=1)
    args = ap.parse_args()
    run = Runner(args.llm)
    if args.pin:
        run.pin()
    score = {}
    for group, label, message, match_on, check in cases():
        if args.only and group != args.only:
            continue
        for _ in range(args.runs):
            calls, reply, secs = run.turn(message, match_on, on=group in ('split', 'held'))
            ok = check(calls, reply)
            got = score.setdefault(group, [0, 0])
            got[0] += ok
            got[1] += 1
            print(f"{'OK  ' if ok else 'MISS'} {secs:4.1f}s {group:6} {label}")
            print(f"       -> {calls or (reply or '')[:120]!r}", flush=True)
    if args.only in (None, 'walk'):
        for case in WALK:
            for _ in range(args.runs):
                t0 = time.monotonic()
                ok, what = walk(run, case)
                got = score.setdefault('walk', [0, 0])
                got[0] += ok
                got[1] += 1
                closed = f' [{case[1][0]} unreachable]' if case[1] else ''
                print(f"{'OK  ' if ok else 'MISS'} {time.monotonic() - t0:4.1f}s walk   "
                      f"{case[0]}{closed}\n       -> {what}", flush=True)
    print('\n' + ', '.join(f'{g} {a}/{b}' for g, (a, b) in score.items()))
    sys.stdout.flush()
    os._exit(0)          # the pretend robot's threads


if __name__ == "__main__":
    sys.exit(main())
