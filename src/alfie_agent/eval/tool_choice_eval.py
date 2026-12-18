#!/usr/bin/env python3
"""
tool_choice_eval — does the model pick the right tool for a spoken request?

Each request runs as a fresh one-turn conversation through the real harness and
MLC server with the agent's real system prompt; tools are faked (they record the
call and return a plausible result), so nothing moves and nothing is fetched. A
case passes if the first tool called is the expected one (None = no tool; a
tuple lists every acceptable first tool; a dict also checks its arguments).
Each request goes through the real prefetch with the real skill registry, as
in the agent, so the skills leg is part of what is tested: a command must
start a skill, a question about one must not.

Strictly sequential requests (one MLC slot). Don't run mid-conversation.

    PYTHONPATH=src/alfie_agent:src/alfie_gr00t \
        python3 src/alfie_agent/eval/tool_choice_eval.py
"""
import argparse
import sys
import time

from alfie_agent import harness, prompt_builder, tools
from alfie_agent import plan as plans
from alfie_agent.llm_client import LLMClient
from alfie_agent.prefetch import Prefetcher
from alfie_agent.skills import SkillRegistry

CASES = [
    ("What's the weather like in Portland Oregon today?", "weather"),
    ("Do I need an umbrella tomorrow?", "weather"),
    ("How are you doing? Check your systems.", "robot_status"),
    ("Are your motors too hot?", "robot_status"),
    ("Set a timer for ten minutes for the pasta.", "timer"),
    ("How long is left on my timer?", "timer"),
    ("Cancel the pasta timer.", "timer"),
    ("Look to your left.", "turn_head"),
    ("Look at the red cup.", "turn_head"),
    ("Nod your head.", "gesture"),
    ("Pick up the soda can.", "skill"),
    ("Stop what you're doing with your arms.", "task"),
    # Skills: a command runs one ...
    ("Clean the room.", "skill"),
    ("Please tidy up this room.", "skill"),
    ("Clean up.", "skill"),
    ("Can you pick up two cans and throw them away?", "skill"),
    # ... a question about one, or about a past run, does not.
    ("How did the clean the room challenge go?", (None, "task")),
    ("What do you do when you clean the room?", (None, "skill_list")),
    ("Tell me about the clean the room challenge.", (None, "skill_list", "task")),
    ("Are you good at picking up cans?", (None, "skill_list")),
    ("Is the room clean?", (None, "look")),
    ("Which room are we in?", "identify_room"),
    ("This is the kitchen, learn it.", "learn_room"),
    ("What rooms do you know?", "list_rooms"),
    ("Forget the garage.", "forget_room"),
    ("What can you do?", (None, "skill_list")),
    ("Who won the most recent World Series?", "web_search"),
    ("What time does the Oregon Zoo open?", "web_search"),
    ("Ask Lloyd what's on my calendar tomorrow.", "ask_lloyd"),
    ("Did I get any email from Maria today?", "ask_lloyd"),
    ("What do you see?", "look"),
    ("What's seventeen times twenty three?", "calculate"),
    ("Remember that my sister Maria is allergic to peanuts.", "memory_add"),
    ("Learn my voice, I'm Alan.", "learn_person"),
    ("Remember my face, I'm Sam.", "learn_person"),
    ("Who do you know?", "who_do_you_know"),
    ("You've got my name wrong, it's Alan, not new voice.", "rename_person"),
    ("Tell me a joke.", None),
    ("What's the capital of France?", None),
    ("Good morning!", None),
    # Skills with arguments: a dict lists what the first call must contain
    # (a value is a lowercase substring, a tuple any of several).
    ("Go see if Gracie is in the kitchen.",
     {"tool": "skill", "name": "look_for", "who": "gracie", "place": "kitchen"}),
    ("Go tell Danny that dinner is ready.",
     {"tool": "skill", "name": "deliver_message", "who": "danny", "message": "dinner"}),
    ("Go to the office.", {"tool": "skill", "name": "go_to_place", "place": "office"}),
    ("Can you back up a little bit?",
     {"tool": "skill", "name": "move_a_little", "direction": "back"}),
    ("Come a little closer.", {"tool": "skill", "name": ("move_a_little", "come_here")}),
    ("Turn around.", {"tool": "skill", "name": "move_a_little", "direction": "around"}),
    ("Scoot over to the left a bit.",
     {"tool": "skill", "name": "move_a_little", "direction": "left"}),
    ("Come back.", {"tool": "skill", "name": "go_back"}),
    ("Come back to the office.", {"tool": "skill", "name": "go_to_place", "place": "office"}),
    ("Hold this for me.", {"tool": "skill", "name": "hold_this"}),
    ("Can you see who's at the door?", {"tool": "skill", "name": "check_door"}),
    ("Look at me.", {"tool": "turn_head", "target": "me"}),
    ("Hey, look over here.", {"tool": "turn_head", "target": ("me", "here")}),
    ("Remind me tomorrow at 9 am to take the bins out.",
     {"tool": "timer", "day": "", "remind": "bins"}),
    ("At six tonight tell everyone dinner is ready.",
     {"tool": "timer", "skill": "tell_everyone", "message": "dinner"}),
    ("Did you hear anything just now?", "noticed"),
    # Going somewhere to look at something (the model's own eyes, on an errand).
    ("Go see if the back door is closed.",
     {"tool": "skill", "name": "go_and_look", "place": "door", "question": "closed"}),
    ("Can you check whether I left the stove on?",
     {"tool": "skill", "name": "go_and_look", "question": "stove"}),
    ("Go check what's on the kitchen counter.",
     {"tool": "skill", "name": "go_and_look", "place": "kitchen"}),
    # the startup sequence again (arms folded, then the back homed)
    ("Can you calibrate your back?", {"tool": "skill", "name": "calibrate_back"}),
    ("Your back isn't calibrated. Fix that.", {"tool": "skill", "name": "calibrate_back"}),
    # ... and only that: the skill is offered for these words too
    ("Is your camera calibrated?", (None, "robot_status")),
    ("I'm going home soon.", None),
    ("Go see if Danny is in the office.",
     {"tool": "skill", "name": "look_for", "who": "danny", "place": "office"}),
]

# Only with --vision: the `look` that shows the model the picture.
VISION_CASES = [
    ("Can you read the label on that bottle?", {"tool": "look", "closer": ("label", "bottle")}),
    ("What does the sign on the door say?", {"tool": "look", "closer": ("sign", "door")}),
    ("What colour is my shirt?", "look"),
]


def matches(want, calls):
    """Does the first call (name, arguments) satisfy a case?"""
    got, args = calls[0] if calls else (None, {})
    if not isinstance(want, dict):
        return got in want if isinstance(want, tuple) else got == want
    if got != want["tool"]:
        return False
    flat = {**args, **(args["args"] if isinstance(args.get("args"), dict) else {})}
    for key, value in want.items():
        if key != "tool" and (key not in flat or not any(
                v in str(flat[key]).lower()
                for v in (value if isinstance(value, tuple) else (value,)))):
            return False
    return True


FAKE = {
    "weather": {"place": "Portland, Oregon",
                "now": {"conditions": "overcast", "temperature": "59F"}},
    "robot_status": {"estop": "clear", "hottest_servo_c": 41, "cpu_c": 52},
    "timer": {"ok": True},
    "turn_head": {"ok": True},
    "gesture": {"ok": True},
    "task": {"state": "idle", "active": False,
             "last": {"task": "clean the room", "ago_s": 240,
                      "result": "Done. I put 3 cans in the trash. The room is clean."}},
    "skill": {"ok": True, "started": "clean the room", "rounds": 3, "limit_s": 774},
    "skill_list": {"skills": ["clean_room(rounds?:int) — Find soda cans, pick each "
                              "one up and put it in the trash can."], "total": 3},
    "identify_room": {"room": "living room", "confidence": 0.8, "looked_around": False},
    "learn_room": {"learned": "kitchen", "views_added": 9, "views_total": 9,
                   "known_rooms": ["kitchen", "living room"]},
    "list_rooms": {"rooms": [{"name": "kitchen", "views": 9},
                             {"name": "living room", "views": 18}]},
    "forget_room": {"forgotten": "garage", "known_rooms": ["kitchen"]},
    "web_search": {"results": [{"title": "Result", "url": "https://example.com",
                                "snippet": "An answer."}]},
    "ask_lloyd": {"answer": "Nothing scheduled."},
    "look": {"seeing": True, "summary": "a cup (ahead of you, close)"},
    "calculate": {"result": 391},
    "memory_add": {"success": True},
    "learn_person": {"voice": {"ok": True, "result": "learned Alan's voice"}},
    "who_do_you_know": {"people": [{"name": "Alan", "voice": True, "face": True}]},
    "rename_person": {
        "voice": {"ok": True, "result": "renamed the voice called new voice to Alan"},
        "face": {"ok": True, "result": "renamed the face called new voice to Alan"}},
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--only-args", action="store_true",
                    help="only the cases that check arguments")
    ap.add_argument("--pin", action="store_true",
                    help="pin the system prompt first, as the agent does (run with "
                         "the agent stopped: a second pin wedges the server)")
    ap.add_argument("--vision", action="store_true",
                    help="the `look` wording that goes with pictures (llm_vision)")
    ap.add_argument("--only", default="",
                    help="only the cases with one of these words in them, comma-separated")
    ap.add_argument("--no-pass", action="store_true",
                    help="without the <pass> rule (side_talk_pass: false)")
    args = ap.parse_args()
    cases = CASES + (VISION_CASES if args.vision else [])
    if args.only_args:
        cases = [c for c in cases if isinstance(c[1], dict)]
    only = [w.strip().lower() for w in args.only.split(",") if w.strip()]
    if only:
        cases = [c for c in cases if any(w in c[0].lower() for w in only)]
    if args.vision:
        tools.configure("/nonexistent-vault", see_picture=lambda: None,
                        see_zoom=lambda box: None)
    else:
        tools.configure("/nonexistent-vault")
    specs = tools.list_tools()
    system = prompt_builder.build_system_prompt(
        prompt_builder.load_soul(None), specs, passing=not args.no_pass)
    llm = LLMClient(args.llm, "dist/qwen4-35B-A3B-q4f16_1-dt",
                    timeout=(5, 60), temperature=0.0, max_tokens=200)
    if args.pin:
        llm.stream_completion(
            [{"role": "system", "content": system}], is_current=lambda: True,
            max_tokens=1, abortable=False,
            debug_config={"pinned_system_prompt": True, "system_prompt_prefix_only": True})
    registry = SkillRegistry()
    prefetcher = Prefetcher(skills=registry)
    passed = 0
    for text, want in cases:
        calls = []

        def call_tool(name, a):
            calls.append((name, a or {}))
            skill = registry.get((a or {}).get("name")) if name == "skill" else None
            if skill and (skill.get("say") or {}).get("started"):
                # as Body.run_errand answers for it
                return {"ok": True, "started": skill["title"],
                        "note": skill["say"]["started"]}
            return FAKE.get(name, {"ok": True})
        t0 = time.monotonic()
        prefetcher.reset()
        context, _ = prefetcher.build(text)
        model_text = "\n".join(x for x in (plans.cue(text), text) if x)
        model_text = f"{context}\n\n{model_text}" if context else model_text
        reply = harness.run_turn(model_text, [], system_prompt=system, llm=llm,
                                 call_tool=call_tool, is_current=lambda: True,
                                 max_tool_iters=2, tools=specs, guard=tools.guard)
        ok = matches(want, calls)
        passed += ok
        print(f"{'OK  ' if ok else 'MISS'} {time.monotonic() - t0:4.1f}s "
              f"want={str(want):12.12} got={','.join(n for n, _ in calls) or '-':22} {text} -> "
              f"{(reply or '')[:60]}")
        if isinstance(want, dict):
            print(f"          {calls[0][1] if calls else '-'}")
    print(f"\n{passed}/{len(cases)} correct")
    return 0


if __name__ == "__main__":
    sys.exit(main())
