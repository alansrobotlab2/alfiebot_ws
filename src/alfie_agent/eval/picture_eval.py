"""
picture_eval — the model's eyes, timed on real camera frames.

  python3 picture_eval.py frame.jpg [more.jpg ...] [--native native.jpg]

For each frame (a JPEG as the camera publishes it):

  with     the question and the picture in one message, as a spoken turn gets
           it with ``picture_with_question``: one generation, and `look` must
           not be called (if it is, it gets the detector's list and no second
           picture, as in the agent);
  look     the same question with no picture, so the model calls `look` and
           is shown the picture after it: what the turn cost before;
  errand   agent_node's errand prompt (steps see / glance) on the picture.

``--native``: a frame from stereo_camera/left_native; its middle is cut out as
`look` closer does and the model is asked what the close-up shows.

Prints the answers and the seconds each took. Nothing is scored: read them
against the pictures. Run with the agent stopped (``--pin`` as the agent).
"""
import argparse
import sys
import time

from alfie_agent import agent_node, harness, picture, prompt_builder, tools
from alfie_agent.llm_client import LLMClient

QUESTION = "What is in front of you right now?"
MORE = ("What do you see?", "What colour are the doors over there?", "What time is it?")
ERRAND_QUESTION = "Is there a door in view, and is it open or closed?"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frames", nargs="+")
    ap.add_argument("--native")
    ap.add_argument("--llm", default="http://localhost:8000/v1")
    ap.add_argument("--pin", action="store_true")
    args = ap.parse_args()
    shown = {}
    tools.configure("/nonexistent-vault", see_picture=lambda: shown.get("jpeg"),
                    see_zoom=lambda box: shown.get("close"),
                    see_detect=lambda prompt, thr=None: {"prompt": prompt, "detections": []})
    specs = tools.list_tools()
    system = prompt_builder.build_system_prompt(prompt_builder.load_soul(None), specs,
                                                passing=True)
    llm = LLMClient(args.llm, "dist/qwen4-35B-A3B-q4f16_1-dt-vl",
                    timeout=(5, 120), temperature=0.0, max_tokens=200)
    if args.pin:
        llm.stream_completion(
            [{"role": "system", "content": system}], is_current=lambda: True,
            max_tokens=1, abortable=False,
            debug_config={"pinned_system_prompt": True, "system_prompt_prefix_only": True})

    def turn(text, pictures=None):
        calls = []

        def call_tool(name, a):
            calls.append(name)
            if name != "look":
                return {"ok": True}
            return tools.see.look_again(a or {}) if pictures else tools.call_tool(name, a)
        t0 = time.monotonic()
        reply = harness.run_turn(text, [], system_prompt=system, llm=llm,
                                 call_tool=call_tool, is_current=lambda: True,
                                 max_tool_iters=2, tools=specs, pictures=pictures)
        return time.monotonic() - t0, calls, " ".join((reply or "").split())

    for path in args.frames:
        jpeg = picture.prepare(open(path, "rb").read())
        shown["jpeg"] = jpeg
        print(f"\n== {path} ({len(jpeg) // 1024} KB as shown)")
        s, calls, reply = turn(QUESTION, [jpeg])
        print(f"with   {s:5.1f}s tools={calls or '-'}: {reply}")
        s, calls, reply = turn(QUESTION)
        print(f"look   {s:5.1f}s tools={calls or '-'}: {reply}")
        for text in MORE:       # the last one is not about the picture at all
            s, calls, reply = turn(text, [jpeg])
            print(f"with   {s:5.1f}s tools={calls or '-'} {text!r}: {reply[:160]}")
        t0 = time.monotonic()
        raw = llm.stream_completion(
            [{"role": "system", "content": agent_node.VISION_PROMPT},
             picture.question([jpeg], ERRAND_QUESTION, note="")],
            is_current=lambda: True, max_tokens=agent_node.VISION_MAX_TOKENS)
        print(f"errand {time.monotonic() - t0:5.1f}s: "
              f"{' '.join(harness.strip_markup(raw or '').split())}")
    if args.native:
        frame = open(args.native, "rb").read()
        shown["jpeg"] = picture.prepare(frame)
        shown["close"] = picture.zoom(frame, (0.42, 0.42, 0.58, 0.58))
        print(f"\n== {args.native}: close-up of the middle")
        for name in ("jpeg", "close"):
            t0 = time.monotonic()
            raw = llm.stream_completion(
                [{"role": "system", "content": agent_node.VISION_PROMPT},
                 picture.question([shown[name]], "Describe the far end of the hallway: "
                                  "what hangs there, and what is on the floor?", note="")],
                is_current=lambda: True, max_tokens=agent_node.VISION_MAX_TOKENS)
            print(f"{'whole ' if name == 'jpeg' else 'closer'} {time.monotonic() - t0:5.1f}s: "
                  f"{' '.join(harness.strip_markup(raw or '').split())}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
