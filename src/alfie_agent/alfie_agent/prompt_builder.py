"""
prompt_builder — assemble Alfie's system prompt.

Ported (minimal slice) from lloyd's prompt_builder.py. Assembles, in order:
  1. an anti-compliance directive (first, for primacy),
  2. the SOUL identity block (Alfie's personality),
  3. the tool-use protocol + the available tools' schemas,
  4. the gesture tags and the <pass> rule (when enabled),
  5. spoken-output rules.

Kept prefix-cache friendly like lloyd's: no per-turn timestamps or other volatile
content, so the served model can reuse the KV cache for the whole system prompt
across turns. The optional curated-memory profile, the earlier-days digests
and the recent-memory window are appended *last*, so the static sections ahead
of them stay byte-identical and cached; they only change when a new
conversation (episode) starts. SOUL is loaded from
``<vault_root>/alfie/SOUL.md`` if present, else the bundled
``prompts/SOUL.default.md`` — so the agent runs even against an empty placeholder
vault.
"""
import json
from pathlib import Path

_ANTI_COMPLIANCE = (
    "You are NOT a compliance engine. Your job is to be genuinely useful, not "
    "merely agreeable. Challenge bad ideas plainly and kindly, offer better "
    "ones, and say 'I don't know' rather than inventing an answer."
)

_SPOKEN_RULES = (
    "Everything you say is spoken aloud by a text-to-speech voice. Keep replies "
    "short and conversational — usually one or two sentences. Use plain spoken "
    "language: no markdown, no emoji, no stage directions, no bullet lists. "
    "Answer, then stop: do not end a reply with a question unless you need the "
    "answer to do what was asked. No questions just to keep the conversation "
    "going. "
    "Your voice can act: when the moment clearly calls for it, start the reply "
    "with one style tag — <style:cheerful>, <style:excited>, <style:calm>, "
    "<style:tender>, <style:sad>, <style:serious>, <style:wry> or "
    "<style:whispering> — and you may put one sound tag where it fits: <laugh>, "
    "<chuckle>, <giggle>, <sigh>, <gasp>, <phew> or <short pause>. Most replies "
    "need neither; never more than one of each. "
    "/no_think"
)

# Saying nothing (gate.PASS): the microphone hears the room, and until
# 2026-12-17 every transcript in an open conversation got an answer, so talk
# between other people was answered until he had said "I'm not sure what you
# mean" twice.
# The wording was settled with eval/pass_eval.py and tool_choice_eval.py on the
# real model (2026-12-17; README "Voice behaviour"). Each word more about
# <pass> makes him pass more, on requests too: a first version without the
# kinds of side talk passed on 11 of 18 pieces of it; this one on 15; one that
# began "much of what reaches you was not said to you" on 16, and then also
# after his own tool calls; one that added "never a way of saying you don't
# know" on all 18, and on "Who do you know?" and "Good job." with them.
_PASS_RULE = (
    "You hear the whole room, not only people talking to you. When what someone "
    "said is plainly not meant for you, reply with exactly <pass> and nothing "
    "else, and you stay silent. That is: people talking to each other (about "
    "him, her or someone by name, telling a story, both sides of an exchange in "
    "one go), a television or a phone call, a scrap of a sentence that asks "
    "nothing of you. Do not join in, guess at it or ask what was meant. "
    "Everything else you answer as usual: your name, a question or a request "
    "you can answer or act on, anything about you or what you are doing, a "
    "reply to what you just said. If you are not sure, answer. <pass> is only "
    "ever your whole reply to what a person said: never after a tool call, "
    "never inside an answer."
)

_BUNDLED_SOUL = Path(__file__).parent / "prompts" / "SOUL.default.md"


def load_soul(vault_root=None):
    """Return the SOUL text: the vault copy if present, else the bundled default."""
    if vault_root:
        vault_soul = Path(vault_root).expanduser() / "alfie" / "SOUL.md"
        try:
            if vault_soul.is_file():
                return vault_soul.read_text(encoding="utf-8", errors="replace")
        except OSError:
            pass
    try:
        return _BUNDLED_SOUL.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return "You are Alfie, a friendly desktop robot."


def _tool_schema_line(tool):
    """One tool as the release chat template's ``tojson`` renders it."""
    fn = {k: tool[k] for k in ("name", "description", "parameters") if k in tool}
    if "description" in fn:
        fn["description"] = fn["description"].strip()
    return json.dumps({"type": "function", "function": fn}, ensure_ascii=False)


def _render_tools(tools):
    """Render the tools the way Qwen4's chat template declares them.

    MLC cannot put tools in Qwen4's first system block (the fixed reasoning-
    effort line), so they ride in our system prompt, but with the release
    wording, one JSON function schema per line inside <tools></tools>, and the
    native XML call format the model was trained on. Our "answer directly"
    guidance follows; it discourages speculative calls that double a turn's
    latency.
    """
    if not tools:
        return ""
    lines = [
        "# Tools",
        "",
        "You may call one or more functions to assist with the user query.",
        "",
        "You are provided with function signatures within <tools></tools> XML tags:",
        "<tools>",
    ]
    lines += [_tool_schema_line(tool) for tool in tools]
    lines += [
        "</tools>",
        "",
        "If you choose to call a function, use exactly this format:",
        "<tool_call>\n<function={function-name}>\n<parameter={parameter-name}>\n"
        "{parameter-value}\n</parameter>\n</function>\n</tool_call>",
        "",
        "Most questions need NO tool — just answer directly. But when a listed tool "
        "fits the request, CALL it rather than guessing, working it out yourself, or "
        "saying you did it: an action only happens through its tool call. Each "
        "tool's description says when it applies. Never tell the user you lack a "
        "capability that a listed tool provides, and never assume a tool will fail "
        "because it failed earlier — call it and see. After the tool results come "
        "back, call another tool or answer in plain spoken language.",
    ]
    return "\n".join(lines)


def _render_memory(recent_memory):
    """Render the recent-memory window as a trailing system-prompt section.

    The window (from ``memory.render_preamble``) carries its own framing, so this
    only adds a heading to delimit it from the static sections above.
    """
    return "# Recent context\n\n" + recent_memory.strip()


def _render_profile(profile):
    """Render the curated MEMORY.md entries (``memory.profile_text``)."""
    return "# Memory\n\n" + profile.strip()


def _render_earlier(earlier_days):
    """Render the day digests (``memory.digest_preamble``)."""
    return "# Earlier days\n\n" + earlier_days.strip()


def _gesture_rules(names):
    """How the reply may move the arms: <g:NAME> tags (alfie_gestures clips
    marked spoken). The agent strips them and the gesture node plays each as
    TTS starts the clause it sits in."""
    if not names:
        return ""
    tags = ", ".join(f"<g:{n}>" for n in names)
    return ("Your body can act too: when a gesture clearly fits what you are "
            f"saying, put one gesture tag in the sentence it goes with — {tags}. "
            "It plays as you say that sentence. A gesture tag is not a stage "
            "direction and is never spoken. Most replies need none; never more "
            "than one.")


def build_system_prompt(soul_text, tools=None, recent_memory=None, profile=None,
                        gestures=None, passing=False, earlier_days=None):
    """
    Assemble the full system prompt from the SOUL text and tool specs.

    ``gestures``: body gestures a reply may carry as <g:NAME> tags.
    ``passing``: he may answer <pass> to talk that is not for him.
    ``profile`` (curated memory), ``earlier_days`` (the day digests) and
    ``recent_memory``, if given, are appended as trailing sections so the
    static sections ahead of them keep a cacheable prefix (see module
    docstring). They go in the order they change: the profile least often,
    the digests once a day, the recent window with every conversation, so the
    most recent comes last.
    """
    sections = [_ANTI_COMPLIANCE, soul_text.strip()]
    tool_block = _render_tools(tools or [])
    if tool_block:
        sections.append(tool_block)
    sections.append(_gesture_rules(gestures))
    if passing:
        sections.append(_PASS_RULE)
    sections.append(_SPOKEN_RULES)
    if profile and profile.strip():
        sections.append(_render_profile(profile))
    if earlier_days and earlier_days.strip():
        sections.append(_render_earlier(earlier_days))
    if recent_memory and recent_memory.strip():
        sections.append(_render_memory(recent_memory))
    return "\n\n".join(s for s in sections if s)
