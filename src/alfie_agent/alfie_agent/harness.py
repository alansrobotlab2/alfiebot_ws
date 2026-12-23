"""
harness — the tool-calling agent loop.

Because the MLC-LLM server can't do native OpenAI tool-calling, the tool protocol
lives in the prompt: Qwen4 is asked for its native
``<tool_call><function=NAME><parameter=KEY>VALUE</parameter></function></tool_call>``
blocks, which we parse out of the streamed text (the Qwen3 JSON form,
``<tool_call>{"name": ..., "arguments": {...}}</tool_call>``, is still accepted).
The loop:

  1. stream a completion,
  2. scan for tool calls; if none, the cleaned text is the spoken answer,
  3. otherwise execute each tool and feed the results back, one ``tool``-role
     message per call in call order (Qwen4's native form; MLC rejects
     ``tool_calls`` / ``tool_call_id`` fields, so neither is sent), then loop,
  4. stop at ``max_tool_iters`` with a final tool-free answer pass.

Cancellation: an ``is_current`` predicate is checked before every LLM call and
every tool call, so a barge-in or newer turn aborts and returns ``None`` without
speaking.

Streaming: with ``on_text`` the spoken part of every generation is handed out
as it streams (``SpokenFilter`` keeps ``<think>`` and ``<tool_call>`` blocks
out of it), so the caller can speak while the model writes — including text the
model says *before* a tool call ("Let me look."), which is heard before the
tool runs. ``on_tool(name)`` fires just before each tool executes.

Pictures: a tool result may carry a JPEG (picture.py). It is taken out of the
result before that is logged or sent, and follows the tool messages as a user
message, the only role the server accepts pictures in.

A cut-off call is never run: when the token cap ends a generation inside a
``<tool_call>``, what there is of it still parses (a note that stops in the
middle of a sentence), so the model is told it was cut off and asked again
with a larger cap (``cut_off`` below).
"""
import json
import re
import time

from alfie_agent import picture
from alfie_agent.llm_client import Completion
from alfie_agent.reasoning import ReasoningFilter, drop_reasoning

_TOOL_CALL_RE = re.compile(r"<tool_call>\s*(.*?)\s*</tool_call>", re.DOTALL)
_THINK_RE = re.compile(r"<think>.*?</think>", re.DOTALL)


def _extract_json_object(s):
    """Return the first balanced ``{...}`` substring of ``s``, or None."""
    start = s.find("{")
    if start < 0:
        return None
    depth = 0
    for i in range(start, len(s)):
        c = s[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return s[start:i + 1]
    return None


def _loads_tolerant(blob):
    """Parse a tool-call JSON blob, tolerating trailing junk / stray braces."""
    blob = blob.strip()
    try:
        return json.loads(blob)
    except json.JSONDecodeError:
        obj = _extract_json_object(blob)
        if obj is not None:
            try:
                return json.loads(obj)
            except json.JSONDecodeError:
                return None
    return None


_XML_FUNC_RE = re.compile(r"<function=([^>\s]+)\s*>(.*?)(?:</function>|$)", re.DOTALL)
_XML_PARAM_RE = re.compile(r"<parameter=([^>\s]+)\s*>\n?(.*?)\n?(?:</parameter>|$)",
                           re.DOTALL)


def _loads_xml_call(blob, param_types=None):
    """
    Parse Qwen4's native ``<function=name><parameter=k>v</parameter>`` form.

    As in Qwen4's template, string values are raw text and other values are
    JSON: a parameter the tool's schema declares ``string`` is kept verbatim,
    anything else is JSON-decoded when it parses (else kept as text).
    ``param_types`` maps tool name -> {param: JSON-schema type}. Returns None
    when the blob is not in that form.
    """
    m = _XML_FUNC_RE.search(blob)
    if not m:
        return None
    name = m.group(1)
    types = (param_types or {}).get(name, {})
    args = {}
    for key, raw in _XML_PARAM_RE.findall(m.group(2)):
        if types.get(key) == "string":
            args[key] = raw
            continue
        try:
            args[key] = json.loads(raw)
        except json.JSONDecodeError:
            args[key] = raw
    return {"name": name, "arguments": args}


def param_types_of(tools):
    """Map each tool spec's name to {param: declared JSON-schema type}."""
    out = {}
    for tool in tools or []:
        props = (tool.get("parameters") or {}).get("properties") or {}
        out[tool["name"]] = {k: (v or {}).get("type") for k, v in props.items()}
    return out


def parse_tool_calls(text, param_types=None):
    """
    Extract tool calls from model text.

    Returns a list of dicts with ``name`` + ``arguments`` (a dict), or an
    ``error`` key for a block that couldn't be parsed. An unterminated
    ``<tool_call>`` (e.g. output cut off) is handled by taking the tail.
    Both Qwen4's native XML parameter form (see ``_loads_xml_call`` for
    ``param_types``) and the Qwen3 JSON form are accepted.
    """
    blobs = _TOOL_CALL_RE.findall(text)
    if not blobs and "<tool_call>" in text:
        blobs = [text.split("<tool_call>", 1)[1]]
    calls = []
    for blob in blobs:
        # The native form first when it is one: an object-valued parameter
        # (skill's args) is JSON inside it, and reading the blob as JSON would
        # take that inner object for the whole call.
        parsed = _loads_xml_call(blob, param_types) \
            if blob.lstrip().startswith("<function=") else None
        if parsed is None:
            parsed = _loads_tolerant(blob)
        if not isinstance(parsed, dict):
            parsed = _loads_xml_call(blob, param_types)
        if not isinstance(parsed, dict) or "name" not in parsed:
            calls.append({"name": None, "arguments": {},
                          "error": f"could not parse tool call: {blob.strip()[:200]}"})
            continue
        args = parsed.get("arguments", {})
        if not isinstance(args, dict):
            args = {}
        calls.append({"name": parsed["name"], "arguments": args})
    return calls


def cut_off(raw):
    """The index where a tool call the token cap cut short begins, or None.

    Only a generation the server ended for length counts (``finish_reason`` on
    llm_client's Completion): a call the model left unclosed on its own is
    still read from its tail, as before.
    """
    if getattr(raw, "finish_reason", None) != "length":
        return None
    start = raw.rfind("<tool_call>")
    if start < 0 or "</tool_call>" in raw[start:]:
        return None
    return start


_CUT_OFF_ERROR = ("this call was cut off before it was complete (your reply ran out "
                  "of length), so nothing was done. Make the call again; if it is "
                  "long, make the content shorter")


def strip_markup(text):
    """Strip <think> reasoning and <tool_call> blocks, leaving spoken text."""
    text = _THINK_RE.sub("", text)
    if "</think>" in text:  # unterminated leading think block
        text = text.split("</think>")[-1]
    text = _TOOL_CALL_RE.sub("", text)
    if "<tool_call>" in text:  # dangling unterminated tool call
        text = text.split("<tool_call>")[0]
    return text.strip()


class SpokenFilter:
    """Pass streamed model text through, minus ``<think>``/``<tool_call>`` blocks.

    Tags can be split across deltas, so a trailing fragment that could still
    become a tag is held until the next delta decides it. Once a tool call
    opens, nothing else in that generation is spoken: the protocol asks the
    model to stop after it, and anything it adds is not meant for the listener.
    Leading whitespace is never emitted (Qwen's empty ``<think></think>`` under
    /no_think leaves a run of newlines). Reasoning in other forms is taken out
    first (reasoning.py).
    """

    _OPEN = ("<think>", "<tool_call>")
    PASS = "<pass>"     # "not for me" (gate.PASS): never spoken

    def __init__(self):
        self._reasoning = ReasoningFilter()
        self._buf = ""
        self._state = "out"     # "out" | "think" | "tool"
        self._started = False   # emitted any non-whitespace yet
        self.saw_tool = False
        self.passed = False     # the generation held a <pass>

    def feed(self, delta):
        return self._feed(self._reasoning.feed(delta))

    def _feed(self, text):
        self._buf += text
        out = []
        while self._buf:
            if self._state == "tool":
                self._buf = ""
                break
            if self._state == "think":
                end = self._buf.find("</think>")
                if end < 0:
                    # Keep only a tail that could be the start of "</think>".
                    self._buf = self._buf[-(len("</think>") - 1):]
                    break
                self._buf = self._buf[end + len("</think>"):]
                self._state = "out"
                continue
            lt = self._buf.find("<")
            if lt < 0:
                out.append(self._buf)
                self._buf = ""
                break
            out.append(self._buf[:lt])
            rest = self._buf[lt:]
            if rest.startswith("<think>"):
                self._state, self._buf = "think", rest[len("<think>"):]
            elif rest.startswith("</think>"):
                self._buf = rest[len("</think>"):]  # stray close: drop the tag
            elif rest.startswith("<tool_call>"):
                self._state, self._buf, self.saw_tool = "tool", "", True
            elif rest.startswith(self.PASS):
                self._buf, self.passed = rest[len(self.PASS):], True
            elif any(t.startswith(rest) for t in self._OPEN + ("</think>", self.PASS)):
                self._buf = rest     # could still become a tag: wait
                break
            else:
                out.append("<")
                self._buf = rest[1:]
        return self._emit("".join(out))

    def flush(self):
        """End of the generation: release a held fragment that never became a tag."""
        text = self._feed(self._reasoning.flush())
        rest = self._buf if self._state == "out" else ""
        self._buf = ""
        return text + self._emit(rest)

    def _emit(self, text):
        if not self._started:
            text = text.lstrip()
            if text:
                self._started = True
        return text


# "<pass>" (not for me) where it is no answer: after a tool ran, or to words
# that began with his name. See run_turn.
# It names the marker: the real model then answers all three eval cases it
# had passed on (2026-12-17), each beginning "<pass>\n\nHmm, actually - ...",
# which _answer and the SpokenFilter take out. With "staying silent is no
# answer" instead it passed three times running on one of them.
_ANSWER_NOTE = ("(That was said to you, so <pass> is no answer to it. Answer in "
                "words now; if you could not find something out, say so.)")


# A generation that was reasoning and nothing else (reasoning.py): unsaid, and
# asked again.
_REASONED_NOTE = ("(Those were thoughts about what was said, and nobody heard them. "
                  "Now do it: call the tool, or say only the words you want to "
                  "say to the person.)")
# ... and again to the last: something has to be said.
LOST_THREAD = "Sorry, I lost my thread. Could you say that again?"


def _only_pass(raw):
    rest = strip_markup(raw).replace(SpokenFilter.PASS, "")
    return SpokenFilter.PASS in raw and not rest.strip(" \n\t.!,;:-\"'")


def _answer(raw):
    """A reply as it is recorded: the marker stays only when it is the whole
    of it. Beside words it was never spoken (SpokenFilter), and left in the
    history it would be copied."""
    if SpokenFilter.PASS not in raw or _only_pass(raw):
        return raw
    return re.sub(r"\s*" + re.escape(SpokenFilter.PASS) + r"\s*", " ", raw).strip()


_MOTION_REFUSAL = ("refused: movement is disabled for the rest of this turn "
                   "because it read web or relayed content; ask the user to "
                   "repeat the request")


def _tool_result_messages(pairs):
    """One Qwen4 ``tool`` message per (name, result), in call order."""
    return [{"role": "tool", "content": json.dumps(result, ensure_ascii=False)}
            for _name, result in pairs]


def approx_tokens(content):
    """Cheap token estimate (~4 chars/token) — no tokenizer needed on-device.

    ``content`` is a message's: text, or a list of text and picture parts."""
    if isinstance(content, (list, tuple)):
        return max(1, sum(approx_tokens(p.get("text", "")) if p.get("type") == "text"
                          else picture.TOKENS for p in content))
    return max(1, len(content or "") // 4)


def budget_trim(turns, max_tokens):
    """
    Drop the oldest turn-pairs until ``turns`` fits ``max_tokens`` (approx).

    Turns are appended as (user, assistant) pairs, so we drop from the front two
    at a time to keep roles paired and always retain at least the last pair.
    Returns a new list; the input is not mutated.
    """
    turns = list(turns)
    total = sum(approx_tokens(t.get("content", "")) for t in turns)
    while total > max_tokens and len(turns) > 2:
        dropped = turns[:2]
        turns = turns[2:]
        total -= sum(approx_tokens(t.get("content", "")) for t in dropped)
    return turns


def budget_trim_groups(groups, max_tokens):
    """
    ``budget_trim`` for faithful history: ``groups`` is a list of per-turn message
    lists (a turn with tool calls is more than one pair), dropped whole from the
    front so a tool response is never left without the call that produced it.
    """
    groups = list(groups)
    size = [sum(approx_tokens(m.get("content", "")) for m in g) for g in groups]
    total = sum(size)
    while total > max_tokens and len(groups) > 1:
        groups.pop(0)
        total -= size.pop(0)
    return groups


# --- episode summarisation (idle compaction; see agent_node) ------------------

# Measured on the real model against the prompt it replaced (2026-12-18,
# eval/summarizer_eval.py, 81 logged conversations; the old prompt is
# eval/summarizer_prompts/first.txt): 52 facts filed where the old one filed
# 141, 2 of the 47 labelled passing moments where it filed 15, 4 facts taken
# from his own recollection where it took 16. Of the 35 labelled durable
# facts it filed 10 by word match where the old prompt, replayed, filed 15;
# read one by one, it says four of those five in other words ("Gracie is
# Alan's dog.") and drops three the old one kept: "just made some code
# changes", a servo count he reported himself, and a name said once. Two
# candidates that went further (made-up examples of what not to file, "at
# most two") dropped more.
_SUMMARIZER_SYS = (
    # The task and the output contract: parse_summary and the memory code read
    # these keys and categories.
    'You compress a short spoken conversation between people and Alfie (a '
    'home robot) into memory. Reply with ONLY a JSON object and nothing '
    'else: {"summary": a one to three sentence third-person summary of what'
    ' happened and what the user wanted, "facts": a JSON array of new '
    'durable facts, each {"entity": who or what the fact is about (a '
    'person\'s name if known, else User), "category": one of preference, '
    'relationship, goal, event, state, skill, general, "fact": one short '
    'self-contained sentence}}. '
    # What a fact is, by a test the model can apply (a month from now), with
    # the kinds worth filing and one lasting state so those are not thrown out.
    'A fact is still true and worth knowing a month from now, about a '
    'person, a pet, a place or Alfie himself: who someone is, a name, a '
    'relationship, a preference, something they can do, own or do '
    'regularly, or a lasting state such as "the left gripper is broken". '
    # What is not: the passing moments that were a third of what the first prompt
    # filed (who was present, where, what was asked, a reading).
    'Not a fact: what was asked or done in this conversation, where anyone '
    'was, who was present or speaking, a greeting, a reading or a plan for '
    'today, what Alfie saw at that moment. Those go in the summary only. '
    # His own recollection is not news: the first prompt filed what he recited from
    # memory again, sometimes changed (a misheard name).
    'Take facts only from what people said. What Alfie tells them from '
    'memory or about earlier days he knows already: file none of it. '
    # Permission to file nothing; without it the model finds something each time.
    'Most conversations have no new fact: then "facts" is []. /no_think'
)
_SUMMARIZER_INSTR = "Summarize the conversation above as the JSON object described."


def _parse_fact(item):
    """One summarizer fact -> ``{"entity", "category", "fact"}`` or None.

    Tolerates the older plain-string shape (filed under ``User``/``general``).
    """
    if isinstance(item, dict):
        fact = str(item.get("fact") or "").strip()
        if not fact:
            return None
        return {"entity": str(item.get("entity") or "User").strip() or "User",
                "category": str(item.get("category") or "general").strip(),
                "fact": fact}
    fact = str(item or "").strip()
    return {"entity": "User", "category": "general", "fact": fact} if fact else None


def parse_summary(raw):
    """Parse the summarizer's reply into ``{"summary", "facts"}`` (tolerant).

    ``facts`` is a list of ``{"entity", "category", "fact"}`` dicts.
    """
    text = strip_markup(raw or "")
    obj = _loads_tolerant(text)
    if isinstance(obj, dict) and "summary" in obj:
        facts = obj.get("facts", [])
        if not isinstance(facts, list):
            facts = []
        return {"summary": str(obj.get("summary") or "").strip(),
                "facts": [f for f in map(_parse_fact, facts) if f]}
    # Not JSON: an unquoted summary, or one the token cap cut short. Take what
    # it does hold rather than keeping the JSON text itself as the summary.
    salvaged = _salvage_summary(text)
    if salvaged is not None:
        return salvaged
    if text.lstrip().startswith(("{", "[")):
        return {"summary": "", "facts": []}
    return {"summary": text.strip()[:400], "facts": []}


_SUMMARY_VALUE_RE = re.compile(
    r'"summary"\s*:\s*"?(.*?)(?:"?\s*,\s*"facts"\s*:|"?\s*\}\s*$|$)', re.DOTALL)
_FACTS_START_RE = re.compile(r'"facts"\s*:\s*\[')


def _salvage_summary(text):
    """``{"summary", "facts"}`` out of a reply that is almost the JSON asked for:
    the summary's text, and every fact that is a whole object. None if the
    reply has no summary key at all."""
    m = _SUMMARY_VALUE_RE.search(text)
    if not m:
        return None
    summary = m.group(1).replace('\\"', '"').replace("\\n", " ").strip().strip('"').strip()
    complete = bool(text[m.end(1):].strip())    # something follows the value
    if not complete and summary:
        # Cut short: keep whole sentences when there are any.
        end = max(summary.rfind(". "), summary.rfind("? "), summary.rfind("! "))
        summary = summary[:end + 1] if end > 0 else summary
    facts = []
    start = _FACTS_START_RE.search(text)
    rest = text[start.end():] if start else ""
    while rest:
        blob = _extract_json_object(rest)
        if blob is None:
            break
        try:
            facts.append(json.loads(blob))
        except json.JSONDecodeError:
            pass
        rest = rest[rest.find(blob) + len(blob):]
    return {"summary": summary, "facts": [f for f in map(_parse_fact, facts) if f]}


def _speakers_note(speakers, labelled=False):
    speakers = sorted(set(speakers))
    if labelled:
        # agent_node keeps who said each turn (participants.py).
        return ("Each line starts with who said it. 'Someone' is a person Alfie "
                "could not identify: do not put their lines down to a named "
                "person. A name marked (probably) is a guess. ")
    if len(speakers) == 1:
        return f"The user in this conversation is {speakers[0]}. "
    if speakers:
        return (f"Voices recognized in this conversation: {', '.join(speakers)} "
                "(lines are not attributed). ")
    return ""


def _transcript(turns):
    """``(text, labelled)``: the turns as 'Who: what' lines.

    User turns that carry a speaker (participants.user_turn) are labelled with
    it; once any turn is, the unattributed ones read 'Someone', not 'User'.
    """
    labelled = any(t.get("speaker") or t.get("speaker_guess") for t in turns)
    lines = []
    for t in turns:
        if t.get("role") != "user":
            who = "Alfie"
        elif t.get("speaker"):
            who = t["speaker"]
        elif t.get("speaker_guess"):
            who = f"{t['speaker_guess']} (probably)"
        else:
            who = "Someone" if labelled else "User"
        lines.append(f"{who}: {t.get('content', '')}")
    return "\n".join(lines), labelled


def _names_note(names):
    """The names Alfie already files facts under, so the summarizer spells a
    person one way. The speech recognizer hears one person several ways: on
    2026-12-17 the vault had 20 fact folders for 414 facts, among them
    ``User``, ``UserAlan`` and case variants of the same names.

    Only the spelling of someone the conversation is plainly about: a name
    that merely sounds like a known one is kept as heard. Matching by sound
    is never done at write time (a guest called Dana would be filed under
    Danny); it is the night job's question, a proposal a person approves."""
    names = [str(n).strip() for n in names or () if str(n).strip()]
    if not names:
        return ""
    return (f"People and things Alfie already knows by name: {', '.join(names)}. "
            "When the conversation is about one of them, spell the name exactly "
            "like this. Someone else keeps the name as it was said. ")


def summarize(turns, llm, *, max_tokens=512, speakers=(), names=(), is_current=None,
              system=None, **llm_kwargs):
    """
    Summarize an episode's turns into ``{"summary", "facts"}`` via the LLM.

    Runs off the conversation critical path (idle compaction). Returns an empty
    summary if the call is cancelled or yields nothing. Lines are attributed to
    whoever said them when the turns say so; otherwise ``speakers`` (the
    people identified in the episode) is all the summarizer is told, so facts
    are filed under the person rather than ``User``. ``names``: the names
    already on file (``entities.names_for_prompt``); with none the prompt is
    as it was.

    ``max_tokens``: 256 cut 2 of 186 logged summaries off inside the JSON.
    ``system``: another system prompt in place of ``_SUMMARIZER_SYS``, for
    ``eval/summarizer_eval.py`` to measure a candidate on logged conversations.
    ``llm_kwargs`` go to ``stream_completion`` (priority, preemptible).
    """
    convo, labelled = _transcript(turns)
    messages = [
        {"role": "system", "content": _SUMMARIZER_SYS if system is None else system},
        {"role": "user", "content": convo + "\n\n"
         + _speakers_note(speakers, labelled) + _names_note(names) + _SUMMARIZER_INSTR},
    ]
    raw = llm.stream_completion(messages, is_current=is_current or (lambda: True),
                                max_tokens=max_tokens, **llm_kwargs)
    if raw is None:
        return {"summary": "", "facts": []}
    return parse_summary(raw)


def run_turn(user_text, history, *, system_prompt, llm, call_tool, is_current,
             logger=None, max_tool_iters=4, max_tokens=None, on_text=None,
             on_tool=None, on_first_delta=None, taint_tools=frozenset(),
             motion_tools=frozenset(), tools=None, trace=None,
             transcript=None, tainted=False, guard=None, cut_off_max_tokens=800,
             priority=None, pictures=None, must_answer=False):
    """
    Run one conversational turn, resolving any tool calls.

    Returns the spoken reply text, or ``None`` if the turn was cancelled.
    ``history`` is a list of prior {role, content} turns and is not mutated.
    ``call_tool(name, arguments) -> dict`` executes a tool.

    The recent-memory window (if any) is folded into ``system_prompt`` by the
    prompt builder — MLC-LLM only accepts a system prompt at position 0, so it
    cannot ride in as a second ``system`` message.

    ``on_text(text)`` receives the spoken part of each generation as it streams
    (see ``SpokenFilter``); ``on_tool(name)`` is called before each tool runs;
    ``on_first_delta()`` once, at the first token of the turn.

    Untrusted content guard: once a tool in ``taint_tools`` (web pages, lloyd's
    relayed answers) has returned in this turn, tools in ``motion_tools`` are
    refused for the rest of it — a page saying "start the task" must not move
    the robot. The user can simply ask again in a new turn. ``tainted``: the
    message itself already holds such content. ``guard(name, arguments)`` ->
    the refusal to give the model, or None, decides it per call instead (a
    timer is fine, a timer that starts a skill is not; see tools.guard).

    ``cut_off_max_tokens``: the cap for the rest of the turn once a tool call
    was cut off by the normal one. ``priority``: passed to the LLM client.

    ``pictures``: JPEGs (picture.prepare) that go with ``user_text``, what the
    camera sees as it is said (picture.question).

    ``must_answer``: ``<pass>`` ("not for me", prompt_builder's rule) is no
    answer to these words (they began with his name): it is asked for one in
    words, once. The same after a tool call, whoever spoke.

    ``tools`` (the specs given to the prompt builder) lets native-form string
    arguments stay strings; without it, values that parse as JSON are decoded.

    ``trace(ev, **fields)`` records what happened, for the conversation log
    (convlog.py): ``gen`` (each generation's raw output), ``tool`` (each call
    with its result), ``refused`` and ``bad_call``.

    ``transcript``, if given, is a dict filled on a completed turn with
    ``messages`` (the messages this turn added after ``history`` — the user turn
    and any tool exchange, as the model saw them — plus its final raw reply) and
    ``tainted`` (whether a ``taint_tools`` result entered the turn). ``history``
    + these is exactly the token stream the server now holds, so a caller that
    appends them to its history lets the next request extend the cached sequence
    instead of diverging from it (see agent_node ``faithful_history``).
    """
    param_types = param_types_of(tools)

    def note(ev, **fields):
        if trace is not None:
            try:
                trace(ev, **fields)
            except Exception:   # the log must never break a turn
                pass
    messages = ([{"role": "system", "content": system_prompt}]
                + list(history)
                + [picture.question(pictures, user_text) if pictures
                   else {"role": "user", "content": user_text}])

    first_new = 1 + len(history)    # index of this turn's first message
    first = {"seen": False}
    cap = {"max_tokens": max_tokens}
    extra = {} if priority is None else {"priority": priority}

    def generate():
        """One streamed completion, its spoken text forwarded to ``on_text``."""
        if on_text is None and on_first_delta is None:
            return llm.stream_completion(messages, is_current=is_current,
                                         max_tokens=cap["max_tokens"], **extra)
        filt = SpokenFilter()

        def on_delta(piece):
            if not first["seen"]:
                first["seen"] = True
                if on_first_delta is not None:
                    on_first_delta()
            if on_text is not None:
                text = filt.feed(piece)
                if text:
                    on_text(text)

        raw = llm.stream_completion(messages, is_current=is_current,
                                    max_tokens=cap["max_tokens"], on_delta=on_delta,
                                    **extra)
        if raw is not None and on_text is not None:
            text = filt.flush()
            if text:
                on_text(text)
        return raw

    turn_t0 = time.monotonic()

    def record(raw):
        if transcript is not None:
            transcript["messages"] = ([dict(m) for m in messages[first_new:]]
                                      + [{"role": "assistant", "content": raw}])
            transcript["tainted"] = tainted
    asked_again = acted = reasoned = False
    for gen in range(max_tool_iters):
        if not is_current():
            return None
        t0 = time.monotonic()
        prompt_tok = sum(approx_tokens(m.get("content", "")) for m in messages)
        raw = generate()
        if raw is None:
            note('gen', i=gen, raw=None, s=round(time.monotonic() - t0, 3),
                 cancelled=True)
            return None  # cancelled mid-stream
        finish = getattr(raw, "finish_reason", None)
        note('gen', i=gen, raw=raw, s=round(time.monotonic() - t0, 3),
             prompt_tok=prompt_tok,
             **({"finish": finish} if finish not in (None, "stop") else {}))
        if logger:
            dt = time.monotonic() - t0
            logger(f"gen {gen}: {dt:.2f}s (prompt ~{prompt_tok} tok, "
                   f"out ~{approx_tokens(raw)} tok)")

        # Neither run on, returned nor kept in the history, where the model
        # would copy it.
        kept = drop_reasoning(raw)
        if kept is not raw:
            if logger:
                logger(f"reasoned aloud; not said: {raw[:80]!r}...")
            if not kept.strip():
                if reasoned:
                    break       # twice: the last, tool-free ask below
                reasoned = True
                messages.append({"role": "user", "content": _REASONED_NOTE})
                continue
            raw = Completion(kept)
            raw.finish_reason = finish      # cut_off reads it

        cut = cut_off(raw)
        if cut is None:
            calls = parse_tool_calls(raw, param_types)
        else:
            # The calls before it are whole and run; the cut one is answered
            # with an error, and the rest of the turn gets more room.
            tail = _XML_FUNC_RE.search(raw[cut:])
            calls = parse_tool_calls(raw[:cut], param_types) + [
                {"name": tail.group(1) if tail else None, "arguments": {},
                 "error": _CUT_OFF_ERROR}]
            cap["max_tokens"] = max(cut_off_max_tokens, cap["max_tokens"] or 0)
            if logger:
                logger(f"tool call cut off by the token cap; not run "
                       f"(cap now {cap['max_tokens']})")
        if (not calls and (gen or must_answer) and not asked_again
                and _only_pass(raw)):
            # "Not for me" after doing what was asked, or to his own name
            # (both seen with the real model, eval 2026-12-17: "Do I need an
            # umbrella tomorrow?" -> weather -> <pass>, when the tool had
            # nothing on tomorrow). The call, or the name, settled whom it was
            # for: ask once for the answer, so it is not met with silence.
            asked_again = True
            if logger:
                logger("a pass where an answer is due; asking for it")
            messages.append({"role": "user", "content": _ANSWER_NOTE})
            continue
        if not calls and (acted or must_answer) and _only_pass(raw):
            break   # ... and again: the last, tool-free ask below
        if not calls:
            if logger:
                logger(f"turn done in {time.monotonic() - turn_t0:.2f}s "
                       f"({gen + 1} generation(s), no tool)" if gen == 0 else
                       f"turn done in {time.monotonic() - turn_t0:.2f}s "
                       f"({gen + 1} generation(s))")
            raw = _answer(raw)
            record(raw)
            return strip_markup(raw)

        # Record the model's tool-call turn (trimmed, as Qwen4's template does
        # with history), then run the tools and feed back one `tool` message each.
        messages.append({"role": "assistant", "content": raw.strip()})
        acted = True
        pairs, shown, shown_note = [], [], picture.NOTE
        for call in calls:
            if not is_current():
                return None
            name = call.get("name")
            if call.get("error") or not name:
                err = {"error": call.get("error", "invalid tool call")}
                note('bad_call', name=name, call=call, result=err)
                pairs.append((name or "unknown", err))
                continue
            if logger:
                logger(f"tool call: {name}({call['arguments']})")
            refusal = None
            if tainted:
                refusal = guard(name, call["arguments"]) if guard is not None else (
                    _MOTION_REFUSAL if name in motion_tools else None)
            if refusal:
                if logger:
                    logger(f"refused {name}: web content entered this turn")
                err = {"error": refusal}
                note('refused', name=name, args=call['arguments'], result=err)
                pairs.append((name, err))
                continue
            if on_tool is not None:
                on_tool(name)
            t_tool = time.monotonic()
            try:
                result = call_tool(name, call["arguments"])
            except Exception as e:  # tools shouldn't raise, but never crash a turn
                result = {"error": f"tool {name} raised: {e}"}
            jpeg = result.pop(picture.KEY, None) if isinstance(result, dict) else None
            note_text = result.pop(picture.NOTE_KEY, None) if isinstance(result, dict) else None
            if jpeg:
                shown.append(jpeg)
                shown_note = note_text or shown_note
            note('tool', name=name, args=call["arguments"], result=result,
                 s=round(time.monotonic() - t_tool, 3))
            if name in taint_tools:
                tainted = True
            pairs.append((name, result))
        messages.extend(_tool_result_messages(pairs))
        if shown:
            messages.append(picture.message(shown, shown_note))

    # Budget exhausted — force a final, tool-free spoken answer.
    if not is_current():
        return None
    messages.append({"role": "user",
                     "content": "Answer now in plain spoken language without "
                                "calling any more tools."})
    t0 = time.monotonic()
    raw = generate()
    note('gen', i=max_tool_iters, raw=raw, s=round(time.monotonic() - t0, 3),
         forced_final=True, cancelled=raw is None)
    if raw is not None and (acted or must_answer) and not asked_again and _only_pass(raw):
        # Out of tool rounds with nothing found, and "<pass>" for an answer.
        messages.append({"role": "user", "content": _ANSWER_NOTE})
        t0 = time.monotonic()
        raw = generate()
        note('gen', i=max_tool_iters + 1, raw=raw, s=round(time.monotonic() - t0, 3),
             forced_final=True, cancelled=raw is None)
    if raw is None:
        return None
    if logger:
        logger(f"turn done in {time.monotonic() - turn_t0:.2f}s "
               f"(hit max_tool_iters={max_tool_iters})")
    kept = drop_reasoning(raw)
    if raw.strip() and not kept.strip():
        kept = LOST_THREAD
        if on_text is not None:
            on_text(kept)
    raw = _answer(kept)
    record(raw)
    return strip_markup(raw)
