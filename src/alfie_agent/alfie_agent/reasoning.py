"""
reasoning — keep the model's thinking out of what is said and remembered.

The LLM runs with thinking off (the served prompt opens each reply with an empty
``<think></think>``). About one generation in a hundred reasons all the same,
where no ``<think>`` filter sees it (logged 2026-12-11 to 2026-12-22):

  * as plain text: ``The user is saying "Come here" - this is a request for me
    to ... Let me use the skill.<tool_call>...``, all of it spoken, 23 s;
  * in a tag of its own making: ``<thinking>...</thinking>``, or
    ``<g:think>...</g:think>``, the "think" gesture taken for a thinking block.

A ``<g:think>`` that is never closed is the gesture, with the answer behind it.
"""
import re

#: How much is held after an opening ``<g:think>`` to see whether it is closed
#: (a block) or not (the gesture). The logged blocks ran to 205 characters; a
#: longer one is said, and speakable.StartsOver catches the answer after it.
HOLD_CHARS = 240
_CLOSE_LEN = 20     # room for a closing tag that starts within HOLD_CHARS

_TOOL = "<tool_call>"
_THINK = re.compile(r"<\s*think(?:ing)?\s*>", re.IGNORECASE)
_G_THINK = re.compile(r"<\s*(?:g|gesture)\s*[:=]\s*think\s*>", re.IGNORECASE)
_THINK_END = re.compile(r"<\s*/\s*think(?:ing)?\s*>", re.IGNORECASE)
_ANY_END = re.compile(
    r"<\s*/\s*(?:think(?:ing)?|(?:g|gesture)(?:\s*[:=]\s*think)?)\s*>", re.IGNORECASE)
_LEAD = re.compile(r"(?:\s|<(?!tool_call|pass)[^<>]{1,40}>)*", re.IGNORECASE)
_FILL = re.compile(r"(?:(?:okay|ok|so|alright|right|well|now|hmm)\b[,.]*\s+)*", re.IGNORECASE)
# He talks to people, never about "the user": no answer of the 990 logged
# generations opens so. "The user manual ..." could.
_USER = re.compile(r"the user(?:['’]s)?\W+(\w+)\W", re.IGNORECASE)
_USER_THINGS = frozenset(
    "manual manuals guide guides interface interfaces name names account accounts "
    "id folder folders experience agreement settings".split())


def _opens_as_reasoning(text):
    """True or False, or None while ``text`` is too short to tell."""
    rest = text[_LEAD.match(text).end():]
    if rest.startswith("<"):
        return False if ">" in rest or len(rest) > 40 else None
    rest = rest[_FILL.match(rest).end():]
    if re.fullmatch(r"\w*[,.]*\s*", rest) and len(rest) < 20:
        return None                     # the first word is not over yet
    low = rest.lower()
    if not low.startswith("the user"[:len(low)]):
        return False
    m = _USER.match(rest)
    if m:
        return m.group(1).lower() not in _USER_THINGS
    return None if len(rest) < 40 else False


class ReasoningFilter:
    """Pass streamed model text through, minus the reasoning it opens with.

    Holds the first words until they show what they are. Everything from the
    first real word or tool call on goes through untouched.
    """

    def __init__(self):
        self._buf = ""
        self._state = "open"    # "open" | "think" | "gesture" | "aside" | "out"
        self._draft = ""        # a closed <g:think> block: the answer if none follows
        self._passed = False    # something other than whitespace went through
        self.dropped = False    # some reasoning was taken out

    def feed(self, delta):
        self._buf += delta or ""
        while self._state != "out":
            if not self._step():
                return ""
        return self._out()

    def flush(self):
        """End of the generation: what is still held, if it is to be said."""
        if self._state in ("think", "aside"):
            # Reasoning to the end; only a tool call written inside it counts.
            at = self._buf.find(_TOOL)
            self._buf = self._buf[at:] if at >= 0 else ""
            self.dropped = True
        out = self._out()
        if not self._passed and self._draft:
            out, self._draft = self._draft, ""
        return out

    def _out(self):
        out, self._buf = self._buf, ""
        self._passed = self._passed or bool(out.strip())
        return out

    def _step(self):
        """Move on by one state; False if that takes more text."""
        buf = self._buf
        if self._state == "open":
            text = buf.lstrip()
            for tag, state in ((_THINK, "think"), (_G_THINK, "gesture")):
                if tag.match(text):
                    self._state, self._buf = state, text
                    return True
            aside = _opens_as_reasoning(buf)
            if aside is None:
                return False
            self._state = "aside" if aside else "out"
            return True
        if self._state == "think":
            return self._close(_THINK_END.search(buf))
        tool, end = buf.find(_TOOL), _ANY_END.search(buf)
        if self._state == "aside":
            if tool >= 0 and not (end and end.start() < tool):
                self._state, self._buf, self.dropped = "out", buf[tool:], True
                return True
            return self._close(end)
        # "gesture": a block if it is closed soon enough
        start = _G_THINK.match(buf).end()
        if _opens_as_reasoning(buf[start:]):
            self._state = "aside"
            return True
        if end and end.start() - start <= HOLD_CHARS and not 0 <= tool < end.start():
            self._draft = buf[:end.start()]
            return self._close(end)
        if end or tool >= 0 or len(buf) - start > HOLD_CHARS + _CLOSE_LEN:
            self._state = "out"
            return True
        return False

    def _close(self, end):
        if end is None:
            return False
        self._state, self._buf, self.dropped = "open", self._buf[end.end():], True
        return True


def drop_reasoning(raw):
    """A whole generation without its reasoning; '' if it was nothing else."""
    f = ReasoningFilter()
    out = f.feed(raw) + f.flush()
    return out if f.dropped else raw
