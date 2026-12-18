"""
llm_client — streaming client for the local MLC-LLM OpenAI-compatible server.

Talks to the MLC-LLM server (Qwen4 35B-A3B) at ``<base_url>/chat/completions``
with ``stream=True`` and returns the accumulated text. No ``tools`` field is
sent: MLC's chatml serving doesn't do native OpenAI tool-calling, so tool calls
are prompted into the text and parsed downstream (see harness.py). Cleaning of
<think>/<tool_call> markup is left to the caller, which needs the raw text.

One request at a time. The server keeps a pinned system-prompt parent resident
in one of its sequence slots (see mlc_llm_serve_node), and two concurrent
requests that both fork from that parent deadlock the engine: neither ever
returns, and every later request queues behind them. So every request of this
process goes through one slot here.

Who gets the slot next goes by priority, not by arrival:

  LIVE        a turn someone is waiting to hear the answer to
  STEP        a plan's step, an errand's look at a picture: nobody spoke
  BACKGROUND  warming the cache, the memory summary

and a request that is no longer wanted never reaches the server:

  * ``is_current`` is asked again while a request waits for the slot and once
    more when it gets it. Before 2026-12-17 it was only asked on the first
    token, so a turn superseded while it queued still sent its prompt and the
    server read all of it: 86 such generations took 286 s of the 1,414 s the
    LLM worked in 13 days of logs, and each one sat in front of the turn that
    replaced it.
  * with ``abort_inflight`` the request that has the slot is cut off as soon
    as ``is_current`` goes false, between tokens too. Measured on the robot
    (2026-12-17): the next request then gets its first token in 0.06-0.15 s,
    as if nothing had been running. It does NOT help while the server is still
    reading a prompt: no reply headers have come yet, and MLC reads a prompt
    to its end whoever is listening (3,000 new words: 4 s before the next
    request's first token, cut or not). What keeps that short is the prefix
    cache, not the cut.
  * a ``preemptible`` BACKGROUND request is cut off when a LIVE or STEP one
    arrives; it returns ``None`` and ``preempted()`` says so, to be tried again.

The text comes back as a ``Completion``: a ``str`` that also says how the
generation ended (``finish_reason``; ``'length'`` means the token cap cut it
off) and how long it waited for the slot.
"""
import itertools
import json
import os
import socket
import threading
import time

import requests

LIVE, STEP, BACKGROUND = 0, 1, 2

_POLL_S = 0.05      # how often a waiting or running request re-checks is_current


class Completion(str):
    """A completion's text, plus how it ended."""

    finish_reason = None    # 'stop', 'length', ...; None if the server didn't say
    usage = None            # the server's usage block, when asked for and sent
    waited_s = 0.0          # time spent waiting for the slot


class _Request:
    def __init__(self, priority, is_current, preemptible):
        self.priority = priority
        self.is_current = is_current
        self.preemptible = preemptible
        self.preempted = False      # a more urgent request wants the slot


class _Slot:
    """The one request the server takes at a time, most urgent first."""

    def __init__(self):
        self._cv = threading.Condition()
        self._waiting = []          # (priority, arrival number, request)
        self._running = None
        self._arrivals = itertools.count()

    def acquire(self, req):
        """Wait for the slot. False if the request stopped being wanted first."""
        entry = (req.priority, next(self._arrivals), req)
        with self._cv:
            self._waiting.append(entry)
        try:
            while True:
                # Asked outside the lock: is_current may take the caller's own.
                if not req.is_current():
                    return False
                with self._cv:
                    running = self._running
                    if running is None and min(self._waiting) is entry:
                        self._running = req
                        return True
                    if (running is not None and running.preemptible
                            and req.priority < running.priority):
                        running.preempted = True
                    self._cv.wait(_POLL_S)
        finally:
            with self._cv:
                self._waiting.remove(entry)
                self._cv.notify_all()

    def release(self, req):
        with self._cv:
            if self._running is req:
                self._running = None
            self._cv.notify_all()

    def busy(self):
        with self._cv:
            return self._running is not None or bool(self._waiting)


def _cut(response):
    """End a streaming response another thread is blocked reading.

    Closing a socket does not wake a thread blocked in recv() on Linux;
    shutting it down does.
    """
    try:
        sock = socket.socket(fileno=os.dup(response.raw.fileno()))
    except Exception:   # noqa: BLE001 - no file descriptor to be had: close, at least
        response.close()
        return
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    finally:
        sock.close()


class LLMClient:
    def __init__(self, base_url, model_id_fallback, *,
                 timeout=(5, 60), temperature=0.7, max_tokens=200,
                 abort_inflight=True, include_usage=False):
        self.base_url = base_url.rstrip("/")
        self.model_id_fallback = model_id_fallback
        self.timeout = timeout
        self.temperature = temperature
        self.max_tokens = max_tokens
        # Cut a running request off when it stops being wanted, instead of
        # waiting for its next token (see the module docstring).
        self.abort_inflight = abort_inflight
        # Ask the server for its token counts and speeds with each completion.
        self.include_usage = include_usage
        self._model_id = None
        self._slot = _Slot()
        self._local = threading.local()

    def resolve_model_id(self):
        """
        Resolve and cache the served model id, falling back to the default.

        Queries ``/v1/models``; on failure returns the configured fallback id.
        """
        if self._model_id:
            return self._model_id
        try:
            r = requests.get(f"{self.base_url}/models", timeout=self.timeout)
            r.raise_for_status()
            self._model_id = r.json()["data"][0]["id"]
        except Exception:
            self._model_id = self.model_id_fallback
        return self._model_id

    def busy(self):
        """A request is running or waiting."""
        return self._slot.busy()

    def preempted(self):
        """The calling thread's last request returned None because a more
        urgent one took the slot (not because it stopped being wanted)."""
        return bool(getattr(self._local, "preempted", False))

    def stream_completion(self, messages, *, is_current, max_tokens=None,
                          debug_config=None, on_delta=None, priority=LIVE,
                          preemptible=False, abortable=True, temperature=None):
        """
        Stream a chat completion and return its text as a ``Completion``.

        Returns ``None`` if ``is_current()`` went false before or during the
        request (cancelled), or if a ``preemptible`` request gave way to a more
        urgent one (then ``preempted()`` is true for this thread). Raises on
        transport/HTTP errors (the caller logs and recovers).

        ``priority``: LIVE, STEP or BACKGROUND. ``abortable=False`` lets a
        request that has started run to its end whatever ``is_current`` says:
        for the pinned system prompt, which must not be left half read.

        ``debug_config`` (dict) is forwarded to MLC's engine — e.g.
        ``{"pinned_system_prompt": True}`` to pin a resident system-prompt parent.
        Requires the server to run with ``--enable-debug`` or it is silently
        dropped (see mlc_llm_serve_node).

        ``on_delta(piece)`` is called with each content delta as it arrives, so
        the caller can start speaking before the completion is finished.

        ``temperature``: for this request only, in place of the client's (the
        night jobs judge facts at 0, not at the conversation's 0.7).
        """
        req = _Request(priority, is_current, preemptible)
        self._local.preempted = False
        t0 = time.monotonic()
        if not self._slot.acquire(req):
            return None     # no longer wanted: nothing was sent
        try:
            return self._stream(req, messages, max_tokens, debug_config, on_delta,
                                abortable, time.monotonic() - t0, temperature)
        finally:
            self._slot.release(req)

    def _stream(self, req, messages, max_tokens, debug_config, on_delta, abortable,
                waited_s, temperature=None):
        payload = {
            "model": self.resolve_model_id(),
            "messages": messages,
            "stream": True,
            "temperature": self.temperature if temperature is None else temperature,
            "max_tokens": max_tokens or self.max_tokens,
        }
        if debug_config is not None:
            payload["debug_config"] = debug_config
        if self.include_usage:
            payload["stream_options"] = {"include_usage": True}

        def wanted():
            if req.preempted:
                return False
            return not abortable or req.is_current()

        if not wanted():    # superseded while the model id was being resolved
            self._local.preempted = req.preempted
            return None
        parts, finish, usage = [], None, None
        done, cut = threading.Event(), threading.Event()
        with requests.post(f"{self.base_url}/chat/completions", json=payload,
                           stream=True, timeout=self.timeout) as r:
            r.raise_for_status()

            def watch():
                while not done.wait(_POLL_S):
                    if not wanted():
                        cut.set()
                        _cut(r)
                        return
            if self.abort_inflight and (abortable or req.preemptible):
                threading.Thread(target=watch, name="llm-watch", daemon=True).start()
            try:
                for line in r.iter_lines(decode_unicode=True):
                    if cut.is_set() or not wanted():
                        self._local.preempted = req.preempted
                        return None  # cancelled (barge-in, newer turn, preempted)
                    if not line or not line.startswith("data:"):
                        continue
                    data = line[5:].strip()
                    if data == "[DONE]":
                        break
                    try:
                        obj = json.loads(data)
                    except json.JSONDecodeError:
                        continue
                    if isinstance(obj.get("usage"), dict):
                        usage = obj["usage"]
                    try:
                        choice = obj["choices"][0]
                    except (KeyError, IndexError, TypeError):
                        continue
                    finish = choice.get("finish_reason") or finish
                    piece = (choice.get("delta") or {}).get("content")
                    if piece:
                        parts.append(piece)
                        if on_delta is not None:
                            on_delta(piece)
            except Exception:
                if cut.is_set():    # the read we cut off ourselves
                    self._local.preempted = req.preempted
                    return None
                raise
            finally:
                done.set()
        if cut.is_set():
            self._local.preempted = req.preempted
            return None
        out = Completion("".join(parts))
        out.finish_reason, out.usage, out.waited_s = finish, usage, waited_s
        return out
