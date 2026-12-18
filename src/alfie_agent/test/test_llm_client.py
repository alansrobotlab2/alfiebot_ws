"""llm_client: one request at a time, most urgent first, and none that is no
longer wanted. Against a small fake server on a local port."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from alfie_agent.llm_client import BACKGROUND, LIVE, STEP, Completion, LLMClient


class _Server:
    """An OpenAI-shaped server that 'reads the prompt' for ``prefill_s`` before
    its first token, and records each request that reached it."""

    def __init__(self, prefill_s=0.4, tokens=('hello ', 'there'), finish='stop',
                 token_gap_s=0.0):
        self.prefill_s, self.tokens, self.finish = prefill_s, tokens, finish
        self.token_gap_s = token_gap_s
        self.posts, self.broken = [], []
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                body = json.dumps({"data": [{"id": "fake"}]}).encode()
                self.send_response(200)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                req = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                text = req['messages'][-1]['content']
                outer.posts.append((time.monotonic(), text, req))
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.end_headers()
                try:
                    end = time.monotonic() + outer.prefill_s
                    while time.monotonic() < end:       # a client that hung up is noticed
                        time.sleep(0.02)
                        self.wfile.write(b': reading\n\n')
                        self.wfile.flush()
                    for i, tok in enumerate(outer.tokens):
                        last = i == len(outer.tokens) - 1
                        chunk = {"choices": [{"delta": {"content": tok},
                                              "finish_reason": outer.finish if last else None}]}
                        self.wfile.write(f'data: {json.dumps(chunk)}\n\n'.encode())
                        self.wfile.flush()
                        time.sleep(outer.token_gap_s)
                    if (req.get('stream_options') or {}).get('include_usage'):
                        usage = {"choices": [], "usage": {"prompt_tokens": 7}}
                        self.wfile.write(f'data: {json.dumps(usage)}\n\n'.encode())
                    self.wfile.write(b'data: [DONE]\n\n')
                except OSError:
                    outer.broken.append(text)

        self.httpd = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.url = f'http://127.0.0.1:{self.httpd.server_address[1]}/v1'
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def texts(self):
        return [text for _, text, _ in self.posts]

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()


@pytest.fixture
def server():
    srv = _Server()
    yield srv
    srv.close()


def _ask(llm, text, **kw):
    kw.setdefault('is_current', lambda: True)
    return llm.stream_completion([{"role": "user", "content": text}], **kw)


def test_completion_says_how_it_ended(server):
    server.finish = 'length'
    llm = LLMClient(server.url, 'fake', include_usage=True)
    out = _ask(llm, 'hi')
    assert out == 'hello there' and isinstance(out, Completion)
    assert out.finish_reason == 'length'
    assert out.usage == {"prompt_tokens": 7}


def test_a_request_can_carry_its_own_temperature(server):
    llm = LLMClient(server.url, 'fake', temperature=0.7)
    _ask(llm, 'chat')
    _ask(llm, 'judge', temperature=0.0)
    assert [req['temperature'] for _, _, req in server.posts] == [0.7, 0.0]


def test_a_turn_superseded_while_it_waits_is_never_sent(server):
    """Three pieces of one utterance, 0.1 s apart, each replacing the turn
    before it: the server must not read the middle one."""
    llm = LLMClient(server.url, 'fake', abort_inflight=False)
    turn, out, threads = [1], {}, []

    def run(my, text):
        out[my] = _ask(llm, text, is_current=lambda: turn[0] == my)
    for my, text in ((1, 'first'), (2, 'first second'), (3, 'first second third')):
        turn[0] = my
        th = threading.Thread(target=run, args=(my, text))
        th.start()
        threads.append(th)
        time.sleep(0.1)
    for th in threads:
        th.join()
    assert server.texts() == ['first', 'first second third']
    assert out[1] is None and out[2] is None and out[3] == 'hello there'


def test_a_running_request_is_cut_off_while_the_prompt_is_read(server):
    server.prefill_s = 2.0
    llm = LLMClient(server.url, 'fake')
    wanted = [True]
    t0 = time.monotonic()
    threading.Timer(0.3, lambda: wanted.__setitem__(0, False)).start()
    assert _ask(llm, 'long prompt', is_current=lambda: wanted[0]) is None
    assert time.monotonic() - t0 < 1.0          # not the 2 s the read would take
    assert not llm.preempted()
    # ... and the next one gets the slot at once.
    server.prefill_s = 0.1
    assert _ask(llm, 'next') == 'hello there'


def test_without_abort_inflight_it_ends_on_the_first_token(server):
    server.prefill_s = 0.5
    llm = LLMClient(server.url, 'fake', abort_inflight=False)
    wanted = [True]
    t0 = time.monotonic()
    threading.Timer(0.1, lambda: wanted.__setitem__(0, False)).start()
    assert _ask(llm, 'x', is_current=lambda: wanted[0]) is None
    assert time.monotonic() - t0 >= 0.45


def test_the_most_urgent_waiter_goes_first(server):
    server.prefill_s = 0.3
    llm = LLMClient(server.url, 'fake')
    threads = [threading.Thread(target=_ask, args=(llm, 'running'))]
    threads[0].start()
    time.sleep(0.1)
    for text, priority in (('summary', BACKGROUND), ('step', STEP), ('turn', LIVE)):
        th = threading.Thread(target=_ask, args=(llm, text), kwargs={'priority': priority})
        th.start()
        threads.append(th)
        time.sleep(0.03)
    for th in threads:
        th.join()
    assert server.texts() == ['running', 'turn', 'step', 'summary']


def test_a_live_turn_preempts_a_background_request(server):
    server.prefill_s = 2.0
    llm = LLMClient(server.url, 'fake')
    got = {}

    def summary():
        got['summary'] = _ask(llm, 'summary', priority=BACKGROUND, preemptible=True)
        got['preempted'] = llm.preempted()
    th = threading.Thread(target=summary)
    th.start()
    time.sleep(0.2)
    server.prefill_s = 0.1
    t0 = time.monotonic()
    assert _ask(llm, 'turn') == 'hello there'
    assert time.monotonic() - t0 < 1.0
    th.join()
    assert got == {'summary': None, 'preempted': True}


def test_a_request_that_is_not_abortable_runs_to_its_end(server):
    """The pinned system prompt: never left half read, whoever is waiting."""
    server.prefill_s = 0.4
    llm = LLMClient(server.url, 'fake')
    wanted = [True]
    threading.Timer(0.1, lambda: wanted.__setitem__(0, False)).start()
    out = _ask(llm, 'pin', is_current=lambda: wanted[0], priority=BACKGROUND,
               abortable=False)
    assert out == 'hello there'
    assert not server.broken


def test_a_cancelled_reply_stops_between_tokens(server):
    server.prefill_s, server.tokens, server.token_gap_s = 0.0, ('a ', 'b ', 'c ', 'd '), 0.15
    llm = LLMClient(server.url, 'fake')
    heard, wanted = [], [True]

    def on_delta(piece):
        heard.append(piece)
        wanted[0] = False
    assert _ask(llm, 'x', is_current=lambda: wanted[0], on_delta=on_delta) is None
    assert heard == ['a ']
