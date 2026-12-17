"""picture.py, and the way of a picture through `look`, the harness and the logs."""
import base64
import json

import cv2
import numpy as np
import pytest

from alfie_agent import harness, picture
from alfie_agent.convlog import ConvLog
from alfie_agent.tools import see

CALL = '<tool_call><function=look></function></tool_call>'


def _jpeg(w, h):
    return cv2.imencode('.jpg', np.full((h, w, 3), 90, np.uint8))[1].tobytes()


class LLM:
    """Plays back replies; keeps a copy of the messages of each request."""

    def __init__(self, *replies):
        self.replies, self.asked = list(replies), []

    def stream_completion(self, messages, *, is_current, max_tokens=None):
        self.asked.append(json.loads(json.dumps(messages)))
        return self.replies.pop(0)


def _turn(llm, results, history=(), **kw):
    results = iter(results)
    return harness.run_turn('what is this?', list(history), system_prompt='S', llm=llm,
                            call_tool=lambda n, a: next(results),
                            is_current=lambda: True, **kw)


@pytest.fixture
def detector():
    box = {'x0': 0.4, 'x1': 0.6, 'y0': 0.4, 'y1': 0.5}

    def wire(shot, found=True, error=None):
        see.configure(lambda prompt, thr=None: {'error': error} if error else {
            'prompt': prompt,
            'detections': [{'label': 'a cup', 'score': 0.5, **box}] if found else []}, shot)
    yield wire
    see.configure()


def test_prepare_scales_to_the_models_size():
    for size in ((1600, 1164), (352, 256), (704, 512)):
        out = cv2.imdecode(np.frombuffer(picture.prepare(_jpeg(*size)), np.uint8), 1)
        assert out.shape[:2] == (picture.HEIGHT, picture.WIDTH)
    assert picture.prepare(None) is None and picture.prepare(b'junk') is None


def test_look_without_vision_is_the_detector_only(detector):
    detector(None)
    assert picture.KEY not in see.call_tool('look', {})
    assert 'picture' not in see.list_tools()[0]['description']


def test_look_returns_picture_and_list(detector):
    detector(lambda: b'jpg')
    got = see.call_tool('look', {'look_for': 'a cup'})
    assert got[picture.KEY] == b'jpg' and got['objects'][0]['object'] == 'a cup'
    assert 'picture' in see.list_tools()[0]['description']


def test_look_lives_with_half_of_it(detector):
    detector(lambda: None)
    got = see.call_tool('look', {})
    assert picture.KEY not in got and got['seeing'] and "didn't arrive" in got['note']
    detector(lambda: b'jpg', error='the vision detector timed out.')
    got = see.call_tool('look', {})
    assert got[picture.KEY] == b'jpg' and 'error' not in got
    detector(lambda: b'jpg', found=False)
    assert 'go by the picture' in see.call_tool('look', {})['summary']


def test_picture_follows_the_tool_results_as_a_user_message():
    llm, trace, transcript = LLM(CALL + CALL, 'A mug.'), [], {}
    out = _turn(llm, [{'count': 1, picture.KEY: b'jpg'}, {'count': 2}],
                transcript=transcript, trace=lambda ev, **f: trace.append((ev, f)))
    assert out == 'A mug.'
    sent = llm.asked[1]
    assert [m['role'] for m in sent] == ['system', 'user', 'assistant', 'tool', 'tool', 'user']
    assert json.loads(sent[3]['content']) == {'count': 1}
    image, text = sent[5]['content']
    assert image['image_url']['url'] == \
        'data:image/jpeg;base64,' + base64.b64encode(b'jpg').decode()
    assert text == {'type': 'text', 'text': picture.NOTE}    # never last: not cached
    assert [f['result'] for ev, f in trace if ev == 'tool'] == [{'count': 1}, {'count': 2}]

    # The next turn sends the same picture again: the server's cache goes by it.
    llm = LLM('Blue.')
    _turn(llm, [], history=transcript['messages'])
    assert llm.asked[0][1:6] == sent[1:6]


def test_a_picture_counts_in_the_history_budget():
    shown = picture.message([b'x' * 90000])
    assert picture.TOKENS < harness.approx_tokens(shown['content']) < picture.TOKENS + 200
    groups = [[shown, {'role': 'assistant', 'content': 'ok'}] for _ in range(9)]
    assert len(harness.budget_trim_groups(groups, 2000)) == 2000 // harness.approx_tokens(
        shown['content'])


def test_pictures_stay_out_of_the_log(tmp_path):
    log = ConvLog(tmp_path / 'conv')
    log.event('turn', history=[picture.message([b'x' * 80000])], message='hi')
    path = log.path
    text = path.read_text()
    assert 'base64' not in text and '(picture, 78 KB)' in text and len(text) < 2000
