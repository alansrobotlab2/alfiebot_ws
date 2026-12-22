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
    assert 'your own eyes' in see.list_tools()[0]['description']


def test_look_lives_with_half_of_it(detector):
    detector(lambda: None)
    got = see.call_tool('look', {})
    assert picture.KEY not in got and got['seeing'] and 'gave nothing' in got['note']
    detector(lambda: b'jpg', error='the vision detector timed out.')
    got = see.call_tool('look', {})
    assert got[picture.KEY] == b'jpg' and 'error' not in got
    detector(lambda: b'jpg', found=False)
    assert 'go by what you see' in see.call_tool('look', {})['summary']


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


# --- a picture with the question, and a close-up (2026-12-17) ---------------------------

def test_a_picture_goes_with_the_question_in_one_message():
    """Picture first, then the note and the words: one request, no `look`."""
    llm = LLM('A red mug.')
    out = harness.run_turn('(Seeing: Alan.)\nwhat is this?', [], system_prompt='S',
                           llm=llm, call_tool=None, is_current=lambda: True,
                           pictures=[_jpeg(704, 512)], transcript=(t := {}))
    assert out == 'A red mug.' and len(llm.asked) == 1
    parts = llm.asked[0][-1]['content']
    assert [p['type'] for p in parts] == ['image_url', 'text']
    assert parts[1]['text'].startswith(picture.SEEN_NOTE)
    assert parts[1]['text'].endswith('what is this?')
    # The turn's messages (the history's copy) hold the same picture bytes.
    assert t['messages'][0]['content'][0] == parts[0]


def test_a_tool_may_name_its_own_note_for_the_picture():
    llm = LLM(CALL, 'It says Pepsi.')
    _turn(llm, [{'close_up_of': 'a can', picture.KEY: _jpeg(704, 512),
                 picture.NOTE_KEY: picture.CLOSE_NOTE}])
    shown = llm.asked[1][-1]['content']
    assert shown[-1]['text'] == picture.CLOSE_NOTE
    assert picture.NOTE_KEY not in llm.asked[1][-2]['content']     # not in the tool result


@pytest.mark.parametrize('box, want', [
    # A small box in the middle of a native frame: one camera pixel per pixel shown.
    ((0.48, 0.48, 0.52, 0.52), (448, 326, 1152, 838)),
    # At the edge: the cut-out stays inside the frame.
    ((0.0, 0.0, 0.05, 0.05), (0, 0, 704, 512)),
    ((0.95, 0.95, 1.0, 1.0), (896, 652, 1600, 1164)),
    # A big box: itself plus the margin, in the picture's shape.
    ((0.25, 0.25, 0.75, 0.75), (200, 146, 1400, 1018)),
    # Bigger than the frame allows: the whole frame's width.
    ((0.0, 0.0, 1.0, 1.0), (0, 0, 1600, 1164)),
])
def test_zoom_box(box, want):
    got = picture.zoom_box(box, 1600, 1164)
    assert all(abs(g - w) <= 2 for g, w in zip(got, want)), got
    x0, y0, x1, y1 = got
    assert 0 <= x0 < x1 <= 1600 and 0 <= y0 < y1 <= 1164
    assert abs((x1 - x0) / (y1 - y0) - 704 / 512) < 0.02


def test_zoom_cuts_the_thing_out_at_the_models_size():
    img = np.zeros((1164, 1600, 3), np.uint8)
    img[500:660, 700:900] = (0, 0, 255)             # a red patch near the middle
    jpeg = cv2.imencode('.jpg', img)[1].tobytes()
    out = cv2.imdecode(np.frombuffer(
        picture.zoom(jpeg, (700 / 1600, 500 / 1164, 900 / 1600, 660 / 1164)), np.uint8), 1)
    assert out.shape[:2] == (picture.HEIGHT, picture.WIDTH)
    red = (out[:, :, 2] > 150) & (out[:, :, 0] < 80)
    assert 0.07 < red.mean() < 0.12                 # 200x160 of 704x512, unscaled
    assert picture.zoom(b'junk', (0, 0, 1, 1)) is None


def test_look_closer_returns_the_close_up_only(detector):
    whole, asked = _jpeg(704, 512), []
    detector(lambda: whole)
    see.configure(see._detect, see._picture, lambda box: asked.append(box) or b'close')
    res = see.call_tool('look', {'closer': 'the cup'})
    assert res[picture.KEY] == b'close' and res[picture.NOTE_KEY] == picture.CLOSE_NOTE
    assert res['close_up_of'] == 'a cup'
    assert asked == [(0.4, 0.4, 0.6, 0.5)]
    assert 'closer' in see.list_tools()[0]['parameters']['properties']
    assert 'close-up' in see.list_tools()[0]['description']


def test_look_closer_falls_back_to_the_whole_view(detector):
    whole = _jpeg(704, 512)
    detector(lambda: whole, found=False)
    see.configure(see._detect, see._picture, lambda box: b'close')
    res = see.call_tool('look', {'closer': 'the label'})
    assert res[picture.KEY] == whole and "couldn't pick out the label" in res['closer']
    # ... and when the camera gives no close-up.
    detector(lambda: whole)
    see.configure(see._detect, see._picture, lambda box: None)
    res = see.call_tool('look', {'closer': 'the cup'})
    assert res[picture.KEY] == whole and 'closer' in res


def test_without_a_zoom_look_offers_no_closer(detector):
    detector(lambda: _jpeg(704, 512))
    tool = see.list_tools()[0]
    assert 'closer' not in tool['parameters']['properties']
    assert 'close-up' not in tool['description'] and tool['description'].endswith('moment.')


def test_a_box_from_the_centre_stream_is_placed_in_the_whole_eye():
    assert see.whole_eye((0.0, 0.0, 1.0, 1.0), 'stereo_camera/left_center/x') == \
        pytest.approx((0.28, 0.28, 0.72, 0.72))
    assert see.whole_eye((0.1, 0.2, 0.3, 0.4), 'stereo_camera/left_wide/x') == (0.1, 0.2, 0.3, 0.4)


def test_look_in_a_turn_that_came_with_the_picture_shows_no_second_one(detector):
    """picture_with_question: the model has this moment's view already; a
    `look` all the same gets the detector's list, a close-up if it asks."""
    whole = _jpeg(704, 512)
    detector(lambda: whole)
    res = see.look_again({})
    assert picture.KEY not in res and res['seeing'] and 'already' not in res.get('summary', '')
    assert 'as it was said' in res['view']
    see.configure(see._detect, see._picture, lambda box: b'close')
    assert see.look_again({'closer': 'the cup'})[picture.KEY] == b'close'
    detector(lambda: whole, error='detector not running')
    assert see.look_again({})['detector'] == 'detector not running'


def test_every_note_has_him_say_what_he_sees():
    """Not "looking at the picture, ...": the notes don't speak of one either."""
    for note in (picture.NOTE, picture.SEEN_NOTE, picture.CLOSE_NOTE):
        assert note.endswith(picture.AS_SEEN + ')')
        assert 'picture' not in note.replace(picture.AS_SEEN, '')
