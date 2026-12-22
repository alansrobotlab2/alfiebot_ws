"""stop_clips: the sound around each "stop" hit ends up in a WAV."""
import json
import time
import wave

from alfie_wakeword.stop_clips import AFTER_S, BEFORE_S, RATE, StopClips
import numpy as np

HOP = 1280


def wait_for(cond):
    end = time.time() + 3.0
    while not cond() and time.time() < end:
        time.sleep(0.01)
    assert cond()


def run(clips, hops, hit_at, **info):
    for i in range(hops):
        chunk = np.full(HOP, i, np.int16)
        if i in hit_at:
            clips.hit(chunk, **info)
        clips.feed(chunk)


def test_a_hit_is_saved_with_what_came_before_and_after(tmp_path):
    run(StopClips(tmp_path), 150, {100}, score=0.79, armed=True)
    log = tmp_path / 'hits.jsonl'
    wait_for(log.exists)
    row = json.loads(log.read_text())
    assert row['score'] == 0.79 and row['armed'] is True
    with wave.open(str(tmp_path / row['wav'])) as w:
        assert w.getframerate() == RATE
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16)
    assert abs(len(x) / RATE - (BEFORE_S + AFTER_S)) < 0.3
    # in order, nothing twice, the hit's own hop included
    assert list(x[::HOP]) == list(range(x[0], x[-1] + 1))
    assert x[0] < 100 < x[-1]


def test_only_the_newest_are_kept(tmp_path):
    for n in range(4):
        (tmp_path / f'2000010{n}_000000_000.wav').write_bytes(b'')
    run(StopClips(tmp_path, keep=2), 60, {20})
    wait_for(lambda: len(list(tmp_path.glob('*.wav'))) == 2)
    assert (tmp_path / '20000103_000000_000.wav').exists()


def test_no_folder_saves_nothing():
    clips = StopClips('')
    run(clips, 60, {20})
    assert not clips._ring and not clips._open
