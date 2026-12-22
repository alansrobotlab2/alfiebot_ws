"""
stop_clips — keep the sound behind every hit of the "stop" word.

The model fires on things that are not speech (2026-12-21: 0.79 in a quiet
room, which ended a plan). Each hit is saved as a 16 kHz mono WAV, a few
seconds before it and a little after, with a line in `hits.jsonl` saying what
Alfie was doing, to find what sets it off and as negatives for the next
training run. The newest `keep` clips stay.
"""
import collections
import json
import threading
import time
import wave
from pathlib import Path

RATE = 16000
BEFORE_S = 4.0      # the model looks at about the last 2 s
AFTER_S = 1.5


class StopClips:
    """Fed every audio chunk; ``hit`` marks one. No ROS."""

    def __init__(self, folder, keep=200, log=lambda text: None):
        self.folder = Path(folder).expanduser() if folder else None
        self.keep, self.log = int(keep), log
        self._ring = collections.deque()
        self._ring_n = 0
        self._open = []     # [info, chunks, samples still to come]

    def feed(self, chunk):
        """Add int16 samples, after the detector has seen them."""
        if self.folder is None:
            return
        self._ring.append(chunk)
        self._ring_n += len(chunk)
        while self._ring_n - len(self._ring[0]) >= BEFORE_S * RATE:
            self._ring_n -= len(self._ring.popleft())
        for clip in self._open:
            clip[1].append(chunk)
            clip[2] -= len(chunk)
        done = [c for c in self._open if c[2] <= 0]
        if done:
            self._open = [c for c in self._open if c[2] > 0]
            for info, chunks, _ in done:
                threading.Thread(target=self._save, args=(info, chunks), daemon=True).start()

    def hit(self, chunk, **info):
        """A hit in ``chunk``, which has not been fed yet."""
        if self.folder is None:
            return
        info['time'] = time.time()
        self._open.append([info, list(self._ring), AFTER_S * RATE + len(chunk)])

    def _save(self, info, chunks):
        t = info['time']
        name = time.strftime('%Y%m%d_%H%M%S', time.localtime(t)) + f'_{int(t % 1 * 1000):03d}.wav'
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            with wave.open(str(self.folder / name), 'wb') as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(RATE)
                w.writeframes(b''.join(c.astype('<i2').tobytes() for c in chunks))
            with open(self.folder / 'hits.jsonl', 'a') as f:
                f.write(json.dumps({'wav': name, **info}) + '\n')
            for old in sorted(self.folder.glob('*.wav'))[:-self.keep]:
                old.unlink()
        except OSError as e:
            self.log(f'stop clip not saved: {e}')
            return
        self.log(f'stop clip saved: {self.folder / name}')
