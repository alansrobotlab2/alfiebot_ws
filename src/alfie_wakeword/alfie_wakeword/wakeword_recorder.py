"""Record real wake-word clips through Alfie's own mic chain, and score models on them.

The bundled models were trained on synthetic (piper) speech only. These clips —
recorded from `audio_frames`, i.e. after the reSpeaker's AEC/beamformer — are
for (a) the real-speech positives/negatives of the next oww training run and
(b) an A/B harness: how each model version scores on the same real clips.

Subcommands (needs bringup's audio_publisher running for `record`/`background`):

  ros2 run alfie_wakeword wakeword_recorder record --label hey_alfie --count 60
      Prompts each take (phrasing + where to stand), waits for speech, saves a
      16 kHz mono int16 WAV. Wake-word positives are 2.0 s, END-aligned (the word
      ends ~0.2 s before the clip end; oww scores the last ~1.3 s), so they drop
      straight into the trainer. Labels -> dirs under ~/alfie_ww_real:
        hey_alfie -> hey_alfie/pos   alfie -> alfie/pos   alfie_stop -> stop/pos
        near_miss -> neg_clips (sound-alike words, trimmed, any length)

  ros2 run alfie_wakeword wakeword_recorder background --minutes 10
      Continuous room audio (TV, talk, Alfie's own TTS, robot noise) in 60 s
      files under ~/alfie_ww_real/neg_stream/ — negatives / false-accept audio.

  ros2 run alfie_wakeword wakeword_recorder score --models DIR [--models DIR2]
      Runs every clip in ~/alfie_ww_real through each model dir (default: the
      installed package models) and prints per-label peak-score stats, recall at
      a few thresholds, and false fires per hour on background/.
"""

import argparse
import glob
import os
import random
import sys
import time
import wave
from collections import deque

import numpy as np

RATE = 16000
HOP = 1280                       # oww hop, 80 ms
DATA_ROOT = os.path.expanduser('~/alfie_ww_real')
# record label -> directory under DATA_ROOT (the PC trainer's layout)
LABEL_DIRS = {'hey_alfie': 'hey_alfie/pos', 'alfie': 'alfie/pos',
              'alfie_stop': 'stop/pos', 'near_miss': 'neg_clips'}
BG_DIR = 'neg_stream'
POS_LEN = 2.0                    # s, positive clip length
POS_TAIL = 0.2                   # s, kept after the end of the word

PROMPTS = {
    'hey_alfie': [
        'hey alfie            (normal, one breath)',
        'hey alfie            (fast, casual)',
        'hey, alfie           (short pause)',
        'hey ... alfie        (long pause, ~0.5 s)',
        'hey alfie            (quiet)',
        'hey alfie            (loud, calling across the room)',
    ],
    'alfie': [
        'alfie                (normal)',
        'alfie                (fast)',
        'alfie?               (questioning)',
        'alfie!               (calling)',
        'um, alfie            (hesitant lead-in)',
    ],
    'alfie_stop': [
        'alfie stop           (normal)',
        'alfie, stop          (short pause)',
        'alfie stop!          (urgent)',
    ],
    'near_miss': [
        'alpha', 'elfie', 'elsie', 'albie', 'alfred', 'always', 'hey all',
        'help me', 'office', 'hey ali', 'stop it', 'hey alexa', 'all free',
        'I told alfie earlier',
        # short affirmations: v2 alfie.onnx fires on some of these in real rooms
        'yeah', 'well', 'mm-hmm', 'okay', 'uh huh', 'yep', 'alright', 'oh well',
    ],
}

PLACES = [
    '~1 m in front', '~2 m in front', '~3 m in front',
    '~2 m to his left', '~2 m to his right', '~2 m behind him',
    'sitting down, ~2 m', 'across the room',
]


def write_wav(path, samples):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(np.asarray(samples, dtype=np.int16).tobytes())


def read_wav(path):
    with wave.open(path, 'rb') as w:
        if w.getframerate() != RATE or w.getnchannels() != 1 or w.getsampwidth() != 2:
            raise ValueError(f'{path}: need 16 kHz mono int16')
        return np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)


# --------------------------------------------------------------------------- audio

class MicTap:
    """Collects `audio_frames` into a ring buffer on a background spin thread."""

    def __init__(self, topic):
        import threading
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from alfie_msgs.msg import AudioFrame

        rclpy.init()
        self.node = Node('wakeword_recorder', namespace='alfie')
        self.lock = threading.Lock()
        self.buf = deque()               # int16 arrays
        self.total = 0                   # samples received
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(AudioFrame, topic, self._on_frame, qos)
        self._rclpy = rclpy
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_frame(self, msg):
        a = np.asarray(msg.audioframe, dtype=np.int16)
        with self.lock:
            self.buf.append(a)
            self.total += len(a)
            while len(self.buf) > 2000:   # ~64 s
                self.buf.popleft()

    def mark(self):
        with self.lock:
            return self.total

    def since(self, mark):
        """Samples received after `mark` (as far as the ring buffer still holds)."""
        with self.lock:
            n = self.total - mark
            if n <= 0:
                return np.zeros(0, dtype=np.int16)
            data = np.concatenate(list(self.buf)) if self.buf else np.zeros(0, np.int16)
        return data[-n:]

    def wait_audio(self, timeout=5.0):
        m = self.mark()
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.mark() > m:
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.node.destroy_node()
        self._rclpy.try_shutdown()


def rms_frames(x, n=HOP // 4):
    k = len(x) // n
    if k == 0:
        return np.zeros(0)
    f = x[:k * n].astype(np.float32).reshape(k, n)
    return np.sqrt((f ** 2).mean(axis=1))


def speech_span(x, floor, max_gap=0.8):
    """(start, end) samples of the longest speech run in `x` (frames > floor,
    gaps < max_gap s merged so "hey ... alfie" stays one run), or None."""
    n = HOP // 4                         # 20 ms frames
    r = rms_frames(x, n)
    loud = np.where(r > floor)[0]
    if len(loud) == 0:
        return None
    # keep the longest run of loud frames joined across short gaps
    runs, start, prev = [], loud[0], loud[0]
    for i in loud[1:]:
        if (i - prev) * n / RATE > max_gap:
            runs.append((start, prev))
            start = i
        prev = i
    runs.append((start, prev))
    s, e = max(runs, key=lambda se: se[1] - se[0])
    if (e - s + 1) * n / RATE < 0.15:
        return None
    return s * n, (e + 1) * n


def trim_speech(x, floor, pre=0.25, post=0.35, max_gap=0.8):
    """Cut `x` to its speech plus padding; None if no speech."""
    span = speech_span(x, floor, max_gap)
    if span is None:
        return None
    a = max(0, span[0] - int(pre * RATE))
    b = min(len(x), span[1] + int(post * RATE))
    return x[a:b]


def end_aligned(x, floor, length=POS_LEN, tail=POS_TAIL, max_gap=0.8):
    """`length` s of `x` ending `tail` s after the speech ends (real room audio
    before it; zero-padded only if the buffer is short). None if no speech, if
    the speech is longer than the clip, or if the tail runs off the buffer."""
    span = speech_span(x, floor, max_gap)
    if span is None:
        return None
    s, e = span
    if (e - s) > (length - tail - 0.05) * RATE:
        return None
    b = e + int(tail * RATE)
    if b > len(x):
        return None
    a = b - int(length * RATE)
    if a < 0:
        return np.concatenate([np.zeros(-a, np.int16), x[:b]])
    return x[a:b]


# --------------------------------------------------------------------------- record

def cmd_record(args):
    label = args.label
    prompts = PROMPTS.get(label, [label])
    out_dir = os.path.join(args.out, LABEL_DIRS.get(label, label))
    positive = label in ('hey_alfie', 'alfie', 'alfie_stop')
    tap = MicTap(args.topic)
    try:
        if not tap.wait_audio():
            sys.exit(f'No audio on {args.topic} — is bringup (audio_publisher) running?')
        print('Measuring room noise, stay quiet for 2 s...')
        m = tap.mark()
        time.sleep(2.0)
        noise = float(np.percentile(rms_frames(tap.since(m)), 90))
        floor = max(args.min_floor, noise * args.floor_mult)
        print(f'noise ~{noise:.0f} RMS -> speech floor {floor:.0f}\n')

        saved, take = 0, 0
        order = [prompts[i % len(prompts)] for i in range(args.count)]
        random.shuffle(order)
        while saved < args.count:
            prompt = order[saved]
            place = PLACES[(saved // args.per_place) % len(PLACES)]
            if saved % args.per_place == 0:
                input(f'\n>>> Move to: {place}  (Enter when ready)')
            take += 1
            print(f'[{saved + 1}/{args.count}] say:  {prompt}')
            m = tap.mark()
            time.sleep(args.window)
            # 1 s of audio from before the prompt, so the end-aligned clip has
            # real room sound in front of the word (prompt-time noise is fine).
            x = tap.since(m - RATE)
            span = speech_span(x[RATE:], floor)
            if span is None:
                print('    (no speech heard, again)')
                continue
            dur = (span[1] - span[0]) / RATE
            if dur > args.max_len:
                print(f'    ({dur:.1f} s is too long — other talk? again)')
                continue
            if positive:
                clip = end_aligned(x, floor)
                if clip is None:
                    print(f'    ({dur:.1f} s of speech does not fit a {POS_LEN} s '
                          'clip, or ran past the window; again)')
                    continue
            else:
                clip = trim_speech(x, floor)
            name = f'{label}_{time.strftime("%Y%m%d_%H%M%S")}_{take:03d}.wav'
            write_wav(os.path.join(out_dir, name), clip)
            saved += 1
            print(f'    saved ({dur:.2f} s speech)  peak {np.abs(clip).max()}')
            time.sleep(0.4)
        print(f'\n{saved} clips in {out_dir}')
    finally:
        tap.close()


def cmd_background(args):
    out_dir = os.path.join(args.out, BG_DIR)
    tap = MicTap(args.topic)
    try:
        if not tap.wait_audio():
            sys.exit(f'No audio on {args.topic} — is bringup (audio_publisher) running?')
        n_files = int(np.ceil(args.minutes))
        print(f'Recording {args.minutes} min of room audio in 60 s files. '
              'Do NOT say the wake words. Ctrl-C to stop early.')
        for i in range(n_files):
            secs = min(60.0, args.minutes * 60 - i * 60)
            m = tap.mark()
            time.sleep(secs)
            x = tap.since(m)
            name = f'bg_{time.strftime("%Y%m%d_%H%M%S")}.wav'
            write_wav(os.path.join(out_dir, name), x)
            print(f'  {name}: {len(x) / RATE:.0f} s, median RMS {np.median(rms_frames(x)):.0f}')
    except KeyboardInterrupt:
        print('stopped')
    finally:
        tap.close()


# --------------------------------------------------------------------------- score

def _load_model(model_dir, keys):
    from openwakeword.model import Model
    paths = [os.path.join(model_dir, f'{k}.onnx') for k in keys
             if os.path.exists(os.path.join(model_dir, f'{k}.onnx'))]
    base = model_dir if os.path.exists(os.path.join(model_dir, 'melspectrogram.onnx')) \
        else _installed_models()
    return Model(wakeword_models=paths, inference_framework='onnx',
                 melspec_model_path=os.path.join(base, 'melspectrogram.onnx'),
                 embedding_model_path=os.path.join(base, 'embedding_model.onnx'))


def _installed_models():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('alfie_wakeword'), 'models')


def _scores(model, x, lead=1.0, tail=0.5):
    """Score trace over x, padded with silence so short clips fill the window."""
    model.reset()
    pad = np.zeros(int(lead * RATE), np.int16)
    x = np.concatenate([pad, x, np.zeros(int(tail * RATE), np.int16)])
    out = {}
    for i in range(0, len(x) - HOP + 1, HOP):
        for k, v in model.predict(x[i:i + HOP]).items():
            out.setdefault(k, []).append(float(v))
    return {k: np.array(v) for k, v in out.items()}


def cmd_score(args):
    keys = ['hey_alfie', 'alfie', 'stop']
    dirs = args.models or [_installed_models()]
    labels = [lab for lab, d in LABEL_DIRS.items()
              if os.path.isdir(os.path.join(args.out, d))]
    thrs = [0.1, 0.2, 0.3, 0.5]
    # which model "should" fire for which label
    target = {'hey_alfie': ['hey_alfie', 'alfie'], 'alfie': ['alfie'],
              'alfie_stop': ['stop']}
    for d in dirs:
        model = _load_model(d, keys)
        mkeys = list(model.models.keys())
        print(f'\n=== {d}  models {mkeys}')
        for lab in labels:
            files = sorted(glob.glob(os.path.join(args.out, LABEL_DIRS[lab], '*.wav')))
            if not files:
                continue
            peaks = {k: [] for k in mkeys}
            for f in files:
                s = _scores(model, read_wav(f))
                for k in mkeys:
                    peaks[k].append(s[k].max())
            print(f'  {lab} ({len(files)} clips)')
            for k in mkeys:
                p = np.array(peaks[k])
                tag = ' <- target' if k in target.get(lab, []) else ''
                rec = '  '.join(f'>={t}:{(p >= t).mean() * 100:3.0f}%' for t in thrs)
                print(f'    {k:10s} median {np.median(p):.2f}  {rec}{tag}')
            if lab == 'hey_alfie':
                both = np.maximum(peaks.get('hey_alfie', [0]), peaks.get('alfie', [0]))
                rec = '  '.join(f'>={t}:{(both >= t).mean() * 100:3.0f}%' for t in thrs)
                print(f'    {"either":10s} median {np.median(both):.2f}  {rec}')
        bg = sorted(glob.glob(os.path.join(args.out, BG_DIR, '*.wav')))
        if bg:
            hours, fires = 0.0, {k: {t: 0 for t in thrs} for k in mkeys}
            for f in bg:
                x = read_wav(f)
                hours += len(x) / RATE / 3600
                s = _scores(model, x, lead=0, tail=0)
                for k in mkeys:
                    for t in thrs:
                        above = s[k] >= t
                        # count rising edges, 1.5 s debounce like the node
                        last, n = -99, 0
                        for i in np.where(above)[0]:
                            if i - last > 1.5 * RATE / HOP:
                                n += 1
                            last = i
                        fires[k][t] += n
            print(f'  {BG_DIR} ({hours * 60:.0f} min): false fires per hour')
            for k in mkeys:
                print(f'    {k:10s} ' + '  '.join(
                    f'>={t}:{fires[k][t] / hours:5.1f}' for t in thrs))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', default=DATA_ROOT, help='data root (default ~/alfie_ww_real)')
    p.add_argument('--topic', default='/alfie/audio_frames')
    sub = p.add_subparsers(dest='cmd', required=True)

    r = sub.add_parser('record', help='prompted wake-word / near-miss takes')
    r.add_argument('--label', required=True,
                   help='hey_alfie | alfie | alfie_stop | near_miss | any name')
    r.add_argument('--count', type=int, default=40)
    r.add_argument('--per-place', type=int, default=8, help='takes before moving')
    r.add_argument('--window', type=float, default=3.0, help='seconds per take')
    r.add_argument('--max-len', type=float, default=3.0, help='reject longer speech')
    r.add_argument('--floor-mult', type=float, default=2.5)
    r.add_argument('--min-floor', type=float, default=300.0)

    b = sub.add_parser('background', help='continuous negative room audio')
    b.add_argument('--minutes', type=float, default=10.0)

    s = sub.add_parser('score', help='score model dirs on the recorded clips')
    s.add_argument('--models', action='append',
                   help='dir with hey_alfie/alfie/stop .onnx (repeatable); '
                        'default: installed package models')

    args = p.parse_args(argv)
    {'record': cmd_record, 'background': cmd_background, 'score': cmd_score}[args.cmd](args)


if __name__ == '__main__':
    main()
