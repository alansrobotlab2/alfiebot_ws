"""
speaker_id — who said this? Voiceprints from 3D-Speaker's CAM++ on CPU.

Each committed utterance is embedded (80-band Kaldi fbank, mean-normalized ->
CAM++ ONNX -> 512-d, L2-normalized; ~25 ms on the Orin's CPU) and compared by
cosine similarity against enrolled voiceprints. A match needs ``min_audio_s`` of
speech, a score >= ``threshold`` and a ``margin`` over the runner-up — short
words ("stop") and close calls stay anonymous rather than guessed.

Enrollment learns the voice that asked. "Alfie, learn my voice — I'm Alan" is
itself the newest utterance, so it anchors the enrollment: of the utterances
heard within ``enroll_window_s`` only those in the same voice
(``same_voice`` similarity to it) are used, however many other people talked
in between. If that voice is already enrolled under another name the request
is refused: a voice is learned from its owner, not from someone introducing
them. So is a voice whose averaged print comes within ``distinct`` (0.7) of
another person's: on 2026-12-15 "Danny"'s voiceprint was built from Alan's
speech that his own print had just missed, and scored 0.89 against Alan's.
(Until 2026-12-05 the majority of the window won instead, and a voiceprint
asked for in the middle of someone else's talk was built from theirs.) A
re-enroll folds new audio into the existing voiceprint (count-weighted mean).
Voiceprints live in a JSON file outside the vault (~/.alfie_asr/voiceprints.json): they are
biometric data and the vault may be shared.

Validated 2026-10-22 on LibriTTS-R voices through Piper: enrolled from three
utterances, 11/12 test utterances right (one true speaker at 0.49, just under the
threshold), no false matches (unknown voices scored up to 0.44).
"""
import json
import threading
import time
from pathlib import Path

import numpy as np

MODEL_URL = ("https://github.com/k2-fsa/sherpa-onnx/releases/download/"
             "speaker-recongition-models/3dspeaker_speech_campplus_sv_en_voxceleb_16k.onnx")
SAMPLE_RATE = 16000


def _mel(f):
    return 1127.0 * np.log1p(np.asarray(f) / 700.0)


def _mel_banks(num_bins=80, n_fft=512, low=20.0, high=SAMPLE_RATE / 2):
    """Kaldi's triangular mel filterbank (torchaudio.compliance.kaldi.get_mel_banks)."""
    n_freq = n_fft // 2
    fft_mel = _mel(np.arange(n_freq) * SAMPLE_RATE / n_fft)
    lo, hi = _mel(low), _mel(high)
    delta = (hi - lo) / (num_bins + 1)
    left = lo + np.arange(num_bins)[:, None] * delta
    center, right = left + delta, left + 2 * delta
    up = (fft_mel - left) / (center - left)
    down = (right - fft_mel) / (right - center)
    banks = np.maximum(0.0, np.minimum(up, down))
    return np.pad(banks, ((0, 0), (0, 1)))          # n_fft/2 + 1 columns


_BANKS = None


def fbank(audio):
    """80-band Kaldi fbank of 16 kHz float audio, mean-normalized (CAM++ input).

    numpy port of ``torchaudio.compliance.kaldi.fbank`` with its defaults (25 ms
    povey window, 10 ms shift, snip edges, DC removal, 0.97 pre-emphasis, power
    spectrum, log mel), dither 0. Plain numpy on purpose: the ASR node must not
    import torch (cuBLAS clash with the GPU ASR model; see parakeet_asr_node).
    """
    global _BANKS
    x = np.asarray(audio, dtype=np.float64)
    win, hop, n_fft = 400, 160, 512
    if len(x) < win:
        return np.zeros((0, 80), dtype=np.float32)
    n = 1 + (len(x) - win) // hop
    frames = np.lib.stride_tricks.sliding_window_view(x, win)[::hop][:n].copy()
    frames -= frames.mean(axis=1, keepdims=True)
    frames[:, 1:] -= 0.97 * frames[:, :-1]
    frames[:, 0] -= 0.97 * frames[:, 0]
    frames *= np.power(0.5 - 0.5 * np.cos(2 * np.pi * np.arange(win) / (win - 1)), 0.85)
    power = np.abs(np.fft.rfft(frames, n=n_fft)) ** 2
    if _BANKS is None:
        _BANKS = _mel_banks()
    feats = np.log(np.maximum(power @ _BANKS.T, np.finfo(np.float32).eps))
    feats -= feats.mean(axis=0, keepdims=True)
    return feats.astype(np.float32)


def normalize(v):
    v = np.asarray(v, dtype=np.float32)
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else v


class SpeakerID:
    def __init__(self, model_path, store_path, *, threshold=0.5, margin=0.08,
                 min_audio_s=1.0, enroll_window_s=90.0, enroll_min_s=3.0,
                 same_voice=0.45, anchor_s=20.0, distinct=0.7, embed_fn=None):
        """``embed_fn(audio) -> vector`` overrides the ONNX model (tests)."""
        self.store_path = Path(store_path).expanduser()
        self.threshold = threshold
        self.margin = margin
        self.min_audio_s = min_audio_s
        self.enroll_window_s = enroll_window_s
        self.enroll_min_s = enroll_min_s
        # Enrollment: utterances this similar to the one that asked are the
        # same voice, and the asking one must be at most anchor_s old.
        self.same_voice = same_voice
        self.anchor_s = anchor_s
        # A new voiceprint this similar to another person's is refused: the
        # two could not be told apart (see enroll).
        self.distinct = distinct
        self._lock = threading.Lock()
        self._recent = []          # (monotonic, seconds, embedding)
        self._prints = {}          # name -> {"emb": np.array, "n": int}
        self._pending = {}         # name -> [(monotonic, emb)] vouched by a face
        self.last_embedding = None  # of the last identify() long enough to embed
        if embed_fn is not None:
            self._embed = embed_fn
        else:
            import onnxruntime as ort
            self._sess = ort.InferenceSession(str(model_path),
                                              providers=["CPUExecutionProvider"])
            self._embed = lambda a: self._sess.run(
                None, {"x": fbank(a)[None]})[0][0]
        self._load()

    # --- persistence ------------------------------------------------------------

    def _load(self):
        try:
            data = json.loads(self.store_path.read_text())
        except (OSError, json.JSONDecodeError):
            return
        for name, v in data.items():
            self._prints[name] = {"emb": normalize(v["emb"]), "n": int(v.get("n", 1))}

    def _save(self):
        self.store_path.parent.mkdir(parents=True, exist_ok=True)
        data = {k: {"emb": [round(float(x), 6) for x in v["emb"]], "n": v["n"]}
                for k, v in self._prints.items()}
        tmp = self.store_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data))
        tmp.chmod(0o600)
        tmp.replace(self.store_path)

    def names(self):
        with self._lock:
            return sorted(self._prints)

    # --- identify -----------------------------------------------------------------

    def identify(self, audio):
        """Embed ``audio`` (16 kHz float) and return ``(name or "", score)``.

        Every utterance long enough is remembered for enrollment.
        """
        seconds = len(audio) / SAMPLE_RATE
        if seconds < self.min_audio_s:
            return "", 0.0
        emb = normalize(self._embed(audio))
        self.last_embedding = emb
        now = time.monotonic()
        with self._lock:
            self._recent = [r for r in self._recent
                            if now - r[0] < self.enroll_window_s][-6:]
            self._recent.append((now, seconds, emb))
            return self._best(emb)

    def _best(self, emb, skip=None):
        """``(name or "", best score)`` of ``emb`` against the voiceprints
        (lock held); ``skip`` leaves one name out."""
        scored = sorted(((float(emb @ v["emb"]), k)
                         for k, v in self._prints.items() if k != skip), reverse=True)
        if not scored:
            return "", 0.0
        best, name = scored[0]
        runner = scored[1][0] if len(scored) > 1 else -1.0
        if best >= self.threshold and best - runner >= self.margin:
            return name, best
        return "", best

    # --- enroll -------------------------------------------------------------------

    def enroll(self, name):
        """Learn ``name``'s voice from whoever just asked (see module docstring)."""
        name = " ".join((name or "").split())[:40]
        if not name:
            return False, "a name is required"
        now = time.monotonic()
        with self._lock:
            recent = [r for r in self._recent if now - r[0] < self.enroll_window_s]
            if not recent or now - recent[-1][0] > self.anchor_s:
                return False, ("I didn't hear enough of your voice just now. Say "
                               "a full sentence or two, then ask again.")
            anchor = recent[-1][2]
            owner, _ = self._best(anchor)
            if owner and owner.lower() != name.lower():
                return False, (f"that was {owner}'s voice asking. I learn a voice "
                               f"from the person it belongs to: {name} needs to "
                               "talk to me for a few sentences, then ask me "
                               "themselves.")
            # Other people may have talked in the window: keep only the
            # utterances in the voice that asked.
            recent = [r for r in recent if float(r[2] @ anchor) >= self.same_voice]
            total = sum(r[1] for r in recent)
            if total < self.enroll_min_s:
                return False, (f"I need about {self.enroll_min_s:.0f} seconds of "
                               f"your speech first; I have {total:.1f}. Talk to me "
                               "a little more, then ask again.")
            new = normalize(np.mean([r[2] for r in recent], axis=0))
            name = self._match(name) or name      # keep the stored spelling
            # The asking utterance may miss another person's voiceprint and
            # still be theirs: averaged, it can sit right on top of it.
            close = sorted(((float(new @ v["emb"]), k) for k, v in self._prints.items()
                            if k != name), reverse=True)
            if close and close[0][0] >= self.distinct:
                return False, (f"that voice sounds too much like {close[0][1]}'s "
                               f"({close[0][0]:.2f}) for me to tell them apart. "
                               f"{name} needs to say a few sentences to me alone, "
                               "then ask again.")
            old = self._prints.get(name)
            if old:
                n = old["n"]
                new = normalize(old["emb"] * n + new * len(recent))
                count = n + len(recent)
            else:
                count = len(recent)
            self._prints[name] = {"emb": new, "n": count}
            self._recent = []
            self._save()
        return True, f"learned {name}'s voice from {len(recent)} utterance(s)"

    def counts(self):
        with self._lock:
            return {k: v["n"] for k, v in self._prints.items()}

    def _match(self, name):
        low = " ".join((name or "").split()).lower()
        return next((k for k in self._prints if k.lower() == low), None)

    def rename(self, old, new):
        """Rename a voice (case-insensitive); merges into ``new`` if it exists."""
        new = " ".join((new or "").split())[:40]
        if not new:
            return False, "a new name is required"
        with self._lock:
            src = self._match(old)
            if src is None:
                return False, f"I don't know a voice called {old}"
            if src == new:
                return False, f"that voice is already called {new}"
            moved = self._prints.pop(src)
            dst = self._match(new) or new
            if dst in self._prints:
                had = self._prints[dst]
                emb = normalize(had["emb"] * had["n"] + moved["emb"] * moved["n"])
                self._prints[dst] = {"emb": emb, "n": had["n"] + moved["n"]}
                msg = f"merged the voice called {src} into {dst}"
            else:
                self._prints[dst] = moved
                msg = f"renamed the voice called {src} to {dst}"
            self._pending.pop(src, None)
            self._save()
        return True, msg

    def vouch(self, name, emb, seconds, *, min_s=2.0, plausible=0.4, cap=50,
              bootstrap=3, bootstrap_sim=0.5, pending_s=600.0):
        """A recognized face says this unrecognized utterance was ``name``'s.

        ``name`` with a voiceprint: the utterance is folded in (weight 1 against
        at most ``cap``) if it already resembles it (>= ``plausible``) - a near
        miss, e.g. a new room or mood. Without one: utterances are held until
        ``bootstrap`` of them agree (leave-one-out >= ``bootstrap_sim``), then
        become the voiceprint. Either way, an utterance that sounds more like
        (or, with no voiceprint yet, at all like) someone else Alfie knows is
        left alone: that person is probably talking from off camera. Returns a
        log line, or None if nothing happened.
        """
        if emb is None or seconds < min_s or not name:
            return None
        emb = normalize(emb)
        now = time.monotonic()
        with self._lock:
            known = self._match(name)
            other, other_sim = max(
                ((k, float(emb @ v["emb"])) for k, v in self._prints.items()
                 if k != known), key=lambda kv: kv[1], default=("", -1.0))
            if known is not None:
                p = self._prints[known]
                sim = float(emb @ p["emb"])
                if sim < plausible:
                    return (f"voice-link: {known}'s face, but the voice is too "
                            f"different ({sim:.2f}); not linked")
                if other_sim > sim:
                    return (f"voice-link: {known}'s face, but the voice is more "
                            f"like {other} ({other_sim:.2f} vs {sim:.2f}); not linked")
                n = min(p["n"], cap)
                self._prints[known] = {"emb": normalize(p["emb"] * n + emb),
                                       "n": p["n"] + 1}
                self._save()
                return f"voice-link: +1 utterance for {known} ({sim:.2f})"
            if other_sim >= plausible:
                return (f"voice-link: {name}'s face, but the voice resembles "
                        f"{other} ({other_sim:.2f}); not noted")
            held = [h for h in self._pending.get(name, []) if now - h[0] < pending_s]
            held = (held + [(now, emb)])[-6:]
            embs = np.array([h[1] for h in held])
            total = embs.sum(axis=0)
            agree = [e for e in embs if len(embs) > 1
                     and float(normalize(total - e) @ e) >= bootstrap_sim]
            if len(agree) >= bootstrap:
                self._prints[name] = {"emb": normalize(np.mean(agree, axis=0)),
                                      "n": len(agree)}
                self._pending.pop(name, None)
                self._save()
                return (f"voice-link: learned {name}'s voice from {len(agree)} "
                        "utterances while their face was in view")
            self._pending[name] = held
        return f"voice-link: {name}'s voice noted ({len(held)}/{bootstrap})"

    def forget(self, name):
        with self._lock:
            match = [k for k in self._prints if k.lower() == (name or "").lower()]
            if not match:
                return False, f"I don't know a voice called {name}"
            del self._prints[match[0]]
            self._save()
        return True, f"forgot {match[0]}'s voice"
