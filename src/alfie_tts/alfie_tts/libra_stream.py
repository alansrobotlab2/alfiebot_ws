"""
libra_stream — Libra TTS (PyTorch/CUDA backend) with streamed output.

``LibraTTS.synthesize`` returns audio only once a whole utterance has been
generated (~0.4-2 s on the Orin). The model itself makes one 80 ms codec frame
per step, and its codec decoder carries causal state between chunks, so this
runs the same steps and yields audio as soon as ``first_frames`` frames exist,
then every ``chunk_frames``: speech starts after ~0.1-0.2 s and, generating
~3x faster than real time, never runs dry.

It re-implements ``TorchBackend.generate`` for a single utterance and calls
``CodecDecoder`` one chunk at a time, so it depends on Libra's internals: it is
written against the copy vendored in ``alfie_tts/libra_tts`` (libra-tts 0.1.1,
see VENDORED.md; weights Ekam/Libra-TTS@a29b9e6) and checks for the pieces it
uses at load.
Same prompt, sampling and seeds as ``synthesize``, so the speech matches it
apart from the end-of-utterance trim (``end_run_on``), done here on the fly.
"""
import numpy as np

SILENCE_DB = -50.0        # end_run_on's near-silence threshold
TRAILING_SILENCE_S = 3.5  # a voice padding with this much silence is done
TAIL_KEEP_S = 0.35        # ...keeping this much after the last voiced frame
MIN_FRACTION = 0.3        # ...but not before this share of the estimate


class LibraStream:
    def __init__(self, model_dir, voice='sam', style=None, pace=None, seed=0,
                 first_frames=3, chunk_frames=6, compile=False, cache_frames=512):
        import torch
        from alfie_tts.libra_tts import LibraTTS
        from alfie_tts.libra_tts.torch_backend import CodecDecoder, _decode_step, _rms  # noqa: F401
        self.torch = torch
        self.tts = LibraTTS(model_dir, backend='cuda', compile=compile)
        self.be = self.tts.backend
        for attr in ('_frame_state', 'text_embed', 'codec_emb', 'talker', 'decoder'):
            if not hasattr(self.be, attr):
                raise RuntimeError(f'libra_tts changed: TorchBackend has no {attr}')
        self._decode_step, self._rms = _decode_step, _rms
        self.cfg = self.tts.cfg
        self.sample_rate = self.tts.sample_rate
        self.samples_per_frame = int(round(self.sample_rate / self.cfg.frame_rate))
        self.voice, self.style, self.pace, self.seed = voice, style, pace, seed
        self.cfg.voice_id(voice)             # fail now on an unknown voice
        self.cfg.style_text(style, pace)     # ... or style
        self.first_frames, self.chunk_frames = int(first_frames), int(chunk_frames)
        # One KV-cache size for every clause up to it (prompt + frames), so one CUDA
        # graph is captured at warm-up instead of a new one (~0.6 s) the first time a
        # longer clause needs the next 256 step.
        self.cache_frames = int(cache_frames)

    @property
    def voices(self):
        return self.tts.voices

    def warm_up(self):
        """Capture the frame graph and touch every kernel once (~2 s), so the first
        real request is as fast as the rest."""
        for _ in self.stream('Hello there.'):
            pass

    # --- one utterance ---------------------------------------------------------

    @property
    def styles(self):
        return self.tts.styles

    @property
    def tags(self):
        return self.tts.tags

    def _prompts(self, text, lang, style, pace):
        from alfie_tts.libra_tts.frontend import language_runs
        from alfie_tts.libra_tts.prompt import build_prompt
        runs = language_runs(text) if lang == 'auto' else [(lang, text)]
        instruction = self.cfg.style_text(style, pace)
        style_ids = self.tts.tok.encode_style(instruction) if instruction else None
        utts = [(lg, u) for lg, t in runs for u in self.tts.front.utterances(t, lg)]
        out = []
        for i, (lg, u) in enumerate(utts):
            est = len(u) / self.cfg.language(lg)['chars_per_second'] * self.cfg.frame_rate
            out.append((build_prompt(self.cfg, self.tts.front.encode(u, lg), self.voice, lg, style_ids),
                        est, min(self.cfg.max_frames, int(est * 2.5) + 75),
                        (self.seed * 1000003 + 7919 * i) & 0x7FFFFFFF))
        return out

    def stream(self, text, lang='auto', gap_s=0.3, cancelled=lambda: False, style=None, pace=None):
        """Yield float32 audio chunks (at ``sample_rate``) for ``text`` as they are
        made. ``cancelled()`` is checked between chunks; returning True stops.
        ``style``/``pace`` override the defaults for this text (None = default)."""
        if style is None:
            style, pace = self.style, self.pace
        prompts = self._prompts(text, lang, style, pace)
        for n, (prompt, est, cap, seed) in enumerate(prompts):
            if n:
                yield np.zeros(int(gap_s * self.sample_rate), np.float32)
            for chunk in self._utterance(prompt, est, cap, seed, cancelled):
                yield chunk
            if cancelled():
                return

    def _utterance(self, prompt, est, cap, seed, cancelled):
        torch, be, s = self.torch, self.be, self.cfg.sampling
        with torch.inference_mode():
            st, length = self._prefill(prompt, cap, seed, s)
            dec = _ChunkDecoder(self, be.decoder)
            pending, frame = [], 0
            trim = _Trim(self.samples_per_frame, est)
            want = self.first_frames
            done = False
            while not done:
                st.frame.fill_(frame)
                st.pos.fill_(length)
                if st.graph is not None:
                    st.graph.replay()
                else:
                    be._step(st, s)
                if bool(st.eos.item()):
                    done = True
                else:
                    pending.append(st.codes[0].to(torch.int64).cpu().numpy())
                    frame += 1
                    length += 1
                    done = frame >= cap
                if pending and (len(pending) >= want or done):
                    audio = dec.decode(np.stack(pending))
                    pending, want = [], self.chunk_frames
                    audio, stop = trim.feed(audio)
                    if len(audio):
                        yield audio
                    if stop or cancelled():
                        return

    def _prefill(self, prompt, cap, seed, s):
        """TorchBackend.generate's prefill for one prompt; returns the frame state
        and the prompt length (the next cache position)."""
        torch, be = self.torch, self.be
        T, dev, dt = be.talker, be.device, be.dtype
        P = len(prompt)
        S = max(self.cache_frames, int(((P + cap + 1 + 255) // 256) * 256))
        st = be._frame_state(1, S, s)
        t = lambda a: torch.from_numpy(np.asarray(a)).to(dev)  # noqa: E731
        ti, ci = t(prompt.text_ids.astype(np.int64))[None], t(prompt.codec_ids.astype(np.int64))[None]
        tm, cm = t(prompt.text_mask)[None], t(prompt.codec_mask)[None]
        x = be.text_embed(ti) * tm[..., None].to(dt) + be.codec_emb(ci) * cm[..., None].to(dt)
        mask = torch.tril(torch.ones(P, P, dtype=torch.bool, device=dev))[None, None]

        def kv_pre(i, k, v):
            st.K[i][:, :, :P] = k
            st.V[i][:, :, :P] = v
            return k, v

        cs = T.rope(torch.arange(P, device=dev)[None])
        for i in range(len(T.layers)):
            x = T.layer(i, x, cs, kv_pre, mask)
        st.h.copy_(self._rms(x, T.norm, T.eps)[:, P - 1])
        st.seen.zero_()
        st.seed.fill_(seed & 0xFFFFFFFF)
        return st, P


class _ChunkDecoder:
    """CodecDecoder.decode, one chunk at a time with its causal state kept."""

    def __init__(self, ls, decoder):
        self.ls, self.d = ls, decoder
        self.state = decoder.initial_state()
        self.start = 0

    def decode(self, codes):
        torch = self.ls.torch
        c = torch.from_numpy(np.clip(codes, 0, None)).to(self.d.device)
        tf32 = torch.backends.cudnn.allow_tf32
        torch.backends.cudnn.allow_tf32 = False  # exact fp32 in the codec head, as Libra does
        try:
            y, self.state = self.ls._decode_step(self.d.params, self.state, c[None],
                                                 *self.d.aux(self.start, len(c)), self.d.c)
        finally:
            torch.backends.cudnn.allow_tf32 = tf32
        self.start += len(c)
        return y[0].float().cpu().numpy()


class _Trim:
    """end_run_on, streamed: once speech has been heard, TRAILING_SILENCE_S of
    near-silent frames (not before MIN_FRACTION of the estimate) ends the
    utterance, keeping TAIL_KEEP_S after the last voiced frame. Silence is held
    back until speech resumes, so nothing is played that would be cut."""

    def __init__(self, spf, est_frames):
        self.spf, self.est = spf, est_frames
        self.thresh = 10 ** (SILENCE_DB / 10)
        self.voiced, self.frames = False, 0
        self.held = []           # silent frames not yet played
        self.need = int(round(TRAILING_SILENCE_S * 12.5))

    def feed(self, audio):
        out, stop = [], False
        for i in range(0, len(audio), self.spf):  # decoded chunks are whole frames
            f = audio[i:i + self.spf]
            self.frames += 1
            if float(np.mean(np.square(f, dtype=np.float64))) > self.thresh:
                self.voiced = True
                out += self.held + [f]
                self.held = []
            elif not self.voiced:
                out.append(f)
            else:
                self.held.append(f)
                if len(self.held) >= self.need and self.frames >= MIN_FRACTION * self.est:
                    keep = int(TAIL_KEEP_S * self.spf * 12.5)
                    out.append(np.concatenate(self.held)[:keep])
                    self.held, stop = [], True
                    break
        if not stop and self.held and len(self.held) * self.spf <= int(TAIL_KEEP_S * self.spf * 12.5):
            # short pauses play now; only a run that may become the trimmed tail waits
            out += self.held
            self.held = []
        return (np.concatenate(out) if out else np.zeros(0, np.float32)), stop
