"""
asr_node — hearing: Silero VAD + turn-1-mini end-of-turn + Parakeet ASR.

Audio arrives on `audio_frames` (int16[512] @ 16 kHz). Three threads, so no
stage can starve another (lloyd's "one stream, one clock, one thread"):

  * the ROS callback only enqueues frames on an *unbounded* queue — a bounded
    one that dropped would reintroduce the silent gaps this rework removes;
  * the hearing thread runs ``hearing.HearingPipeline`` (VAD with pre-roll, the
    streamed turn model, the hold) and publishes `vad/speech` edges at once;
  * the transcription thread runs Parakeet on each committed turn and publishes
    `asrresult` with timing fields for the agent's latency log.

Early transcription (`early_asr_ms`, 160; 0 = off): a turn cannot commit until
the speaker has been quiet for the VAD's 380 ms, and Parakeet used to start
only then. Now it starts on the audio so far once they have been quiet for
`early_asr_ms`; if the turn commits with that same speech (the usual case) the
transcript is already there, and `asrresult.reason` ends in "+early". If they
went on talking, the early transcript is thrown away.

Topics:
  `vad/speech` (Bool)    true at a speech onset, false when a segment closes.
                         The agent uses it for sustained-speech barge-in.
  `asrresult` (ASRResult) one committed turn: transcript + speech_end time,
                         durations, the turn score and the commit reason.

Speaker ID (speaker_id.py): `asrresult.speaker` per turn; services
`asr/enroll_speaker` (EnrollSpeaker), `asr/rename_speaker` (RenamePerson) and
`asr/list_speakers` (Trigger; JSON {name: utterances} in `message`). With
`voice_link_enabled`, an unrecognized turn of 2 s or more, said while
alfie_face's `faces` shows exactly one named face near the middle (and not
while Alfie was talking, per `speaking`), is offered to that person's voice.

Optional `capture_dir`: every committed turn is saved as a 16 kHz WAV plus a
JSON line, so misses can be replayed through the same pipeline
(`ros2 run alfie_asr replay <wav>`).
"""
import os
import sys

# Set ONNX Runtime options BEFORE importing any ONNX-related libraries
os.environ['ORT_DISABLE_AFFINITY'] = '1'  # Disable thread affinity
os.environ['OMP_NUM_THREADS'] = '4'  # Set number of OpenMP threads

# No HF_HUB_OFFLINE here: model_manager loads from ~/.alfie_asr/models and only
# touches HuggingFace for the one-time download when that directory is empty.

import json
import queue
import threading
import time
import wave
from pathlib import Path

import numpy as np
import onnxruntime as ort
import onnx_asr

from alfie_asr.model_manager import (ensure_models, ensure_speaker_model,
                                     ensure_turn_model, ModelNotAvailableError)

# IMPORTANT: Load the ASR model before anything that might initialise CUDA
# through PyTorch (cuBLAS handle conflict). Nothing below imports torch any more
# — the VAD runs through onnxruntime directly (hearing.SileroOnnx) — but the
# order is kept so a future import can't reintroduce the clash.
try:
    _asr_model_dir, _vad_model_path = ensure_models()
except ModelNotAvailableError as e:
    print(f"FATAL: {e}")
    sys.exit(1)
_turn_model_path = ensure_turn_model()
_speaker_model_path = ensure_speaker_model()

ort.set_default_logger_severity(3)
_sess_options = ort.SessionOptions()
_sess_options.intra_op_num_threads = 4
_sess_options.inter_op_num_threads = 1
_sess_options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
_sess_options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
# CPU only, no memory arena. The int8 model is dynamically quantized
# (DynamicQuantizeLinear / MatMulInteger / ConvInteger), which the CUDA EP can't
# run: with CUDA, onnxruntime splits the graph with 742 CPU<->GPU copies, and the
# CUDA context plus both arenas grew the node to ~9 GB over days of uptime.
# Measured on the Orin (2026-12-02, same clips): CPU is as fast for 1-6 s turns
# (1.2 s: 129 vs 153 ms, 4.7 s: ~380 ms both), slower only on rare long ones
# (30 s: 2.65 vs 2.09 s), and stays flat at ~1.0 GB. The arena would grow to the
# longest utterance and never shrink.
_sess_options.enable_cpu_mem_arena = False
_providers = ['CPUExecutionProvider']
_asr_model = onnx_asr.load_model(
    "istupakov/parakeet-tdt-0.6b-v2-onnx",
    path=str(_asr_model_dir),
    quantization="int8",
    sess_options=_sess_options,
    providers=_providers
)

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool
from alfie_msgs.msg import AudioFrame, ASRResult, Faces, Speaking
from alfie_msgs.srv import EnrollSpeaker, RenamePerson
from std_srvs.srv import Trigger

from alfie_asr.hearing import SAMPLE_RATE, build_pipeline
from alfie_asr.speaker_id import SpeakerID


class ASRNode(Node):
    def __init__(self):
        super().__init__('asr_node')

        # Log per-turn timing / turn commits at INFO (debugging); off = only what
        # was heard, enrolment, start-up, warnings and errors. Settable at runtime.
        self.verbose = bool(self.declare_parameter('verbose', False).value)
        self.add_on_set_parameters_callback(self._on_set_verbose)

        # --- parameters (lloyd's measured defaults; see hearing.py) ---
        vad_threshold = float(self.declare_parameter('vad_threshold', 0.45).value)
        # 0 = auto: 380 ms with the turn model, 500 ms without.
        min_silence_ms = int(self.declare_parameter('min_silence_ms', 0).value)
        speech_pad_ms = int(self.declare_parameter('speech_pad_ms', 220).value)
        min_utterance_ms = int(self.declare_parameter('min_utterance_ms', 250).value)
        max_utterance_ms = int(self.declare_parameter('max_utterance_ms', 30000).value)
        turn_enabled = bool(self.declare_parameter('turn_enabled', True).value)
        turn_path = self.declare_parameter(
            'turn_model_path', str(_turn_model_path or '')).value
        turn_threshold = float(self.declare_parameter('turn_threshold', 0.06).value)
        hold_timeout_ms = int(self.declare_parameter('hold_timeout_ms', 2200).value)
        hold_max_s = float(self.declare_parameter('hold_max_s', 12.0).value)
        early_asr_ms = int(self.declare_parameter('early_asr_ms', 160).value)
        capture_dir = self.declare_parameter('capture_dir', '').value
        # Speaker ID (speaker_id.py): CAM++ voiceprints on CPU, ~25 ms per turn.
        speaker_enabled = bool(self.declare_parameter('speaker_id_enabled', True).value)
        speaker_threshold = float(self.declare_parameter('speaker_threshold', 0.5).value)
        speaker_store = self.declare_parameter(
            'speaker_store', '~/.alfie_asr/voiceprints.json').value
        # Face-vouched voices (alfie_face): an unrecognized utterance said while
        # exactly one recognized face is in view, near the middle, is offered to
        # that person's voiceprint (SpeakerID.vouch has the rules).
        self.voice_link = bool(self.declare_parameter('voice_link_enabled', True).value)
        self.voice_link_center = float(
            self.declare_parameter('voice_link_center', 0.2).value)
        self._faces = (0.0, [])        # (monotonic, [(name, cx)]) latest frame
        self._speaking = False         # Alfie talking (its voice may leak in)
        self._speak_end = 0.0          # wall time Alfie last stopped talking

        self.pipeline = build_pipeline(
            _vad_model_path, turn_path if turn_enabled else None,
            vad_threshold=vad_threshold, min_silence_ms=min_silence_ms,
            speech_pad_ms=speech_pad_ms, min_utterance_ms=min_utterance_ms,
            max_utterance_ms=max_utterance_ms, turn_threshold=turn_threshold,
            hold_timeout_ms=hold_timeout_ms, hold_max_s=hold_max_s,
            early_ms=early_asr_ms, log=self.get_logger().warn)
        # Early transcription: the speech (start, end samples) the hearing
        # thread last offered, and the transcript made of it.
        self._early_token = None
        self._early_result = None   # (token, text, asr_s, speaker, score, spk_ms, emb)
        self.asr_model = _asr_model
        self._capture_dir = Path(capture_dir).expanduser() if capture_dir else None
        if self._capture_dir:
            self._capture_dir.mkdir(parents=True, exist_ok=True)

        self.speaker_id = None
        if speaker_enabled and _speaker_model_path is not None:
            try:
                self.speaker_id = SpeakerID(_speaker_model_path, speaker_store,
                                            threshold=speaker_threshold)
                self.create_service(EnrollSpeaker, 'asr/enroll_speaker',
                                    self._on_enroll)
                self.create_service(RenamePerson, 'asr/rename_speaker', self._on_rename)
                self.create_service(Trigger, 'asr/list_speakers', self._on_list)
                self._detail(
                    f'speaker ID on: {len(self.speaker_id.names())} voice(s) enrolled')
            except Exception as e:
                self.get_logger().error(f'speaker ID unavailable: {e}')

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher_ = self.create_publisher(ASRResult, 'asrresult', qos)
        self.vad_pub = self.create_publisher(Bool, 'vad/speech', qos)

        # (frame, wall arrival time). Unbounded on purpose: never drop audio.
        self._frames = queue.Queue()
        self._turns = queue.Queue()
        threading.Thread(target=self._hearing_loop, daemon=True).start()
        threading.Thread(target=self._asr_loop, daemon=True).start()

        self.create_subscription(AudioFrame, 'audio_frames', self.audio_callback, qos)
        if self.speaker_id is not None and self.voice_link:
            self.create_subscription(Faces, 'faces', self._on_faces, qos)
            self.create_subscription(Speaking, 'speaking', self._on_speaking, qos)

        seg = self.pipeline.segmenter
        self.get_logger().info(
            f'ASRNode initialized: vad thr {seg.threshold:.2f}, min silence '
            f'{seg._min_silence * 1000 // SAMPLE_RATE} ms, pad {speech_pad_ms} ms, '
            f'turn model {"on (thr %.2f)" % turn_threshold if self.pipeline.turn else "off"}, '
            f'early transcription {"at %d ms" % early_asr_ms if early_asr_ms > 0 else "off"}.')

    def _detail(self, msg: str) -> None:
        """Diagnostic messages: INFO when the verbose parameter is on, else DEBUG."""
        if self.verbose:
            self.get_logger().info(msg)
        else:
            self.get_logger().debug(msg)

    def _on_set_verbose(self, params):
        for p in params:
            if p.name == 'verbose':
                self.verbose = bool(p.value)
        return SetParametersResult(successful=True)

    def audio_callback(self, msg):
        # Audio is always processed (even while the robot speaks): the reSpeaker's
        # hardware AEC removes the robot's own voice, and the agent decides what
        # an utterance during speech means (barge-in, backchannel or echo).
        self._frames.put((np.frombuffer(msg.audioframe, dtype=np.int16).copy(),
                          time.time()))

    def _publish_vad(self, value):
        m = Bool()
        m.data = value
        self.vad_pub.publish(m)

    def _hearing_loop(self):
        while rclpy.ok():
            frame, arrived = self._frames.get()
            try:
                events = self.pipeline.feed(frame)
            except Exception as e:
                self.get_logger().error(f'hearing pipeline failed: {e}')
                continue
            # `arrived` is the wall time of the newest audio; events refer back
            # into it by sample count.
            backlog = self._frames.qsize()
            if backlog > 30:  # ~1 s behind real time
                self.get_logger().warn(f'hearing is {backlog} frames behind',
                                       throttle_duration_sec=5.0)
            for ev in events:
                if ev.kind == 'speech_start':
                    self._early_token = None
                    self._publish_vad(True)
                elif ev.kind == 'speech_end':
                    self._publish_vad(False)
                elif ev.kind == 'resume':
                    self._early_token = None    # they went on: that transcript is stale
                elif ev.kind == 'early':
                    self._early_token = (ev.start_sample, ev.end_sample)
                    self._turns.put((ev, None))
                elif ev.kind == 'turn':
                    speech_end = arrived - ev.lag_samples / SAMPLE_RATE
                    self._detail(
                        f'turn committed: {ev.audio.size / SAMPLE_RATE:.2f}s '
                        f'({ev.reason}, p={ev.turn_prob:.3f})')
                    self._turns.put((ev, speech_end))

    def _recognize(self, audio):
        """Transcribe and identify: (text, asr_s, speaker, score, spk_ms, embedding)."""
        t0 = time.monotonic()
        text = str(self.asr_model.recognize(audio, sample_rate=SAMPLE_RATE))
        asr_s = time.monotonic() - t0
        speaker, score, spk_ms, emb = '', 0.0, 0.0, None
        if self.speaker_id is not None:
            t1 = time.monotonic()
            try:
                speaker, score = self.speaker_id.identify(audio)
                emb = self.speaker_id.last_embedding
            except Exception as e:
                self.get_logger().warn(f'speaker ID failed: {e}',
                                       throttle_duration_sec=30.0)
            spk_ms = (time.monotonic() - t1) * 1000
        return text, asr_s, speaker, score, spk_ms, emb

    def _asr_loop(self):
        while rclpy.ok():
            ev, speech_end = self._turns.get()
            if ev.audio is None or ev.audio.size == 0:
                continue
            token = (ev.start_sample, ev.end_sample)
            if ev.kind == 'early':
                # Skip it if the speaker has gone on since (or it already closed).
                if token != self._early_token:
                    continue
                try:
                    self._early_result = (token,) + self._recognize(ev.audio)
                except Exception as e:
                    self.get_logger().warn(f'early transcription failed: {e}',
                                           throttle_duration_sec=30.0)
                continue
            early, self._early_result = self._early_result, None
            used_early = early is not None and early[0] == token
            try:
                text, asr_s, speaker, score, spk_ms, emb = (
                    early[1:] if used_early else self._recognize(ev.audio))
            except Exception as e:
                self.get_logger().error(f'transcription failed: {e}')
                continue
            if used_early and self.speaker_id is not None:
                self.speaker_id.last_embedding = emb    # for _maybe_vouch
            msg = ASRResult()
            msg.asrresult = text
            msg.speech_end = float(speech_end)
            msg.duration = float(ev.audio.size / SAMPLE_RATE)
            msg.asr_seconds = float(asr_s)
            msg.turn_prob = float(ev.turn_prob)
            msg.reason = ev.reason + ('+early' if used_early else '')
            msg.speaker = speaker
            msg.speaker_score = float(score)
            if not speaker and spk_ms:
                self._maybe_vouch(msg.duration, float(speech_end))
            self.publisher_.publish(msg)
            who = f' [{speaker or "?"} {score:.2f}, {spk_ms:.0f} ms]' if spk_ms else ''
            if self.verbose:
                self.get_logger().info(
                    f'[asr] {msg.duration:.2f}s audio in {asr_s * 1000:.0f} ms'
                    f'{" (early)" if used_early else ""}: {text!r}{who}')
            else:
                self.get_logger().info(f'heard: {text!r}' + (f' ({speaker})' if speaker else ''))
            if self._capture_dir:
                self._capture(ev, msg)

    def _on_enroll(self, req, resp):
        if req.forget:
            resp.ok, resp.message = self.speaker_id.forget(req.name)
        else:
            resp.ok, resp.message = self.speaker_id.enroll(req.name)
        self.get_logger().info(f'enroll_speaker({req.name!r}, forget={req.forget}): '
                               f'{resp.message}')
        return resp

    def _on_faces(self, msg):
        self._faces = (time.monotonic(), [
            (f.name, (f.x0 + f.x1) / 2.0) for f in msg.faces])

    def _on_speaking(self, msg):
        if self._speaking and not msg.is_speaking:
            self._speak_end = time.time()
        self._speaking = bool(msg.is_speaking)

    def _maybe_vouch(self, duration, speech_end):
        """Offer an unrecognized utterance to the one known face in view."""
        if not self.voice_link or self.speaker_id is None:
            return
        # Alfie's own voice can leak past the AEC: nothing said while it talked
        # (or within 1 s after) may become anyone's voice.
        start = speech_end - duration
        if self._speaking or self._speak_end > start - 1.0:
            return
        t, faces = self._faces
        if time.monotonic() - t > 1.0 or len(faces) != 1:
            return
        name, cx = faces[0]
        if not name or abs(cx - 0.5) > self.voice_link_center:
            return
        note = self.speaker_id.vouch(name, self.speaker_id.last_embedding, duration)
        if note:
            self.get_logger().info(note)

    def _on_rename(self, req, resp):
        resp.ok, resp.message = self.speaker_id.rename(req.old_name, req.new_name)
        self.get_logger().info(
            f'rename_speaker({req.old_name!r} -> {req.new_name!r}): {resp.message}')
        return resp

    def _on_list(self, _req, resp):
        resp.success = True
        resp.message = json.dumps(self.speaker_id.counts())
        return resp

    def _capture(self, ev, msg):
        stamp = time.strftime('%Y%m%d_%H%M%S') + f'_{int(time.time() * 1000) % 1000:03d}'
        try:
            pcm = np.clip(ev.audio * 32768.0, -32768, 32767).astype(np.int16)
            with wave.open(str(self._capture_dir / f'{stamp}.wav'), 'wb') as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(SAMPLE_RATE)
                w.writeframes(pcm.tobytes())
            with open(self._capture_dir / 'turns.jsonl', 'a') as f:
                f.write(json.dumps({'wav': f'{stamp}.wav', 'text': msg.asrresult,
                                    'reason': msg.reason.replace('+early', ''),
                                    'turn_prob': msg.turn_prob,
                                    'asr_seconds': msg.asr_seconds}) + '\n')
        except Exception as e:
            self.get_logger().warn(f'capture failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ASRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
