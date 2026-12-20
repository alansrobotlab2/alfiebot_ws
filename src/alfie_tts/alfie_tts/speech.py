"""
tts_node — speech out of Alfie's speaker, one reply streamed as clauses.

Voice: Libra TTS (0.3B, GPU, ``libra_voice``, default sam), streamed so a clause
starts playing ~0.15 s after it arrives (libra_stream.py). The Libra code is
vendored (alfie_tts/libra_tts); PyTorch lives in the package's venv
(~/.alfie_tts/venv, built by `ros2 run alfie_tts setup_venv`) and the weights are
fetched on the first start (model_manager.py). Started under any other python,
the node re-executes itself with the venv's interpreter (``main``), so plain
`ros2 run` and a respawn under an old launch both work.

Per request: ``style`` (SpeechRequest.style, "excited" or "calm slow"; '' = the
node's ``libra_style``) and inline sound tags in the text (<laugh>, <sigh>, ...).
Tags Libra was not trained on are dropped rather than read out, and tags never
appear on ``tts/spoken``.

Libra's voice is reshaped on the way out by sox (``tempo -s`` = WSOLA time
stretch tuned for speech, then ``pitch``): ``libra_tempo`` 1.10 and
``libra_pitch`` +0.5 semitone make Sam a little quicker and younger for a small
robot. One sox process per clause, fed chunk by chunk (~3 ms added).

The agent publishes a reply as a run of `speechrequest`s while the model is
still writing it: each carries one clause, its `turn_id`, and
`more_follows=true`; an empty request with `more_follows=false` ends the reply.
(A request with `more_follows=false` and text — the old one-shot form — is a
whole reply on its own.)

Two threads, so a clause is synthesised while the previous one plays and the
voice never has dead air between clauses (lloyd's "clauses play back to back"):

  * the synth thread turns queued requests into audio;
  * the play thread keeps ONE output stream open for the whole reply, writing
    silence while it waits for the next clause or while paused, so `speaking`
    stays high from the first clause to the last instead of flickering between
    them (which re-opened the agent's follow-up window mid-reply).

Control:
  `tts/pause` (Bool)  true pauses at once, false resumes from the same sample —
                      the agent's barge-in "pause, then decide".
  `tts/stop` (Empty)  and `barge_in` (Empty): stop now, drop everything queued,
                      and ignore late clauses from any turn up to the newest one
                      seen (a generation counter, so nothing from before the
                      stop is ever spoken).
Out:
  `speaking` (Speaking), `tts/level` (RMS per ~24 ms window for the LED pulse),
  `tts/spoken` (String) each clause once its audio has been written out, so the
  agent can tell the next turn what the listener actually heard;
  `tts/clause_start` (String, JSON {"text"}) as each clause starts playing,
  for the gesture node to time reply gestures by.
"""
import collections
import json
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time

import numpy as np
import sounddevice as sd

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, Empty, Float32, String
from alfie_msgs.msg import SpeechRequest
from alfie_msgs.msg import Speaking

# Default of the `speaker` parameter: a substring (case-insensitive) of the name
# of the PulseAudio sink all sound goes to. Match by name (the sink name carries
# a unit-specific serial and the ALSA card index is not stable across replugs).
#
# A USB speaker stands in since 2026-12-16 (this one since 2026-12-19): the reSpeaker's
# speaker amp died. Set this back to 'respeaker' once the board is replaced: its AEC only
# cancels what is played through the board itself, so with any other speaker the
# mics hear Alfie's own voice.
SPEAKER_DEFAULT = 'usb-jieli_technology'
# Default of the `speaker_volume` parameter: the sink volume (%) that a request
# at volume 100 plays at. 70 suits the Jieli USB speaker (software volume, see
# config/51-alfie-speaker.lua); the reSpeaker needs 100.
SPEAKER_VOLUME_DEFAULT = 70

# PortAudio device to play through, in order of preference. We must open the
# sound server explicitly: ALSA's `default` on this Jetson is the Tegra APE
# card, so an unqualified stream bypasses PipeWire entirely and the audio is
# silently discarded regardless of which sink pactl has made default.
OUTPUT_DEVICE_PREFERENCE = ('pipewire', 'pulse')

# Audio is written in small windows with an RMS level published per window on
# `tts/level`, paced to playback by the blocking stream write. ~24 ms at the
# ~21 kHz output rate.
LEVEL_WINDOW_SAMPLES = 512
# Silence written per loop while waiting for the next clause or while paused.
IDLE_WRITE_S = 0.02
# While waiting for audio, silence is written only once the stream holds less
# than this much still to play. Writing it any earlier puts the silence behind
# speech already buffered: every chunk that came a little late cut a gap into
# the middle of a word, which made the first seconds of each reply stutter,
# before the synth had a lead over playback.
IDLE_MARGIN_S = 0.04
# A clause starts playing only once this much of it is queued (counting what the
# stream still holds of the clause before), or all of it is: the first chunk is
# short (3 codec frames, ~85 ms once sox's tempo has kept its lookahead) and the
# next comes ~0.25 s later at Libra's ~2x real time on the shared GPU, so
# starting at once played a syllable and then a gap. Costs ~0.15 s of latency.
PREBUFFER_S = 0.3
# ...but a synth slower than that never holds a clause back longer than this.
PREBUFFER_MAX_WAIT_S = 1.0
# Appended to the end of every reply (not every clause) so the last syllable is
# never the audio sitting in a buffer that gets cut (lloyd's tail_silence_ms).
TAIL_SILENCE_S = 0.25
# A reply whose end marker never arrives (agent crashed mid-turn) is closed
# after this long with nothing to say.
MORE_FOLLOWS_TIMEOUT_S = 30.0
# A pause the agent never resolves (it died mid-decision) resumes on its own.
MAX_PAUSE_S = 15.0
# How often to check that the speaker is still the default sink.
SINK_CHECK_S = 2.0
# After the stop button mutes us, requests are still taken for this long: the
# "E-stop engaged" announcement the press itself causes gets said, then quiet.
MUTE_GRACE_S = 2.0
# PipeWire can fail to create the speaker's sink at all, leaving the card listed
# but with no sink (seen with the reSpeaker): at boot its open of the playback
# PCM races another process probing the device ("playback open failed: Device or
# resource busy") and is never retried. Once the sink has been missing this
# long with the card present, cycle the card's profile (off -> output) to make
# PipeWire build it again; retry no more often than SINK_REVIVE_RETRY_S.
SINK_REVIVE_AFTER_S = 6.0
SINK_REVIVE_RETRY_S = 30.0
SPEAKER_OUTPUT_PROFILE = 'output:analog-stereo'


TAG = re.compile(r"<[^<>]{1,40}>")


def without_tags(text):
    """Text as heard: sound tags removed, spaces tidied."""
    return re.sub(r"\s+", " ", TAG.sub(" ", text)).strip()


class AlfieTTS(Node):
    def __init__(self):

        super().__init__('alfie_speech')

        # '' = ~/.alfie_tts/models/libra-tts, downloaded on the first start
        self.libra_model_dir = self.declare_parameter('libra_model_dir', '').value
        self.libra_voice = self.declare_parameter('libra_voice', 'sam').value
        self.libra_style = self.declare_parameter('libra_style', '').value or None
        self.libra_tempo = float(self.declare_parameter('libra_tempo', 1.10).value)
        self.libra_pitch = float(self.declare_parameter('libra_pitch', 0.5).value)  # semitones
        self.speaker = self.declare_parameter('speaker', SPEAKER_DEFAULT).value.lower()
        self.speaker_volume = int(
            self.declare_parameter('speaker_volume', SPEAKER_VOLUME_DEFAULT).value)
        self._fx_cmd = None
        self.libra = None
        self.latency = 0.15
        self.speaking = False

        # Generation counter: bumped by a stop; queued work from an older
        # generation is dropped wherever it is found.
        self._gen = 0
        self._dropped_through = 0   # ignore requests with turn_id <= this
        self._max_turn_seen = 0
        self._paused = False
        self._pause_time = 0.0
        self._requests = queue.Queue()
        self._audio = queue.Queue()
        # audio items the prebuffer took ahead (play thread only; a stop's new
        # generation makes them stale like anything else queued)
        self._pending = collections.deque()
        self._volume = None
        self._play_end = 0.0        # when the audio written so far ends (monotonic)
        self._gaps, self._gap_s = 0, 0.0

        # Resolve and select the speaker's sink as the default PulseAudio sink.
        # (PulseAudio resamples our 24 kHz synthesis to the sink's rate.)
        # The sink can be missing at startup (PipeWire hasn't registered it yet,
        # or the device is mid re-enumeration), and when it drops off USB
        # and comes back it re-registers under a new name while WirePlumber
        # falls back to the Jetson's analog output (the LEDs still pulse, but
        # nothing is heard). So keep checking and re-select it whenever it
        # isn't the default.
        self.output_sink = None
        self._sink_lost_since = time.monotonic()
        self._last_revive = 0.0
        self._sink_lost = not self._select_speaker_sink()
        if self._sink_lost:
            self.get_logger().error(
                f"No PulseAudio sink matches speaker '{self.speaker}'; TTS has no output "
                f"device. Retrying every {SINK_CHECK_S:g}s; check that it is plugged in.")
        self.create_timer(SINK_CHECK_S, self._check_sink)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        # Which PortAudio device to hand to sounddevice (see
        # OUTPUT_DEVICE_PREFERENCE). Resolved once; the index is stable for the
        # life of the process.
        self.output_device = self._resolve_output_device()

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)

        self.speaking_pub = self.create_publisher(Speaking, 'speaking', best_effort)
        # Live speech amplitude (RMS 0..1) for the speaking-state LED pulse.
        self.level_pub = self.create_publisher(Float32, 'tts/level', best_effort)
        self.spoken_pub = self.create_publisher(String, 'tts/spoken', reliable)
        # The moment each clause's audio starts (JSON {"text": heard}): the
        # gesture node times the agent's <g:...> reply gestures by it.
        self.clause_start_pub = self.create_publisher(String, 'tts/clause_start', reliable)

        self._load_libra()

        # Callbacks only enqueue or flip flags; the blocking work lives on the two
        # threads below. Speech requests get their own mutually exclusive group so
        # they are queued strictly in arrival order (a reentrant group let the
        # end-of-reply marker overtake the clause before it), and control gets
        # another so a stop is never stuck behind a request.
        speech_group = MutuallyExclusiveCallbackGroup()
        control_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(SpeechRequest, 'speechrequest',
                                 self.speech_request_callback, reliable,
                                 callback_group=speech_group)
        self.create_subscription(Empty, 'barge_in', self.stop_callback, best_effort,
                                 callback_group=control_group)
        self.create_subscription(Empty, 'tts/stop', self.stop_callback, reliable,
                                 callback_group=control_group)
        self.create_subscription(Bool, 'tts/pause', self.pause_callback, reliable,
                                 callback_group=control_group)
        # Alfie's stop button (the reSpeaker's mute button; respeaker_control,
        # latched): while a press holds the stop, the speaker stays quiet too.
        self._muted = False
        self._mute_time = 0.0
        self.create_subscription(
            Bool, 'respeaker/stop_button', self.mute_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=control_group)

        threading.Thread(target=self._synth_loop, daemon=True).start()
        threading.Thread(target=self._play_loop, daemon=True).start()

        # Publish initial state (not speaking)
        self.publish_speaking(False)

    def _load_libra(self):
        from alfie_tts.libra_stream import LibraStream
        from alfie_tts.model_manager import ensure_model
        t = time.monotonic()
        model = ensure_model(self.libra_model_dir or None, log=self.get_logger().info)
        self.libra = LibraStream(str(model), voice=self.libra_voice,
                                 style=self.libra_style)
        self.libra.warm_up()
        self.out_rate = self.libra.sample_rate
        self._fx_cmd = self._sox_command(self.out_rate)
        self.get_logger().info(
            f"Libra TTS ready: voice {self.libra_voice}, style {self.libra_style or '-'}, "
            f"{self.out_rate} Hz ({time.monotonic() - t:.1f} s to load and warm up)")

    def _sox_command(self, rate):
        """sox pipeline for libra_tempo / libra_pitch, or None when both are neutral
        (or sox is missing)."""
        fx = []
        if abs(self.libra_tempo - 1.0) > 1e-3:
            fx += ['tempo', '-s', f'{self.libra_tempo:g}']
        if abs(self.libra_pitch) > 1e-3:
            fx += ['pitch', f'{self.libra_pitch * 100:g}']
        if not fx:
            return None
        if shutil.which('sox') is None:
            self.get_logger().error("sox not found: libra_tempo / libra_pitch ignored")
            return None
        raw = ['-t', 'raw', '-r', str(rate), '-e', 'signed', '-b', '16', '-c', '1', '-']
        self.get_logger().info(f"Voice effects: {' '.join(fx)}")
        return ['sox', '--buffer', '1024', '-q'] + raw + raw + fx

    def _select_speaker_sink(self):
        """Find the speaker's sink and make it the default. Returns True if found."""
        sink = self._resolve_speaker_sink()
        if not sink:
            return False
        self.output_sink = sink
        self._volume = None   # force set_volume to reach the new sink
        self.set_volume(100)  # now, not at the next reply: beeps play here too
        try:
            subprocess.run(["pactl", "set-default-sink", sink], check=True)
            self.get_logger().info(f"Set default sink to {sink}")
        except Exception as e:
            self.get_logger().warn(f"Failed to set default sink: {e}")
        return True

    def _check_sink(self):
        try:
            default = subprocess.run(
                ["pactl", "get-default-sink"],
                check=True, capture_output=True, text=True).stdout.strip()
        except Exception:
            default = ""
        if self.speaker in default.lower():
            if default != self.output_sink:
                self.output_sink = default
                self._volume = None   # re-apply volume to the re-registered sink
                self.set_volume(100)
            return
        if self._select_speaker_sink():
            self.get_logger().info("Speaker sink re-selected; TTS output restored.")
            self._sink_lost = False
            return
        now = time.monotonic()
        if not self._sink_lost:
            self.get_logger().warn(
                "Speaker sink gone (default is now "
                f"{default or 'unknown'}); waiting for it to come back.")
            self._sink_lost = True
            self._sink_lost_since = now
        if (now - self._sink_lost_since >= SINK_REVIVE_AFTER_S
                and now - self._last_revive >= SINK_REVIVE_RETRY_S):
            self._last_revive = now
            self._revive_speaker_sink()

    def _revive_speaker_sink(self):
        """Cycle the speaker card's profile so PipeWire rebuilds a sink it
        failed to create. Returns True if a card was found and cycled."""
        try:
            out = subprocess.run(
                ["pactl", "list", "cards", "short"],
                check=True, capture_output=True, text=True).stdout
        except Exception as e:
            self.get_logger().warn(f"Could not list PulseAudio cards: {e}")
            return False
        card = None
        for line in out.splitlines():
            fields = line.split('\t')
            if len(fields) > 1 and self.speaker in fields[1].lower():
                card = fields[1]
                break
        if card is None:
            return False   # speaker is off USB; nothing to revive until it returns
        self.get_logger().warn(
            f"Speaker card {card} has no sink; cycling its profile to rebuild it.")
        try:
            subprocess.run(["pactl", "set-card-profile", card, "off"],
                           check=True, capture_output=True, text=True)
            time.sleep(0.5)
            subprocess.run(["pactl", "set-card-profile", card, SPEAKER_OUTPUT_PROFILE],
                           check=True, capture_output=True, text=True)
        except Exception as e:
            self.get_logger().warn(f"Profile cycle on {card} failed: {e}")
            return False
        return True

    def _resolve_speaker_sink(self):
        """Return the PulseAudio sink name for the speaker, or None."""
        try:
            out = subprocess.run(
                ["pactl", "list", "sinks", "short"],
                check=True, capture_output=True, text=True).stdout
        except Exception as e:
            self.get_logger().warn(f"Could not list PulseAudio sinks: {e}")
            return None
        for line in out.splitlines():
            name = line.split('\t')[1] if '\t' in line else line
            if self.speaker in name.lower():
                return name
        return None

    def _resolve_output_device(self):
        """Return the PortAudio index of the sound server, or None for default."""
        try:
            devices = sd.query_devices()
        except Exception as e:
            self.get_logger().warn(f"Could not query audio devices: {e}")
            return None
        for want in OUTPUT_DEVICE_PREFERENCE:
            for index, dev in enumerate(devices):
                if dev['max_output_channels'] > 0 and dev['name'].lower() == want:
                    self.get_logger().info(f"Using output device '{dev['name']}' (index {index})")
                    return index
        self.get_logger().warn(
            "No PipeWire/PulseAudio output device found; falling back to the "
            "ALSA default, which may not reach the speaker.")
        return None

    def publish_speaking(self, is_speaking):
        msg = Speaking()
        msg.is_speaking = is_speaking
        self.speaking = is_speaking
        self.speaking_pub.publish(msg)

    def publish_level(self, level):
        msg = Float32()
        msg.data = float(level)
        self.level_pub.publish(msg)

    def _on_set_parameters(self, params):
        for p in params:
            if p.name == 'speaker_volume':
                if not 0 <= p.value <= 100:
                    return SetParametersResult(successful=False, reason='0 to 100')
                self.speaker_volume = int(p.value)
                self._volume = None
                self.set_volume(100)
                self.get_logger().info(f'speaker volume -> {self.speaker_volume}%')
        return SetParametersResult(successful=True)

    def set_volume(self, volume):
        # A pactl subprocess per utterance was measurable latency; only call it
        # when the requested volume actually changes.
        if not self.output_sink or volume == self._volume:
            return
        try:
            subprocess.run(
                ["pactl", "set-sink-volume", self.output_sink,
                 f"{round(volume * self.speaker_volume / 100)}%"],
                check=True)
            self._volume = volume
        except Exception as e:
            self.get_logger().warn(f"Failed to set sink volume: {e}")

    # --- callbacks (never block) ---

    def speech_request_callback(self, msg):
        if self._muted and time.monotonic() - self._mute_time > MUTE_GRACE_S:
            return  # the stop button is pressed: nothing is said until it is released
        if msg.turn_id and msg.turn_id <= self._dropped_through:
            return  # a clause of a turn that was stopped
        self._max_turn_seen = max(self._max_turn_seen, msg.turn_id)
        if msg.text:
            self.get_logger().info(f"Speech request [{msg.turn_id}]: {msg.text}")
        self._requests.put((self._gen, msg.text, msg.turn_id, msg.more_follows, msg.volume,
                            msg.style))

    def stop_callback(self, msg):
        # User started talking over the robot, or the agent superseded the
        # reply: stop now and forget everything queued.
        self._gen += 1
        self._dropped_through = max(self._dropped_through, self._max_turn_seen)
        self._paused = False
        for q in (self._requests, self._audio):
            try:
                while True:
                    q.get_nowait()
            except queue.Empty:
                pass
        if self.speaking:
            self.get_logger().info("Stop received; interrupting speech.")
        # Don't touch the stream here: abort() from this thread while the play
        # thread is blocked in write() wedges that write forever on PipeWire's
        # ALSA plugin (no audio, `speaking` stuck high). The play thread sees the
        # new generation within one LEVEL_WINDOW_SAMPLES write (~24 ms) and
        # aborts the stream itself.

    def mute_callback(self, msg):
        muted = bool(msg.data)
        if muted == self._muted:
            return
        self._muted = muted
        if muted:
            self._mute_time = time.monotonic()
            self.stop_callback(msg)     # cut what is playing or queued
        self.get_logger().info("Muted by the stop button." if muted else "Unmuted.")

    def pause_callback(self, msg):
        if bool(msg.data) != self._paused:
            self._paused = bool(msg.data)
            self._pause_time = time.monotonic()
            self.get_logger().info("Paused." if self._paused else "Resumed.")

    def _is_paused(self):
        if self._paused and time.monotonic() - self._pause_time > MAX_PAUSE_S:
            self.get_logger().warn("Pause never resolved; resuming.")
            self._paused = False
        return self._paused

    # --- synthesis thread ---

    def _synth_loop(self):
        while rclpy.ok():
            gen, text, turn_id, more, volume, style = self._requests.get()
            if gen != self._gen:
                continue
            if not text.strip():
                self._audio.put((gen, text, None, more, volume, True))  # end-of-reply marker
                continue
            try:
                self._synth_libra(gen, text, more, volume, style)
            except Exception as e:
                self.get_logger().error(f"Synthesis failed: {e}")

    def _style(self, request_style):
        """(style, pace) for a request: its own if Libra knows it, else the default."""
        words = (request_style or '').lower().replace(',', ' ').split()
        if not words:
            return None, None
        pace = words.pop() if words[-1] in ('slow', 'fast') else None
        style = ' '.join(words) or self.libra_style or 'calm'
        if style not in self.libra.styles:
            self.get_logger().warn(f"unknown style {request_style!r}; using the normal voice")
            return None, None
        return style, pace

    def _clean_tags(self, text):
        """Keep the sound tags Libra was trained on; drop any other <...>."""
        known = set(self.libra.tags)
        return re.sub(r"\s+", " ", TAG.sub(lambda m: m.group(0) if m.group(0) in known else " ",
                                           text)).strip()

    def _synth_libra(self, gen, text, more, volume, request_style=''):
        """Queue each chunk the moment it is made (more=True keeps the stream open
        between chunks), then an empty `final` item carrying the request's `more`:
        the clause is published on tts/spoken once that is reached. With voice
        effects the chunks go through one sox process and are queued as sox
        returns them."""
        def put(pcm):
            if len(pcm) and gen == self._gen:
                self._audio.put((gen, heard, pcm, True, volume, False))

        style, pace = self._style(request_style)
        speak = self._clean_tags(text)
        heard = without_tags(text)
        if not re.search(r"\w", without_tags(speak)) and not TAG.search(speak):
            self._audio.put((gen, heard, np.zeros(0, np.int16), more, volume, True))
            return
        chunks = self.libra.stream(speak, cancelled=lambda: gen != self._gen,
                                   style=style, pace=pace)
        to_pcm = lambda c: (np.clip(c, -1.0, 1.0) * 32767).astype(np.int16)  # noqa: E731
        if self._fx_cmd is None:
            for chunk in chunks:
                put(to_pcm(chunk))
        else:
            proc = subprocess.Popen(self._fx_cmd, stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, bufsize=0)

            def read():
                carry = b''
                while True:
                    data = os.read(proc.stdout.fileno(), 8192)
                    if not data:
                        return
                    data, carry = carry + data, b''
                    if len(data) % 2:
                        data, carry = data[:-1], data[-1:]
                    put(np.frombuffer(data, np.int16))

            reader = threading.Thread(target=read, daemon=True)
            reader.start()
            try:
                for chunk in chunks:
                    if gen != self._gen:
                        break
                    proc.stdin.write(to_pcm(chunk).tobytes())
                proc.stdin.close()      # flush sox's tail
                reader.join(timeout=5.0)
            finally:
                if proc.poll() is None:
                    proc.kill()
                proc.wait()
        if gen == self._gen:
            self._audio.put((gen, heard, np.zeros(0, np.int16), more, volume, True))

    # --- playback thread ---

    def _open_stream(self):
        stream = sd.RawOutputStream(
            samplerate=self.out_rate, channels=1, dtype='int16',
            latency=self.latency, device=self.output_device)
        stream.start()
        self._play_end = time.monotonic()
        self._gaps, self._gap_s = 0, 0.0
        return stream

    def _write(self, stream, data):
        """stream.write, keeping track of when what has been written ends."""
        t = time.monotonic()
        stream.write(data)
        self._play_end = max(self._play_end, t) + len(data) / 2 / self.out_rate

    def _ahead(self):
        """Seconds of written audio not yet played (an estimate)."""
        return self._play_end - time.monotonic()

    def _write_idle(self, stream, idle, gap):
        """Write silence if the stream is about to run dry; `gap` = in the
        middle of a clause, so the silence is a stutter (counted)."""
        if self._ahead() > IDLE_MARGIN_S:
            return
        if gap:
            self._gaps += 1
            self._gap_s += IDLE_WRITE_S
        self._write(stream, idle)

    def _next_audio(self, timeout):
        if self._pending:
            return self._pending.popleft()
        return self._audio.get(timeout=timeout)

    def _prebuffer(self, stream, item, idle):
        """Hold a clause's first chunk until PREBUFFER_S of the clause is queued
        (counting what the stream still has to play) or the clause has ended,
        keeping the stream fed with silence meanwhile."""
        gen = item[0]
        have = len(item[2]) / self.out_rate
        for p in self._pending:
            if p[2] is None or p[5]:
                return
            have += len(p[2]) / self.out_rate
        deadline = time.monotonic() + PREBUFFER_MAX_WAIT_S
        while (have + max(self._ahead(), 0.0) < PREBUFFER_S
               and time.monotonic() < deadline and gen == self._gen):
            try:
                nxt = self._audio.get(timeout=0.01)
            except queue.Empty:
                try:
                    self._write_idle(stream, idle, False)
                except Exception:
                    return   # the stream failed; the clause's own write reports it
                continue
            self._pending.append(nxt)
            if nxt[2] is None or nxt[5]:
                return   # the clause (or the reply) is complete
            have += len(nxt[2]) / self.out_rate

    def _close_stream(self, stream, drain):
        if self._gaps:
            self.get_logger().warn(
                f"Synthesis fell behind playback: {self._gaps} gaps, "
                f"{self._gap_s * 1000:.0f} ms of silence mid-clause.")
            self._gaps, self._gap_s = 0, 0.0
        try:
            if drain:
                stream.write(np.zeros(int(self.out_rate * TAIL_SILENCE_S), np.int16).tobytes())
                stream.stop()   # waits for queued audio to actually play
            else:
                stream.abort()
            stream.close()
        except Exception:
            pass

    def _play_loop(self):
        idle = np.zeros(int(self.out_rate * IDLE_WRITE_S), np.int16).tobytes()
        stream = None
        gen = self._gen
        expecting_more = False
        more_deadline = 0.0
        clause_open = False   # a clause's first chunk has been played
        while rclpy.ok():
            if stream is not None and gen != self._gen:
                # Stopped mid-reply.
                self._close_stream(stream, drain=False)
                stream, expecting_more = None, False
                self.publish_level(0.0)
                self.publish_speaking(False)
            try:
                item = self._next_audio(IDLE_WRITE_S if stream else 0.2)
            except queue.Empty:
                if stream is None:
                    continue
                waiting = expecting_more and time.monotonic() < more_deadline
                if self._is_paused() or waiting or not self._requests.empty():
                    try:
                        # hold the stream (and `speaking`) open
                        self._write_idle(stream, idle, clause_open and not self._is_paused())
                    except Exception:
                        pass
                    continue
                # Reply finished: let the tail play out, then drop `speaking`.
                self._close_stream(stream, drain=True)
                stream = None
                self.publish_level(0.0)
                self.publish_speaking(False)
                continue

            item_gen, text, audio, more, volume, final = item
            if item_gen != self._gen:
                continue
            if item_gen != gen:
                clause_open = False
            gen = item_gen
            expecting_more = more
            more_deadline = time.monotonic() + MORE_FOLLOWS_TIMEOUT_S
            if audio is None:
                continue  # end-of-reply marker
            if stream is None and not len(audio):
                continue  # a clause's done marker after a stop: nothing to open for
            if stream is None:
                self.set_volume(volume)
                try:
                    stream = self._open_stream()
                except Exception as e:
                    self.get_logger().error(f"Could not open output stream: {e}")
                    continue
                self.publish_speaking(True)
            if len(audio) and not clause_open:
                self._prebuffer(stream, item, idle)
                if gen != self._gen:
                    continue
                clause_open = True
                self.clause_start_pub.publish(String(data=json.dumps({'text': text})))
            if final:
                clause_open = False
            if self._play_clause(stream, audio, gen) and final:
                m = String()
                m.data = text
                self.spoken_pub.publish(m)

    def _play_clause(self, stream, audio, gen):
        """Write one clause; True if it played to the end (not stopped)."""
        idle = np.zeros(int(self.out_rate * IDLE_WRITE_S), np.int16).tobytes()
        i = 0
        while i < len(audio):
            if gen != self._gen:
                return False
            if self._is_paused():
                # Hold position; silence keeps the stream (and AEC reference) live.
                try:
                    self._write_idle(stream, idle, False)
                    time.sleep(0.005)
                except Exception:
                    return False
                continue
            win = audio[i:i + LEVEL_WINDOW_SAMPLES]
            i += LEVEL_WINDOW_SAMPLES
            rms = float(np.sqrt(np.mean(np.square(win.astype(np.float32))))) / 32768.0
            self.publish_level(rms)
            try:
                self._write(stream, win.tobytes())
            except Exception as e:
                # A stop's abort() unblocks write() with an error; that's expected.
                if gen == self._gen:
                    self.get_logger().error(f"Playback error: {e}")
                return False
        return gen == self._gen


def _ensure_venv_python():
    """Re-exec under the package's venv unless already running on it (started by
    system python, or respawned under a launch that predates the switch). Checked
    by prefix, not by `import torch`: ~/.local may hold some other PyTorch."""
    from alfie_tts.model_manager import venv_python
    py = str(venv_python())
    venv = os.path.realpath(os.path.dirname(os.path.dirname(py)))
    if os.path.realpath(sys.prefix) == venv:
        return
    if os.environ.get('ALFIE_TTS_REEXEC') or not os.path.exists(py):
        raise SystemExit(f"PyTorch is not importable and there is no venv at {py}: "
                         "run `ros2 run alfie_tts setup_venv` once on this machine")
    os.environ['ALFIE_TTS_REEXEC'] = '1'
    os.execv(py, [py] + sys.argv)


def main(args=None):
    _ensure_venv_python()
    rclpy.init(args=args)
    alfietts = AlfieTTS()

    executor = MultiThreadedExecutor()
    executor.add_node(alfietts)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        alfietts.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
