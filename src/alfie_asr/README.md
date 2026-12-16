# alfie_asr

Alfie's hearing: speech detection, end-of-turn detection, transcription and
speaker identification. `asr_node` takes the microphone stream that alfie_mic's
`audio_publisher` publishes on `audio_frames`, decides when someone has
finished a turn, transcribes it with NVIDIA Parakeet TDT 0.6B v2 (int8 ONNX, on
the CPU) and says whose voice it was. Its main consumer is the conversation
agent (alfie_agent README, "Voice behaviour", "Speaker ID", "People"); the
speech edges on `vad/speech` also drive barge-in, idle_behavior's listening
head and the gesture node. Everything runs offline once the models are on
disk.

It starts with bringup in the `agent` group (`bringup_agent.launch.py`,
user service `alfie@agent`), together with the wakeword node, the LLM and the
agent; `alfie_chat.py` starts it as part of the voice-only stack. The node is
`/alfie/asr_node`.

## Topics and services

All topics are relative to the `/alfie` namespace. Topics are BEST_EFFORT,
depth 10.

| | Name | Type | |
|---|---|---|---|
| sub | `audio_frames` | `alfie_msgs/AudioFrame` | int16[512] at 16 kHz, from alfie_mic `audio_publisher` |
| sub | `faces` | `alfie_msgs/Faces` | alfie_face; only with speaker ID and `voice_link_enabled` |
| sub | `speaking` | `alfie_msgs/Speaking` | TTS; only with speaker ID and `voice_link_enabled` |
| pub | `vad/speech` | `std_msgs/Bool` | true at a speech onset, false when a speech segment closes |
| pub | `asrresult` | `alfie_msgs/ASRResult` | one committed turn (below) |
| srv | `asr/enroll_speaker` | `alfie_msgs/EnrollSpeaker` | learn (or with `forget`, delete) a voice |
| srv | `asr/rename_speaker` | `alfie_msgs/RenamePerson` | rename a voice; merges if the new name exists |
| srv | `asr/list_speakers` | `std_srvs/Trigger` | JSON `{name: utterances}` in `message` |

The services exist only when speaker ID loaded. Their callers are alfie_agent's
`tools/people.py` tools (`learn_person`, `rename_person`, `who_do_you_know`).

`ASRResult` fields:

| Field | |
|---|---|
| `asrresult` | the transcript |
| `speech_end` | wall time (`time.time()`) the speaker stopped, for the agent's latency log |
| `duration`, `asr_seconds` | seconds of audio transcribed, and how long Parakeet took |
| `turn_prob` | end-of-turn score at the commit; -1 when no turn model ran |
| `reason` | `complete`, `hold_released`, `hold_timeout`, `hold_max` or `no_turn_model`; `+early` appended when the early transcript was used |
| `speaker`, `speaker_score` | the enrolled voice it matched ('' if none), and the best cosine similarity (set even below the threshold) |

Audio is processed while Alfie talks too: the reSpeaker's hardware AEC removes
his own voice, and the agent decides what speech during a reply means
(barge-in, backchannel or echo).

## How it works

`parakeet_asr_node.py` runs three threads so no stage can starve another:

1. The ROS callback only puts each frame on an unbounded queue (dropping audio
   would leave silent gaps). The hearing thread warns when it falls more than
   30 frames (about 1 s) behind.
2. The hearing thread runs `hearing.HearingPipeline` and publishes the
   `vad/speech` edges as they happen.
3. The transcription thread runs Parakeet and speaker ID on each committed turn
   and publishes `asrresult`.

`hearing.py` has no ROS in it, so the same pipeline runs from a WAV
(`replay`) and in the unit tests. It was ported from lloyd's
`agent-services/voice/`. Time is counted in samples since the stream opened,
so a replay behaves exactly like the live stream. Per 512-sample frame:

- **Speech detection.** Silero VAD (ONNX, run through onnxruntime directly, no
  torch) scores each frame. Speech starts at `vad_threshold` (0.45) and ends
  below 0.15 less (0.30), so a brief dip mid-word does not close the segment.
  A segment closes after `min_silence_ms` of silence. It keeps
  `speech_pad_ms` (220 ms) of audio from before the onset and the same amount
  of the closing silence; the rest of the silence is cut off, as it invites
  ASR hallucination. Speech shorter than `min_utterance_ms` (250 ms, not
  counting the pads) is dropped, but still sends the falling `vad/speech` edge.
  A segment that reaches `max_utterance_ms` (30 s) is cut and continues
  straight into the next one, so the word after the cut is not lost.
- **End of turn.** p99lab's turn-1-mini (5.3M params, ~2 ms per 160 ms step on
  one core) is fed every frame with its state carried, because its answer
  depends on the ~7 s before a close. At each segment close its score decides:
  at or above `turn_threshold` (0.06; its scores are not calibrated, and 0.06 is
  LiveKit's eot-bench 300 ms operating point) the turn commits (`complete`).
  Below it the turn is held and whatever is said next is glued onto it. A held
  turn is released when the speaker is quiet and the score crosses
  (`hold_released`), `hold_timeout_ms` (2.2 s) after the close if they trailed
  off (`hold_timeout`), or at a close once it holds `hold_max_s` (12 s) of
  audio (`hold_max`). It is never released while they are still talking.
- **Fail open.** Without the turn model (missing file, load error, or a run
  error, which disables it) every close commits (`no_turn_model`), and the
  silence before a close defaults to 500 ms instead of 380 ms: 380 ms alone
  splits about 4 in 10 utterances at a breath, which only the turn model can
  glue back.
- **Early transcription.** A turn cannot commit until the speaker has been
  quiet for 380 ms. Once they have been quiet for `early_asr_ms` (160 ms), the
  pipeline hands the speech so far to the transcription thread. If the turn
  then commits with the same speech (same start and end sample), that
  transcript is used and `reason` ends in `+early`; if they went on talking it
  is thrown away. Only speech up to 8 s is transcribed early.

**Transcription.** Parakeet runs on the CPU with 4 threads and no memory arena.
The int8 model is dynamically quantized, which the CUDA provider can't run: on
CUDA, onnxruntime split the graph with 742 CPU/GPU copies and the node grew to
~9 GB over days. Measured on the Orin (2026-12-02, same clips): 1.2 s of speech
in 129 ms on the CPU (153 ms on CUDA), 4.7 s in ~380 ms on both, 30 s in 2.65 s
(2.09 s on CUDA), with the node flat at ~1.0 GB.

## Speaker ID

`speaker_id.py` embeds every turn of at least 1 s with 3D-Speaker's CAM++
(ONNX on the CPU, 80-band Kaldi fbank computed in numpy, 512-d, ~25 ms a turn)
and compares it by cosine similarity with the enrolled voiceprints. A match
needs `speaker_threshold` (0.5) and a lead of 0.08 over the runner-up; shorter
turns and close calls stay anonymous.

- **Enroll** (`asr/enroll_speaker`): the voice that asked is the one learned.
  The request itself must have been heard in the last 20 s; of the turns from
  the last 90 s (at most 7 are kept), only those with a similarity of 0.45 or
  more to it count, and together they need 3 s of speech. It is refused if the
  asking voice already matches someone else, or if the new voiceprint comes
  within 0.7 of another person's. Enrolling an existing name folds the new
  audio into it (count-weighted mean).
- **Face to voice** (`voice_link_enabled`): an unrecognized turn of 2 s or more,
  said while alfie_face's latest `faces` (under 1 s old) shows exactly one named
  face within `voice_link_center` (0.2) of the middle of the image, and not
  while Alfie talked or within 1 s after, is offered to that person. With a
  voiceprint, it is folded in if it already resembles it (0.4 or more) and
  doesn't sound more like someone else. Without one, it is ignored if it
  resembles another known voice (0.4 or more); otherwise it is held (for up to
  10 min) until 3 held turns agree, and those become the voiceprint.
- **Storage:** `~/.alfie_asr/voiceprints.json`, written with mode 600, outside
  the Obsidian vault: voiceprints are biometric data and the vault may be shared.

How the agent uses the voice, and the history of mixed-up voiceprints: alfie_agent
README, "Speaker ID", "Who is speaking" and "People". The reverse link, voice to
face, is alfie_face's `AutoLinker` (alfie_face README).

## Parameters

| Param | Default | |
|---|---|---|
| `verbose` | false | Per-turn timing and commits at INFO; otherwise only what was heard. Settable at runtime |
| `vad_threshold` | 0.45 | Silero speech onset |
| `min_silence_ms` | 0 | Silence that closes a segment; 0 = 380 with the turn model, 500 without |
| `speech_pad_ms` | 220 | Pre-roll and kept tail |
| `min_utterance_ms` | 250 | Shorter speech is dropped |
| `max_utterance_ms` | 30000 | Segment cap |
| `turn_enabled` | true | Use turn-1-mini |
| `turn_model_path` | the downloaded model | |
| `turn_threshold` | 0.06 | |
| `hold_timeout_ms` | 2200 | Release a held turn after this much quiet |
| `hold_max_s` | 12.0 | Release a held turn at this length |
| `early_asr_ms` | 160 | Quiet before early transcription; 0 = off |
| `capture_dir` | '' | Save every committed turn here (below) |
| `speaker_id_enabled` | true | |
| `speaker_threshold` | 0.5 | |
| `speaker_store` | `~/.alfie_asr/voiceprints.json` | |
| `voice_link_enabled` | true | Face-vouched voices |
| `voice_link_center` | 0.2 | Max distance of the face's centre from the middle (normalized image width) |

Only `verbose` is read at runtime; the rest take effect at start-up. Bringup
passes none of them.

## Models (offline)

All models live in `~/.alfie_asr/models/` (`model_manager.py`) and the node
loads them from there. Each is fetched once when missing and a connection is
available:

| Model | Path | If missing and offline |
|---|---|---|
| Parakeet TDT 0.6B v2, int8 (`istupakov/parakeet-tdt-0.6b-v2-onnx`) | `parakeet-tdt-0.6b-v2-onnx/` | the node exits (FATAL) |
| Silero VAD | `silero_vad.onnx`, copied from the `silero-vad` pip package | the node exits |
| turn-1-mini (`p99lab/turn-1-mini`, Apache-2.0) | `turn-1-mini/onnx/turn-1-mini.step.onnx` | VAD silence alone ends turns |
| CAM++ (sherpa-onnx release `3dspeaker_speech_campplus_sv_en_voxceleb_16k.onnx`) | `speaker/campplus_en_voxceleb_16k.onnx` | speaker ID off |

Python dependencies are pip-only and listed in `setup.py` (`onnx_asr`,
`onnxruntime-gpu`, `silero-vad`, `torchaudio`, `numpy`, `huggingface_hub`). The
node itself never imports torch.

## Replaying audio

`capture_dir` saves every committed turn as a 16 kHz mono WAV plus a line in
`turns.jsonl` (file, text, reason, turn score, ASR time). It is a start-up
parameter that bringup does not set. `replay` feeds WAVs through the same
pipeline and prints every VAD edge and turn, so a missed or split turn can be
reproduced and a threshold change judged on real audio:

```bash
ros2 run alfie_asr replay clip.wav [more.wav ...]
ros2 run alfie_asr replay clip.wav --asr                 # also transcribe each turn (slow to start)
ros2 run alfie_asr replay clip.wav --no-turn             # VAD silence only
ros2 run alfie_asr replay clip.wav --turn-threshold 0.1 --vad-threshold 0.5 --min-silence-ms 0
```

WAVs must be 16 kHz mono 16-bit. `--tail-ms` (3000) of silence is appended so
the last turn can close. Replay does not run early transcription.

## Tests

```bash
python3 -m pytest -q src/alfie_asr/test/test_hearing.py src/alfie_asr/test/test_speaker_id.py
ros2 topic echo /alfie/asrresult
ros2 topic echo /alfie/vad/speech
ros2 service call /alfie/asr/list_speakers std_srvs/srv/Trigger
ros2 param set /alfie/asr_node verbose true
```

`test_hearing.py` fakes the VAD and turn model to test the segment, hold and
early-transcription state machine exactly; its last test loads the real Silero
and turn-1-mini models when they are on disk. `test_speaker_id.py` uses fake
embeddings.
