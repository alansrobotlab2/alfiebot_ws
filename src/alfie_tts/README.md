# alfie_tts

Alfie's voice. `tts_node` turns text into speech with Libra TTS (a 0.3B
model on the GPU, 24 kHz) and plays it through Alfie's speaker. The
conversation agent (alfie_agent) sends a reply as a run of clauses while the
LLM is still writing it; each clause starts playing about 0.15 s after it
arrives, and the clauses play back to back. A few other nodes speak through it
too: master_low_status announces e-stop changes, and the DOA and stereo
calibration tools talk the operator through their steps. The node reports
whether he is speaking, how loud, and which words were heard, for the agent,
the ASR and wake word nodes, the LED ring, the eyes and the gesture node.

It runs in the `audio` bringup group (`alfie restart audio`), apart from the
agent, so it stays up when the agent is stopped. robot_init's startup and
error sounds play through the sink that this node selects.

## Node: `tts_node`

Executable `alfietts` (`speech.py`). Bringup runs it as `/alfie/tts_node`
with `libra_voice` from the `tts_voice` launch argument (default `sam`),
`libra_tempo` 1.10 and `libra_pitch` 0.5, and with the `tts` GPU priority
tier (alfie_bringup `gpu_priority.py`).

| | Topic | Type | From / to |
|---|---|---|---|
| in | `speechrequest` | `alfie_msgs/SpeechRequest` | agent_node, master_low_status, doa_calibrate, stereo_calibrate_node |
| in | `tts/pause` | `std_msgs/Bool` | agent_node: true pauses at once, false resumes from the same sample |
| in | `tts/stop` | `std_msgs/Empty` | agent_node: stop and drop everything queued |
| in | `barge_in` | `std_msgs/Empty` | wakeword_node, respeaker_control (stop button): same as `tts/stop` |
| in | `respeaker/stop_button` | `std_msgs/Bool` (latched) | respeaker_control: while true, nothing is said |
| out | `speaking` | `alfie_msgs/Speaking` | true from the first clause of a reply to the end of the last |
| out | `tts/level` | `std_msgs/Float32` | RMS (0..1) per 512-sample window, for the LED pulse and the eyes |
| out | `tts/spoken` | `std_msgs/String` | each clause, without sound tags, once its audio has been written out |
| out | `tts/clause_start` | `std_msgs/String` | JSON `{"text": ...}` as each clause starts playing; gesture_node times reply gestures by it |

`speechrequest`, `tts/*` and the two text outputs are RELIABLE (depth 50);
`speaking`, `tts/level` and `barge_in` are BEST_EFFORT.

### SpeechRequest

| Field | Meaning |
|---|---|
| `text` | The clause. Sound tags go inline: `<laugh>`, `<sigh>`, ... |
| `volume` | Sink volume in percent (default 100), applied with `pactl` when a reply's output stream opens |
| `turn_id` | The agent turn the clause belongs to (0 = untagged) |
| `more_follows` | True while more clauses of the same reply are coming. An empty `text` with `more_follows=false` ends the reply; text with `more_follows=false` is a whole reply on its own |
| `style` | `''` = the node's `libra_style`; otherwise a Libra style, optionally followed by `slow` or `fast` (`"calm slow"`) |

Styles: warm, cheerful, excited, sad, frightened, calm, serious, wry, tender,
whispering, dramatic, documentary. An unknown style is logged and the clause is
read in the normal voice. Tags the model was trained on (`<laugh>`, `<chuckle>`,
`<giggle>`, `<sigh>`, `<gasp>`, `<short pause>`, ... the full list is `tags` in
the model's `config.json`) are performed; any other `<...>` is dropped rather
than read out. The agent's side of this (the `<style:NAME>` markup in a reply)
is in alfie_agent `speakable.py` and `prompt_builder.py`.

## How it works

**Streaming synthesis.** Libra makes one 80 ms codec frame per step.
`libra_stream.py` re-implements the vendored `TorchBackend.generate` for one
utterance and decodes the codec a chunk at a time, keeping the decoder's causal
state: the first chunk after 3 frames, then every 6. The end-of-utterance trim
Libra applies to whole utterances (`end_run_on`) is done on the fly. A KV cache
of 512 frames is used for every clause so one CUDA graph, captured at warm-up
(about 2 s at start), serves them all.

**Two threads.** The synth thread turns queued requests into audio chunks. The
play thread keeps one output stream open for the whole reply and writes silence
while it waits for the next clause or while paused, so `speaking` stays high
across clause boundaries. A clause starts only once 0.3 s of it is queued (or
all of it, or after 1 s at most), so a slow first chunk does not play a syllable
then a gap. 0.25 s of silence ends every reply so the last syllable is not cut.
Gaps where synthesis fell behind are counted and logged when the reply ends.

**Voice effects.** With `libra_tempo` or `libra_pitch` away from neutral, each
clause runs through one `sox` process (`tempo -s` then `pitch`), fed chunk by
chunk. Without sox installed the effects are skipped with an error in the log.

**Stopping.** A stop (`tts/stop`, `barge_in`, a stop-button press) bumps a
generation counter: queued requests and audio from the old generation are
dropped wherever they are found, and the play thread aborts its own stream
within one window. Requests whose `turn_id` is at or below the newest turn seen
before the stop are ignored when they arrive late. A pause that is never
resolved resumes after 15 s; a reply whose end marker never arrives is closed
after 30 s. When the stop button is pressed, requests are still taken for 2 s
(so the "E-stop engaged" announcement is said), then nothing until it is
released.

**Output device.** The node finds the PulseAudio/PipeWire sink whose name
contains the `speaker` parameter, makes it the default (so everything else that
plays to the default sink follows), and checks every 2 s that it still is (a
speaker that drops off USB re-registers under a new name). If the card is
present but has no sink for 6 s, it cycles the card's profile (off, then
`output:analog-stereo`) to make PipeWire rebuild it, at most every 30 s. Audio
is written through PortAudio's `pipewire` (or `pulse`) device: ALSA's default on
the Jetson is the Tegra APE card, which never reaches the speaker.

The current speaker (Jieli, since 2026-12-19) offers a hardware volume control but
ignores it, so it always played at full level. `config/51-alfie-speaker.lua` makes
PipeWire scale the audio in software for it. It is installed by hand:

```bash
mkdir -p ~/.config/wireplumber/main.lua.d
cp src/alfie_tts/config/51-alfie-speaker.lua ~/.config/wireplumber/main.lua.d/
systemctl --user restart wireplumber
```

Since 2026-12-16 the speaker is a USB one: the reSpeaker's own speaker amp died.
To go back once the board is replaced, set `SPEAKER_DEFAULT` in `speech.py` to
`respeaker`, rebuild and `alfie restart audio`. Until then the reSpeaker's echo
canceller, which only removes what is played through the board, does nothing for
Alfie's voice, so `audio_publisher` mutes the mics while he talks
(`mute_while_speaking`, alfie_mic README). Set that to false and
`SPEAKER_VOLUME_DEFAULT` to 100 when going back.

## Parameters

Read once at start; restart the node to change them. `speaker_volume` can be
set live: `ros2 param set /alfie/tts_node speaker_volume 30`.

| Param | Default | |
|---|---|---|
| `speaker` | `usb-jieli_technology` | Part of the name of the sink to play through (case-insensitive); see `pactl list sinks short` |
| `speaker_volume` | 70 | Sink volume (%) that a request at volume 100 plays at; beeps and startup sounds use it too |
| `libra_voice` | `sam` | nina, sofia, aliya, maya, omar, jon, bob, sam. Bringup: `tts_voice` launch argument |
| `libra_style` | `''` | Default style for requests that set none (`''` = the voice's normal read) |
| `libra_tempo` | 1.10 | sox `tempo -s` factor; 1.0 = off |
| `libra_pitch` | 0.5 | Pitch shift in semitones; 0 = off |
| `libra_model_dir` | `''` | `''` = `~/.alfie_tts/models/libra-tts` |

## Setup

The Libra code is vendored in `alfie_tts/libra_tts`; source, commit and what
was kept are in [VENDORED.md](alfie_tts/libra_tts/VENDORED.md). PyTorch lives
in a venv of its own, built once per machine after `colcon build`:

```bash
ros2 run alfie_tts setup_venv            # ~/.alfie_tts/venv, then the weights
ros2 run alfie_tts setup_venv --force    # rebuild the venv from scratch
```

`setup_venv` makes the venv from `/usr/bin/python3` (with `uv` when it is
installed, else `venv` + pip), installs the pinned packages in
`venv-packages.txt` (torch and triton from the PyTorch cu132 index; numpy 1.x
because ROS Jazzy's message modules are built against it), downloads the Libra
weights (`Ekam/Libra-TTS` at a pinned revision, about 1 GB) and checks that
CUDA and the vendored Libra import. Run it again after changing
`venv-packages.txt`.

Everything lives under `~/.alfie_tts` (`ALFIE_TTS_HOME` overrides;
`ALFIE_TTS_VENV` points at another venv). The node can be started by any
python: `main` re-executes it with the venv's interpreter, so plain `ros2 run`
and launch both work. If the venv is missing it exits naming the setup command.
If the weights are missing at start, the node downloads them; with no internet
it fails to start.

System packages (package.xml): `sox`, `pulseaudio-utils` (for `pactl`),
`python3-sounddevice-pip` and `python3-alsaaudio`.

## Testing

```bash
python3 -m pytest src/alfie_tts/test        # copyright, flake8, pep257
ros2 topic pub --once /alfie/speechrequest alfie_msgs/msg/SpeechRequest \
    "{text: 'Hello, I am Alfie. <laugh>', style: 'cheerful'}"
ros2 topic echo /alfie/tts/spoken
ros2 topic echo /alfie/speaking
ros2 topic pub --once /alfie/tts/stop std_msgs/msg/Empty
```

Don't start a second `tts_node` next to the bringup one: both would play every
request. To try parameters, stop the audio group or override them in
`bringup_audio.launch.py` and `alfie restart audio`.
