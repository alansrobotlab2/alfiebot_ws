# alfie_mic

Alfie's microphone array: the Seeed reSpeaker XVF3800 4-Mic Array (USB
2886:001a), with its 12-LED ring and mute button. Three nodes share it:

| Node | Talks to the board over | Does |
|---|---|---|
| `audio_publisher` | ALSA (PortAudio) | publishes the AEC-cleaned mic stream on `audio_frames` |
| `respeaker_control` | libusb vendor control transfers | DSP tuning, direction of arrival, LED writes, the mute button as Alfie's stop button |
| `led_behavior` | nothing (ROS only) | decides what the ring shows and sends it to `respeaker_control` |

`audio_frames` feeds the ASR node (alfie_asr README), the wake word node
(alfie_wakeword README) and alfie_senses' `sound_node`. The direction of arrival
feeds idle_behavior (turning the head to a speaker) and `sound_node`; the stop
button feeds command_mux's e-stop. The reSpeaker is normally
Alfie's sound card too; a USB speaker stands in since 2026-12-16 (alfie_tts
README, "Output device").

All three start with bringup in the `audio` group (`bringup_audio.launch.py`,
user service `alfie@audio`, with TTS), as `/alfie/audio_publisher_node`,
`/alfie/respeaker_control_node` and `/alfie/led_behavior_node`, respawned if
they exit. `alfie_chat.py` starts the same three for the voice-only stack.
Topic names below are relative to `/alfie`.

## audio_publisher

Opens the first PortAudio input device whose name contains "respeaker" (gen1
"ReSpeaker 4 Mic Array" and gen2 "reSpeaker XVF3800 4-Mic Array" both match)
at 16 kHz, mono, int16, in 512-sample blocks, and publishes each block as one
message:

| | Name | Type | |
|---|---|---|---|
| pub | `audio_frames` | `alfie_msgs/AudioFrame` | int16[512] (32 ms), BEST_EFFORT, depth 10 |

The ASR and wake word nodes rely on the board's hardware AEC having removed
Alfie's own voice from this stream (the AEC parameters are under
respeaker_control).

Recovery, checked once a second from the main thread:

- **Stall:** no block for 2 s means the board dropped off USB (PortAudio then
  polls the deleted device at 100% CPU and never calls back). The stream is
  aborted and reopened; the device is looked up by name again each time, since
  a re-enumerated board can get a different index.
- **Overflow:** an input-overflow status from the callback requests a reopen.
- **Hourly:** the stream is reopened every 3600 s regardless.
- **Missing board:** retried every second, warning every 30 s.

| Param | Default | |
|---|---|---|
| `mute_while_speaking` | true | Publish silence while TTS is playing and for 0.7 s after. Needed while Alfie speaks through anything but the reSpeaker, whose AEC then can't remove his voice: without it he answers himself. He can't be interrupted by voice while it is on; the stop button still works |

## respeaker_control

The only owner of the board's USB control handle (`xvf3800/respeaker.py`, a
port of Seeed's `python_control` example). Parameters are read and written as
`(resid, cmdid)` vendor control transfers; reads retry while the board answers
"retry". It needs the udev rule below.

| | Name | Type | |
|---|---|---|---|
| pub | `respeaker/doa` | `alfie_msgs/Doa` | `DOA_VALUE` at 10 Hz: angle 0..359 deg (0 = front of the array) and the array's own speech flag |
| pub | `respeaker/beams` | `std_msgs/Float32MultiArray` | with each DOA poll (`publish_beams`): `[0:4]` beam azimuths in deg (beam 1, beam 2, free-running, auto-select), `[4:8]` their speech energies, `[8:10]` `AUDIO_MGR_SELECTED_AZIMUTHS` in deg |
| sub | `respeaker/led_command` | `alfie_msgs/LedCommand` | effect, brightness, speed, colour; RELIABLE |
| sub | `respeaker/led_doa_colors` | `std_msgs/UInt32MultiArray` | `[ring, pointer]` colours of the DOA effect, which ignores `LedCommand.color` |
| pub | `respeaker/stop_button` | `std_msgs/Bool`, latched | true while a press holds the stop (with `stop_button`) |
| pub | `estop` | `std_msgs/Empty`, latched | engages command_mux's e-stop |
| pub | `barge_in` | `std_msgs/Empty` | the hard stop: TTS cuts off, the agent drops its turn and task |
| sub | `estop_state` | `std_msgs/Bool`, latched | command_mux's latch |
| client | `estop_reset` | `std_srvs/Trigger` | clears command_mux's latch |

The beams don't wait for the array's speech detector the way `DOA_VALUE` does.
idle_behavior takes the speaker direction from either (`doa_source`, default
`beams`): measured 2026-12-03, `DOA_VALUE` never moved in 151 samples of speech
from four sides, while the selected beam fit within 16 deg (comment in
`idle_behavior.py`). `alfie_bringup/doa_calibrate.py` fits the angle-to-head
mapping from either source.

**On every connect** (start-up and after a replug) it reapplies everything the
board forgets on re-enumeration:

- fixed tuning: `PP_AGCMAXGAIN` 1000.0, `PP_AGCDESIREDLEVEL` 0.03, and
  `LED_GAMMIFY` 1 so breaths and crossfades fade smoothly;
- the AEC parameters (table below);
- the playback mixer: the board ships its speaker path at -20 dB, too quiet for
  the 5 W speaker, so `amixer` sets `PCM,0` and `PCM,1` on the reSpeaker's ALSA
  card to 60 (0 dB). This is tried even when the USB control handle is missing.

**Reconnect.** A replug or power blip invalidates the USB handle. A transfer
that fails with ENODEV, ENXIO or EPIPE, or 5 failures in a row, drops the
handle, and the node looks for the board again every 2 s. LED writes skip
fields that haven't changed since the last command, so a 30 Hz animation costs
about one transfer a frame and the DOA poll stays responsive; the cache is
cleared on reconnect.

### Stop button

With `stop_button` (default on), the reSpeaker's mute button is Alfie's stop
button and its red LED means "stopped". The decisions are in `stop_button.py`
(no I/O, unit-tested); `respeaker_control` polls the button at 50 Hz and acts on
them.

- **Pressed while Alfie runs:** `respeaker/stop_button` goes true (TTS stays
  quiet while it is), `estop` engages command_mux's e-stop, and `barge_in` cuts
  speech. The button now holds the stop: a reset from anywhere else (joystick,
  voice, a restarted command_mux) is undone by engaging the e-stop again.
- **An e-stop from anywhere else** (tilt, servo fault, joystick) lights the red
  LED too: the node sets the board's mute line itself.
- **Pressed while stopped,** by the button or anything else: the node calls
  `estop_reset` (retrying for up to 5 s if command_mux is not up) and
  `respeaker/stop_button` goes false. The LED stays dark for 1 s while the clear
  lands and comes back if it didn't.
- **A press within 1 s of a stop engaging** was meant to stop, not to clear: it
  takes the stop over instead.

The mute line cuts the microphones in hardware, so Alfie is deaf while the LED
is lit.

A press is seen two ways: the mute line changing without the node having
written it (the board latches that, so a press of any length is seen at the
next poll), or the button seen held down (the only sign once the node has set
the line itself, because the board's own mute flag and the line then disagree;
seen 2026-12-13, firmware 2.0.6). Both signs of one press, and a bounce, count
once within 0.5 s. For 0.25 s after the node writes the mute line, a reading
of the line that disagrees is taken as the board not having applied the write
yet, not as a press. After a (re)connect the first reading is a baseline: a lit LED
means stopped (fail stopped), a dark one never clears anything. When the button
releases the stop, the latched `estop` publisher is recreated, so a command_mux
started later does not come up stopped by the old press. More detail in the
`stop_button.py` module docstring; what the e-stop itself does is in the
alfie_bringup README ("What the e-stop does").

### Parameters

| Param | Default | |
|---|---|---|
| `publish_beams` | true | Publish `respeaker/beams` |
| `stop_button` | true | Mute button as the stop button |
| `pp_agc_onoff` | 1 | `PP_AGCONOFF`, automatic gain control |
| `pp_echo` | 1 | `PP_ECHOONOFF`, linear AEC |
| `pp_nlatten` | 1 | `PP_NLATTENONOFF`, non-linear residual echo suppression |
| `ref_gain` | -1.0 | `AUDIO_MGR_REF_GAIN`, AEC reference gain |
| `mic_gain` | -1.0 | `AUDIO_MGR_MIC_GAIN` |
| `pp_min_ns` | -1.0 | `PP_MIN_NS`, noise suppression floor |
| `pp_min_nn` | -1.0 | `PP_MIN_NN` |

The `pp_*` and `*_gain` parameters can be set at runtime and are written to the
board at once and on every reconnect. A float left at -1 is never written (the
firmware default stays); the on/off ints are always written. What sweeping them
did to barge-in: alfie_wakeword README, "Barge-in".

## led_behavior

Maps what Alfie is doing to the ring, and publishes it for `respeaker_control`
to write. The XVF3800 shows one colour on the whole ring (no per-LED control),
so the animated states stream `LED_COLOR` at 30 Hz; static states publish on a
change and every 5 s.

| | Name | Type | From |
|---|---|---|---|
| sub | `speaking` | `alfie_msgs/Speaking` | TTS |
| sub | `tts/level` | `std_msgs/Float32` | TTS, the voice level |
| sub | `generating` | `std_msgs/Bool` | the agent (LLM generating) |
| sub | `conversation/open` | `std_msgs/Bool`, latched, repeated every second | the agent |
| sub | `wakeword/detection` | `std_msgs/String` | wakeword_node and the agent |
| sub | `estop_state` | `std_msgs/Bool`, latched | command_mux |
| sub | `bringup/state` | `std_msgs/String`, latched | robot_init |
| pub | `respeaker/led_command` | `alfie_msgs/LedCommand` | RELIABLE |
| pub | `respeaker/led_doa_colors` | `std_msgs/UInt32MultiArray` | for the two DOA states |

States, highest priority first:

| State | When | Ring |
|---|---|---|
| ESTOP | `estop_state` true | solid red, full brightness |
| SPEAKING | TTS talking | cyan, brightness following `tts/level` (instant attack, ~0.4 s fall) |
| THINKING | `generating` | cyan to purple crossfade, 1 s cycle |
| BOOT_INIT | `bringup/state` `initializing` | amber breath, 2 s |
| BOOT_GROOT | `bringup/state` `waiting_groot` | magenta breath, 3 s |
| BOOT_FAILED | `bringup/state` `failed` | solid orange until robot_init runs again |
| ENGAGED | `conversation/open` true, last heard under 3 s ago | DOA effect: green ring, bright green pointer at the speaker (just talk) |
| LISTENING | default | DOA effect: dim blue ring, teal pointer (say the wake word) |
| IDLE | 30 s with no speaking, thinking, open conversation, detection or bringup change | dim solid |

Over any state but ESTOP, a `wakeword/detection` flashes the whole ring for
0.45 s: red for `stop`, `bargein` and `closed` (the agent closed the
conversation), green for anything else (a wake word, or a conversation the
agent opened without one). `bringup/state` `ready` ends the boot states with a
1 s green flash. Without robot_init nothing is published on `bringup/state` and
the ring starts in LISTENING.

Colours, timings and brightness are constants at the top of `led_behavior.py`;
the node has no parameters.

## Setup: udev rule

`respeaker_control` needs raw USB access to the board. Without the rule every
transfer fails with `USBError: [Errno 13] Access denied` and tuning, AEC, DOA,
LED and stop-button I/O are skipped. The rule is not installed by colcon:

```bash
sudo cp ~/alfiebot_ws/src/alfie_mic/99-alfie-respeaker.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

It gives 2886:001a mode 0666. The file's header has a command to check the
device node's permissions.

Python dependencies: `pyusb` and `sounddevice` (`setup.py`); the playback gain
uses `amixer` (alsa-utils).

## Tests

```bash
python3 -m pytest -q src/alfie_mic/test/test_stop_button.py   # stop button against a simulated board and command_mux
ros2 topic hz /alfie/audio_frames          # 31.25 Hz (16000 / 512)
ros2 topic echo /alfie/respeaker/doa       # talk from different sides
ros2 topic echo /alfie/respeaker/beams
ros2 topic echo /alfie/respeaker/stop_button
ros2 param get /alfie/respeaker_control_node pp_echo
```
