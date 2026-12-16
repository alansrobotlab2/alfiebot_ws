# alfie_msgs

The custom messages and services for Alfie's hardware, perception and speech:
servo, arm, head, back and base commands and state for the Pico boards, his
health summary, the faces, pets, bodies, detections and sounds he notices, and
the audio, transcripts and speech requests that carry a conversation. Anything
that fits a standard type (velocity commands, odometry, images, IMU) uses the
standard type instead; the base, for instance, is driven with a
`geometry_msgs/Twist` on `/alfie/low/mecanumdrive`.

Topic names below are given in full. Almost every node runs in the `/alfie`
namespace and uses relative names (`low/headstate`, `faces`).

## How commands and state flow

Anything that moves a joint publishes on `/alfie/cmd/<subsystem>/<source>`
(`left_arm`, `right_arm`, `head`, `back`, `eyes`; sources such as `init`,
`tool`, `vr`, `groot`, `hold`, `gesture`, `editor`, `nav`, `agent`, `idle`).
alfie_bringup's `command_mux` forwards the highest-priority fresh source of each
subsystem to the board topic under `/alfie/low/`, and merges the winning
`EyeCmd` into the outgoing `HeadCmd`. The Pico boards (alfie_firmware, micro-ROS)
publish their state under `/alfie/low/`, and `master_low_status` merges it all
into one `RobotLowState` on `/alfie/robotlowstate`.

The Pico topics are BEST_EFFORT. A RELIABLE subscriber never matches them and
sits silent.

## Hardware

| Interface | What it is | Topic / service | Published / served by | Used by |
|---|---|---|---|---|
| `ServoCmd` | One serial bus servo: torque on/off, target position (rad, -pi..pi), speed (rad/s), acceleration (rad/s^2), torque limit (1000 = 100% of locked-rotor torque) | inside `ArmCmd`, `HeadCmd`, `RobotLowCmd` | | |
| `ServoState` | `ServoCmd`'s targets plus measured position (rad), speed (rad/s), load (%), temperature (deg C), vendor status, moving flag, voltage (V), current (mA) | inside `ArmState`, `HeadState`, `RobotLowState` | | |
| `ArmCmd` | 6 joints of one arm: shoulder yaw, shoulder pitch, elbow pitch, wrist pitch, wrist roll, gripper. The firmware drives shoulder pitch as a mirrored pair, so 6 joints move 7 servos | `/alfie/cmd/{left,right}_arm/<source>`, forwarded to `/alfie/low/{left,right}_arm/armcmd` | robot_init, servotool, alfie_vr, alfie_gr00t (action publisher, `ab_trial`), alfie_agent `body.py` (`hold`, `groot`), alfie_gestures; command_mux forwards | picoarmdriver |
| `ArmState` | The 6 joints' `ServoState`, the board's 8-byte flash id, the side it resolved (0 left, 1 right, 255 unknown), board temperature (deg C) | `/alfie/low/{left,right}_arm/armstate` | picoarmdriver | master_low_status, robot_init, pico_link_monitor, servotool |
| `HeadCmd` | 3 neck servos ([0] yaw/pan, [1] pitch/tilt, [2] roll) and the two eye LEDs as raw PWM, 0..4095 | `/alfie/cmd/head/<source>`, forwarded to `/alfie/low/headcmd` | robot_init, servotool, alfie_vr, alfie_gr00t, alfie_gestures, alfie_nav (`nav_head_node`, localizer, explore), alfie_agent (`agent`), idle_behavior (`idle`), doa_calibrate, stereo_calibrate | picoheaddriver |
| `HeadState` | The 3 neck servos' `ServoState`, the eye PWM last applied, board temperature (deg C) | `/alfie/low/headstate` | picoheaddriver | master_low_status, robot_init, idle_behavior, pico_link_monitor, alfie_agent, alfie_nav, alfie_senses (sound, objects), servotool |
| `EyeCmd` | Eye LED PWM only, 0..4095, so a source can animate the eyes without owning the neck | `/alfie/cmd/eyes/<source>`, merged into `/alfie/low/headcmd` | idle_behavior, alfie_gestures, joydrive, servotool | command_mux |
| `BackCmd` | Back height target (m). Velocity (m/s) and acceleration (m/s^2) are limits, not setpoints; 0 means the board's maximum | `/alfie/cmd/back/<source>`, forwarded to `/alfie/low/backcmd` | robot_init, servotool, alfie_vr, alfie_gr00t, alfie_agent (`hold`, `groot`), alfie_gestures | picobackdriver |
| `BackState` | Back actuator: commanded and measured position (m), velocity (m/s), acceleration (m/s^2), encoder count, signed PWM, limit switch, calibration status, fault code (`ERROR_*` constants), stall position and count, the BNO085 as `ImuState`, board temperature | `/alfie/low/backstate`, 50 Hz | picobackdriver | master_low_status, imu_bridge, robot_init, pico_link_monitor, servotool, the Foxglove servo tool panel |
| `ImuState` | BNO085 orientation quaternion, whether its heading is magnetometer-referenced (`orientation_reliable`), angular velocity (rad/s), linear acceleration (m/s^2, gravity included) | inside `BackState.imu` | picobackdriver | imu_bridge (republishes as `sensor_msgs/Imu`) |
| `BackRequestCalibration` (srv) | Home the back to its bottom limit switch and zero the position. Empty request, `success` back | `/alfie/low/calibrate_back` | picobackdriver | robot_init, servotool |
| `MecanumState` | Fused wheel odometry: pose in odom (x, y in m, yaw in rad), body velocity (vx, vy in m/s, wz in rad/s), board temperature. The stamp is the board's uptime, not wall time | `/alfie/low/mecanumstate`, 50 Hz | picomecanumdriver | master_low_status (republishes as `nav_msgs/Odometry` on `/alfie/low/odom`), pico_link_monitor |
| `ServoService` (srv) | Read or change one servo's register table: `operation` `'r'` read, `'w'` write `value` to `address`, `'u'` / `'l'` unlock / lock the EEPROM. Returns a `ServoMemoryMap` | `/alfie/low/{left,right}_arm/servoservice`, `/alfie/low/headservoservice` | picoarmdriver, picoheaddriver | servotool |
| `ServoMemoryMap` | The Feetech ST3215 register table in address order, plus the outcome of the call (`writebyteresult`, `writewordresult`, `readmemoryresult`) | `ServoService` response | | |
| `RobotLowState` | Whole-body state: IMU (`sensor_msgs/Imu`), `BackState`, eye PWM, measured base velocity, the base command before and after rate limiting, and all 15 arm and head servos (0-5 left arm, 6-11 right arm, 12-14 head) | `/alfie/robotlowstate` | master_low_status | groot_client and its observation bridge, data_recorder (and so the rosbags `rosbag_to_groot` converts), command_mux, alfie_agent, alfie_vr, alfie_gestures (gesture node, editor), `ab_trial` |
| `RobotLowCmd` | Whole-body command: eyes, back, base `Twist`, 15 servos in `RobotLowState`'s order | none; built in-process | alfie_gr00t action publisher, which slices it onto the `groot` command sources | |
| `JetsonState` | Orin health: temperatures (deg C), CPU and GPU load and clocks, RAM, swap and disk, power (W), network and WiFi, load averages, fan, model and JetPack version | `/alfie/low/jetsonstate` | jetson_stats | master_low_status, alfie_agent |
| `MotorState` | One DC motor: moving flag, PWM, velocity (m/s), acceleration (m/s^2), encoder count | unused | | |

## Perception

| Interface | What it is | Topic / service | Published / served by | Used by |
|---|---|---|---|---|
| `Detect` (srv) | Run one open-vocabulary detection on the latest frame: comma-separated `prompt` and `threshold` in, `Detections` out. Empty prompt or threshold <= 0 uses the node's defaults | `/alfie/nanoowl/detect` | alfie_nanoowl `nanoowl_node` | alfie_agent (`look`), pet_node, body_node, objects_node, idle_behavior |
| `Detection` | One NanoOWL match: the query text, its index in the prompt, score 0..1, box in normalized image coordinates (corner format, origin top-left) | inside `Detections` | | |
| `Detections` | All matches for one frame, with the source topic, prompt and image size | `Detect` response; each call is also republished on `/alfie/nanoowl/detections` | nanoowl_node | nothing in src subscribes to the topic |
| `Face` | One tracked face: track id, recognized name ('' unknown), match score, detection score, how squarely it faces the camera (1.0 straight at him), normalized box | inside `Faces` | | |
| `Faces` | All faces tracked in one frame of the wide eye | `/alfie/faces` | alfie_face `face_node` | alfie_agent, parakeet_asr_node (who is speaking), idle_behavior, body_node |
| `Pet` | One tracked animal: track id, name, species, scores, normalized box | inside `Pets` | | |
| `Pets` | All animals tracked in one frame | `/alfie/pets` | alfie_face `pet_node` | alfie_agent |
| `Body` | One person tracked by their whole body: track id, name from a face, box, 17 COCO keypoints, map or odom position and distance (m), gestures (pointing and where it meets the floor, waving, lying) | inside `Bodies` | | |
| `Bodies` | All bodies tracked in one frame | `/alfie/bodies` | alfie_senses `body_node` (in `senses_node`) | alfie_agent |
| `SoundEvent` | A recognized household sound: Alfie's label, the AudioSet class behind it, score 0..1, bearing (rad, CCW+, relative to the body) when the mic array gave one | `/alfie/sound_events` | alfie_senses `sound_node` | alfie_agent |
| `Doa` | reSpeaker direction of arrival: azimuth 0..359 deg (0 = front of the array) and the voice-activity flag | `/alfie/respeaker/doa` | alfie_mic `respeaker_control` | idle_behavior, sound_node, doa_calibrate |
| `EnrollFace` (srv) | Learn or forget a face (or a pet) by name. `track_id` picks the face (-1 = nearest the middle); pet_node ignores it | `/alfie/face/enroll`, `/alfie/pet/enroll` | face_node, pet_node | alfie_agent |
| `RenamePerson` (srv) | Rename someone in one identity store, case-insensitive; renaming onto an existing name merges the two | `/alfie/face/rename`, `/alfie/pet/rename`, `/alfie/asr/rename_speaker` | face_node, pet_node, parakeet_asr_node | alfie_agent |

## Microphone and speech

| Interface | What it is | Topic / service | Published / served by | Used by |
|---|---|---|---|---|
| `AudioFrame` | 512 signed 16-bit PCM samples (16 kHz mono from the reSpeaker) | `/alfie/audio_frames` | alfie_mic `audio_publisher` | parakeet_asr_node, wakeword_node, sound_node, wakeword_recorder |
| `ASRResult` | One transcribed turn: text, when the speaker stopped (wall time), audio and transcription seconds, end-of-turn score and reason, and the enrolled voice it matched (`speaker`, '' unknown) with its score | `/alfie/asrresult` | alfie_asr `parakeet_asr_node` | alfie_agent, face_node (links voices to faces) |
| `EnrollSpeaker` (srv) | Learn or forget a voice from what the ASR heard in the last ~90 s | `/alfie/asr/enroll_speaker` | parakeet_asr_node | alfie_agent |
| `SpeechRequest` | One clause to say: text, volume, the agent turn it belongs to, whether more clauses follow, and a delivery style for Libra TTS | `/alfie/speechrequest` | alfie_agent, master_low_status (health announcements), doa_calibrate, stereo_calibrate | alfie_tts `alfietts` |
| `Speaking` | True while he is talking | `/alfie/speaking` | alfietts | alfie_agent, parakeet_asr_node, wakeword_node, sound_node, led_behavior, idle_behavior, gesture_node, doa_calibrate, stereo_calibrate |
| `LedCommand` | reSpeaker LED ring: effect (`EFFECT_*` constants), brightness, speed, colour as 0x00RRGGBB | `/alfie/respeaker/led_command` | alfie_mic `led_behavior` | respeaker_control |

## The firmware copies

The Pico firmware in `src/alfie_firmware` is built with PlatformIO, not colcon
(the folder has a `COLCON_IGNORE`). micro-ROS can only build interfaces it can
see, so each board carries its own copy of the part of alfie_msgs it uses, in
`extra_packages/alfie_msgs`:

| Board | Copy holds |
|---|---|
| picoarmdriver | `ServoCmd`, `ServoState`, `ArmCmd`, `ArmState`, `ServoMemoryMap`, `ServoService` |
| picoheaddriver | `ServoCmd`, `ServoState`, `HeadCmd`, `HeadState`, `ServoMemoryMap`, `ServoService` |
| picobackdriver | `ImuState`, `BackCmd`, `BackState`, `BackRequestCalibration` |
| picomecanumdriver | `MecanumState` |

These files must stay identical to the ones here. A board built from an older
copy still connects to the agent, but its messages no longer match the type the
Orin side was built with: the topic stops matching, or carries wrong values. As
of 2026-12-15 all four copies match. After changing any of
them, copy the file into every board that holds it, then rebuild and flash
those boards, cleaning the micro-ROS build first so the change is picked up:

```bash
cd src/alfie_firmware/picobackdriver
~/.platformio/penv/bin/pio run -e back -t clean_microros
~/.platformio/penv/bin/pio run -e back -t upload
```

The environments are `left` and `right` (picoarmdriver), `head`, `back` and
`mecanum`. Stop the bringup before flashing (`alfie stop`, then `alfie start`);
see picobackdriver/README.md and picomecanumdriver/README.md.

To check the copies:

```bash
cd src
for d in alfie_firmware/*/extra_packages/alfie_msgs; do
  (cd $d && find msg srv -type f 2>/dev/null) | while read f; do
    diff -q alfie_msgs/$f $d/$f
  done
done
```

No output means they match.

## Adding an interface

1. Add the `.msg` or `.srv` under `msg/` or `srv/`, with comments that give the
   units.
2. List it in `rosidl_generate_interfaces` in `CMakeLists.txt`. A file that
   isn't listed is not built.
3. Rebuild and re-source:

   ```bash
   cd ~/alfiebot_ws
   colcon build --packages-select alfie_msgs
   source install/setup.bash
   ```

   Plain `colcon build`, never `--symlink-install`. Running nodes keep the old
   definitions until they are restarted (`alfie restart <group>`).
4. If a Pico uses it, also add it to that board's
   `extra_packages/alfie_msgs` (the file and its `CMakeLists.txt`), and rebuild
   and flash the board as above.
