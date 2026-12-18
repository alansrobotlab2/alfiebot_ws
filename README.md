# Alfiebot Workspace

<div align="center">

**A ROS2 Jazzy workspace for an intelligent, interactive humanoid robot**

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License](https://img.shields.io/badge/License-Apache%202.0-brightgreen.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Jetson-76B900.svg)](https://developer.nvidia.com/embedded/jetson)

</div>

---

## Overview

Alfie is a conversational humanoid robot built on ROS2 Jazzy. He talks
(wake word, speech recognition, a local LLM, text-to-speech), sees (the LLM
looks through his camera; faces, pets, rooms, open-vocabulary objects, stereo
depth), maps and drives himself around the house, and picks things up with an
NVIDIA GR00T N1.7 policy. His body is driven by five micro-ROS Pico boards.

| | |
|---|---|
| Arms | two, each five joints and a gripper (Waveshare serial bus servos) |
| Back | 1-DOF lift that raises and lowers the arms |
| Neck | 3 DOF (yaw, pitch, roll) |
| Base | mecanum drive |
| Sensors | stereo USB camera, reSpeaker XVF3800 4-mic array (with direction of arrival), BNO085 IMU in the back |
| Speaker | amplified, driven through the reSpeaker |
| Boards | five RP2040 Picos running micro-ROS firmware: drive, back, head, left arm, right arm |
| Computer | Jetson AGX Orin 64GB developer kit, JetPack 7.2 (L4T r39.2), Ubuntu 24.04 |

Everything runs on the Orin, the LLM and the GR00T server included.

---

## What He Can Do

You start almost all of this by talking to him: "hey Alfie", then the
request. Within a conversation, the follow-ups need no wake word. The agent
turns a request into a tool call or a skill
([alfie_agent](src/alfie_agent/README.md), "Body tools", "Skills",
"Errands"). The links say where each part is documented.

**Conversation**
- Spoken conversation with an LLM that runs on the Orin itself, not in the cloud. You can talk over him to cut him off. ([alfie_wakeword](src/alfie_wakeword/README.md), [alfie_asr](src/alfie_asr/README.md), [alfie_llm](src/alfie_llm/README.md), [alfie_tts](src/alfie_tts/README.md))
- Waits for you to finish when you pause mid-sentence, and usually stays quiet when the talk in the room is not meant for him: people talking to each other, the television (15 of 18 such pieces in the test set, none before). Words that begin with his name get an answer. (alfie_agent "Voice behaviour")
- Remembers what he is told about people and the household from one conversation to the next. Answers the time, the weather and sums, searches the web, and sets timers and reminders, including repeating ones. Nothing he reads on the web can move him or change what he remembers. ([alfie_agent](src/alfie_agent/README.md))
- Knows who is talking, by voice and by face, and learns a new person or dog when introduced. ([alfie_face](src/alfie_face/README.md), alfie_agent "People", "Pets")

**Seeing** (the same LLM, through the left camera; alfie_agent "What he sees")
- Answers questions about what is in front of him: "what is this?", "what am I holding?", "what colour is my shirt?", "how many fingers?". The picture goes to the model with the question.
- Looks closer at one thing: "can you read the label on that bottle?" gets a close-up of it at the camera's full resolution, about 2.3 times the detail of the whole view.
- Goes and looks: "go see if the back door is closed", "check whether the stove is on". He drives there, looks ahead, left and right, comes back and tells you. (alfie_agent "Errands", `go_and_look`)
- What moves him still goes by the detector, depth and the map, not by what the model says it sees.

**People and pets**
- When he is idle, he turns toward a voice or a sound and keeps faces in view. ([alfie_bringup](src/alfie_bringup/README.md) idle_behavior)
- Sees someone wave and comes over. Asks someone lying on the floor whether they are OK, and raises the alarm when they aren't or don't answer. ([alfie_senses](src/alfie_senses/README.md))
- Runs messages: tells someone something, asks someone a question and brings back the answer, tells everyone in the house, or lets you know when he next sees a person or the dog. (alfie_agent "Errands")

**Around the house** (with navigation and a map)
- Builds a map of the house, driven or exploring on his own. Knows the rooms drawn on it, and can be taught to recognize a room by sight. ([alfie_nav](src/alfie_nav/README.md), [alfie_room](src/alfie_room/README.md))
- Goes to a room or a remembered spot, comes to you, follows you, goes where you point and goes back. Also moves a little on request ("back up a bit", "turn around").
- Stays out of places you tell him to ("don't go past here"). Keeps away from drop-offs and from ground he hasn't looked at. ([alfie_depth](src/alfie_depth/README.md), alfie_nav "Safety")
- Walks the house and reports who and what is where. Goes to the front door to look when someone knocks or rings, and says in his own words who or what is there.
- Remembers where he last saw everyday things (keys, phone, remote, glasses, ...) and goes and shows you. ([alfie_senses](src/alfie_senses/README.md) objects_node)

**Hands** (GR00T N1.7 policies learned from VR demonstrations, [alfie_gr00t](src/alfie_gr00t/README.md))
- Finds a soda can and picks it up, and puts it in the trash. Combined with driving: brings you a soda, brings the can you point at, or clears a room of cans.
- Takes a small thing you hand him and holds it until told to let go.

**Noticing things**
- Hears household sounds and where they came from: doorbell, knocking, a smoke alarm, breaking glass, a crying baby, a ringing phone. He announces the urgent ones at once and can push them to a phone. ([alfie_senses](src/alfie_senses/README.md))
- Finds anything you name and turns to it ("look at the mug", "where is the remote?"). ([alfie_nanoowl](src/alfie_nanoowl/README.md))

**Body language**
- Nods, shakes and tilts his head, and plays arm gestures (a wave, a shrug, ...) in time with what he says. He rests his arms in idle postures. ([alfie_gestures](src/alfie_gestures/README.md))
- His eyes and the mic array's LED ring show whether he is listening, thinking or talking. ([alfie_mic](src/alfie_mic/README.md))
- Calibrates his own back when asked ("calibrate your back"): folds both arms in first, then homes the back on its limit switch and raises it again, the same sequence as at startup. (alfie_agent "Errands", `calibrate_back`)

**Safety**
- Saying "stop" halts any motion at once, with no wake word needed, also when the policy client has stopped reporting.
- A learned task does not start from a pose it was not trained from: if the arms can't reach the start pose he says so instead.
- A latched e-stop cuts all motion until it is reset. It is set by the mic array's button, a gamepad button or the Foxglove tool panels, or by itself on a servo fault or a tilt. ([alfie_bringup](src/alfie_bringup/README.md) command_mux)

**Teleoperation and tools**
- He can be driven and puppeted in VR (Meta Quest) to record demonstrations. A VR operator can take over a GR00T run to record a correction. ([alfie_vr](src/alfie_vr/README.md))
- Foxglove panels for the bringup services, episode review, servo setup, gesture editing and the map. ([alfie_foxglove_extension](src/alfie_foxglove_extension/README.md))

---

## Package Structure

| Package | What it is |
|---|---|
| [alfie_agent](src/alfie_agent/README.md) | The conversation agent: transcript in, LLM turn with tools, skills and the camera picture, spoken reply out |
| [alfie_asr](src/alfie_asr/README.md) | Hearing: speech and end-of-turn detection, Parakeet transcription, speaker identification |
| [alfie_bringup](src/alfie_bringup/README.md) | Launch files for every bringup group, the body's core nodes (command mux, board status, robot_init, camera, odometry) |
| [alfie_depth](src/alfie_depth/README.md) | Stereo depth from the head cameras and the nvblox obstacle map |
| [alfie_face](src/alfie_face/README.md) | Face recognition (YuNet + SFace on the CPU) and pet recognition |
| [alfie_firmware](src/alfie_firmware/) | Micro-ROS firmware for the five Pico boards (PlatformIO, not built by colcon) and their udev rules |
| [alfie_foxglove_extension](src/alfie_foxglove_extension/README.md) | Alfie's Foxglove panels: Alfie Services, Episode Manager, Servo Tool, Gesture Editor, Map Editor, AlfieVR |
| [alfie_gestures](src/alfie_gestures/README.md) | Keyframed gesture clips, the gesture node that plays them and keeps the arms at rest, and the gesture editor |
| [alfie_gr00t](src/alfie_gr00t/README.md) | GR00T N1.7 integration: inference server and client, episode recording, conversion and review, training config |
| [alfie_llm](src/alfie_llm/README.md) | The local MLC-LLM server (Qwen with vision, OpenAI-compatible API on localhost port 8000) as a ROS node |
| [alfie_mic](src/alfie_mic/README.md) | The reSpeaker XVF3800 mic array: audio stream, DSP and DOA control, LED ring, stop button |
| [alfie_msgs](src/alfie_msgs/README.md) | Custom messages and services for the boards, perception and speech |
| [alfie_nanoowl](src/alfie_nanoowl/README.md) | On-demand open-vocabulary object detection (NanoOWL, TensorRT) |
| [alfie_nav](src/alfie_nav/README.md) | Mapping, localization and driving: RTAB-Map, Nav2, rooms and no-go zones |
| [alfie_room](src/alfie_room/README.md) | Teachable room recognition, and where on the map a picture was taken |
| [alfie_senses](src/alfie_senses/README.md) | Body pose and gestures, household sounds with a direction, object memory |
| [alfie_tools](src/alfie_tools/README.md) | Bench and teleop tools: servotool, joydrive, servo ID setting |
| [alfie_tts](src/alfie_tts/README.md) | Text-to-speech (Libra TTS) through Alfie's speaker |
| [alfie_urdf](src/alfie_urdf/README.md) | Robot description: the URDF and its meshes |
| [alfie_vr](src/alfie_vr/README.md) | VR teleoperation (WebXR, Meta Quest) for driving him and recording demonstrations |
| [alfie_wakeword](src/alfie_wakeword/README.md) | Wake word (openWakeWord), conversation gating and barge-in |
| [micro_ros_setup](src/micro_ros_setup/README.md) | Upstream micro-ROS build tools (submodule) |
| [uros/micro-ROS-Agent](src/uros/micro-ROS-Agent/README.md) | The micro-ROS agent, a fork on the `feature/nested_namespaces` branch (submodule) |
| [uros/micro_ros_msgs](src/uros/micro_ros_msgs/README.md), [uros/drive_base](src/uros/drive_base/README.md) | Upstream message packages from micro_ros_setup's agent workspace (submodules) |

### Nodes

Every node in the workspace, by its `ros2 run <package> <executable>` name.
"Group" is the bringup service that starts it (`alfie@<group>`, see
[systemd/README.md](systemd/README.md)); "by hand" means nothing starts it.

| Package | Executable | Group | What it does |
|---|---|---|---|
| alfie_agent | `agent_node` | agent | The conversation: transcript in, an LLM turn with tools and skills, a spoken reply out; runs skills and errands |
| alfie_asr | `parakeet_asr_node` | agent | Speech detection, end of turn, Parakeet transcription and speaker ID (`asr_node`) |
| alfie_bringup | `master_low_status` | hw | Merges the boards' state into `robotlowstate` and `joint_states`; health checks; servo-fault and tilt auto e-stop |
| | `command_mux` | hw | Per-subsystem priority mux from `cmd/<subsystem>/<source>` to the boards; the latched e-stop; base speed limits |
| | `pico_link_monitor` | hw | USB-resets a Pico (or hub) that has gone silent |
| | `idle_behavior` | hw | Lowest-priority life: eye glow, turning the head to voices and faces, a base turn toward them |
| | `jetson_stats` | hw | Jetson temperatures, load, memory, disk and WiFi, 1 Hz |
| | `robot_init` | init | Startup: head to zero, arms tucked, back homed, startup sound |
| | `gstreamer_camera_node` | camera | The stereo USB camera as wide, center and full JPEG streams per eye, and the left eye at native resolution on demand |
| | `stereo_camera_info_pub` | camera | Calibrated CameraInfo for the wide streams |
| | `imu_bridge` | odom | The back board's BNO085 as `/alfie/imu` |
| | `odom_covariance_relay` | odom | Wheel odometry with covariances, for the EKF |
| | `odom_tf_broadcaster` | odom | Wheel odometry straight to TF, when the EKF is off (`use_ekf:=false`) |
| | `service_manager` | foxglove | Backend of the Alfie Services panel |
| | `odom_check` | by hand | Measures real turns and distances against odometry, to calibrate the base |
| | `doa_calibrate` | by hand | Measures how the reSpeaker's direction of arrival maps to head angles |
| alfie_depth | `depth` | depth | Runs the depth pipeline and restarts it when it ends or stalls |
| | `stereo_decode` | depth | Stereo front end: pairs the eyes' frames by stamp, throttles and decodes them, adds the calibrated CameraInfo |
| | `depth_filter` | depth | Cleans the depth (dark areas, edges, the robot's own body) before nvblox and nav read it |
| | `stereo_calibrate` | by hand | Spoken, headless chessboard calibration of the head cameras |
| alfie_face | `face_node` | perception | Face detection and recognition (YuNet + SFace) |
| | `pet_node` | perception | The household's dogs: NanoOWL finds them, DINOv2 tells them apart |
| alfie_gestures | `gesture_node` | hw | Plays keyframed gesture clips; keeps the arms in rest postures |
| | `gesture_editor` | gesture_editor | Backend of the Gesture Editor panel |
| alfie_gr00t | `groot_client` | groot | Observations to the GR00T server, action chunks to the command mux |
| | `data_recorder` | groot | Records demonstration and takeover episodes as rosbags |
| | `groot_inference_server` | groot_server | The GR00T N1.7 model behind ZMQ (the launch runs it from the Isaac-GR00T venv) |
| | `episode_manager` | episode_manager | Converts, plays, relabels and deletes episodes; backend of the Episode Manager panel |
| alfie_llm | `mlc_llm_serve_node` | agent | Runs the local MLC-LLM server (OpenAI API on port 8000) and reports when it is ready |
| | `llama_serve_node`, `vllm_serve_node`, `ollama_serve_node` | by hand | Alternative LLM servers; not used by bringup |
| alfie_mic | `audio_publisher` | audio | The mic array's AEC-cleaned audio on `audio_frames` |
| | `respeaker_control` | audio | DSP tuning, direction of arrival, LED writes, the mute button as a stop button |
| | `led_behavior` | audio | Chooses what the LED ring shows from the conversation state |
| alfie_nanoowl | `nanoowl_node` | perception | Open-vocabulary detection on request (`nanoowl/detect`) |
| alfie_nav | `nav_helpers` | nav | `guard`, `nav_head`, `view_frame`, `map_filter` and the localizer in one process |
| | `guard` | nav (in nav_helpers) | Keeps Nav2 out of no-go zones, away from drop-offs and off ground he hasn't looked at |
| | `nav_head` | nav (in nav_helpers) | Points the head where he is driving |
| | `view_frame` | nav (in nav_helpers; on its own when mapping) | The camera's view flattened onto the floor, for RTAB-Map |
| | `map_filter` | nav (in nav_helpers) | RTAB-Map's 2D grid cleaned for the planner; the Map Editor panel's backend |
| | `explore` | by hand | Builds the map on his own: frontier goals and look-arounds |
| alfie_room | `room_node` | perception | Room recognition by appearance (DINOv2), and where on the map a view was taken |
| alfie_senses | `senses_node` | perception | `body_node`, `sound_node` and `objects_node` in one process |
| | `body_node` | perception (in senses_node) | Whole-body tracking with pose: pointing, waving, lying down |
| | `sound_node` | perception (in senses_node) | Household sounds with a direction |
| | `objects_node` | perception (in senses_node) | Where everyday things were last seen on the map |
| alfie_tools | `servotool` | servotool | Backend of the Servo Tool panel: servo bring-up and diagnostics |
| | `joydrive` | by hand | USB gamepad driving (`ros2 launch alfie_tools joydrive.launch.py`) |
| alfie_tts | `alfietts` | audio | Libra TTS, streamed clause by clause to the speaker (`tts_node`) |
| alfie_vr | `alfie_teleop_vr` | groot | VR teleop: the WebXR page, and headset and controllers to the command mux |
| alfie_wakeword | `wakeword_node` | agent | Wake word detection, conversation gating and barge-in |

Bringup also runs nodes from outside the workspace: five micro-ROS agents and
robot_state_publisher (`hw`), the robot_localization EKF (`odom`),
foxglove_bridge (`foxglove`), the Isaac ROS stereo network and nvblox
(`depth`), and RTAB-Map and Nav2 (`nav`).

Tools that are not nodes:

| Package | Executable | What it does |
|---|---|---|
| alfie_asr | `replay` | Feeds WAV files through the hearing pipeline |
| alfie_face | `fetch_face_models` | Fetches the face models once, for offline use |
| alfie_senses | `fetch_models` | Fetches the pose and sound models once |
| alfie_tts | `setup_venv` | Builds the TTS venv and fetches its weights |
| alfie_wakeword | `wakeword_recorder` | Records wake word clips through the mic chain and scores models on them |
| alfie_gr00t | `groot_open_loop_eval`, `groot_replay_eval` | Replays training episodes through the server, or through the full client |
| alfie_gr00t | `smoothing_simulator`, `smoothing_analysis`, `ensemble_characterization` | Offline action-smoothing and chunking analysis |

### Outside `src/`

| Path | |
|---|---|
| `alfie_env.sh` | ROS 2 Jazzy, the workspace and the DDS settings every Alfie process shares |
| [systemd/](systemd/README.md) | The bringup user services and the `alfie` command; the nginx proxy for Foxglove and the panels; zram swap and NVMe heartbeat system services |
| [alfienet/](alfienet/) | WiFi hotspot and network management scripts |
| [SETUP.md](SETUP.md) | Environment setup |
| `CLAUDE.md` | Project notes for the GR00T work and the coding agent |
| `rosdep/` | Local rosdep rules for pip packages (see SETUP.md) |

---

## Quick Start

### Prerequisites

- NVIDIA Jetson AGX Orin (Alfie runs the 64GB developer kit)
- ROS2 Jazzy
- Ubuntu 24.04 (JetPack 7.2)

### Setup

For detailed environment setup and dependencies, see **[SETUP.md](SETUP.md)**.

```bash
# Clone the repository
git clone https://github.com/alansrobotlab2/alfiebot_ws.git
cd alfiebot_ws

# Install dependencies
rosdep install --from-paths src --ignore-src -r -y

# Build the workspace (plain build; --symlink-install breaks respawning launches)
colcon build

# ROS 2 Jazzy, the workspace and Alfie's shared ROS settings, in one script
echo 'source ~/alfiebot_ws/alfie_env.sh' >> ~/.zshrc && source ~/.zshrc

# Install the bringup services (start at boot, no sudo)
systemd/install.sh
```

### Running Alfiebot

Alfie starts by himself at boot: bringup runs as fifteen user services, one
per group of nodes (body, camera, depth, nav, agent, GR00T, the Foxglove
tool backends, ...), so any group can be restarted without taking the robot
down.

```bash
alfie status            # every group and its state
alfie restart depth     # one group; the rest keeps running
alfie stop agent        # free the LLM's ~25 GB for GR00T or depth work
alfie logs camera       # follow a group's log
alfie stop / alfie start
```

Groups and details: [systemd/README.md](systemd/README.md). For a run in a
terminal instead, `alfie stop` first, then
`ros2 launch alfie_bringup alfie_bringup.py`.

---

## Documentation

- **[SETUP.md](SETUP.md)** - Detailed installation and configuration guide
- **[systemd/README.md](systemd/README.md)** - Bringup services and the `alfie` command
- **Package READMEs** - one per package, linked in the table above
- **Firmware** - [back board](src/alfie_firmware/picobackdriver/README.md), [drive board](src/alfie_firmware/picomecanumdriver/README.md)
- **[alfienet/](alfienet/)** - Network configuration documentation

---

## Contributing

Contributions are welcome! This is an active research and development project.

---

## License

This project is licensed under the Apache License 2.0 - see the [LICENSE](LICENSE) file for details.

---

## Maintainer

**Alan's Robot Lab**  
alansrobotlab@gmail.com  
[GitHub](https://github.com/alansrobotlab2)

---

<div align="center">
  <sub>Built with ROS2</sub>
</div>


