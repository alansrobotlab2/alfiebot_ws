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
(wake word, speech recognition, a local LLM, text-to-speech), sees (faces,
pets, rooms, open-vocabulary objects, stereo depth), maps and drives himself
around the house, and picks things up with an NVIDIA GR00T N1.7 policy. His
body is driven by five micro-ROS Pico boards.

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

### Key Features

- **Voice Interaction** - wake word, Parakeet speech recognition with speaker identification, barge-in
- **LLM Integration** - Qwen through a local MLC-LLM server; an agent with tools and skills
- **Text-to-Speech** - Libra TTS on the GPU, played through the reSpeaker
- **Manipulation** - GR00T N1.7 policies (pick up a soda can, put it in the trash), trained from VR teleop demonstrations
- **Navigation** - stereo depth and nvblox, RTAB-Map localization and Nav2 on the mecanum base
- **Perception** - faces, pets, rooms, NanoOWL object detection, body pose and household sounds
- **Motor Control** - a priority command mux with a latched e-stop in front of the micro-ROS boards
- **Tools** - Foxglove panels for services, episodes, servos, gestures and maps
- **Network Management** - WiFi hotspot scripts in `alfienet/`

---

## Package Structure

| Package | What it is |
|---|---|
| [alfie_agent](src/alfie_agent/README.md) | The conversation agent: transcript in, LLM turn with tools and skills, spoken reply out |
| [alfie_asr](src/alfie_asr/README.md) | Hearing: speech and end-of-turn detection, Parakeet transcription, speaker identification |
| [alfie_bringup](src/alfie_bringup/README.md) | Launch files for every bringup group, the body's core nodes (command mux, board status, robot_init, camera, odometry) |
| [alfie_depth](src/alfie_depth/README.md) | Stereo depth from the head cameras and the nvblox obstacle map |
| [alfie_face](src/alfie_face/README.md) | Face recognition (YuNet + SFace on the CPU) and pet recognition |
| [alfie_firmware](src/alfie_firmware/) | Micro-ROS firmware for the five Pico boards (PlatformIO, not built by colcon) and their udev rules |
| [alfie_foxglove_extension](src/alfie_foxglove_extension/README.md) | Alfie's Foxglove panels: Alfie Services, Episode Manager, Servo Tool, Gesture Editor, Map Editor, AlfieVR |
| [alfie_gestures](src/alfie_gestures/README.md) | Keyframed gesture clips, the gesture node that plays them and keeps the arms at rest, and the gesture editor |
| [alfie_gr00t](src/alfie_gr00t/README.md) | GR00T N1.7 integration: inference server and client, episode recording, conversion and review, training config |
| [alfie_llm](src/alfie_llm/README.md) | The local MLC-LLM server (Qwen, OpenAI-compatible API on port 8000) as a ROS node |
| [alfie_mic](src/alfie_mic/README.md) | The reSpeaker XVF3800 mic array: audio stream, DSP and DOA control, LED ring, stop button |
| [alfie_msgs](src/alfie_msgs/README.md) | Custom messages and services for the boards, perception and speech |
| [alfie_nanoowl](src/alfie_nanoowl/README.md) | On-demand open-vocabulary object detection (NanoOWL, TensorRT) |
| [alfie_nav](src/alfie_nav/README.md) | Mapping, localization and driving: RTAB-Map, Nav2, rooms and no-go zones |
| [alfie_room](src/alfie_room/README.md) | Teachable room recognition, and where on the map a picture was taken |
| [alfie_senses](src/alfie_senses/README.md) | Body pose and gestures, household sounds with a direction, object memory |
| [alfie_tools](src/alfie_tools/README.md) | Bench and teleop tools: servotool, joydrive, servo ID setting |
| [alfie_tts](src/alfie_tts/README.md) | Text-to-speech (Libra TTS) through the reSpeaker's speaker |
| [alfie_urdf](src/alfie_urdf/README.md) | Robot description: the URDF and its meshes |
| [alfie_vr](src/alfie_vr/README.md) | VR teleoperation (WebXR, Meta Quest) for driving him and recording demonstrations |
| [alfie_wakeword](src/alfie_wakeword/README.md) | Wake word (openWakeWord), conversation gating and barge-in |
| [micro_ros_setup](src/micro_ros_setup/README.md) | Upstream micro-ROS build tools (submodule) |
| [uros/micro-ROS-Agent](src/uros/micro-ROS-Agent/README.md) | The micro-ROS agent, a fork on the `feature/nested_namespaces` branch (submodule) |
| [uros/micro_ros_msgs](src/uros/micro_ros_msgs/README.md), [uros/drive_base](src/uros/drive_base/README.md) | Upstream message packages from micro_ros_setup's agent workspace (submodules) |

Outside `src/`:

| Path | |
|---|---|
| `alfie_env.sh` | ROS 2 Jazzy, the workspace and the DDS settings every Alfie process shares |
| [systemd/](systemd/README.md) | The bringup user services and the `alfie` command; the nginx proxy for Foxglove and the panels; zram swap and NVMe heartbeat system services |
| [alfienet/](alfienet/) | WiFi hotspot and network management scripts |
| [SETUP.md](SETUP.md) | Environment setup |
| `CLAUDE.md` | Project notes for the GR00T work and the coding agent |
| `rosdep/` | Local rosdep rules for pip packages (see SETUP.md) |
| `docs/`, `scripts/`, `RTC_ANALYSIS.md`, `DEADBAND_ANALYSIS.md`, `SMOOTHIT.md` | GR00T and LLM analysis notes and scripts |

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

## Development Status

### Active Tasks

- [ ] Troubleshoot micro ros agent locking out usb when quitting launchfile
- [ ] Evaluate BEST_EFFORT vs RELIABLE QoS for core topics
- [ ] Debug message/video lag after overnight operation
- [ ] Benchmark Foxglove Bridge performance (on-device vs off-device)
- [ ] Fix ServoTool2 memory offset bug affecting EEPROM writes
- [ ] Add rate limiting to ServoTool slider (target: 20Hz)
- [ ] Implement min/max value constraints in ServoTool UI
- [ ] Add raw/degrees/radians unit selector to ServoTool I/O

### Modeling & Simulation

- [ ] Create simplified OnShape CAD model
- [ ] Export URDF for Foxglove Studio visualization
- [ ] Export model to NVIDIA Omniverse

### Hardware Development

- [ ] Build teleoperation rig with Teensy 4.2
- [ ] Implement "high five" gesture interaction

#### Upcoming Hardware Improvements

- [ ] Install dual antennas on head with body extensions
- [ ] Replace 6.6ft USB-C cable with 5ft version
- [ ] Upgrade shoulder bearings

#### Completed Hardware Updates

- [x] Installed smaller diameter middle wheel inserts (reduced turn jiggle)
- [x] Replaced with quieter case fans in base
- [x] Added wiring harness slack for 180° head rotation
- [x] Centered Jetson for improved airflow

---

## Future Roadmap

### Hardware Evolution

- **Base Redesign** - Lower-mounted drive wheels or omniwheel configuration
- **Autonomous Charging** - Docking station with automatic charge detection
- **Cable Management** - Cleaner internal wiring layout

### Software Enhancements

- Advanced behavioral planning and decision-making
- Multi-modal interaction (vision + voice)
- Cloud integration for knowledge updates
- Improved power management and battery monitoring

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


