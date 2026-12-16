# Alfie VR Teleoperation

This package provides VR-based teleoperation for the Alfie robot using a VR headset (Meta Quest browser, WebXR) and controllers.

## Running

Bringup runs it as `/alfie/alfie_teleop_vr_node` in the `groot` group (`alfie_bringup/launch/bringup_groot.launch.py`, the `alfie@groot` user service), with the GR00T client and the episode recorder, and no parameter overrides. `alfie restart groot` restarts all three.

```bash
# To run it standalone instead (with the groot service stopped):
ros2 launch alfie_vr alfie_teleop_vr.py   # or: ros2 run alfie_vr alfie_teleop_vr
```

Then open `https://<robot-ip>:8443` in the headset browser. The page takes its camera video and robot state from the Foxglove bridge through the nginx proxy on 8082. See [CERTIFICATES.md](CERTIFICATES.md) for the self-signed certificate setup.

Python dependencies: `websockets`, `numpy`, `scipy`, `pyyaml` (`pygame` only for the optional debug visualizer).

## How VR takes and releases control

The node publishes to the per-subsystem command_mux inputs `/alfie/cmd/<subsystem>/vr` (priority 100), but only for subsystems it is actually driving. Anything VR has not claimed falls through to the next mux source (GR00T, idle, joy, ...).

| Subsystem | Claimed when | On link loss |
|-----------|--------------|--------------|
| Head | headset is tracked | released immediately (the next mux source takes over); with passthrough on, held until the controllers are gone too |
| Base | a controller is tracked | zero velocity for `base_stop_sec`, then released |
| Left / right arm | first grip on that arm, or Y reset | held at last target (`hold_timeout`) |
| Back | first A/B press, or setting `back_height` | held at last target (`hold_timeout`) |

- A device counts as lost when no data has arrived for `link_timeout` (0.3 s). The browser also sends an explicit release when the XR session ends, the page is hidden, or a controller disconnects. Closing the websocket releases immediately.
- On claim, targets are seeded from the measured pose (`/alfie/robotlowstate`), so nothing moves until you move.
- Published arm and head joint targets are rate-limited to `max_joint_speed` (4 rad/s). Joint targets are clamped to the URDF limits; head targets to `head_*_limit`.
- **E-stop** (`/alfie/estop_state`): VR input is ignored, and the arms and head go limp (the back holds). The targets follow the measured pose meanwhile, so after reset VR resumes from where the robot actually is.
- `hold_timeout < 0` (default) holds arms/back until a new VR session takes over. A positive value releases them after that many seconds without VR input. Note that released arms go limp (firmware watchdog) unless another source commands them; the gesture node catches an arm VR lets go of away from rest and settles it to a rest posture (alfie_gestures README, "The gesture node").
- During a GR00T run VR releases everything and only observes (see below).

## GR00T takeover (correction episodes)

With `groot_takeover` on (the default), VR records corrections of a policy run. The data side (what the episode stores, how it is converted) is in alfie_gr00t `DATA_COLLECTION.md`, "Takeover Episodes".

| Mode | When | What VR does |
|------|------|--------------|
| TELEOP | normal | as above |
| OBSERVE | `/alfie/groot_client/status` reports `ACTIVE` or `CONNECTING` | releases every subsystem, ignores all input but the left stick click, turns passthrough on |
| TAKEOVER | left stick click in OBSERVE (ignored while the e-stop is latched) | claims every subsystem at the commanded pose, gripper included, and stops the base; publishes the latched `/alfie/groot/takeover` event, which stops groot_client and the agent's task; starts recording; turns passthrough off |

In TAKEOVER the head follows headset motion relative to the frozen pose, and each gripper holds until its trigger catches up with it. Grip, sticks and A/B work as in normal teleop. The right stick click ends the episode; VR goes back to TELEOP once the recording has stopped, GR00T is idle and at least 3 s have passed. A run that ends without a click goes straight back to TELEOP.

## VR Controller Mapping

### Head Tracking
The headset orientation (relative to where you faced when the VR session started) drives the head, at 2x gain:
- **Yaw** (looking left/right) → Head yaw servo
- **Pitch** (looking up/down) → Head pitch servo
- **Roll** (tilting head) → Head roll servo

### Left Controller

| Input | Function |
|-------|----------|
| **Thumbstick Y** | Drive forward/backward |
| **Thumbstick X** | Strafe left/right |
| **Thumbstick press** | Toggle passthrough mode; during a GR00T run, take over (see above) |
| **Grip Button (hold)** | Enable left arm tracking |
| **X Button (hold)** | Show the controls key in place of the HUD; release to return (browser only, `web-ui/controls_key.png`) |
| **Y Button** | Move both arms to the zero (ready) pose: forearms folded up, as at the GR00T start |

### Right Controller

| Input | Function |
|-------|----------|
| **Thumbstick X** | Rotate robot left/right |
| **Thumbstick press** | Toggle episode recording (also ends a takeover episode) |
| **A Button** | Lower back to the next preset (0.34 → 0.25 → 0.15 → 0.0 m) |
| **B Button** | Raise back to the next preset (0.0 → 0.15 → 0.25 → 0.34 m) |
| **Grip Button (hold)** | Enable right arm tracking |

### Arm Control (while grip held, either arm)
- **Controller Z movement** (forward/back) → Arm reach (forward/back)
- **Controller Y movement** (up/down) → Arm height (up/down)
- **Controller X movement** (left/right) → Shoulder pan (rotate)
- **Controller pitch rotation** → Wrist pitch
- **Controller roll rotation** → Wrist roll
- **Trigger** → Gripper, proportional (released = open, fully pulled = closed)

Arm control uses **delta tracking**: the arm moves relative to controller movement while the grip button is held.

1. Press and hold the grip button to start tracking
2. Move the controller to move the arm
3. Release the grip button to stop tracking; the arm stays where it is
4. Press grip again to resume from the current position

This lets you reposition your hand in VR space without moving the robot arm.

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `link_timeout` | 0.3 | Seconds without data before a VR device counts as lost |
| `hold_timeout` | -1.0 | Seconds to hold arms/back after link loss before releasing (< 0 = hold) |
| `base_stop_sec` | 0.3 | Seconds of explicit zero velocity after link loss |
| `max_joint_speed` | 4.0 | Rate limit on published arm/head targets (rad/s) |
| `head_yaw_limit` / `head_roll_limit` | 3.142 / 0.35 | Head command limits (rad; yaw is the full ±180° the neck supports) |
| `head_pitch_down_limit` / `head_pitch_up_limit` | 1.230 / 1.047 | Head pitch limits (rad). Down matches the tilt servo's max angle limit, 2850 counts |
| `head_*_multiplier` | 2.0 | Headset → head gain |
| `head_yaw_sign` / `head_pitch_sign` / `head_roll_sign` | -1.0 | Headset → servo direction (servo +yaw turns right, +pitch looks down) |
| `max_linear_vel` / `max_angular_vel` | 0.30 / 1.0 | Joystick velocity scaling, real m/s and rad/s (accel limits are in command_mux). Episodes recorded before 2026-12-06 used 0.15 / 0.5 on a base that did twice what it was told: the same motion, with base velocities logged at half their real value |
| `back_height` | 0.350 | Applied only when set at runtime: commands a back height (clamped to 0.0–0.350 m) |
| `groot_takeover` | true | Observe during GR00T runs and take over with a left stick click. Read at start only |

All but `groot_takeover` can be changed live, e.g. `ros2 param set /alfie/alfie_teleop_vr_node back_height 0.25`.

## Debug Visualizer

Set `enable_debug_viz = True` in `alfie_teleop_vr.py` for a pygame window showing arm kinematics:

| Key | Function |
|-----|----------|
| **L** | View left arm |
| **R** | View right arm |
| **Tab** | Toggle between arms |
| **Q / Esc** | Close visualizer |

## Topics

### Published (command_mux inputs, only while claimed)
- `/alfie/cmd/left_arm/vr`, `/alfie/cmd/right_arm/vr` (alfie_msgs/ArmCmd)
- `/alfie/cmd/head/vr` (alfie_msgs/HeadCmd)
- `/alfie/cmd/back/vr` (alfie_msgs/BackCmd)
- `/alfie/cmd/base/vr` (geometry_msgs/Twist)
- `/alfie/recording/start`, `/alfie/recording/stop` (std_msgs/Bool) - to alfie_gr00t's data_recorder
- `/alfie/groot/takeover` (std_msgs/String, JSON `{stamp_ns, task, run_id, policy_ckpt, takeover_s}`, latched) - the takeover event

### Subscribed
- `/alfie/robotlowstate` (alfie_msgs/RobotLowState) - Robot state feedback
- `/alfie/estop_state` (std_msgs/Bool, latched) - command_mux e-stop latch
- `/alfie/groot_client/status` (std_msgs/String, a Python dict) - whether a GR00T run is active, and the run being corrected
- `/alfie/recording/status` (std_msgs/String: `STOPPED`, `STARTING:...` or `RECORDING:...`) - the recorder's state

## Browser ↔ robot protocol

WebSocket `wss://<robot>:8442`, JSON:
- Pose frame: `{seq, timestamp, headset?, leftController?, rightController?}`. A device key is omitted while that device is not tracked.
- The controls key is a 1920x1080 render of the dark 16:9 controls sheet. Re-render it when the mapping changes.
- `{"type": "release_all", "reason": ...}` and `{"type": "release_hand", "hand": "left"|"right", "reason": ...}`.
- Server → client: `{"command": "passthrough_mode", "active": bool}`.

## Tools and tests

- `alfie_vr/kinematics_test.py` - interactive pygame tool for the arm IK/FK (`python3 kinematics_test.py` from `alfie_vr/alfie_vr/`).
- `scripts/analyze_tf_cdr.py` - prints the CDR byte layout of `/alfie/tf` messages, for debugging the page's JavaScript CDR decoder.
- `graphics/` - sources of the controls key and printed controls sheets; see [graphics/README.md](graphics/README.md) after any mapping change.
- `test/test_estop_reseed.py` (pytest; ROS sourced, no running nodes): VR targets follow the measured pose during an e-stop. `test_flake8.py`, `test_pep257.py` and `test_copyright.py` are the ament linters.
