# GR00T N1.7 Inference Client

This document explains the GR00T N1.7 inference client for Alfiebot (`nodes/groot_client.py`). The client and the inference server both run on the Jetson AGX Orin; the client reaches the server over localhost TCP.

## Timing

| Loop | Rate | Purpose |
|------|------|---------|
| Action step | 15 FPS (`training_fps`) | Advance one action in the current chunk |
| Inference | once per chunk, every `n_action_steps` = 8 action steps (533 ms) | Get the next 16-action chunk from the server |
| Command | **100 Hz** | Publish the current action to the command_mux `groot` inputs |
| Status | 1 Hz | Publish status information |

The command loop runs at 100 Hz. It steps through the chunk at the training rate and passes each target through the rate-limited interpolator, so joints move smoothly between action steps.

Execution (classic mode, `continuous_inference: false`): the first chunk of a run executes from `action[0]`. Every later chunk executes `actions[latency_skip : latency_skip + n_action_steps]` = `actions[3:11]`. The next inference fires when those 8 steps are done (`inference_trigger_step: 8`), and the overflow actions `[11:16]` (333 ms) keep the robot moving until the new chunk arrives. With `rtc_enabled` the client sends the committed actions with each observation (see `core/rtc_prefix.py`).

## Architecture Overview

```
┌──────────────────────────── Jetson AGX Orin ─────────────────────────────────┐
│                                                                              │
│  ┌─────────────────┐    ┌──────────────────┐    ┌─────────────────────────┐  │
│  │  Cameras (4x)   │───▶│ ObservationBridge│───▶│ ZMQAsyncClient          │  │
│  │  CompressedImage│    │ - Sync & fit     │    │ PUSH obs  -> :5556      │  │
│  └─────────────────┘    │ - Extract state  │    │ PULL acts <- :5557      │  │
│  ┌─────────────────┐    │                  │    │ (ZMQClient REQ/REP :5555│  │
│  │  RobotLowState  │───▶│                  │    │  for ping/info/sync)    │  │
│  └─────────────────┘    └──────────────────┘    └───────────┬─────────────┘  │
│                                                             │ 127.0.0.1      │
│                                                             ▼                │
│                       ┌──────────────────────────────────────────────────┐   │
│                       │ groot_inference_server.py (Isaac-GR00T venv)     │   │
│                       │ - 4 JPEG images + 22D state + language (+ RTC)   │   │
│                       │ - INT8 TensorRT full pipeline                    │   │
│                       │ - Returns 16 x 22D actions in physical units     │   │
│                       └───────────────────────┬──────────────────────────┘   │
│                                               ▼                              │
│  ┌──────────────────────┐   ┌────────────────────────────────────────────┐   │
│  │ /alfie/cmd/*/groot   │◀──│ RateLimitedInterpolator + ActionPublisher  │   │
│  │ @ 100 Hz             │   │ - joint rate limit + EMA                   │   │
│  │ (arms, head, back,   │   │ - base velocity cap + accel limit          │   │
│  │  base)               │   │ - e-stop / watchdog check                  │   │
│  └──────────────────────┘   └────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────────────────────────┘
```

## Components

### 1. ObservationBridge (`core/observation_bridge.py`)

Collects and synchronizes sensor data from ROS2 topics:

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/alfie/stereo_camera/left_wide/image_raw/compressed` | CompressedImage | Left wide camera |
| `/alfie/stereo_camera/right_wide/image_raw/compressed` | CompressedImage | Right wide camera |
| `/alfie/stereo_camera/left_center/image_raw/compressed` | CompressedImage | Left center camera |
| `/alfie/stereo_camera/right_center/image_raw/compressed` | CompressedImage | Right center camera |
| `/alfie/robotlowstate` | RobotLowState | Robot state (servos, velocity, IMU) |

**Processing:**
- Uses `ApproximateTimeSynchronizer` with 50ms slop
- Decodes each JPEG and fits it to 352x256 (`core/image_utils.fit_image`: center-crop to the aspect, then resize; a no-op for live frames, which are already 352x256), converts to RGB and re-encodes as JPEG Q95
- Optional `h264_conditioning` (off by default) passes each frame through the training pipeline's H.264 encode/decode
- Extracts the 22D state vector from RobotLowState, in raw physical units

### 2. State Vector (22 dimensions)

```
Index   Description                     Source
------  ----------------------------    --------------------------------
[0]     Base linear velocity X          robotlowstate.current_cmd_vel.linear.x
[1]     Base linear velocity Y          robotlowstate.current_cmd_vel.linear.y
[2]     Base linear velocity Z          robotlowstate.current_cmd_vel.linear.z
[3]     Base angular velocity X         robotlowstate.current_cmd_vel.angular.x
[4]     Base angular velocity Y         robotlowstate.current_cmd_vel.angular.y
[5]     Base angular velocity Z         robotlowstate.current_cmd_vel.angular.z
[6]     Back joint                      robotlowstate.back_state.current_position
[7]     Left shoulder yaw               robotlowstate.servo_state[0].current_location
[8]     Left shoulder pitch             robotlowstate.servo_state[1].current_location
[9]     Left elbow pitch                robotlowstate.servo_state[2].current_location
[10]    Left wrist pitch                robotlowstate.servo_state[3].current_location
[11]    Left wrist roll                 robotlowstate.servo_state[4].current_location
[12]    Left gripper                    robotlowstate.servo_state[5].current_location
[13]    Right shoulder yaw              robotlowstate.servo_state[6].current_location
[14]    Right shoulder pitch            robotlowstate.servo_state[7].current_location
[15]    Right elbow pitch               robotlowstate.servo_state[8].current_location
[16]    Right wrist pitch               robotlowstate.servo_state[9].current_location
[17]    Right wrist roll                robotlowstate.servo_state[10].current_location
[18]    Right gripper                   robotlowstate.servo_state[11].current_location
[19]    Head yaw                        robotlowstate.servo_state[12].current_location
[20]    Head pitch                      robotlowstate.servo_state[13].current_location
[21]    Head roll                       robotlowstate.servo_state[14].current_location
```

### 3. ZMQClient / ZMQAsyncClient (`core/zmq_client.py`, `core/zmq_async_client.py`)

The client speaks Isaac-GR00T's PolicyServer protocol. Live inference uses async PUSH/PULL when `use_async_zmq` is true (the yaml setting): observations are pushed to port 5556 and action chunks come back on 5557. The REQ/REP socket on 5555 is always created; it carries `ping` (readiness), `info` (which checkpoint is loaded) and, with `use_async_zmq: false`, synchronous inference.

**Observation request (Client → Server):**
```python
{
    "endpoint": "get_action",
    "data": {
        "observation": {
            "obs_id": 42,                  # async only: monotonic counter, echoed back
            "timestamp": 12345.678,        # async only: time.monotonic() at push
            "left_wide": b"...",           # JPEG bytes, 352x256
            "right_wide": b"...",
            "left_center": b"...",
            "right_center": b"...",
            "state": [0.0, 0.0, ...],      # 22D, raw physical units
            "language": "find the can and pick it up",
            "prev_actions": [[...], ...],  # RTC only: K x 22 committed actions
            "rtc_frozen_steps": 3,         # RTC only: = latency_skip
        },
    },
}
```

**Action response (Server → Client):**
```python
[
    {"actions": [[...], [...], ...]},      # 16 x 22D, physical units
    {"obs_id": 42, "server_timing": {...}, ...},   # info
]
```

**Serialization:** msgpack with `use_bin_type=True`; numpy arrays use Isaac-GR00T's MsgSerializer encoding.

### 4. ActionPublisher (`core/action_publisher.py`)

Converts each 22D action into the command_mux `groot` inputs (best-effort QoS). There is no `/alfie/robotlowcmd` topic; the mux arbitrates each subsystem separately.

| Action Index | Field | Topic |
|--------------|-------|-------|
| [0-5] | Twist linear.x/y/z, angular.x/y/z | `/alfie/cmd/base/groot` |
| [6] | BackCmd.position (velocity 0.2, acceleration 0.1) | `/alfie/cmd/back/groot` |
| [7-11] | servo 0-4 target_location (left arm) | `/alfie/cmd/left_arm/groot` (ArmCmd) |
| [12] | servo 5 target_location (left gripper) | `/alfie/cmd/left_arm/groot` |
| [13-17] | servo 6-10 target_location (right arm) | `/alfie/cmd/right_arm/groot` (ArmCmd) |
| [18] | servo 11 target_location (right gripper) | `/alfie/cmd/right_arm/groot` |
| [19-21] | servo 12-14 target_location (head) | `/alfie/cmd/head/groot` (HeadCmd) |

**Processing:**
1. No denormalization in the client: the server returns actions in physical units
2. Joints, grippers and back go through the rate-limited interpolator (`rate_limit_*`, 4 rad/s for arms, grippers and head, 0.3 m/s for the back) with a target EMA of `joint_smoothing_alpha` (0.3)
3. Base velocity is capped per axis (`max_base_linear_x/y` 0.30 m/s, `max_base_angular_z` 1.6 rad/s) and acceleration-limited (`max_base_linear_accel` 0.6, `max_base_angular_accel` 3.0)
4. Safety check (e-stop and watchdog only), then publish with the per-group servo speed/acceleration/torque (`servo_*`; speed and acceleration 0 = unlimited, torque arms 1.0, grippers 0.2, head 0.5)

### 5. SafetyMonitor (`utils/safety.py`)

The publish path uses only:

| Check | Value |
|-----------|-------|
| E-stop | `~/estop` true blocks publishing |
| Watchdog timeout | `n_action_steps / training_fps + 1.0` s (1.53 s): no inference result for that long blocks publishing |
| Max consecutive failures | 5 (synchronous REQ/REP loop): the client goes to ERROR |

`safety.py` also holds a joint-limit table and 0.15 m/s / 0.5 rad/s velocity limits, but nothing in the client applies them; joint limits are left to the hardware and base limits come from the `max_base_*` parameters.

### 6. Normalization

The client does not normalize. The server normalizes state and RTC prefixes and unnormalizes actions with the statistics in the checkpoint's `processor_config.json`. `core/normalization.py` is not used by the client.

### 7. Task registry (`task_registry.py`, `config/tasks.yaml`)

The client looks up the current task text in `config/tasks.yaml` (`tasks_file: ""` = the installed copy). On activation it compares the back and head with the task's start pose and logs mismatches. While a run is active it evaluates the task's `done` condition on the measured state; once it holds for `hold_s`, the client holds the current pose with the base stopped and pauses inference until the task text changes or the client is deactivated. A task text that is not in the registry still runs but never reports done.

## Running the Client

### Prerequisites

1. **Install Python dependencies.** The client runs on system python:
```bash
sudo apt install python3-zmq python3-msgpack
```

2. **Build the package:**
```bash
cd ~/alfiebot_ws
colcon build --packages-select alfie_gr00t
source install/setup.zsh
```

3. **Ensure the inference server is running** (`alfie status`; the `groot_server` group, see `ORIN_AGX_SERVER.md`).

### Normal operation

Bringup runs the client as the `alfie@groot` user service (`alfie_bringup/launch/bringup_groot.launch.py` includes `groot_inference.launch.py`). Restart it with `alfie restart groot`. Stop the service (`alfie stop groot`) before launching a client by hand: a second client would also answer the activate topic. The launch respawns the client 2 s after a crash.

Once the server answers a ping, the client latches `True` on `/alfie/groot_client/ready`; robot_init waits for that before the startup sound.

### Transport Modes

| Mode | Address | Use |
|------|---------|-----|
| **TCP** | `tcp://127.0.0.1:5555` (REQ/REP), 5556/5557 (async) | The only transport the server binds (default) |
| **IPC** | `ipc:///tmp/groot_inference.sock` | Still accepted by the client for REQ/REP, but `groot_inference_server.py` binds TCP only, so nothing listens there |

Async PUSH/PULL always uses TCP to `server_host`.

### Launch Methods

**Default (everything from `groot_client.yaml`):**
```bash
ros2 launch alfie_gr00t groot_inference.launch.py
```

Launch arguments override the yaml for one run. Only these exist: `transport`, `server_host`, `server_port`, `ipc_path`, `use_async_zmq`, `async_push_port`, `async_pull_port`, `task_description`, `enable_safety_limits`, `base_smoothing_alpha`, `joint_smoothing_alpha`, `action_chunk_size`, `n_action_steps`, `latency_skip`, `inference_trigger_step`, `chunk_blend_steps`, `interpolate_actions`, `continuous_inference`, `rtc_enabled`, `rtc_overlap_steps`, `deadband_back`, `deadband_left_arm`, `deadband_right_arm`, `deadband_head`, `back_max_height`, `csv_log_path`.

**Custom task description** (must match a `text` in `config/tasks.yaml` character for character to get a done condition):
```bash
ros2 launch alfie_gr00t groot_inference.launch.py \
    task_description:="put the can in the trash can"
```

**4-step server** (RTT about 100 ms):
```bash
ros2 launch alfie_gr00t groot_inference.launch.py latency_skip:=2
```

**Running the node directly** (the yaml is keyed `/alfie/groot_client`, so the namespace is needed):
```bash
ros2 run alfie_gr00t groot_client \
  --ros-args -r __ns:=/alfie --params-file /home/alfie/alfiebot_ws/src/alfie_gr00t/config/groot_client.yaml
```

### Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/alfie/groot_client/activate` | std_msgs/Bool | sub | Activate (true) / deactivate (false) inference |
| `/alfie/groot_client/estop` | std_msgs/Bool | sub | Software e-stop (true) / reset (false) |
| `/alfie/groot_client/task_description` | std_msgs/String | sub | Update the task text; releases a finished task's hold |
| `/alfie/estop_state` | std_msgs/Bool | sub, latched | command_mux e-stop latch: ends a run, blocks activation |
| `/alfie/groot/takeover` | std_msgs/String | sub, latched | VR takeover (alfie_teleop_vr): ends a run without the servo-disable stop |
| `/alfie/groot_client/status` | std_msgs/String | pub, 1 Hz | Python dict repr: `state`, `active`, `task`, `run_id`, `run_s`, `policy_ckpt`, `task_done`, `last_stop`, `zmq`, `observation`, `action`, `safety` |
| `/alfie/groot_client/ready` | std_msgs/Bool | pub, latched | False at start, True once the server answers a ping |
| `/alfie/cmd/{base,back,left_arm,right_arm,head}/groot` | Twist / BackCmd / ArmCmd / HeadCmd | pub, 100 Hz | Commands to command_mux |

### Activating the Client

The client starts in IDLE state. The agent starts tasks through its skills (task text, then activate), and `scripts/ab_trial.py` runs a trial from the task's start pose. By hand:

```bash
# Activate inference
ros2 topic pub --once /alfie/groot_client/activate std_msgs/Bool "data: true"

# Deactivate
ros2 topic pub --once /alfie/groot_client/activate std_msgs/Bool "data: false"

# Emergency stop
ros2 topic pub --once /alfie/groot_client/estop std_msgs/Bool "data: true"

# Update task
ros2 topic pub --once /alfie/groot_client/task_description std_msgs/String "data: 'put the can in the trash can'"
```

Activating by hand skips the start pose; the policy expects back 0.34 m, arms tucked and head centred.

### Configuration

Edit `config/groot_client.yaml` (restart the client afterwards). Key settings:

```yaml
/alfie/groot_client:
  ros__parameters:
    transport: "tcp"
    server_host: "127.0.0.1"
    server_port: 5555
    use_async_zmq: true            # code default false
    async_push_port: 5556
    async_pull_port: 5557

    inference_timeout_ms: 5000
    action_chunk_size: 16          # = the checkpoint horizon
    training_fps: 15.0             # code default 10.0
    n_action_steps: 8
    latency_skip: 3                # 2 for a 4-step server
    inference_trigger_step: 8
    chunk_blend_steps: 0           # code default 2
    rtc_enabled: true              # code default false
    rtc_overlap_steps: 6
    task_description: "find the can and pick it up"
    tasks_file: ""

    enable_safety_limits: true
    base_smoothing_alpha: 1.0
    joint_smoothing_alpha: 0.3     # code default 0.95
    rate_limit_enabled: true
    csv_log_path: "/tmp/groot_client_debug.csv"
    back_init_height: 0.34
    continuous_inference: false
```

Several code defaults differ from the yaml (marked above, plus the rate limits and servo speeds); the yaml is what runs.

## State Machine

```
         ┌──────────┐◀──── /activate false, /estop_state true,
         │   IDLE   │◀──── VR takeover (from ACTIVE)
         └────┬─────┘◀─────────────────────────────┐
              │ /activate true                     │
              ▼                                    │
         ┌──────────┐                              │
         │CONNECTING│◀──────────┐ /activate true   │
         └────┬─────┘           │                  │
              │                 │                  │
     ┌────────┴────────┐        │                  │
     │ success    fail │        │                  │
     ▼                 ▼        │                  │
┌──────────┐     ┌──────────┐───┘                  │
│  ACTIVE  │────▶│  ERROR   │ 5 sync failures      │
└────┬─────┘     └──────────┘                      │
     │                                             │
     │ /estop true (from any state)                │
     ▼                                             │
┌──────────┐                                       │
│  E_STOP  │───────────────────────────────────────┘
└──────────┘  /estop false
```

- Activation is refused while in E_STOP or while `/alfie/estop_state` is true.
- `/activate false` publishes a stop (zero base velocity, servos disabled); the robot e-stop and VR takeover end the run without it.
- A finished task stays ACTIVE: pose held, base stopped, inference paused (`task_done` in the status).

## Inference Server

The server is `scripts/groot_inference_server.py`, run from the Isaac-GR00T venv by `launch/groot_server.launch.py` (the `alfie@groot_server` service) with the settings in `config/groot_server.yaml`. It binds REQ/REP on 127.0.0.1:5555 (endpoints `ping`, `info`, `get_action`) and async PULL 5556 / PUSH 5557, and only answers a ping once the model is loaded and warmed up. See `ORIN_AGX_SERVER.md`.

The ROS2 node `groot_server` (`nodes/groot_server.py`) imports a `GrootInferenceServer` class that `groot_inference_server.py` no longer has, so it does not start.

## Episode Replay Mode

The standalone server can serve a recorded episode instead of running the model (Isaac-GR00T `ReplayPolicy`). The client needs no changes. Replay looks up the modality config in Isaac-GR00T's built-in table, which has no entry for `NEW_EMBODIMENT` unless `alfiebot_config.py` is registered, so check that it starts before relying on it.

### How It Works

1. `--dataset-path` enables replay; the server loads episode `--episode-index` from the LeRobot dataset
2. Each request returns the next 16-step action horizon from the episode
3. Each request advances the replay by `--execution-horizon` steps (default 16)
4. Past the end of the episode the server pads with the last action
5. There is no warmup and no RTC in replay mode

### Dataset Location

Datasets live in session folders under `~/alfie_data/raw`, for example:
```
/home/alfie/alfie_data/raw/2026-11-11_s01_hw2/lerobot/
├── data/chunk-000/
│   ├── episode_000000.parquet
│   └── ...
├── meta/
│   ├── info.json
│   ├── episodes.jsonl
│   └── ...
└── videos/chunk-000/
    └── ...
```

### Running Replay

Stop the deployed server first (`alfie stop groot_server`; it holds port 5555), then from `~/Isaac-GR00T` with the venv active:

```bash
python ~/alfiebot_ws/src/alfie_gr00t/alfie_gr00t/scripts/groot_inference_server.py \
    --host 127.0.0.1 --embodiment NEW_EMBODIMENT \
    --dataset-path /home/alfie/alfie_data/raw/2026-11-11_s01_hw2/lerobot \
    --episode-index 0 --execution-horizon 8
```

Then activate the client and watch the commands:
```bash
ros2 topic pub --once /alfie/groot_client/activate std_msgs/Bool "data: true"
ros2 topic echo /alfie/cmd/right_arm/groot
```

Afterwards: `alfie start groot_server`.

## Troubleshooting

### Server not ready
```bash
ros2 topic echo /alfie/groot_client/ready --once   # true once the server answers a ping
ss -ltn | grep -E ':555[567]'                     # server ports listening
```

### No Observations
```bash
# Check camera topics
ros2 topic hz /alfie/stereo_camera/left_wide/image_raw/compressed

# Check robot state
ros2 topic echo /alfie/robotlowstate --once
```

### Check Status
```bash
ros2 topic echo /alfie/groot_client/status
```

## File Structure

```
alfie_gr00t/
├── alfie_gr00t/
│   ├── core/
│   │   ├── observation_bridge.py       # ROS2 sensor collection
│   │   ├── image_utils.py              # 352x256 fit_image
│   │   ├── zmq_client.py               # REQ/REP (ping, info, sync inference)
│   │   ├── zmq_async_client.py         # PUSH/PULL live inference
│   │   ├── rtc_prefix.py               # RTC committed-action prefix
│   │   ├── rate_limited_interpolator.py
│   │   ├── action_publisher.py         # command_mux groot inputs
│   │   ├── chunk_buffer.py             # continuous mode only
│   │   ├── action_smoother.py          # continuous mode only
│   │   ├── action_interpolator.py      # used only with rate_limit_enabled false
│   │   └── normalization.py            # not used by the client
│   ├── utils/
│   │   └── safety.py                   # e-stop, watchdog
│   ├── task_registry.py                # config/tasks.yaml loader
│   ├── nodes/
│   │   └── groot_client.py             # Main ROS2 node
│   └── scripts/
│       ├── groot_inference_server.py   # The server
│       └── ab_trial.py                 # One trial from the start pose
├── config/
│   ├── groot_client.yaml
│   ├── groot_server.yaml
│   └── tasks.yaml
├── launch/
│   ├── groot_inference.launch.py       # Client
│   └── groot_server.launch.py          # Server
└── GROOT_CLIENT.md                     # This document
```
