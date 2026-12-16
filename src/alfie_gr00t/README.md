# alfie_gr00t

NVIDIA GR00T N1.7 integration for Alfie robotics platform - Can-Do Challenge Edition

## Mission: Can-Do Challenge (February 2025)

Train a GR00T policy for Alfie to autonomously:
1. **Find** a soda can on the floor
2. **Identify** the soda can among other objects
3. **Pick up** the soda can successfully

## Mission Parameters:
1. Back Height set at 0.100 Meters (the can_do_challenge recordings, hw1 in
   `config/hardware.yaml`; the CleanTheRoom recordings the deployed checkpoint
   was trained on start at 0.34 m, the `tucked` pose in `config/tasks.yaml`)
2. All Episodes captured with right hand
3. Can always placed radially at any angle within 1 to 3 feet of robot
4. Can is always right side up
5. Can can be facing any direction
6. Alfie will:
  - turn head to find can, right first, then left
  - turn to face the can 
  - then approach to 1.25 foot from right corner of base
  - pick up the can, centered, right side up, 1 foot from the floor (approx)
7. (bonus) Alfie will set the can back down, 1 foot from center of robot

The trained tasks are in `config/tasks.yaml`: `pick_up_soda_can` (policy text
"find the can and pick it up") and `put_soda_can_in_trash` ("put the can in
the trash can"). There is no set-down task yet.

## GR00T N1.7 Overview

GR00T (Generalist Robot 00 Technology) N1.7 is NVIDIA's foundation model for humanoid robotics that enables:
- Vision-language-action (VLA) learning
- Real-world imitation learning from demonstrations
- Multi-modal input: RGB cameras, proprioception and a language instruction
- End-to-end visuomotor policies
- Direct deployment on Jetson platforms

On Alfie the policy sees four 352x256 camera views (`left_wide`,
`right_wide`, `left_center`, `right_center`), the 22D state and the task
string, and returns a chunk of 16 future 22D actions at 15 FPS
(`alfiebot_config.py`; the deployed checkpoint's `processor_config.json` is
what the server actually uses). Code: [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T).

### 22D State/Action Vector

| Index | Part | |
|-------|------|---|
| 0:6 | base velocity | linear xyz, angular xyz |
| 6 | back | height, m |
| 7:12 | left arm | shoulder yaw, shoulder pitch, elbow pitch, wrist pitch, wrist roll |
| 12 | left gripper | |
| 13:18 | right arm | as the left arm |
| 18 | right gripper | |
| 19:22 | head | yaw, pitch, roll |

## System Architecture

```
┌───────────────────────────────────────────────────────────────────┐
│              Real-World Data Collection (Alfie)                   │
├───────────────────────────────────────────────────────────────────┤
│  VR teleoperation                                                 │
│  - data_recorder: MCAP bags of the 4 compressed camera streams    │
│    and /alfie/robotlowstate, one folder per recording session     │
│  - episode_manager: convert (rosbag_to_groot.py), review, relabel │
│  - Takeover episodes: corrections recorded during a GR00T run     │
└───────────────────────────────────────────────────────────────────┘
                              │
                              ▼ build_views.py, sync_sessions.py
┌───────────────────────────────────────────────────────────────────┐
│                   Training Machine                                │
├───────────────────────────────────────────────────────────────────┤
│  Isaac-GR00T launch_finetune.py                                   │
│  - Base model GR00T N1.7 3B, modality config alfiebot_config.py   │
│  - Checkpoint carries processor_config.json (stats, actions)      │
└───────────────────────────────────────────────────────────────────┘
                              │
                              ▼ INT8 full-pipeline TensorRT engines
┌───────────────────────────────────────────────────────────────────┐
│        Alfie (Jetson AGX Orin 64GB)                               │
├───────────────────────────────────────────────────────────────────┤
│  groot_inference_server.py     │  groot_client (ROS 2 node)       │
│  - Isaac-GR00T venv            │  - 4 cameras + 22D state         │
│  - TensorRT engines, RTC       │  - ZMQ over localhost            │
│  - 127.0.0.1:5555/5556/5557    │  - /alfie/cmd/<part>/groot 100 Hz│
└───────────────────────────────────────────────────────────────────┘
```

Server and client both run on the Orin and talk over localhost TCP: REQ/REP
on 5555 (ping, sync inference), async PUSH/PULL on 5556/5557 (live
inference, `use_async_zmq: true`).

## Current Deployment

From `config/groot_server.yaml` and `config/groot_client.yaml`:

| Setting | Value |
|---------|-------|
| Checkpoint | `~/Isaac-GR00T/checkpoints/alfie/checkpoint-v4-40000` (16-step horizon) |
| Engines | `~/Isaac-GR00T/gr00t_trt_deployment/alfie_v4_40k_int8_rtc/engines`, per-step action-head engines (`fused_action_head: false`) |
| Denoising steps | 8 |
| RTC | server `rtc: true`, client `rtc_enabled: true`, `rtc_overlap_steps: 6` |
| Client chunking | `action_chunk_size` 16, `n_action_steps` 8, `latency_skip` 3, `inference_trigger_step` 8: executes actions[3:11] |
| Rates | 15 FPS action steps (`training_fps`), 100 Hz command output |

The deployed checkpoint has a RELATIVE back action (its
`processor_config.json`); `alfiebot_config.py` makes the back ABSOLUTE from the
next retrain on.

## Hardware

### Training Workstation
- **NVIDIA RTX 5090** (32GB VRAM)
  - Fine-tuning with Isaac-GR00T (`gr00t/experiment/launch_finetune.py`)

### Deployment Platform (Alfie Robot)
- **NVIDIA Jetson AGX Orin 64GB** developer kit (Gen2; Gen1 was an Orin NX 16GB, hw1)
  - **JetPack 7.2.1** (L4T r39.2.1), Ubuntu 24.04
  - ROS 2 Jazzy
  - Runs both the inference server and the client

### Sensors (Alfie Platform)
- Stereo camera, published as four compressed views under `/alfie/stereo_camera/`
  (`left_wide`, `left_center`, `right_center`, `right_wide`)
- Servo position feedback, back height and base velocity in `/alfie/robotlowstate`
- ReSpeaker microphone (not used by the policy)

### Actuators
- Two arms, 5 joints each, with a 1-DOF gripper
- 1-DOF back that raises and lowers the arms
- 3-DOF neck
- Mecanum base

## Software Stack

- Ubuntu 24.04, ROS 2 Jazzy
- Client and other nodes: system python. Needs `python3-zmq` and
  `python3-msgpack` (apt); `av` only when `h264_conditioning` is on
- Server: an Isaac-GR00T checkout at `~/Isaac-GR00T` and its `.venv` (torch,
  TensorRT). `groot_server.launch.py` runs the server with that interpreter
- Scripts that need pyarrow/pandas (`build_views.py`, the converter, the
  episode manager's parquet edits) also run with the Isaac-GR00T venv python

## Running

Bringup starts everything as user services: `alfie@groot_server` (the
server, `launch/groot_server.launch.py`), `alfie@groot` (the client
and the data recorder) and `alfie@episode_manager`. Restart one with
`alfie restart groot_server` / `alfie restart groot`. The server takes 1-4
minutes to load; the client latches `/alfie/groot_client/ready` once the
server answers a ping.

```bash
# One trial: start pose from tasks.yaml, set the task text, activate, stop after --duration
python3 src/alfie_gr00t/alfie_gr00t/scripts/ab_trial.py --task pick_up_soda_can --duration 45

# Or by hand
ros2 topic pub --once /alfie/groot_client/task_description std_msgs/msg/String "{data: 'find the can and pick it up'}"
ros2 topic pub --once /alfie/groot_client/activate std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /alfie/groot_client/activate std_msgs/msg/Bool "{data: false}"
```

See ORIN_AGX_SERVER.md (server), GROOT_CLIENT.md (client) and
DATA_COLLECTION.md (recording, conversion, training sets).

## ROS2 Package Structure

```
alfie_gr00t/
├── alfie_gr00t/
│   ├── alfiebot_config.py               # Training modality config (cameras, 22D state/action, horizon, representations)
│   ├── dataset_paths.py                 # Where sessions live (~/alfie_data/raw/<session>/)
│   ├── task_registry.py                 # Loader + done/close condition evaluator for config/tasks.yaml
│   ├── recording_context.py             # Operator-set facts stored with every episode
│   ├── training_views.py                # Rules for turning closed sessions into a training build
│   ├── nodes/
│   │   ├── groot_client.py              # Inference client (entry point groot_client)
│   │   ├── data_recorder.py             # Episode recorder (entry point data_recorder)
│   │   └── groot_server.py              # Older ROS 2 server wrapper (entry point groot_server); imports
│   │                                    #   GrootInferenceServer, which groot_inference_server.py no longer has
│   ├── core/
│   │   ├── observation_bridge.py        # Cameras + state -> 352x256 JPEGs + 22D state
│   │   ├── image_utils.py               # Image size and fit_image (crop + resize)
│   │   ├── zmq_client.py                # REQ/REP client (ping, sync inference, evals)
│   │   ├── zmq_async_client.py          # PUSH/PULL client (live inference)
│   │   ├── rtc_prefix.py                # Committed-action prefix sent for RTC
│   │   ├── action_publisher.py          # Base limits, servo config, CSV logs, /alfie/cmd/<part>/groot
│   │   ├── rate_limited_interpolator.py # Per-joint speed limits at 100 Hz
│   │   ├── action_interpolator.py       # Linear / cubic-spline interpolation (rate limiter off)
│   │   ├── chunk_buffer.py              # Temporal ensembling (continuous mode)
│   │   ├── action_smoother.py           # Savitzky-Golay / Butterworth filters
│   │   └── normalization.py             # State/action normalization from training stats
│   ├── utils/safety.py                  # Joint position/velocity limits
│   ├── viz/visualizer.py                # Gradio visualizer (used only by nodes/groot_server.py)
│   ├── episode_manager/                 # Episode review web app (entry point episode_manager, port 7880)
│   └── scripts/
│       ├── groot_inference_server.py    # The inference server (entry point groot_inference_server; run from the Isaac-GR00T venv)
│       ├── ab_trial.py                  # One robot trial from a task's start pose
│       ├── rtc_ab_analysis.py           # Compare live runs from the client's CSV/JSONL logs
│       ├── hybrid_image_test.py         # Saved live images + GT state through the server; Test 7 = consistency
│       ├── groot_open_loop_eval.py      # Replay an episode through the server vs ground truth (entry point)
│       ├── groot_replay_eval.py         # Same, through the client-side pipeline (entry point)
│       ├── rtc_validate.py              # Check the server's native RTC path offline (Isaac-GR00T venv)
│       ├── action_horizon_analysis.py   # How k-step-ahead predictions agree with fresh inference
│       ├── overlapped_execution_test.py # Sequential vs overlapped execution, caches horizons
│       ├── ensemble_characterization.py # Ensemble weighting from overlapping horizons (entry point)
│       ├── smoothing_simulator.py       # Offline temporal-ensembling simulator (entry point)
│       ├── smoothing_analysis.py        # Smoothness metrics and scoreboard (entry point)
│       ├── smoothing_sweep.py           # Parameter sweep over groot_replay_eval.py
│       ├── compare_rosbag_vs_training.py # What H.264 does to training images
│       └── dump_episode_csv.py          # Episode actions from parquet to CSV
├── launch/
│   ├── groot_server.launch.py           # Server from groot_server.yaml, Isaac-GR00T venv
│   ├── groot_inference.launch.py        # Client from groot_client.yaml
│   ├── data_collection.launch.py        # Data recorder
│   └── capture_training.py              # Includes data_collection.launch.py (bringup provides camera + VR)
├── config/
│   ├── groot_server.yaml                # Server settings (checkpoint, engines, steps, RTC, ports)
│   ├── groot_client.yaml                # Client parameters
│   ├── tasks.yaml                       # Task registry: task text, start pose, time cap, done conditions
│   ├── objects.yaml                     # Objects tasks act on
│   └── hardware.yaml                    # Hardware versions (hw1, hw2)
├── scripts/
│   ├── rosbag_to_groot.py               # Bags -> GR00T LeRobot v2 (MP4 + parquet)
│   ├── build_views.py                   # Training build from closed sessions
│   ├── sync_sessions.py                 # Copy closed sessions to/from the training machine
│   ├── backfill_sessions.py             # Move a pre-session dataset into sessions
│   ├── update_task_index.py             # Rewrite parquet task_index from episodes.jsonl
│   ├── check_topics.sh                  # Are the recording topics up?
│   └── record_demo.sh                   # Recording convenience wrapper
├── test/                                # pytest: task registry, sessions, training views, lint
├── package.xml
├── setup.py
└── setup.cfg
```

## Key Topics and Interfaces

### Subscribed Topics (groot_client)
```python
# Camera input (4 stereo views, compressed)
/alfie/stereo_camera/left_wide/image_raw/compressed     # sensor_msgs/CompressedImage
/alfie/stereo_camera/right_wide/image_raw/compressed    # sensor_msgs/CompressedImage
/alfie/stereo_camera/left_center/image_raw/compressed   # sensor_msgs/CompressedImage
/alfie/stereo_camera/right_center/image_raw/compressed  # sensor_msgs/CompressedImage

# Robot state (proprioception)
/alfie/robotlowstate                    # alfie_msgs/RobotLowState

# Control
/alfie/groot_client/activate            # std_msgs/Bool
/alfie/groot_client/estop               # std_msgs/Bool
/alfie/groot_client/task_description    # std_msgs/String
/alfie/estop_state                      # std_msgs/Bool, the robot's e-stop (latched)
/alfie/groot/takeover                   # std_msgs/String, VR takeover (latched)
```

### Published Topics (groot_client)
```python
# Robot commands: command_mux "groot" inputs, 100 Hz
/alfie/cmd/left_arm/groot               # alfie_msgs/ArmCmd
/alfie/cmd/right_arm/groot              # alfie_msgs/ArmCmd
/alfie/cmd/head/groot                   # alfie_msgs/HeadCmd
/alfie/cmd/back/groot                   # alfie_msgs/BackCmd
/alfie/cmd/base/groot                   # geometry_msgs/Twist
# Status
/alfie/groot_client/status              # std_msgs/String, 1 Hz
/alfie/groot_client/ready               # std_msgs/Bool, latched once the server answers a ping
```

The data recorder also records the `camera_info` topics, `/alfie/tf`,
`/alfie/tf_static`, `/alfie/robot_description` and `/alfie/groot/takeover`
(DATA_COLLECTION.md).

## Documents

| File | What it covers |
|------|----------------|
| ORIN_AGX_SERVER.md | Running the server on the Orin |
| GROOT_SERVER.md | Server protocol and internals |
| GROOT_CLIENT.md | Client node, parameters, topics |
| DATA_COLLECTION.md | Recording, takeover episodes, episode review, conversion, training builds |
| QUICK_REFERENCE.md | Data collection commands |
| RTC_AB_RUNBOOK.md | RTC A/B trials on the robot |
| CLIENT_SERVER.md | Latency and chunk-execution design notes, with results |
| ACTION_SMOOTHING.md | Temporal ensembling and filter benchmarks |
| SMOOTHIT.md | The Jul 2026 smoothing replay sweep (alpha 0.3, Butterworth 3 Hz) |
| DEADBAND_ANALYSIS.md | The per-joint deadband filter for N1.6 inference jitter (off now) |
| RTC_ANALYSIS.md | RTC on N1.6: the >= 4 denoising steps finding (N1.7 differs: ORIN_AGX_SERVER.md) |
| ALFIE_G1_MIGRATION.md, G1_CONTROL.md, SMOOTH_GROOT.md | Smoothing in NVIDIA's reference deployments and how it was carried over |
| ALFIE_GR00T_REFACTOR.md, PHASE2_SUMMARY.md | Earlier refactor and data-pipeline records |

## Resources

- [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T)
- [NVIDIA GR00T Project Page](https://developer.nvidia.com/project-gr00t)
- [JetPack Documentation](https://developer.nvidia.com/embedded/jetpack)
- [TensorRT Documentation](https://docs.nvidia.com/deeplearning/tensorrt/)

## Original Plan (2025-12-29)

The sections from here to the Timeline Summary are the plan as written on
2025-12-29, for GR00T N1.6 on the Gen1 Orin NX 16GB. They are kept as a
record; the checkboxes are as they were then. What was built differs:

- GR00T N1.7, fine-tuned with Isaac-GR00T. There is no ONNX export or
  quantization step in this package: the server loads Isaac-GR00T's INT8
  full-pipeline TensorRT engines (`~/Isaac-GR00T/gr00t_trt_deployment/`).
- Inference runs on the Jetson AGX Orin 64GB as two processes, a server and a
  ROS 2 client, at 15 FPS action steps and 100 Hz command output.
- The policy takes the four RGB views at 352x256 (no square resize, no
  depth), the 22D state and a task string.
- Commands go to the command_mux `groot` inputs (`/alfie/cmd/<part>/groot`);
  there is no `/alfie/robotlowcmd` topic.
- Data is recorded with VR teleop into recording sessions under
  `~/alfie_data/raw` (DATA_COLLECTION.md).

### Implementation Roadmap

#### Phase 1: Environment Setup (Week 1)
**Training Workstation (RTX 5090):**
- [ ] Install GR00T SDK n1.6 and dependencies
- [ ] Download pre-trained GR00T n1.6 foundation model
- [ ] Verify GPU compute capability and drivers
- [ ] Set up Python virtual environment
- [ ] Install PyTorch, ONNX tools, TensorRT

**Alfie Robot (Jetson Orin NX):**
- [ ] Verify JetPack 6.2.1 installation
- [ ] Configure ROS2 Jazzy workspace with alfie_gr00t package
- [ ] Install TensorRT 10.x runtime
- [ ] Set up camera calibration
- [ ] Verify all sensor topics publishing correctly

#### Phase 2: Teleoperation & Data Collection (Week 1-3)
- [X] Set up teleoperation system for Alfie:
  - [X] Implement ROS2 teleoperation node
  - [X] VR controller or gamepad control
  - [X] Joint-level control interface
  - [X] Gripper open/close commands
- [X] Implement data recording pipeline:
  - [X] Record RGB camera streams (4 stereo streams, compressed)
  - [X] Record joint states (positions, velocities)
  - [X] Record gripper states (gdb0, gdb1)
  - [X] Record base commands (backcmd)
  - [X] Timestamp synchronization (automatic via ROS2 bag)
  - [X] ROS2 bag storage format (MCAP + zstd compression)
- [ ] Collect real-world demonstrations:
  - [ ] 500+ successful can pickup trajectories
  - [ ] Varying can positions and orientations
  - [ ] Different lighting conditions
  - [ ] Multiple starting configurations
  - [ ] Multiple environments
- [ ] Label and validate demonstration quality:
  - [ ] Mark successful vs failed attempts
  - [ ] Annotate grasp quality
  - [ ] Filter out corrupted recordings

#### Phase 3: GR00T Policy Fine-Tuning (Week 3-5)
- [ ] Prepare training dataset:
  - [ ] Convert ROS2 bags to GR00T format
  - [ ] Preprocess observations (resize, normalize)
  - [ ] Augment data (flips, color jitter, noise)
  - [ ] Split train/val/test sets (80/10/10)
- [ ] Configure GR00T n1.6 fine-tuning:
  - [ ] Load pre-trained foundation model
  - [ ] Define observation space (RGB, depth, joint states)
  - [ ] Define action space (arm joints, gripper, base Twist)
  - [ ] Set learning rate and batch size
  - [ ] Configure behavior cloning loss
- [ ] Train on RTX 5090:
  - [ ] Fine-tune GR00T on Alfie demonstrations
  - [ ] Monitor training loss and validation metrics
  - [ ] Save checkpoints every N iterations
  - [ ] Early stopping on validation plateau
  - [ ] Target <0.01 demonstration loss

#### Phase 4: Model Quantization & Optimization (Week 5-6)
- [ ] **Export to ONNX**:
  - [ ] Export trained PyTorch model to ONNX format
  - [ ] Verify ONNX model outputs match PyTorch
  - [ ] Simplify ONNX graph (remove unused nodes)
- [ ] **INT8 Quantization**:
  - [ ] Collect calibration dataset (1000+ diverse observations)
  - [ ] Run PTQ (Post-Training Quantization) to INT8
  - [ ] Measure accuracy degradation (target <2% drop)
  - [ ] Fine-tune quantization-aware if needed
- [ ] **TensorRT Engine Building**:
  - [ ] Build TensorRT engine for Jetson Orin NX
  - [ ] Enable DLA (Deep Learning Accelerator) if applicable
  - [ ] Optimize for INT8 throughput
  - [ ] Target <30ms inference latency
- [ ] **Validation**:
  - [ ] Test quantized model in Isaac Sim
  - [ ] Compare success rates: FP32 vs INT8
  - [ ] Profile memory usage on Jetson
  - [ ] Benchmark inference FPS

#### Phase 5: Jetson Deployment (Week 6-7)
- [ ] **Jetson Setup** (already on JetPack 6.2.1):
  - [ ] Verify JetPack 6.2.1 components
  - [ ] Install/verify TensorRT 10.x runtime
  - [ ] Configure power mode (15W or 25W)
  - [ ] Optimize CPU/GPU clocks for inference
  - [ ] Set up NVMe SSD for model storage (if available)
- [ ] **ROS2 Integration**:
  - [ ] Implement observation bridge (ROS2 → GR00T):
    - [ ] Subscribe to 4 camera streams (`/alfie/stereo_camera/*/image_raw/compressed`)
    - [ ] Subscribe to robot state (`/alfie/robotlowstate`)
    - [ ] Decompress JPEG images from compressed topics
    - [ ] Resize camera images (352x256 → model input size, e.g., 224x224)
    - [ ] Normalize pixel values (0-255 → model range)
    - [ ] Parse robotlowstate into GR00T observation format
    - [ ] Synchronize multi-modal inputs (cameras + state) with timestamps
    - [ ] Package observations into GR00T-compatible tensor/dict
  - [ ] Implement TensorRT inference node:
    - [ ] Load INT8 TensorRT engine on Jetson
    - [ ] Create inference pipeline with batching (batch_size=1)
    - [ ] Handle GPU memory management
    - [ ] Profile inference latency (target <30ms)
  - [ ] Implement action publisher (GR00T → ROS2):
    - [ ] Convert GR00T action tensor to `/alfie/robotlowcmd` message
    - [ ] Map action dimensions to robot command fields
    - [ ] Apply action scaling/denormalization
    - [ ] Implement temporal action smoothing filter
    - [ ] Add workspace boundary checks
    - [ ] Add velocity/acceleration limits
  - [ ] Add safety monitors and E-stop handling:
    - [ ] Subscribe to E-stop topic
    - [ ] Implement watchdog timer for inference failures
    - [ ] Add collision detection checks
    - [ ] Graceful degradation on errors
- [ ] **Deploy to Alfie**:
  - [ ] Transfer INT8 TensorRT engine to Jetson
  - [ ] Calibrate camera extrinsics/intrinsics
  - [ ] Test with real soda cans in controlled environment
  - [ ] Monitor CPU/GPU utilization and thermals
  - [ ] Iterate on domain randomization gaps

#### Phase 6: Real-World Testing (Week 7-8)
- [ ] Create test scenarios with increasing difficulty:
  - [ ] Level 1: Can in fixed position, good lighting
  - [ ] Level 2: Can in random positions
  - [ ] Level 3: Multiple objects, can among distractors
  - [ ] Level 4: Poor lighting, occlusions
  - [ ] Level 5: Moving can, dynamic environment
- [ ] Measure success metrics:
  - [ ] Detection accuracy
  - [ ] Grasp success rate
  - [ ] Task completion time
  - [ ] Failure modes
- [ ] Collect real-world failure cases
- [ ] Fine-tune policy with real data (optional)

#### Phase 7: Competition Preparation (Week 8-10)
- [ ] Optimize policy for competition rules
- [ ] Add fail-safe behaviors and recovery
- [ ] Test in competition-like conditions
- [ ] Prepare backup policies
- [ ] Create demonstration video
- [ ] Document approach and results
- [ ] Pack and ship hardware to venue (if required)

### Training Strategy

#### Imitation Learning (Behavior Cloning)
1. Collect diverse real-world demonstrations on Alfie hardware
2. Fine-tune pre-trained GR00T n1.6 foundation model
3. Use behavior cloning loss (MSE on actions)
4. Augment data with:
   - **Visual**: Color jitter, brightness, contrast, Gaussian noise
   - **Temporal**: Random frame skipping, speed variations
   - **Spatial**: Small rotations, translations (within valid workspace)

#### Foundation Model Transfer
- Start with GR00T n1.6 pre-trained on large-scale robot data
- Leverage learned visual representations and manipulation priors
- Fine-tune final layers for Alfie-specific can pickup task
- Much faster convergence than training from scratch

### Success Metrics

#### Training Metrics (RTX 5090)
- [ ] Demonstration loss (MSE) < 0.01
- [ ] Validation loss plateau detection
- [ ] Action prediction accuracy > 95%
- [ ] Policy inference (FP32) < 20ms @ 500+ FPS

#### Quantization Metrics
- [ ] INT8 accuracy drop < 2% vs FP32
- [ ] Model size reduction: ~4x (from ~500MB to ~125MB)
- [ ] Jetson inference latency < 30ms @ 33+ FPS
- [ ] Memory footprint < 2GB on Jetson
- [ ] Power consumption < 15W during inference

#### Real-World Metrics (Jetson Orin NX)
- [ ] Can detection accuracy > 90%
- [ ] Grasp success rate > 80%
- [ ] Task completion time < 30 seconds
- [ ] Zero hardware collisions/damage
- [ ] Stable operation for 1+ hour continuous use

### Risk Mitigation

#### Technical Risks
- **Sim-to-real gap**: Extensive domain randomization, real-world fine-tuning
- **Grasp failures**: Multiple grasp strategies, recovery behaviors
- **Quantization accuracy loss**: Careful calibration, QAT if needed, validate <2% drop
- **Jetson inference latency**: TensorRT optimization, DLA offloading, input resolution tuning
- **Memory constraints on Jetson**: Model pruning, efficient preprocessing, batch size = 1
- **Thermal throttling**: Power mode tuning (15W vs 25W), active cooling
- **Hardware failures**: Redundant sensors, safety monitors, watchdog timers

#### Competition Risks
- **Novel scenarios**: Train on diverse environments
- **Lighting conditions**: Test in various lighting
- **Can variations**: Train on multiple can types
- **Time constraints**: Optimize for speed and reliability

### Timeline Summary

| Week | Phase | Key Deliverables | Hardware |
|------|-------|------------------|----------|
| 1    | Environment Setup | GR00T SDK + JetPack verified | RTX 5090 + Jetson |
| 1-3  | Teleoperation & Data | 500+ real-world demonstrations | Alfie Hardware |
| 3-5  | Fine-Tuning | GR00T policy fine-tuned (FP32) | RTX 5090 |
| 5-6  | Quantization | INT8 model, TensorRT engine | RTX 5090 + Jetson |
| 6-7  | Jetson Deployment | Policy running on Orin NX | Jetson Orin NX |
| 7-8  | Testing | >80% real-world success rate | Jetson Orin NX |
| 8-10 | Competition Prep | Competition-ready system | Jetson Orin NX |

**Competition Date: February 2025**


## License

Apache-2.0

## Maintainers

- Alfie Team <alansrobotlab@gmail.com>

---

**Status**: checkpoint-v4-40000 deployed on the robot (config/groot_server.yaml)

**Last Updated**: 2026-12-15
