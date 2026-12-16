# GR00T Data Collection - Quick Reference

## Requirements

The recorder and the episode manager run on system python with nothing extra.
The converter, `build_views.py` and the open-loop eval import pyarrow,
zstandard or PyAV, which system python on the Orin lacks: run them with the
Isaac-GR00T venv python (`~/Isaac-GR00T/.venv/bin/python`, ROS sourced), which
has all of them.

## Pre-flight Check

```bash
./src/alfie_gr00t/scripts/check_topics.sh
```
Verify all camera, state, and command topics are available.

## Recording Commands

### Start Data Recorder
It already runs in the `alfie@groot` service. On its own (after `alfie stop groot`):
```bash
ros2 launch alfie_gr00t data_collection.launch.py
```

### Start Recording
Right stick click in VR toggles recording, or:
```bash
ros2 topic pub --once /alfie/recording/start std_msgs/msg/Bool '{data: true}'
```

### Stop Recording
```bash
ros2 topic pub --once /alfie/recording/stop std_msgs/msg/Bool '{data: true}'
```

### Check Status
```bash
ros2 topic echo /alfie/recording/status
```

### Check Topics Publishing
```bash
ros2 topic hz /alfie/stereo_camera/left_wide/image_raw/compressed
ros2 topic hz /alfie/robotlowstate
```

## Workflow

1. **Launch recorder** → `ros2 launch alfie_gr00t data_collection.launch.py`
2. **Position can** → Place on floor in camera view
3. **Start recording** → Publish to `/alfie/recording/start`
4. **Teleoperate** → Drive → Align → Reach → Grasp → Lift
5. **Stop recording** → Publish to `/alfie/recording/stop`
6. **Repeat** → New position, record again

## Review / Relabel Episodes

The episode manager runs as the `alfie@episode_manager` service; use the
Episode Manager panel in Foxglove, or `http://alfiebot.local:7880/`. By hand
(after `alfie stop episode_manager`):

```bash
ros2 run alfie_gr00t episode_manager --ros-args -p dataset:=2026-11-12_s01_hw2
```

## Playback

```bash
ros2 bag play ~/alfie_data/raw/<session>/demonstrations/demo_YYYYMMDD_HHMMSS
```

## Inspection

```bash
ros2 bag info ~/alfie_data/raw/<session>/demonstrations/demo_YYYYMMDD_HHMMSS
```

## Open-Loop Evaluation

Replays a recorded episode through the ZMQ client→server inference pipeline and
compares predicted actions against ground truth. Produces trajectory plots and
communication diagnostics. No ROS2 required.

```bash
~/Isaac-GR00T/.venv/bin/python ./src/alfie_gr00t/alfie_gr00t/scripts/groot_open_loop_eval.py \
    --dataset-path /home/alfie/alfie_data/raw/2026-11-11_s01_hw2/lerobot \
    --episode-index 0 \
    --host 127.0.0.1 --port 5555 \
    --save-plot /tmp/groot_eval/episode_000.png \
    --task "find the can and pick it up" \
    --stats-path <a stats.json> \
    --closed-loop
```

The script opens `--stats-path` but does not use the values. Sessions carry no
stats file, so the default path fails: point it at any `stats.json`, e.g. one
written by `gr00t/data/stats.py` for that dataset.

### Options

| Option | Default | Description |
|--------|---------|-------------|
| `--dataset-path` | *(required)* | Path to LeRobot-format dataset |
| `--episode-index` | `0` | Episode index to evaluate |
| `--host` | `127.0.0.1` | Inference server host |
| `--port` | `5555` | Inference server port |
| `--transport` | `tcp` | ZMQ transport (`tcp` or `ipc`) |
| `--timeout-ms` | `5000` | Inference timeout (ms) |
| `--action-horizon` | `16` | Steps per inference chunk |
| `--task` | `"find the can and pick it up"` | Language instruction sent to model |
| `--stats-path` | `{dataset}/meta/stats.json` | Normalization statistics file (must exist) |
| `--save-plot` | `/tmp/groot_eval/episode_N.png` | Trajectory plot output path |
| `--closed-loop` | off | Feed predicted actions back as state instead of the recorded state |
| `--verbose` | off | Enable debug logging |

### Output

- **Trajectory plot** — per-joint comparison of state, ground truth action, and predicted action with inference points marked
- **Comms plot** — round-trip latency, message sizes, and effective FPS over time (`_comms.png` suffix)
- **Console** — MSE/MAE per joint, latency (mean/median/p95/p99/min/max), message sizes and bandwidth over the run (the "10 FPS client rate" it prints is a hard-coded label; the client runs at 15)

## Inference Server (standalone)

The server runs as the `alfie@groot_server` service on port 5555
(`config/groot_server.yaml`); the manual command is in
[ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md). Stop the service
(`alfie stop groot_server`) or pick another `--port` before starting one by
hand, from `~/Isaac-GR00T` with its venv:

```bash
# Replay mode: serves the recorded actions of an episode
python ~/alfiebot_ws/src/alfie_gr00t/alfie_gr00t/scripts/groot_inference_server.py \
    --dataset-path ~/alfie_data/raw/2026-11-11_s01_hw2/lerobot \
    --episode-index 0 --port 5555
```

## Storage Location

Default: `~/alfie_data/raw/<session>/demonstrations/` (bags) and
`~/alfie_data/raw/<session>/lerobot/` (converted). Pick the dataset with
`dataset:=NAME` on bringup, `--dataset NAME` on the scripts, or
`ros2 param set /alfie/data_recorder dataset NAME` while running.

## Target

- **500+ successful demonstrations**
- Diverse positions, lighting, can types
- 2-3 hours recording/day for 10 days
