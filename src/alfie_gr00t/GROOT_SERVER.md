# GR00T N1.7 Inference Server

This document explains the GR00T N1.7 inference server for Alfiebot,
`alfie_gr00t/scripts/groot_inference_server.py`. It runs the NVIDIA GR00T model
on the robot's Jetson AGX Orin with Isaac-GR00T's full-pipeline TensorRT
engines and serves action chunks to the client node over ZeroMQ. How it is
launched on the robot is in [ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md).

## Architecture

The server wraps Isaac-GR00T's `Gr00tPolicy` in a `JpegPolicyWrapper` and
serves it through Isaac-GR00T's `PolicyServer` (REQ/REP) plus its own async
PUSH/PULL sockets:

```
┌─────────────────────────────────────────────────────────────────┐
│               Jetson AGX Orin (server and client)               │
│                                                                 │
│  ┌───────────────────────────────────────────────────────────┐ │
│  │        groot_inference_server.py (Isaac-GR00T venv)       │ │
│  │                                                           │ │
│  │  1. Receives an observation                               │ │
│  │     - 4 JPEG images (352x256)                             │ │
│  │     - 22D state vector, physical units                    │ │
│  │     - Language task description                           │ │
│  │     - RTC prefix (optional)                               │ │
│  │                                                           │ │
│  │  2. Processes the observation                             │ │
│  │     - Decodes JPEG images -> RGB                          │ │
│  │     - Splits the state into body-part groups              │ │
│  │     - GR00T processor (normalize, tokenize, collate)      │ │
│  │                                                           │ │
│  │  3. Runs inference                                        │ │
│  │     - TensorRT full-pipeline engines (deployed)           │ │
│  │     - or PyTorch (~390 ms, too slow for the client)       │ │
│  │                                                           │ │
│  │  4. Returns the action chunk                              │ │
│  │     - 16 x 22D action chunk, physical units               │ │
│  │     - Server timing breakdown                             │ │
│  └───────────────────────────────────────────────────────────┘ │
│                              │                                  │
│                              ▼                                  │
│      REQ/REP tcp://127.0.0.1:5555 (ping, info, get_action)      │
│      PULL tcp://127.0.0.1:5556 <- client observations           │
│      PUSH tcp://127.0.0.1:5557 -> client actions                │
└─────────────────────────────────────────────────────────────────┘
```

## Features

### Sockets

| Socket | Address | Use |
|--------|---------|-----|
| **REQ/REP** | `tcp://<host>:5555` (`--port`) | Ping, `info`, synchronous `get_action` (open-loop eval, diagnostic scripts, client with `use_async_zmq: false`) |
| **PULL** | `tcp://<host>:5556` (`--async-pull-port`) | Observations from the live client (`use_async_zmq: true`, the default) |
| **PUSH** | `tcp://<host>:5557` (`--async-push-port`) | Action chunks to the live client |

All sockets are TCP; the server has no IPC transport. The deployment binds
`127.0.0.1` (`host` in `config/groot_server.yaml`); the script's own default
is `0.0.0.0`. The PULL and PUSH sockets keep one message each (HWM 1), so a
stale observation is dropped rather than queued.

### Inference Modes

1. **Production** (`--checkpoint`)
   - Loads the GR00T N1.7 checkpoint with `Gr00tPolicy`
   - With `--trt-engine-dir`, runs Isaac-GR00T's full-pipeline TensorRT
     engines (ViT + LLM + action head); without it, PyTorch
   - Runs 3 warmup inferences on black frames before binding its sockets

2. **Replay** (`--dataset-path`)
   - Serves recorded actions from a LeRobot-format dataset through
     Isaac-GR00T's `ReplayPolicy`; no model is loaded
   - See [Episode Replay Mode](#episode-replay-mode)

There is no mock mode.

## Message Protocol

Messages use Isaac-GR00T's `MsgSerializer` format: msgpack, with numpy arrays
encoded as `{"__ndarray_class__": True, "as_npy": <bytes>}`
(`core/zmq_client.py` has a compatible copy for system python).

### Request (Client -> Server)

REQ/REP requests name an endpoint:

```python
{
    "endpoint": "get_action",
    "data": {
        "observation": {
            "left_wide": b"...",               # JPEG bytes, 352x256
            "right_wide": b"...",
            "left_center": b"...",
            "right_center": b"...",
            "state": [0.0, 0.0, ...],          # 22D, physical units
            "language": "find the can and pick it up",
            # RTC (client rtc_enabled, see core/rtc_prefix.py):
            "prev_actions": [[...], ...],      # K x 22: actions committed for the K frames after the observation
            "rtc_frozen_steps": 3,             # how many of them run before this chunk arrives
        },
        "options": None,
    },
}
```

The live client pushes the same `{"endpoint": "get_action", "data":
{"observation": {...}}}` message on the PULL socket, with an `obs_id` counter
in the observation. The image keys are optional (missing cameras are skipped);
`hybrid_image_test.py` also sends `raw_images` (raw RGB arrays, no JPEG) in
some of its tests.

### Endpoints (REQ/REP)

| Endpoint | Reply |
|----------|-------|
| `ping` | `{"status": "ok", "message": "Server is running"}` |
| `info` | `{"checkpoint", "policy_ckpt", "trt_engine_dir", "denoising_steps"}`; the client tags takeover episodes with `policy_ckpt` |
| `get_action` | Action chunk, below |
| `reset` | Resets the policy |
| `get_modality_config` | The policy's modality config |

The REQ/REP socket is bound only after the model is loaded and warmed up, so
a ping is answered only once the server can serve. `kill` is also registered by
`PolicyServer`, but the script runs its own receive loop and ignores it; stop
the service instead.

### Response (Server -> Client)

`get_action` returns a two-element list, `[action, info]`:

```python
[
    {
        "actions": [                       # H-step action chunk (H = 16)
            [0.1, 0.2, ...],               # Step 0 (22D, physical units)
            ...
            [0.1, 0.2, ...],               # Step 15
        ],
    },
    {
        "server_timing": {                 # milliseconds
            "prep_ms": 3.1, "vla_prep_ms": 9.8, "gpu_infer_ms": 140.2,
            "infer_ms": 150.4, "reassemble_ms": 0.1, "handler_ms": 153.5, ...
        },
        # PUSH replies only:
        "obs_id": 42,
        "rtc_overlap": 6, "rtc_frozen": 3,  # when an RTC prefix was used
    },
]
```

The timing values above are illustrative. `core/zmq_client.py` turns the REQ/REP
reply into `{"actions", "status": "ok", "server_timing", "client_timing"}`.

### Error Response

When a REQ/REP request fails, the server logs the traceback and replies:

```python
{"error": "<exception message>"}
```

The client logs `Server error: ...` and treats the request as failed. A failure
on the async path is only logged on the server; nothing is pushed back.

## Configuration

`launch/groot_server.launch.py` turns each key of
[config/groot_server.yaml](config/groot_server.yaml) into the matching flag
(see [ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md)); a launch argument overrides a
key for one run. Current keys:

```yaml
groot_server:
  isaac_groot_dir: "/home/alfie/Isaac-GR00T"           # working directory
  python: "/home/alfie/Isaac-GR00T/.venv/bin/python"   # venv interpreter
  checkpoint: "/home/alfie/Isaac-GR00T/checkpoints/alfie/checkpoint-v4-40000"
  embodiment: "NEW_EMBODIMENT"
  device: "cuda:0"
  trt_engine_dir: "/home/alfie/Isaac-GR00T/gr00t_trt_deployment/alfie_v4_40k_int8_rtc/engines"
  denoising_steps: 8
  fused_action_head: false      # per-step action-head engines
  gpu_image_preprocessing: true
  host: "127.0.0.1"
  port: 5555
  async_pull_port: 5556
  async_push_port: 5557
  rtc: true
  rtc_frozen_steps: -1          # -1 = as sent by the client
  rtc_overlap_steps: 0          # 0 = as sent by the client
  rtc_ramp_rate: 3.0
  verbose: false
```

The launch also accepts `gpu_timeslice_us` (bringup passes it). The action
horizon is not a setting: it comes from the checkpoint's `processor_config.json`
(action `delta_indices` 0..15 = 16 steps for checkpoint-v4-40000), and
`action_chunk_size` in `groot_client.yaml` must match it.

### CLI Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `--checkpoint`, `-c` | `""` | GR00T checkpoint directory (production mode) |
| `--embodiment`, `-e` | `new_embodiment` | Embodiment tag |
| `--device`, `-d` | `cuda:0` | CUDA device |
| `--host` | `0.0.0.0` | Bind host for all three sockets |
| `--port`, `-p` | `5555` | REQ/REP port |
| `--async-pull-port` | `5556` | PULL port (client observations) |
| `--async-push-port` | `5557` | PUSH port (actions to the client) |
| `--trt-engine-dir` | `""` | Full-pipeline TRT `engines/` dir; empty = PyTorch |
| `--fused-action-head` / `--no-fused-action-head` | on | Fused action-head engine for the step count when the dir has one, or the per-step engines |
| `--gpu-image-preprocessing` / `--no-gpu-image-preprocessing` | on | VLM image preprocessing on the GPU |
| `--denoising-steps` | `0` | Flow-matching steps (0 = checkpoint default, 4) |
| `--rtc` | off | Real-Time Chunking from the client's `prev_actions` |
| `--rtc-frozen-steps` | `-1` | Replace the client's frozen count (-1 = as sent) |
| `--rtc-overlap-steps` | `0` | Cap the client's overlap (0 = as sent) |
| `--rtc-ramp-rate` | `3.0` | Ramp rate from frozen to free steps |
| `--no-backbone-pipeline` | off | Don't overlap the next backbone on a second CUDA stream (REQ/REP prefetch requests only) |
| `--compile-backbone`, `--compile-backbone-mode` | off, `default` | torch.compile the backbone (PyTorch mode only) |
| `--compile-action-head` | off | torch.compile the action encoder/decoder |
| `--torch-compile` | off | torch.compile the DiT (PyTorch mode only) |
| `--verbose`, `-v` | off | Library INFO logs, warnings and per-request diagnostics |
| `--dataset-path`, `--episode-index`, `--execution-horizon` | `""`, `0`, `16` | Replay mode |

## Running the Server

### Prerequisites

1. Isaac-GR00T checked out at `~/Isaac-GR00T` with its venv at
   `~/Isaac-GR00T/.venv` (torch, TensorRT and `gr00t` live there, not in
   system python).
2. The checkpoint under `~/Isaac-GR00T/checkpoints/alfie/` and full-pipeline
   engines built for it under `~/Isaac-GR00T/gr00t_trt_deployment/`
   (`scripts/deployment/build_trt_pipeline.py`). Engines are tied to the
   venv's TensorRT version.
3. The backbone (`nvidia/Cosmos-Reason2-2B`) in `~/.cache/huggingface`: the
   server sets `HF_HUB_OFFLINE=1`; export `HF_HUB_OFFLINE=0` once on a fresh
   machine to allow the download.
4. The package built (plain `colcon build`, no `--symlink-install`); the launch
   runs the installed copy of the script:
   ```bash
   cd ~/alfiebot_ws
   colcon build --packages-select alfie_gr00t
   source install/setup.bash
   ```

### Launch Methods

**On the robot (normal use):** the `alfie@groot_server` user service.

```bash
alfie restart groot_server    # reload the server (1-4 min)
alfie logs groot_server
```

**Server only, by hand (services stopped):**
```bash
ros2 launch alfie_gr00t groot_server.launch.py
```

**Manual command:** see [ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md).

`launch/groot_inference.launch.py` starts the client only.

The ROS node `groot_server` (`alfie_gr00t/nodes/groot_server.py`) is stale: it
imports a `GrootInferenceServer` class that the script no longer has, so
`ros2 run alfie_gr00t groot_server` fails. There is no server status topic.

## Performance

### Jetson AGX Orin 64GB (checkpoint-v4-40000, INT8 RTC engines, 8 steps)

| Backend | Per inference | Robot round trip | GPU memory |
|---------|---------------|------------------|------------|
| TRT, per-step action head (deployed) | 158 ms offline | 155 ms | 4.1 GiB |
| TRT, fused 8-step action head | 140 ms offline | 131 ms | 8.5 GiB |
| PyTorch | ~390 ms | - | - |

Offline figures and memory are from 2026-12-12 (stack down); robot round trips
from `~/gr00t_ab/2026-11-12` and `-13`. Both TRT variants fit inside the
client's `latency_skip: 3` (200 ms). At 4 denoising steps the round trip was
~100 ms, which allows `latency_skip: 2`.

### Optimization Tips

1. **Use the TRT engines:** PyTorch is too slow for the client's timing
2. **Denoising steps:** 8 keeps the head scan and full-rate base turns that 4
   averages away (2026-11-12)
3. **Per-step vs fused:** the fused head saves ~20 ms per inference for about
   4.3 GiB more GPU memory
4. **GPU image preprocessing:** on by default, ~10 ms less CPU per request

## Implementation Details

### Inference Pipeline

1. **Receive observation** on the PULL socket (live client) or REP socket
2. **Deserialize** msgpack -> Python dict
3. **Decode images** from JPEG -> RGB, split the 22D state into body-part
   groups (base, back, left_arm, left_hand, right_arm, right_hand, head)
4. **GR00T processor** prepares the model inputs; with RTC, the committed
   prefix is normalized into the action-head seed
5. **Run inference:** backbone + action head (TRT engines or PyTorch)
6. **Decode** the normalized actions to physical units, reassemble a flat
   H x 22 list
7. **Send** the `[action, info]` reply

### Threads

- Main thread: the REQ/REP loop (1 s receive timeout so SIGINT/SIGTERM can
  stop it)
- Async IO thread: PULL -> decode, processor and RTC seed (CPU) -> a single-slot
  buffer, where a newer observation replaces one not yet started
- Async GPU thread: inference on the buffered input -> PUSH
- REQ/REP `get_action` and the async GPU thread share the model without a
  lock; run the eval tools only while the live client is inactive

### Error Handling

- A failed REQ/REP request returns `{"error": ...}`; the loop keeps serving
- A failed async request is logged; no reply is pushed
- A missing checkpoint exits at startup; the launch restarts the server after
  15 s
- On SIGINT/SIGTERM the server closes its sockets and exits (the launch allows
  15 s before SIGKILL escalation)

## File Structure

```
alfie_gr00t/
├── alfie_gr00t/
│   ├── core/
│   │   ├── rtc_prefix.py              # Client RTC prefix (prev_actions)
│   │   ├── zmq_async_client.py        # Client PUSH/PULL
│   │   └── zmq_client.py              # Client REQ/REP (ping, info, sync inference)
│   ├── nodes/
│   │   ├── groot_client.py            # Client node
│   │   └── groot_server.py            # Stale ROS wrapper (broken import)
│   └── scripts/
│       └── groot_inference_server.py  # The server
├── config/
│   ├── groot_client.yaml              # Client configuration
│   └── groot_server.yaml              # Server configuration
├── launch/
│   ├── groot_inference.launch.py      # Client only
│   └── groot_server.launch.py         # Server from the Isaac-GR00T venv
├── GROOT_CLIENT.md                    # Client documentation
├── GROOT_SERVER.md                    # This document
└── ORIN_AGX_SERVER.md                 # Launching the server on the robot
```

## Troubleshooting

### Server won't start

```bash
# Follow the server log
alfie logs groot_server

# Something else on the ports? The launch skips starting if 5555 is taken.
ss -ltnp | grep -E ':555[567]'
```

### Model not loading

```bash
# Check the checkpoint and engines exist
ls ~/Isaac-GR00T/checkpoints/alfie/checkpoint-v4-40000/processor_config.json
ls ~/Isaac-GR00T/gr00t_trt_deployment/alfie_v4_40k_int8_rtc/engines/
```

Loading takes 1-4 minutes; the server answers pings only after it.

### Slow inference

```bash
# Is it on the TRT engines? The startup log says "TensorRT mode: ..."
alfie logs groot_server

# GPU load
tegrastats
```

Run the Test 7 consistency check in `scripts/hybrid_image_test.py` after any
engine rebuild (CLAUDE.md, "Quick Diagnostic Commands").

### Connection Issues

```bash
# Is the client up and has it reached the server?
ros2 topic echo --once /alfie/groot_client/ready
ros2 topic echo /alfie/groot_client/status
```

## Integration with Client

The server works with [groot_client.py](alfie_gr00t/nodes/groot_client.py). See
[GROOT_CLIENT.md](GROOT_CLIENT.md) for client documentation.

**Typical deployment:** both run as bringup services (`alfie@groot_server`,
`alfie@groot`). The client latches `/alfie/groot_client/ready` once the server
answers a ping. To run a task by hand:

```bash
ros2 topic pub --once /alfie/groot_client/activate std_msgs/Bool "data: true"
```

## Episode Replay Mode

Replay mode serves recorded actions from a LeRobot-format dataset through
Isaac-GR00T's `ReplayPolicy`, in place of model inference. No model is loaded
and RTC is off.

### Dataset Structure

```
/home/alfie/alfie_data/raw/2026-11-11_s01_hw2/lerobot/
├── data/chunk-000/
│   ├── episode_000000.parquet    # 22D state + action vectors
│   ├── episode_000001.parquet
│   └── ...
├── meta/
│   ├── stats.json                # Normalization statistics
│   ├── episodes.jsonl            # Episode metadata
│   └── info.json                 # Dataset info
└── videos/chunk-000/
    └── ...
```

### Running Replay

Stop the `groot_server` service first (the ports are the same):

```bash
cd ~/Isaac-GR00T
.venv/bin/python ~/alfiebot_ws/src/alfie_gr00t/alfie_gr00t/scripts/groot_inference_server.py \
    --dataset-path /home/alfie/alfie_data/raw/2026-11-11_s01_hw2/lerobot \
    --episode-index 0 \
    --host 127.0.0.1 --port 5555
```

### Behavior

- Each request returns the next 16 recorded actions in physical units and
  advances by `--execution-horizon` steps (default 16)
- Past the end of the episode the last action is repeated
- Known issues in the code as of 2026-12-15: the script looks up the
  `new_embodiment` modality config without importing `alfiebot_config.py`,
  which registers it, and it does not pass `--episode-index` to
  `ReplayPolicy` (which starts at episode 0)

## Development

### Testing without the Robot

Use the diagnostic scripts against the running server instead of a live run:
`scripts/groot_open_loop_eval.py` (see [ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md))
and `scripts/hybrid_image_test.py`.

### Changing the Inference Backend

Inference goes through `JpegPolicyWrapper._gpu_infer()` (async path) and
`_get_action()` (REQ/REP) in
[groot_inference_server.py](alfie_gr00t/scripts/groot_inference_server.py);
both must return the flat H x 22 action list.

## See Also

- [ORIN_AGX_SERVER.md](ORIN_AGX_SERVER.md) - Launching the server on the robot
- [GROOT_CLIENT.md](GROOT_CLIENT.md) - Client node documentation
- [README.md](README.md) - Package overview
- [alfiebot_config.py](alfie_gr00t/alfiebot_config.py) - GR00T modality configuration (training; the server reads the checkpoint's config)
