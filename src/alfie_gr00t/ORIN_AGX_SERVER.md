# GR00T Server on the Orin AGX

## Launching the server (normal use)

The server runs as the `alfie@groot_server` user service (bringup group
`groot_server`, `alfie_bringup/launch/bringup_groot_server.launch.py`); the
client is the separate `alfie@groot` group. `alfie restart groot_server`
reloads the server, `alfie restart groot` restarts only the client and keeps
the loaded model. The manual `ros2 launch alfie_bringup alfie_bringup.py`
includes both unless `launch_groot_server:=false` / `launch_groot:=false`.
Bringup also passes `gpu_timeslice_us` (from `alfie_bringup/gpu_priority.py`),
which the launch sets as `NVRM_GPU_CHANNEL_TIMESLICE`. To run the server on its
own (services stopped):

```bash
ros2 launch alfie_gr00t groot_server.launch.py
```

`groot_server.launch.py` runs `groot_inference_server.py` with the Isaac-GR00T
venv python from `~/Isaac-GR00T`, with the venv's TensorRT/CUDA libraries on
`LD_LIBRARY_PATH`. Every flag comes from `config/groot_server.yaml`, which is
the current deployment: `checkpoint-v4-40000`, the `alfie_v4_40k_int8_rtc`
engines, 8 denoising steps on the per-step action-head engines
(`fused_action_head: false`: 4.1 GiB of GPU memory against 8.5 GiB for the
fused 8-step head, at 158 vs 140 ms per inference offline), `--rtc`, bound to
127.0.0.1. Any yaml key can be overridden for one run. The 40k engine build has
only the fused 8-step action head; for a fused 4-step run go back to the 26k
pair:
`checkpoint:=/home/alfie/Isaac-GR00T/checkpoints/alfie/checkpoint-v2-26000
trt_engine_dir:=/home/alfie/Isaac-GR00T/gr00t_trt_deployment/alfie_v2_26k_int8_rtc/engines
denoising_steps:=4 fused_action_head:=true` (then start the client with
`latency_skip:=2`). If something is already listening on port 5555 (a server
started by hand), the launch logs that and starts nothing. If the server exits,
the launch restarts it after 15 s. Loading takes 1-4 minutes; the client idles
until activated, so it can start first.

The equivalent manual command, from `~/Isaac-GR00T` with the venv active (the
ports, `--gpu-image-preprocessing` and the RTC overrides are the script's
defaults):

```bash
python ~/alfiebot_ws/src/alfie_gr00t/alfie_gr00t/scripts/groot_inference_server.py \
  --host 127.0.0.1 --embodiment NEW_EMBODIMENT \
  --checkpoint checkpoints/alfie/checkpoint-v4-40000 \
  --trt-engine-dir ~/Isaac-GR00T/gr00t_trt_deployment/alfie_v4_40k_int8_rtc/engines \
  --denoising-steps 8 --no-fused-action-head --rtc
```

The venv's `activate` script does not set `LD_LIBRARY_PATH`; the launch adds
the venv's `tensorrt_libs`, `nvidia/*/lib` and `torch/lib` directories and the
CUDA `lib64` itself.

## Network and options

The inference server and the ROS2 client both run on the Orin; there is no
separate GPU workstation. The client reaches the server over localhost TCP
(REQ/REP on 5555, async PUSH/PULL on 5556/5557). `--host 127.0.0.1` keeps the
server off the robot's network; the script's own default is `0.0.0.0`, so pass
`--host 127.0.0.1` on a manual run unless you need to reach it from another
machine.

`--rtc` enables Real-Time Chunking: the client sends the actions it has already
committed for the frames after each observation (`rtc_enabled` in
`groot_client.yaml`) and the server seeds the new chunk with them through
N1.7's native inpainting, so consecutive chunks agree where they meet. It
works from 2 denoising steps up (deployed at 8): on N1.7's native inpainting
2-step RTC smooths seams as well as 4-step (offline eval 2026-11-12; the N1.6
finding in `RTC_ANALYSIS.md` that 2 steps cannot adapt no longer holds).
`--rtc-ramp-rate` shapes the blend from frozen to free steps;
`--rtc-frozen-steps` replaces the frozen count the client sends and
`--rtc-overlap-steps` caps its overlap.

TensorRT: `--trt-engine-dir <engines/>` loads Isaac-GR00T's full-pipeline
engines (ViT + LLM + action head, built by
`scripts/deployment/build_trt_pipeline.py`) through
`gr00t.policy.inference_optimizations.load_tensorrt_engines`. By default the
fused action-head engine matching `--denoising-steps` is used when the engines
dir has one; `--no-fused-action-head` (the deployed setting) hides the fused
engines so the per-step engines run. Both honor RTC. Without
`--trt-engine-dir` the server runs PyTorch (~390 ms, too slow for the client).
Run from `~/Isaac-GR00T/.venv`; engines are tied to its TRT version.
`--no-backbone-pipeline` turns off running the next frame's backbone on a
second CUDA stream; that overlap only happens for REQ/REP requests that carry a
prefetch observation (`groot_replay_eval.py`), never on the live client's
PUSH/PULL path.

## Open-Loop Evaluation

Replays a recorded episode through the ZMQ client→server inference pipeline and
compares predicted actions against ground truth. Produces trajectory plots and
communication diagnostics. No ROS2 required, but it needs the Isaac-GR00T venv
python (system python has no `av` or `pyarrow`). It uses the REQ/REP port of
the running server.

```bash
~/Isaac-GR00T/.venv/bin/python ~/alfiebot_ws/src/alfie_gr00t/alfie_gr00t/scripts/groot_open_loop_eval.py \
    --dataset-path ~/alfie_data/raw/2026-11-11_s01_hw2/lerobot \
    --episode-index 0 \
    --host 127.0.0.1 --port 5555
```
