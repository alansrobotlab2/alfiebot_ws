# alfie_llm

The language model Alfie thinks with. `mlc_llm_serve_node` starts a local,
custom-built MLC-LLM server with Qwen4 35B-A3B (q4f16_1) on the Orin's GPU and
exposes it as an OpenAI-compatible HTTP API on port 8000. Its one consumer on
the robot is the conversation agent: alfie_agent's `agent_node` streams chat
completions from `http://localhost:8000/v1` (`llm_client.py`) and waits for
this node's latched `llm/ready` before it takes any speech. The agent's eval
scripts (`alfie_agent/eval/`) use the same endpoint.

The package has three other serve nodes (llama.cpp, Ollama, vLLM). Nothing
launches them; see [Alternatives](#alternatives).

## Running it

Bringup runs it as `/alfie/mlc_llm_node` in the `agent` group
(`bringup_agent.launch.py`, the `alfie@agent` user service), together with
agent_node, ASR and the wake word node. `alfie_chat.py` (the voice stack on
its own) starts it the same way. It takes about 25 GB of GPU memory and about
30 s to load; `alfie_bringup_noagent.py` or `alfie stop agent` leaves that
memory for depth, nav and GR00T.

```bash
alfie restart agent      # LLM and agent together
alfie logs agent
```

Restart the LLM and the agent together, never agent_node alone. The agent pins
its system prompt into the server once per `llm/ready` rising edge; a second pin
on a server that is still running wedges the engine (the agent stops answering,
its requests time out after 60 s). The bringup group exists so they restart as
a pair. When only the LLM node restarts, it publishes `False` then `True`, and a
running agent pins again on the fresh server.

## Node: `mlc_llm_serve_node`

| | Name | Type | |
|---|---|---|---|
| out | `llm/ready` | `std_msgs/Bool` (latched: RELIABLE, TRANSIENT_LOCAL) | False at start and on failure; true once `GET /v1/models` answers 200 |
| HTTP | `127.0.0.1:8000` | OpenAI-compatible (`mlc_llm serve`) | `GET /v1/models`, `POST /v1/chat/completions` (the agent streams with `stream=True`) |

The node runs, in a bash child:

```bash
cd ~/mlc-llm && source .envrc.local && \
MLC_PREFIX_CACHE_FORK_RECYCLED=<0|1> MLC_TOKENIZE_CACHE=<0|1> MLC_REUSE_INPUT_BUFFERS=<0|1> \
  exec .venv/bin/python -m mlc_llm serve <model> \
  --model-lib <model_lib> --device cuda:0 --mode interactive --host 127.0.0.1 --port 8000 \
  --enable-debug --overrides "context_window_size=...;max_history_size=...;max_num_sequence=...;prefix_cache_max_num_recycling_seqs=...;gpu_memory_utilization=..."
```

`.envrc.local` in the MLC tree puts the locally built `mlc_llm` and TVM on
`PYTHONPATH`. `--model-lib` is required: without it the JIT cache resolves to a
FlashInfer variant that segfaults on the Orin (sm_87).

## How it works

**Supervision** (`proc_util.py`). The server is started in its own session with
the kernel's parent-death signal armed (`PR_SET_PDEATHSIG`, SIGKILL), so it dies
with the node even when the node is SIGKILLed or crashes. SIGTERM is routed
through the same path as Ctrl-C, so a plain `kill <pid>` or launch's escalation
still runs cleanup. On shutdown the node sends SIGINT to the server's process
group, then SIGKILL after 5 s. This replaced a time when killed nodes left
duplicate LLM servers holding the GPU.

**Fail fast.** If the server exits, or `/v1/models` has not answered within
`ready_timeout` (300 s), the node drops `llm/ready` and exits with code 1. The
bringup launch respawns it 10 s later (`respawn_delay`; a broken model or lib
only fails after the full load). Once ready, the node only watches for the
server process exiting: it does not poll the endpoint again, so an engine that
hangs with its process alive is not detected.

**Prefix caching.** Qwen4 35B-A3B is a hybrid model (attention plus a
GatedDeltaNet recurrent state), so the server cannot reuse an arbitrary prefix
for free. Instead the agent pins its constant base system prompt once
(`debug_config.pinned_system_prompt`) and every turn forks from it. The
settings that make this work, all load-time engine config (the engine-side
problem and its history: [mlc_prefix_cache_problem_statement.md](mlc_prefix_cache_problem_statement.md)):

| Setting | Bringup | Why |
|---|---|---|
| `--enable-debug` | always on | Without it the server strips `debug_config` from requests and the pin is silently dropped |
| `max_num_sequence` | 2 | The pinned sequence permanently takes a slot; too few slots kills the engine loop (`rnn_state GetFreeSlot: sequence slot is full`) |
| `prefix_cache_recycling_seqs` | 2 | Keeps the last two turns' sequences so the next turn continues one of them, also when the last one no longer matches the history. Needs an mlc-llm engine built 2026-12-17 or later |
| `fork_recycled` | true | That continuation is a fork, so a turn cut off by a barge-in does not take the conversation's cache with it. Needs `max_num_sequence + prefix_cache_recycling_seqs >= 3` |
| `tokenize_cache` | true | The server keeps the token ids of each message instead of tokenizing the whole conversation again on every request: 16 ms off the first token with the 21 KB system prompt. Same ids. Needs an mlc-llm checkout from 2026-12-20 or later |
| `reuse_input_buffers` | true | The engine keeps its small GPU input buffers instead of allocating and freeing them on every step; the free waited for the GPU. 0.7 ms a token and 5 ms off the first token, same replies. Needs an mlc-llm engine built 2026-12-20 or later |
| `max_history_size` | 4 | Size of the rollback ring, about 61 MB per step for each of the 4 slots. 4 is enough only with the agent's `pin_prefix_only`; the older `[system, 'hi']` pin needs 16 |

These pair with the agent's `faithful_history`, `warm_episode` and
`pin_prefix_only` parameters; change them together, the agent first. Never set
the recycling count to -1: the engine reload deadlocks. Background and
measurements: alfie_agent README, "Prefix caching".

**One request at a time.** With the pin holding one of the two slots, two
concurrent requests that fork from it deadlock the engine. The agent serializes
its own requests (a lock in `llm_client.py`); anything else that talks to the
server has to stay out of the way of a live conversation.

**GPU share.** Bringup passes the `llm` tier of alfie_bringup's
`gpu_priority.py` (a 6 ms GPU timeslice, below GR00T and TTS) in the node's
environment; the server inherits it.

## Parameters

Read once at start. Relative paths are under `mlc_dir`.

| Param | Default | |
|---|---|---|
| `mlc_dir` | `/home/alfie/mlc-llm` | The MLC source tree, with `.envrc.local` and `.venv` |
| `model` | `dist/qwen4-35B-A3B-q4f16_1-dt` | Weights directory |
| `model_lib` | `dist/qwen4-35B-A3B-q4f16_1-dt/lib.so` | Compiled model library; must come from the same build as `model` |
| `device` | `cuda:0` | |
| `mode` | `interactive` | `mlc_llm serve --mode` |
| `host`, `port` | `127.0.0.1`, 8000 | Local only: the server has no authentication, and with `--enable-debug` any client can pin a prompt and use up the one working slot. The agent's `llm_base_url` default is `http://localhost:8000/v1`. To serve other machines, set `host` to `0.0.0.0` in `bringup_agent.launch.py` |
| `context_window_size` | 32768 | KV-cache context cap |
| `max_num_sequence` | 2 | |
| `prefix_cache_recycling_seqs` | 0 | Bringup: 2 |
| `fork_recycled` | false | Bringup: true. Sets `MLC_PREFIX_CACHE_FORK_RECYCLED` for the server |
| `tokenize_cache` | false | Bringup: true. Sets `MLC_TOKENIZE_CACHE` for the server |
| `reuse_input_buffers` | false | Bringup: true. Sets `MLC_REUSE_INPUT_BUFFERS` for the server |
| `max_history_size` | 16 | Bringup: 4 |
| `gpu_memory_utilization` | 0.5 | Fraction of GPU memory for the server's pool |
| `ready_timeout` | 300.0 | Seconds for `/v1/models` to first answer before the node gives up and exits |

## Models and setup

There is no fetch command: the server, its TVM and the compiled model are a
local build in `~/mlc-llm` (custom mlc-llm sources with engine fixes, built
against CUDA 13.2 per `.envrc.local`). The deployed model directory
`dist/qwen4-35B-A3B-q4f16_1-dt` holds `lib.so`, the weight shards and, for this
"-dt" build, a 41 GB n-gram table (`ngram_table_0.bin`) that the server reads
from the directory; keep it intact. Other builds in `dist/` can be selected
with `model` and `model_lib`, as long as both come from the same build (a
`_fused` lib looks up tensor names that only exist in `_fused` weights).

### Vision

`dist/qwen4-35B-A3B-q4f16_1-dt-vl` is the same model with its vision tower. It
answers text the same way and also takes pictures. Which of the two is served is
the whole switch; bringup serves the vision one (`VISION` in
`bringup_agent.launch.py`, which also sets the agent's `llm_vision`).

- It costs 0.86 GB more GPU memory, and about 1 GB more once it has seen
  pictures. Its weights are hard links to the text-only directory's: never edit
  a `.bin` file in place in either.
- Pictures are `image_url` parts with a `data:` URL, in user messages only; put
  text after the last one (a prompt that ends in a picture is not cached), and
  send the same bytes again on later turns.
- Needs an mlc-llm engine built 2026-12-17 or later. How to build it, limits and
  timings: `~/mlc-llm/vision_serving.md`.

`scripts/convert.sh <Author/Model> <quantization>` is the generic MLC
conversion: it clones the Hugging Face repo, then runs `mlc_llm convert_weight`,
`gen_config` (`--max-batch-size 1 --context-window-size 16536 --conv-template
chatml`) and `compile` to `lib.so`. It works in `/data` and expects `mlc_llm` on
`PATH`; it is not installed by `colcon build`, so run it from the source tree.

## Alternatives

Not launched by bringup, and none of them publishes `llm/ready`, so agent_node
would never start talking with one of them.

| Node | What it runs | Notes |
|---|---|---|
| `llama_serve_node` | `~/llama.cpp/build/bin/llama-server` with `~/models/qwen3.6-35b-a3b/Qwen3.6-35B-A3B-UD-Q4_K_S.gguf` (+ `mmproj-F16.gguf` when `use_mmproj`) | Port 8001, `ctx_size` 262144, all layers on the GPU, flash attention, q8_0 KV cache, temperature 0.6 / top-p 0.95 / top-k 20. Params: `llama_dir`, `model_dir`, `model_file`, `mmproj_file`, `host`, `port`, `ctx_size`, `use_mmproj`, `api_key` |
| `ollama_serve_node` | `ollama serve` | No parameters; supervised like the MLC node |
| `vllm_serve_node` | Docker image `ghcr.io/nvidia-ai-iot/vllm:r36.4-tegra-aarch64-cu126-22.04` serving `cyankiwi/Qwen3.6-35B-A3B-AWQ-4bit` as `qwen3.6-35b-a3b` | Port 8000 (same as MLC). Downloads the model (~20 GB) to `~/models/` on first start and reinstalls a vLLM wheel from Hugging Face on every container start, so it needs the network. fp8 KV cache, prefix caching, hermes tool-call and qwen3 reasoning parsers |

llama.cpp, Ollama and the vLLM image are not installed on the robot as of
2026-12-15.

## Testing

```bash
python3 -m pytest src/alfie_llm/test        # copyright, flake8, pep257
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /alfie/llm/ready
curl -s localhost:8000/v1/models
```

`/v1/models` is safe at any time. A chat request competes with the agent for
the one free slot: send one only while Alfie is not in a conversation, one at
a time, and never with a `debug_config` pin. The agent's evals against the live
server are in the alfie_agent README, "Build & test".
