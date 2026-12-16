# alfie_agent

The conversation **brain** for Alfie. It bridges ASR and TTS: it takes a
transcript (`asrresult`), runs an agentic turn against the local MLC-LLM server
(Qwen4 35B-A3B) — which can call **tools** such as reading, writing, and
searching notes in a shared Obsidian vault — and publishes the spoken reply as
`speechrequest`s, clause by clause while the model is still writing. Ported
(minimal slice) from the [lloyd](https://github.com/alansrobotlab2/lloyd) agent;
the voice behaviour follows lloyd's `architecture/voice.md` (see
[Voice behaviour](#voice-behaviour)).

## Architecture

```
asrresult ─▶ agent_node ─▶ prefetch.py ─(<context> on the user msg)─▶ harness.run_turn ──▶ MLC-LLM (localhost:8000)
                │  ▲          └─ facts / qmd lex / earlier episodes (150 ms budget)     │
                │  │(MEMORY.md + recent memory)                                     └─▶ tools/ ── vault_read / vault_write
                │  │                                                                          ├── vault_search ──▶ QMD fork (localhost:8181)
                │  │                                                                          ├── memory_add / _replace / _remove
                │  │                                                                          └── fact_get
                │  └─ memory.py ◀── idle: summarize ▶ memory/episodes/*.md + recent.jsonl + memory/facts/
                └─▶ speechrequest (TTS),  generating (thinking LED)
```

- **`agent_node.py`** — ROS node: topic I/O, wake gating, conversation rules,
  pause-then-decide barge-in, turn-id cancellation, fillers, latency log.
  Delegates thinking to the harness.
- **`speakable.py`** — `ClauseStream`: streamed text → speakable clauses (lloyd's).
- **`conversation.py`** — backchannel / closer / stopper vocabularies, transcript
  wake, mention and echo detection, tool fillers.
- **`timeline.py`** — the per-turn `[latency]` line.
- **`harness.py`** — the tool-calling loop. MLC-LLM can't do native OpenAI
  tool-calling, so tools are declared in the system prompt in Qwen4's native
  layout (JSON schemas inside `<tools>`). Qwen4 emits
  `<tool_call><function=NAME><parameter=KEY>VALUE</parameter></function></tool_call>`
  blocks (string parameters raw, others JSON; the Qwen3 JSON form is still
  parsed), and each result goes back as a `tool`-role message. Measured
  2026-12-04 with `eval/tool_choice_eval.py`: 39/40 against a pinned server,
  vs 26/40 with the old Qwen3 JSON prompt.
- **`llm_client.py`** — streaming client for the MLC-LLM OpenAI-compatible server.
- **`prompt_builder.py`** — assembles the system prompt: anti-compliance directive
  + SOUL personality + tool protocol. Loads `SOUL.md` from the vault
  (`<vault_root>/alfie/SOUL.md`) if present, else the bundled
  `prompts/SOUL.default.md`.
- **`memory.py`** — the memory subsystem (context management; see below).
- **`prefetch.py`** — per-turn automatic context injection (lloyd's
  "subliminal", slimmed down; see below).
- **`activity.py`** — words `Body.activity()` (what the body is doing, who or
  what started it, what ended lately) into the `(Doing now: ...)` lines each
  turn carries (see [Activity awareness](#activity-awareness)).
- **`skills/`** — the skill registry and its YAML files: what the `skill` tool
  can run (see [Skills](#skills)).
- **`tools/`** — in-process tool modules behind lloyd's `list_tools()` /
  `call_tool()` interface (so they can be lifted behind an MCP server later):
  - `vault.py` — `vault_read`, `vault_write` (path-escape-guarded, audited).
  - `qmd_search.py` — `vault_search` via the QMD daemon (below).
  - `memory_tools.py` — `memory_add`, `memory_replace`, `memory_remove` over the
    curated `alfie/MEMORY.md` (byte-capped, injection-screened).
  - `facts.py` — lloyd-format fact files and the read-only `fact_get`.
  - `clock.py`, `calc.py`, `see.py`, `estop.py` — `current_datetime`,
    `calculate`, `look`, `clear_estop`.
  - `room.py` — `learn_room`, `identify_room`, `forget_room`, `list_rooms` over
    the alfie_room service. Learning sweeps the head 0 to -180, then back
    through 0 to +180 (`head_motion.room_sweep_yaws`, `Body.sweep_head`), a
    view every 45 deg; identifying glances ahead and sweeps only when unsure.
    The stop word cancels a sweep (see `alfie_room/README.md`).
  - `robot.py` — `robot_status`, `turn_head`, `gesture`, `timer`, `skill`,
    `skill_list`, `task`, backed by **`body.py`** and **`skills/`** (see
    [Body tools](#body-tools) and [Skills](#skills)).
  - `weather.py` — `weather` via Open-Meteo (no key).
  - `web.py` — `web_search` (DuckDuckGo via `ddgs`) and `web_fetch`
    (trafilatura), voice-sized (see [Web and lloyd](#web-and-lloyd)).
  - `lloyd.py` — `ask_lloyd`: relay a request to lloyd's agent API.
  - `people.py` — `learn_person` (voice, face or both; or forget), `who_do_you_know`,
    `rename_person` (both stores at once); see [People](#people).

### ROS interface

| Direction | Topic | Type |
|---|---|---|
| in | `asrresult` | `alfie_msgs/ASRResult` |
| in | `wake` | `std_msgs/String` (RELIABLE) |
| in | `barge_in` | `std_msgs/Empty` — hard stop (stop word / wake over speech) |
| in | `barge_in/soft` | `std_msgs/Empty` — energy-gate candidate: pause (once the VAD agrees it is speech), then decide |
| in | `vad/speech` | `std_msgs/Bool` — ASR node's VAD edges (sustained-speech barge-in) |
| in | `speaking` | `alfie_msgs/Speaking` |
| in | `tts/spoken` | `std_msgs/String` — clauses TTS finished playing (what was heard) |
| in | `llm/ready` | `std_msgs/Bool` (latched) |
| out | `speechrequest` | `alfie_msgs/SpeechRequest` (RELIABLE) — one clause, `turn_id`, `more_follows` |
| out | `tts/pause` | `std_msgs/Bool` — true pauses, false resumes |
| out | `tts/stop` | `std_msgs/Empty` — stop and drop queued clauses |
| out | `generating` | `std_msgs/Bool` |
| out | `conversation/open` | `std_msgs/Bool` (latched, repeated every second) — speech is taken without the wake word; the ring shows it |
| out | `wakeword/detection` | `std_msgs/String` — `closed` when a conversation ends on an end word or by leaving (red flash, eye blink); `listening` when one opens without the wake word: a wave, a greeting or announcement that leaves him listening, a question he asks, an attention or transcript wake (green flash, eye blink, as for the wake word) |
| in | `low/headstate` | `alfie_msgs/HeadState` — head pose for `turn_head` / `gesture` |
| in | `robotlowstate` | `alfie_msgs/RobotLowState` — servos and back, for `robot_status` |
| in | `low/jetsonstate` | `alfie_msgs/JetsonState` — temperatures, power, wifi |
| out | `cmd/head/agent` | `alfie_msgs/HeadCmd` — the mux's `agent` head source (priority 30), 20 Hz while a motion plays |
| out | `groot_client/task_description` | `std_msgs/String` — task for the GR00T policy |
| out | `groot_client/activate` | `std_msgs/Bool` — start / stop the policy |
| in | `groot_client/status` | `std_msgs/String` — GR00T client state (1 Hz) |
| in | `faces` / `faces/arrived` | `alfie_msgs/Faces` / `std_msgs/String` — alfie_face: who is in view, arrivals to greet |
| in | `pets` / `pets/arrived` | `alfie_msgs/Pets` / `std_msgs/String` — alfie_face pet_node |
| in | `speaker_bearing` | `std_msgs/Float32` — idle_behavior: head-relative speech bearing (rad, CCW+) |
| in | `room` | `std_msgs/String` (latched) — alfie_room: last identified room |

### ROS parameters (declared with defaults)

| Param | Default | Notes |
|---|---|---|
| `llm_base_url` | `http://localhost:8000/v1` | MLC-LLM OpenAI API |
| `model_id` | `dist/qwen4-35B-A3B-q4f16_1-dt` | fallback if `/v1/models` fails |
| `vault_root` | `~/obsidian` | shared-with-lloyd Obsidian vault |
| `qmd_url` | `http://localhost:8181/query` | QMD search daemon |
| `qmd_skip_rerank` | `true` | skip the cross-encoder reranker (unneeded in agent use; much faster on CPU) |
| `max_tool_iters` | `4` | max tool round-trips per turn |
| `max_history_turns` | `6` | **deprecated** — declared for launch compat; superseded by `active_token_budget` |
| `active_token_budget` | `2000` | approx-token cap on the live episode's raw turns |
| `recent_window_min` | `30` | how far back the injected recent-memory window reaches (minutes) |
| `recent_max_items` | `5` | max recent-interaction summaries injected at episode start |
| `compaction_enabled` | `true` | write episode summaries into memory on idle |
| `memory_max_bytes` | `1500` | byte cap on `alfie/MEMORY.md` (injected every episode); adds past it are refused |
| `prefetch_enabled` | `true` | per-turn `<context>` prefetch (`prefetch.py`) |
| `prefetch_budget_ms` | `150` | hard wall for the prefetch legs; late legs are abandoned (a late vault hit rides the next turn) |
| `prefetch_max_chars` | `1200` | cap on the injected `<context>` block (prefill latency) |
| `head_enabled` | `true` | allow `turn_head` / `gesture` to move the head |
| `skills_dir` | `''` | folder of skill YAML files; `''` = the packaged `alfie_agent/skills/` |
| `tasks_file` | `''` | GR00T task registry; `''` = the installed `alfie_gr00t` `config/tasks.yaml` |
| `weather_location` | `''` | default place for `weather` (e.g. `Portland, Oregon`) |
| `weather_units` | `fahrenheit` | or `celsius` |
| `lloyd_url` | `''` | lloyd's API over the tailnet, e.g. `http://<lloyd-host>:8080`; `''` disables `ask_lloyd` |
| `lloyd_timeout` | `90.0` | seconds to wait for lloyd's answer |
| `primary_user` | `''` | entity whose facts a first-person question ("what's *my*...") loads when speaker ID can't tell (short utterance, or ID off). e.g. `Alan` |
| `max_tokens` / `temperature` | `200` / `0.7` | generation |
| `followup_window_s` | `6.0` | listening window after a wake / after each reply |
| `question_window_s` | `10.0` | window after a reply that ended with a question (not after a "what do you mean?" reply: that gets `followup_window_s`) |
| `lost_limit` | `2` | replies in a row saying he can't tell what was meant before Alfie leaves the conversation, the last one unspoken (0 = never) |
| `merge_gap_s` | `3.0` | an utterance starting this soon after the last one, before any of its reply was heard, is answered together with it (0 = off) |
| `text_wake` | `true` | a transcript that opens with a wake phrase wakes Alfie |
| `closer_ack` | `true` | say a short sign-off ("You're welcome.", "Bye!") after a polite end word |
| `closed_quiet_s` | `120.0` | after an end word, only the wake word reopens the conversation for this long (see [Ending a conversation](#ending-a-conversation)) |
| `barge_mode` | `pause` | `pause` (pause, then decide on the transcript) or `off` |
| `barge_min_speech_s` | `0.5` | sustained speech needed to pause |
| `barge_warmup_s` | `2.0` | no speech-triggered pause in the first seconds of a reply |
| `false_interruption_s` | `2.0` | resume if no words this long after the speaker goes quiet |
| `max_pause_s` | `10.0` | resume a pause no transcript ever resolved |
| `echo_overlap` | `0.6` | word overlap (plus a 3-word run) that marks a transcript as own echo |
| `filler_after_s` | `2.5` | say "One moment." if nothing has been said by then |
| `progress_every_s` | `8.0` | progress line during a long tool phase |
| `attention_wake` | `off` | talk without the wake word when facing Alfie: `off`, `known` (face or voice names someone Alfie knows) or `any` (see [Attention](#attention)). Off since 2026-12-04: both conversations it had opened were talk between other people |
| `attention_min_words` | `3` | shorter utterances never wake by attention |
| `attention_facing_min` | `0.6` | how squarely the speaker must face Alfie (alfie_face `facing`) |
| `attention_min_face_width` | `0.035` | normalized face width, about 1.6 m away |
| `attention_match_deg` | `20.0` | speech bearing within this of a face picks it as the speaker |
| `conversation_log_dir` | `~/.alfie_agent/conversations` | per-conversation JSONL record ([Conversation log](#conversation-log)); `''` = off |
| `conversation_log_days` | `30.0` | conversation log files older than this are deleted |
| `speaker_carry_s` | `45.0` | a follow-up too short for voice ID, this soon after the last turn and with nobody else about, is taken to be the same person (`participants.py`) |
| `camera_hfov_deg` | `104.0` | wide-eye field of view, for face bearings |
| `ambient_enabled` | `true` | `(Around you: ...)` line per turn (see [Ambient context](#ambient-context)) |
| `ambient_threshold` | `0.2` | NanoOWL score for an ambient object; 0.1 names things that aren't there |
| `ambient_max_age_s` | `90.0` | older scans are not described |

## Voice behaviour

- **Streaming reply.** The harness hands out the spoken part of each generation
  as it streams (`SpokenFilter` drops `<think>`/`<tool_call>`); `ClauseStream`
  cuts it into clauses — the first may be cut at a comma once 20 chars long — and
  each is published immediately with `more_follows=true`. An empty request with
  `more_follows=false` ends the reply. Text written before a tool call ("Let me
  look.") is spoken before the tool runs.
- **Fillers.** Nothing said 2.5 s in → "One moment."; a tool about to run with
  nothing said → a contextual line ("Let me take a look.", "Let me check my
  notes."); long tool phases → "Still working on it." every 8 s.
- **Barge-in: pause, then decide.** See `alfie_wakeword/README.md#barge-in`. A new
  request — including one made during a silent tool phase — supersedes the running
  turn, and the next turn is told what the listener actually heard and not to
  resume or repeat the interrupted reply.
- **One thought, two utterances.** The turn model sometimes commits half a
  sentence, and the rest arrives as a second utterance while the first is
  being answered (23% of logged turns were cancelled this way, half of them
  before anything was heard). If the second starts within `merge_gap_s` of the
  first, no tool has run and none of the reply has been heard, the two are
  answered as one request; otherwise it is a new request, as before.
- **Leaving when lost.** A reply in which Alfie says he can't tell what was
  meant (`conversation.is_lost_reply`: "Flip what?", "I'm not sure what you
  mean", "Could you clarify?") is followed by the short window only. A second
  one in a row is not spoken: he leaves the conversation as if told "never
  mind" (red flash, wake word only for `closed_quiet_s`). Talk he woke up into
  by mistake costs one reply, not seven.
- **No trailing questions.** The spoken rules tell the model to answer and
  stop, and to ask only when it needs the answer. 64% of logged replies ended
  with a question, which kept the long window open most of the time.
- **Quiet during a GR00T run** (`quiet_during_groot`, default on). The policy
  gets the GPU; only the hard-wired motion stop ("stop", "Alfie, stop",
  "halt", "freeze", "let go": CPU ASR, no wake word, no LLM) gets through.
  Anything else heard is logged (`GR00T run: not answering ...`) and dropped,
  a wake word opens no conversation (its warm-up is an LLM prefill),
  announcements and the sign-off wait for the run to end, and so does memory
  compaction. A reply already running when the run starts (usually the one
  that started it) ends normally. Depth pauses as well
  (`alfie_depth` `pause_during_groot`); senses, face and pet recognition were
  already paused.
- **Ending a conversation.** See [below](#ending-a-conversation).
- **Latency.** Each turn logs one line, e.g.
  `[latency] eos->audio 1.30s | speech_end -> asr_done +451ms -> turn_start +1ms -> first_delta +479ms -> first_clause +303ms -> first_audio +56ms -> done +550ms | asr 120ms/1.5s (complete, p=0.50)`.
  `eos->audio` is end of speech to the first sound Alfie makes.

## Ending a conversation

While the window is open, an end word closes it (`conversation.closer_kind`).
The whole utterance must be end words, acknowledgements and the name, so "say
thank you to Danny" and "stop the music" are still requests.

| Kind | Examples | Alfie says |
|---|---|---|
| thanks | "thanks", "thank you", "okay cool, thanks Alfie" | "You're welcome." / "Anytime." / "No problem." |
| bye | "goodbye", "bye", "see you later" | "Bye!" / "See you later." / "Talk to you later." |
| night | "good night" | "Good night." / "Night!" |
| done | "that's all", "that's it", "I'm good", "no thanks", "go to sleep" | "Okay." / "Alright." |
| quiet | "stop", "be quiet", "never mind" | nothing |
| dismiss | "not you", "go away", "ignore that"; anywhere in a sentence: "I wasn't talking to you", "nobody asked you", "mind your own business" | nothing |

What an end word does:

- Stops the reply or the turn in progress, if there is one.
- Shuts the window at once. Speech during the sign-off is not heard as a turn.
- Starts a quiet period (`closed_quiet_s`, 120 s) in which only the wake word
  (spoken, or opening a transcript) starts a new conversation: no attention
  wake, no arrival greeting, and a timer announcement leaves no follow-up
  window behind it.
- Flashes the ring red and blinks the eyes (`wakeword/detection` = `closed`).
- Ends the episode, so it is compacted into memory as usual.

After Alfie asked something, thanks behind an answer is the answer ("Want me
to save it?" "Yes, thank you" is a turn); a bare "thank you" still closes.
Alfie's own "thanks" or "bye" leaking past the AEC is dropped as echo.
`closer_ack: false` turns the spoken sign-off off. The vocabulary is `CLOSERS`
and `SIGN_OFFS` in `conversation.py`.

## Context management & memory

Alfie has no "new chat" button, so context is managed automatically as
**stateless episodes over an actively-managed memory subsystem** (`memory.py`):

- **Episode = one wake-initiated conversation.** Raw turns accumulate only within
  the live episode, bounded by `active_token_budget` (approx-token trim, oldest
  pairs dropped first — `harness.budget_trim`). There is no cross-episode raw
  history.
- **Idle compaction (hard reset + memory).** When the follow-up window lapses with
  un-compacted turns, an idle timer hands the episode to a background thread that
  summarizes it (one LLM call, run while the GPU is otherwise free) and then
  clears active context. The summary and the extracted facts
  (`{entity, category, fact}`) are written to:
  - `<vault>/memory/episodes/<ts>.md` — a permanent, **QMD-indexed** note;
  - `<vault>/memory/recent.jsonl` — the rolling working-memory log;
  - `<vault>/memory/facts/<Entity>/<Entity>-<category>.md` — one file per entity
    and category in **lloyd's fact-file format** (same frontmatter, category
    vocabulary, `<prefix>-NNN` ids and bitemporal `expired_at`/`invalid_at`
    fields; `provenance: ALFIE_VOICE`). Exact duplicates are refused. Entity
    resolution, contradiction handling and graph edges are lloyd's nightly job
    and are not done on the Orin.
- **Curated memory — `alfie/MEMORY.md`.** A short list the model edits itself with
  `memory_add` / `memory_replace` / `memory_remove` (lloyd's memory tools). Capped
  at `memory_max_bytes`; writes matching lloyd's prompt-injection shapes ("ignore
  previous instructions", "you are now a", ...) are refused — anyone in the room
  can talk to Alfie.
- **Episode-start injection.** A fresh wake folds `MEMORY.md` (`# Memory`) and a
  time+size-windowed view of `recent.jsonl` (`# Recent context`,
  `recent_window_min` / `recent_max_items`) into the system prompt as trailing
  sections, after the pinned base prompt (MLC only accepts a system message at
  position 0), so the pinned prefix is never invalidated.
- **Per-turn prefetch (`prefetch.py`).** Before each turn, three CPU-only legs run
  in parallel under `prefetch_budget_ms`, and what finishes is rendered into a
  `<context>` block (≤ `prefetch_max_chars`) prepended to the *model's copy* of
  the user message (history keeps what was said). A fourth, the in-memory
  **skills** leg, runs inline and is listed first (see [Skills](#skills)):
  - **facts** — entities named in the message (`Alfie` for "you/your";
    `primary_user` + `User` for "I/my") → up to 2 entities × 3 facts;
  - **vault** — one OR-mode BM25 qmd query over the message's content words plus
    the episode's decaying focus keywords; a hit is kept only if it shares ≥ 2 of
    the message's own (stemmed) keywords — qmd's fused score is rank-relative and
    the vector leg matches *something* on a small vault, so it cannot gate;
  - **earlier** — only on explicit past-conversation cues ("yesterday", "what did
    we", "last time"): episode summaries older than the recent window.

  Messages under 10 characters skip it. Measured on the Orin: 10–20 ms per turn.
  No LLM call — lloyd's every-5-turns topic extraction would compete for the one
  MLC slot.
- **Deeper recall stays on-demand** via `vault_search` and `fact_get`.

**Eval** (`eval/memory_eval.py`, 15 recall questions over a seeded throwaway
vault, real MLC server, 2026-10-22):

| arm | accuracy | mean turn | tool calls / q |
|---|---|---|---|
| tools only | 6/15 | 0.86 s | 0.60 |
| + MEMORY.md & recent window | 11/15 | 1.14 s | 0.67 |
| + per-turn prefetch | **15/15** | **0.70 s** | 0.20 |

The prefetch arm is the fastest as well as the most accurate: an injected fact
replaces a `fact_get` / `vault_search` round trip (~0.5–1 s each).

## Body tools

`body.py` owns the robot-facing ROS I/O; `tools/robot.py` is the model-facing
half. Safety checks live in `Body`, next to the state they read.

- **`turn_head(target)` / `gesture(name)`** — keyframe plans from `head_motion.py`
  (pure, unit-tested) published on `cmd/head/agent` at 20 Hz while they last;
  then the agent goes quiet and the idle behavior takes the head back. A target
  is a direction (`left`, `right`, `up`, `down`, `forward`, `behind`) or an
  object: the detector finds it and the box centre becomes a bearing, using
  idle_behavior's pinhole geometry (`left_wide` 104°, `left_center` ~59°).
  Gestures: `nod`, `shake`, `tilt`, `look_around`. Refused while e-stopped, while a
  task owns the head, or when the head isn't reporting.
- **`robot_status()`** — e-stop, hottest servo and lowest servo voltage, back
  calibration and height, Jetson temperatures, RAM, power and wifi, task state.
- **`timer(action, minutes?, seconds?, label?)`** — `set` / `list` / `cancel`.
  When one ends Alfie says so (announcements wait until he is idle, then open a
  follow-up window).
- **`skill(name, args?)`** — runs a registered skill (see [Skills](#skills)).
  Needs the GR00T client running and idle and the e-stop clear. There is no
  free-text way to start the policy: it only knows its trained task strings.
- **`skill_list(query?)`** — the skills Alfie has, optionally filtered.
- **`noticed(action, what?, minutes?)`** — what alfie_senses picked up:
  `heard` (sounds in the last N minutes, with a direction or place),
  `where_is` (where and how long ago a thing was seen, from
  `~/alfie_maps/<map>.objects.json`), `pointing` (the spot someone pointed at
  in the last 20 s, and the nearest place).
- **`task(action, who?)`** — `status` (what is running and what started it,
  stage, rounds done, the result of the last run so "how did it go?" has an
  answer after it ended, holding, watches, a policy run started from outside,
  recent events), `stop` (everything that moves: the task, a GR00T run whoever
  started it, a head motion; holding, watches and timers stay) or
  `stop_watching` (`who`). Not a motion tool, so a stop is never refused after
  web content.
- **Hard-wired stop.** While a task or head motion runs, any transcript with a
  stop word (`stop`, `halt`, `freeze`, `abort`, `let go`, or any stopper) stops
  both at once: no wake word, no LLM call (`conversation.is_motion_stop`). A
  hard `barge_in` stops them too.

## Activity awareness

Many behaviours start without the LLM: a wave starts `come_here`, a timer
runs a skill, an operator runs the policy with `ab_trial.py`, a watch fires.
The model only thinks when someone speaks, so every turn's message carries
what the body is doing, after `(Around you: ...)`:

```
(Doing now: come over, started 41 s ago because Danny waved at you; now driving to Danny. It is you doing this; if asked to stop or cancel it, call task with action stop.)
(Holding something in your grippers; the let_go skill releases it.)
(Watching for: Gracie in the kitchen (3 h 50 min left). task action stop_watching with who cancels one.)
(Timers: dinner (runs tell everyone) in 4 min. timer action cancel stops one.)
(Lately: 2 min ago come over (started because Danny waved at you) ended: "Here I am.".)
```

- **Origin.** Every task records what started it: `Danny asked you` (the
  voice-ID name of the asker), `you were asked`, `Danny waved at you`, `the
  dinner timer went off`. `run_skill` / `run_errand` take `origin`.
- **Events.** Task ends (with what was announced), stops (and why: by voice,
  when asked, timed out, e-stopped, VR takeover), a GR00T run starting or
  ending with no task of Alfie's behind it, a watch sighting, a timer going
  off, letting go. The last few minutes' events are shown (`activity.RECENT_S`,
  at most 3), each is logged (`activity: ...`) and written to the open
  conversation's record as an `activity` event.
- **Cancelling.** The hard-wired stop word still works without the wake word
  while anything moves; in a conversation, "never mind, don't come" or "stop
  following me" reaches the model, which now knows what to stop.

Before this, Alfie asked "why are you rolling around?" during a wave-started
come_here said he had no idea (conversation log 2026-12-11 18:05).

## Skills

A skill is something Alfie can be asked to do, described as data. The LLM
decides whether a request is one: there is no phrase matching, so "clean the
room" runs the skill and "how did the clean the room challenge go?" is answered.

Four kinds:

| kind | what it is | how it runs |
|---|---|---|
| task | one trained GR00T task | generated from every entry of `alfie_gr00t/config/tasks.yaml` that has a `description` (`pick_up_soda_can`, `put_soda_can_in_trash`) |
| `sequence` | task steps in order, optionally repeated (`clean_room`) | `Body.run_skill` on a worker thread |
| `prompt` | instructions returned to the LLM, to carry out with its other tools | the tool result; moves nothing itself |
| `errand` | go / find / say / return / mark steps on the house map (`deliver_message`, `look_for`, `go_to_place`, `go_back`, `remember_place`) | `Body.run_errand` on a worker thread; see [Errands](#errands) |

- **Where they live.** One YAML file per skill in `alfie_agent/skills/` (format
  in `skills/__init__.py`). What a GR00T task needs — exact training string,
  start pose, time cap, attempts, done condition — lives in the task registry
  on the gr00t side, where the policy client also reads it.
- **How the LLM learns about them.** Not through the system prompt, which is
  pinned in the LLM server and would grow with every skill. The prefetch's
  skills leg injects the up to three skills whose name, description or
  `triggers` share a word with the request, as `name(args) — description`, and
  `skill_list` covers anything it missed. With `prefetch_enabled: false` only
  `skill_list` remains.
- **Adding one.** A new trained task: add it to `tasks.yaml` with a
  `description`. A routine: add a YAML file here. Files are re-read when they
  change, so the agent needs no restart; the gr00t client does, to pick up a
  new task's done condition.
- **What a sequence does.** Start pose, then `rounds` x the steps. A step ends
  when the client reports its task done; the next is a task-text switch with
  the client left active, so whatever is held is not dropped. A step that times
  out is retried from the start pose up to its `attempts`, unless its
  `accept_on_timeout` condition holds (the gripper already has the can). The
  hard-wired stop cancels it at once.
- **Checking the model's judgement.** `eval/tool_choice_eval.py` runs spoken
  requests through the real prompt, prefetch and LLM with faked tools; it
  includes commands that must start a skill and questions that must not.

## Errands

"Go to the family room and tell Dani that dinner is ready" and "go see if
Gracie is in the kitchen" are errands: skills of kind `errand`, run by
`errand.py` on the same task slot as GR00T skills, so `task status`, the stop
word, the e-stop, VR takeover and the time limit (15 min) work the same way.

| Say | Skill | What Alfie does |
|---|---|---|
| "Go tell Dani dinner is ready" | `deliver_message(who, message, place?)` | goes to the room (or where Dani was last seen), finds Dani, says "Danny, dinner is ready", comes back, says "I told Danny." |
| "Go see if Gracie is in the kitchen" | `look_for(who, place?)` | goes, looks, comes back, reports either way |
| "Go to the kitchen" | `go_to_place(place)` | goes and stays |
| "Come back" | `go_back` | returns to where the last errand started |
| "Remember this spot as the couch" | `remember_place(place)` | marks the spot on the map |
| "Ask Dani if she'd like pizza" | `ask_someone(who, question, place?)` | finds Dani, asks, waits 12 s for the answer (asks once more if none), comes back, says "Danny said: ..." |
| "Tell everyone dinner is ready" | `tell_everyone(message)` | drives to every place on the map, nearest first (taught places within 2.5 m of one already visited are skipped; rooms drawn on the map never are), says it in each, comes back |
| "Come here" | `come_here` | turns to where the voice came from, finds the asker's face (by voice name, else the face nearest the middle), drives to 0.9 m from them |
| "Follow me" | `follow_me` | keeps 1.2 m behind the asker until the stop word, 8 s out of sight ("I lost sight of you") or 10 min |
| "Bring me a soda" | `bring_soda(place=kitchen)` | drives there, runs the trained `pick_up_soda_can`, holds the can, drives back, says "Here's your soda..." and lets go when the person answers (no answer in 20 s: keeps holding) |
| "Let go" | `let_go` | opens the grippers and stops holding (works any time, no map needed) |
| "Tell me when Gracie comes into the kitchen" | `tell_me_when_seen(who, place?)` | returns at once; for 4 h, the first time Gracie is recognized (in the kitchen, if given) Alfie says "Gracie is in the kitchen." |
| "Don't go past here" | `keep_out(name?)` | a no-go zone 1.2 m wide, 0.3-0.9 m ahead of Alfie, on the map (alfie_nav guard) |
| "You can go there again" | `allow_again(name?)` | removes it (no name, or "all": every zone) |
| "Go over there" (pointing) | `go_there` | drives to 0.6 m short of where the arm's line meets the floor (alfie_senses body_node; the point is good for 20 s) |
| "Bring me that" (pointing at a can) | `bring_that` | `go_there`, then pick, hold, come back and hand over as `bring_soda` |
| "Go find my keys" | `find_object(what)` | the last spot objects_node saw them, checked with the detector (an empty spot is forgotten); else every room nearest first, the head sweeping at two downward tilts; walks up to 0.9 m and looks right at it: "Here's the keys, in the kitchen." |
| "Check the house" | `check_house` | every room (2.5 m rule as `tell_everyone`), a full head sweep in each, comes back: "the family room: Danny and Gracie; the kitchen: someone I didn't recognize" |

**Without a room**, a `find` starts where the person or dog was last seen,
then tries every other place on the map, nearest first, one spot each
("I looked all around the house and didn't see Gracie").

**Whole bodies** (alfie_senses `bodies`): a body counts as a person for
`find`, `come`, `follow` and the house check, with its map position measured
by body_node. Its track keeps its id (and name, once a face inside it was
recognized) when the person turns away, so following from behind works, and a
wave aims `come_here` at that exact person.

**Answers** (`ask`, `hand_over`): while an errand waits, the next transcript
goes to it, with no wake word and not to the LLM (own-voice echo is dropped).
The stop word still stops the errand.

**Fetching** (`task`, `hold`, `hand_over`): the `task` step runs a trained
GR00T task from the task registry where Alfie stands (start pose, attempts and
done condition as usual) and leaves the client active. `hold` then publishes
the current arm and back positions, grippers squeezed 0.15 rad tighter, at 50 Hz
on the mux's `hold` source (priority 60, above groot) and stands the client
down, so its servo disable never reaches the arms. The hold lasts past the
errand until `let_go` or a successful hand-over; while holding, GR00T skills
and errands with a task step are refused.

**GR00T attempts inside errands** are logged one line each to
`~/alfie_logs/groot_attempts.jsonl` (time, duration, errand, task, attempt,
result, place): the list of failures to correct with a VR takeover.

**Scheduled and repeating errands**: the `timer` tool takes `skill` + `args`
and either `at` ("18:00", "6:30 pm"; tomorrow if already passed) or
`minutes`, and `every_minutes` to repeat ("at 6 tell everyone dinner is
ready", "check on Gracie every hour"). When it fires it runs the skill through
the same checks as the skill tool; if another task is running it retries every
minute (10 times), and failures are announced. Timers live in memory: a restart
drops them.

**Finding someone** (`find` step): the head sweeps all the way round (level
for people, tilted down for dogs) and watches at each stop for the face or
dog to be recognized. Faces are recognized out to about 1.5 m only, so a face
or dog seen but not recognized is placed on the map with the depth image and
Alfie walks up to 1.1 m from it to look again. A box whose real size (from
depth) can't be a face or a dog is ignored. Then the place's other taught
spots, up to 3. Found: he walks up, faces them and speaks.

**What it needs** (each missing piece is a clear refusal the LLM passes on):

- Navigation running on the house map: the bringup's `launch_nav:=true`
  (alfie_nav, localization mode). Before an errand drives, RTAB-Map must have
  recognized where Alfie is: a loop closure in `nav/info` since it started
  (not `nav/localization_pose`, which RTAB-Map publishes matched or not); if
  it hasn't, he looks around first.
- **Rooms**: the outlines drawn in the Foxglove Map Editor (alfie_nav README,
  "Rooms and no-go zones"). They need no teaching: he picks a place to stand in
  the room himself, and who or what is "in the kitchen" goes by the outline.
- **Where he is**: errands start only when alfie_nav's localizer says he knows;
  if not, it looks round first.
- **Places**, for what has no outline: `learn_room` and a confident `identify_room` remember where Alfie
  stood on the map, while localized, so teaching the rooms again with
  navigation running puts them on the map. `remember_place` marks any spot.
  Stored per map in `~/alfie_maps/<map>.places.json` (`alfie_nav.places`).
- **Who**: an enrolled face or dog (`learn_person`, `learn_pet`). Spoken names
  match the closest enrolled one ("Dani" -> "Danny").
- **Last seen**: every recognized face or dog in view is saved with the
  robot's map position (at most every 10 s per name), so an errand without a
  room starts where they were last seen.

ROS: `navigation.py` (TF on its own node and thread, the Nav2
`nav/navigate_to_pose` action, `faces`, `pets`, and `/alfie/depth/depth` only
while looking); `cmd/{left_arm,right_arm,back}/hold` while holding. Parameters `errands_enabled` (true) and `nav_map` (`home`).

## Senses

`senses.py` reacts to alfie_senses on its own (see that package's README for
the models and limits):

- **Sounds** (`sound_events`): every one turns the free head toward it and is
  kept for `noticed heard`. Urgent (smoke alarm, alarm tone, breaking glass, a
  scream): announced at once, cutting off a reply in progress, and pushed to
  `notify_url`. Doorbell, knock, baby crying, phone: announced when idle (dropped
  after 30 s). Barking, a timer beep, running water: only noted.
- **Waving** (raised hand held over 3 of 4 frames, while idle): the eyes blink
  at once, then with `wave_action: come` Alfie drives to that person
  (`come_here`) with the listening window open as he sets off, so "no, stay
  there" needs no wake word; else (or when he can't come) he turns and says
  "Yes, Alan?" with the listening window open. One answer per 20 s, and 30 s
  per person.
- **Lying down** for 4 s: "Alan, are you OK?" (twice). "Fine / OK / yes" ends it
  for 10 min; "help / hurt / fell", a bare "no", or silence to both: "Alan may
  have fallen and needs help!" three times plus `notify_url`.

Parameters: `notify_url` ('' = log only; otherwise a JSON POST of
`{"title", "message"}`, e.g. an ntfy or home-automation webhook) and
`wave_action` (`come` or `answer`).

## Web and lloyd

- **`web_search(query)`** — top 3 DuckDuckGo results (title, URL, 300-char
  snippet); about 2–3 s.
- **`web_fetch(url, question?)`** — trafilatura text of the page, cut to the
  ~1500-character window covering the most question words; under 1 s for a
  typical page. Only `http(s)`, and **every redirect hop must resolve to a
  public address** — loopback, private, link-local and reserved addresses are
  refused, so a page can't make Alfie call his own services (LLM on 8000, qmd on
  8181) or anything on the LAN. 2 MB download cap.
- **`ask_lloyd(request)`** — `POST <lloyd_url>/api/message/stream`; the final
  `done` event's `response` is stripped of markdown and spoken. lloyd's session
  id is kept for the episode, so follow-ups continue the same lloyd conversation.
  lloyd only serves `/api` to its trusted networks (Tailscale `100.64.0.0/10` by
  default), so the Orin reaches it over the tailnet.
- **Untrusted-content guard.** Once `web_search`, `web_fetch` or `ask_lloyd` has
  returned in a turn, the harness refuses `turn_head`, `gesture`, `skill` and `task` for
  the rest of that turn (`harness.run_turn(taint_tools=, motion_tools=)`). A page
  that says "start the task" can't move the robot; the user just asks again.

**Tool choice** (`eval/tool_choice_eval.py`: 23 fresh one-turn requests, real
model, faked tools, 2026-10-22): 22/23. The miss is "look at the red cup", which
picks `look` rather than `turn_head` (a fair reading). The new tools add ~350
tokens to the pinned base prompt (~1370 total, 23 tools).

## Speaker ID

The ASR node (`alfie_asr/speaker_id.py`) embeds every utterance of at least 1 s
with 3D-Speaker's **CAM++** (ONNX, CPU, 30–100 ms; Kaldi fbank in plain numpy,
because the ASR node must not import torch) and matches it against enrolled
voiceprints by cosine similarity. `ASRResult` carries `speaker` and
`speaker_score`.

- **Enroll:** "Alfie, learn my voice, I'm Alan" → `learn_person` (what=voice) →
  `asr/enroll_speaker` (`alfie_msgs/EnrollSpeaker`). The request is the newest
  utterance, so its voice is the one learned: of the utterances heard in the
  last 90 s, only those in that voice count (at least 3 s of speech), whoever
  else talked in between. If that voice is already enrolled under another name
  the request is refused ("that was Alan's voice asking"): a voice is learned
  from its owner, not from someone introducing them. A voice that comes within
  0.7 of another person's voiceprint is refused as well ("sounds too much like
  Alan's"), even if no single utterance was recognized. `forget=true` deletes a
  voice.
- **Per turn:** the voice is one of the inputs to who is speaking (see
  "Who is speaking" below); it is not passed to the model on its own.
- **Storage:** `~/.alfie_asr/voiceprints.json` (mode 600), outside the vault:
  voiceprints are biometric data and the vault may be shared.
- **ASR params:** `speaker_id_enabled` (`true`), `speaker_threshold` (`0.5`),
  `speaker_store`. The model downloads once to
  `~/.alfie_asr/models/speaker/` on first start.
- **Measured** (Piper LibriTTS-R voices fed through `audio_frames`, 2026-10-22):
  the enrolled voice matched at 0.58–0.79; unknown voices scored 0.13–0.44.
  Real microphone audio will differ, so tune `speaker_threshold` live.
- **Check the voiceprints** when names come out wrong: two people's
  voiceprints should have a cosine similarity well under 0.5. On 2026-12-05
  Alan and Danny were at 0.83, because Danny's had been enrolled in the middle
  of Alan's talk (the old enrollment averaged the whole 90 s window), and Alan
  was heard as Danny about half the time. The fix for a mixed voiceprint is
  `learn_person(name, what=voice, forget=true)` and enrolling again. It
  happened again on 2026-12-15 (0.89): Alan's "I'm doing fine" missed his own
  voiceprint and became Danny's, which the 0.7 check now refuses.

## Face ID

`alfie_face` (YuNet + SFace on the CPU; see its README) publishes `faces` with a
name per tracked face.

- **Per turn:** names in view in the last `face_seen_window_s` (3 s) reach the
  model as `(Seeing: Alan, and 1 face you haven't recognized.)`; with more
  than one face in view each name says where it is: `(Seeing: Alan ahead, and
  Danny to your left.)`.
- **Enroll:** "remember my face, I'm Sam" → `learn_person` (what=face) → `face/enroll`
  (`alfie_msgs/EnrollFace`; waits up to ~4 s for a clear view). It names the
  face the asking voice came from (`Utterance.face_to_learn`: the "by doa"
  speaker); asked from where no face is, it refuses rather than learning the
  face in view, which is someone else's (2026-12-15: Lisa asked from off camera
  and Danny's face was taken). `forget=true` deletes a face. Faces are also linked from recognized voices automatically
  (see alfie_face).
- **Greeting:** `faces/arrived` (a known person not seen for 30 min) makes
  Alfie say a short time-of-day hello (`conversation.greeting`), but only when
  idle: no turn or speech, nobody talking, no task or GR00T run, no e-stop. A
  greeting it can't say within 15 s is dropped. `greet_enabled` (`true`) turns
  greetings off. Like any unprompted line that leaves him listening (timers,
  task notices), the greeting opens a proper conversation (full prompt, as a
  wake would) and the next turn is told he said it (`conversation.greeting_note`),
  so "Good morning, Alfie" is taken as greeting him back, not as a fresh hello.
  The follow-up window runs from the end of the line.

## Attention

`attention.py` keeps the last minute of `faces` (with each face's `facing`,
from alfie_face) and `speaker_bearing` (idle_behavior: each accepted DOA fix as
a head-relative bearing, the same frame as a face's position in the wide eye,
because mic ring and cameras both ride on the head). For each transcript it
gathers what was in view while it was said and picks the speaker:

- **by DOA:** the face within `attention_match_deg` (20) of the speech bearing
  and at least 10 deg nearer it than any other face;
- **only face:** no bearing heard, and exactly one face in view;
- **off camera:** a bearing that matches no face. Nobody is picked.

Two uses:

- **Who is talking:** the face the speech came from is the second input to
  "Who is speaking" below.
- **Talking without the wake word** (`attention_wake`): with the window shut, a
  transcript still starts a conversation when the speaker faced Alfie
  (`facing` ≥ 0.6) through at least 60% of it, close enough, with nobody else
  in view facing Alfie too. The utterance must be 3+ words and not a
  backchannel or closer. In `known` mode face or voice must name someone Alfie
  knows, and agree if both do. That keeps a face on the TV or a passing
  stranger from waking him. Every refusal is logged as `No wake word (<why>)`.

## Who is speaking

`participants.py` decides who said each turn and keeps track of the
conversation's speakers, so that when the speaker changes Alfie notices
instead of going on calling everyone by the first name he heard. Per
utterance it weighs the voice (speaker ID), the face the speech came from
(attention: by DOA, or the only face in view) and who spoke last:

| voice | face the speech came from | result | the model sees |
|---|---|---|---|
| a name | the same, or none | that name | `(Speaking: Alan)` |
| a name | another, by DOA, and the voice's owner is not in view | the face | `(Speaking: Alan, recognized by face)` |
| a name | another, otherwise | not identified | `(Speaker not identified: could be Alan or Danny. Don't use a name.)` |
| unknown or too short | a known face, by DOA | the face | `(Speaking: Alan, recognized by face)` |
| unknown or too short | the only face in view | a guess | `(Speaking: probably Alan)` |
| too short | none, nobody else about, within `speaker_carry_s` of the last turn | the last speaker, as a guess | `(Speaking: probably Alan)` |
| unknown | none | not identified | `(Voice not recognized: don't assume who is speaking.)` |
| too short | none (otherwise) | not identified | `(Speaker not identified: don't assume it is Alan.)` |

- **A change of speaker is said outright:** `(Speaking: Alan now, not Danny.)`.
- **History stays attributed.** Each user turn is stored with who said it and
  sent to the model under its own `(Speaking: ...)` line
  (`participants.render_history`); before, only the newest turn had one, so
  everything earlier read as one person's.
- **Names.** SOUL tells the model to use a name only when the current turn's
  line gives one. A guess or an unidentified speaker gets no name.
- **Facts and memory.** The prefetch's first-person facts follow the result
  (nobody's when the speaker is not identified and others are about), and the
  summarizer gets a transcript with a name per line (`Someone` where there was
  none), so facts are filed under whoever said them.
- **Log:** every turn logs `Speaker: Alan [face; voice: Danny; face: Alan by
  doa, was Danny]`: the result, then the evidence. Start here when a name
  comes out wrong.

The roster lasts one conversation.

## Conversation log

`convlog.py` keeps a complete record of every conversation as the model saw
it: one JSONL file per conversation under
`~/.alfie_agent/conversations/<YYYY-MM-DD>/<HHMMSS>.jsonl`, one event per line.

| `ev` | what |
|---|---|
| `open` | why it started, the system prompt it ran on (memory and recent sections included) |
| `turn` | what was heard, the speaker verdict with its evidence, the history and the user message exactly as sent, prefetch stats |
| `gen` | each generation's raw output (tool calls, style tags, text never spoken) |
| `tool` / `refused` / `bad_call` | each tool call: name, arguments, result, seconds |
| `reply` | what was spoken, the full reply, a reply left unsaid, the latency marks |
| `cancel` | a turn cut off: why, and what the listener heard |
| `say` | greetings, sign-offs, announcements |
| `closed` / `close` | a closer ended it / the file was closed |
| `summary` | the memory summary and facts it was compacted into |

- Outside the vault (dirs 700, files 600): it holds voice and face IDs.
- Files older than `conversation_log_days` (30) are deleted at start and once
  a day. `conversation_log_dir: ''` turns the log off.
- Speech Alfie ignored (no wake word) is not here; it is in the ASR log.

```bash
# the latest conversation, turn by turn
f=$(ls -t ~/.alfie_agent/conversations/*/*.jsonl | head -1)
jq -c 'select(.ev=="turn" or .ev=="tool" or .ev=="reply")
       | {ev, heard, who: .speaker.name, name, args, result, spoken}' "$f"
```

## Ambient context

`ambient.py`: when a conversation opens and after each turn (at most every
20 s, never during a GR00T run or skill), a background NanoOWL detection with a
household list (`AMBIENT_PROMPT`) runs. Each turn then carries

    (Around you: a laptop ahead, 2 chairs to your left; room: kitchen, identified 4 min ago.)

People are left out (they are in `Seeing`). Scans older than 90 s are dropped,
and the room is the last one `identify_room` / `learn_room` published on
`room`. NanoOWL's scores are low on the dim 352x256 eye: measured 2026-12-03 in
the hallway, 0.1 reported a couch and keys that weren't there, so the threshold
is 0.2. Expect nothing in dim rooms rather than wrong things.

## Pets

alfie_face's `pet_node` (see its README) recognizes the household's dogs and
publishes `pets`.

- **Per turn:** known pets join the Seeing line, e.g. `(Seeing: Alan, and
  Biscuit (the dog).)`, and unknown ones appear as `a dog you don't know`. The
  window is 4 s, because pets are detected about once a second.
- **Learn:** "this is Biscuit" → `learn_pet(name, forget)` → `pet/enroll`. It
  learns the dog nearest the middle of the view, waiting up to ~8 s.
  `who_do_you_know` lists `pets`, and `rename_person` falls back to `pet/rename`
  when no voice or face has the old name.
- **Hello:** `pets/arrived` (a known pet not seen for 30 min) gets a short
  hello (`conversation.pet_greeting`) under the same idle rules as a person's
  greeting. A person's pending greeting wins.

## People

The only link between a person's voice (alfie_asr), face (alfie_face) and vault
facts is the **name**. `tools/people.py` keeps the voice and face stores in step:

- `learn_person(name, what=both|voice|face, forget)`: "learn me, I'm Sam"
  teaches both (`asr/enroll_speaker` and `face/enroll`), and each part reports
  its own result.
- `who_do_you_know`: merges `asr/list_speakers` and `face/list` (both
  `std_srvs/Trigger`, JSON in `message`) into `[{name, voice, face}]`.
- `rename_person(old_name, new_name)`: `asr/rename_speaker` and `face/rename`
  (`alfie_msgs/RenamePerson`). It merges if the new name exists, and fixes a
  misheard name such as "new voice" in one step. Vault facts are not renamed.
- **The stores teach each other:**
  - Voice to face (alfie_face `AutoLinker`): a recognized voice adds samples
    to the single face in view.
  - Face to voice (alfie_asr `SpeakerID.vouch`, `voice_link_enabled`): an
    unrecognized utterance of 2 s or more, said while exactly one recognized
    face is near the middle of the view, and not while Alfie was talking or
    within 1 s after, counts towards that person's voice. If they already have
    a voiceprint, it is folded in only if it already resembles it (≥ 0.4). If
    they don't, 3 agreeing utterances create one.

## Prefix caching — fast first turns (`_pin_base_prefix`)

Every request carries the same ~800-token system prompt. Without help, the
**first turn of each conversation re-prefills all of it** — measured **~2.3 s**
TTFT cold on the Orin. The fix (validated on-device 2026-07-13) pins that prompt
once so first turns **fork** from it and prefill only the user delta: **~0.31 s**
(~8× faster). Resolved the engine-side problem posed in
[`docs/mlc_prefix_cache_problem_statement.md`](../../docs/mlc_prefix_cache_problem_statement.md).

**Why it's not automatic (the hybrid wall).** Qwen3.6-35B-A3B is a *hybrid*
model — attention KV **plus** a GatedDeltaNet **recurrent** state. Pure-attention
engines (vLLM/SGLang) reuse any prefix for free because KV pages are
position-independent. The GDN recurrent state only exists at a sequence's *latest*
position, so reusing an interior prefix normally means rolling that state back —
bounded and memory-expensive. The escape hatch: the system prompt is byte-identical
every request, so its terminal GDN state is a **constant** — capture it once and
every request forks with ~zero rollback.

**How the agent does it.** On `llm/ready`, `_pin_base_prefix` sends one
`max_tokens=1` completion of the **base** system prompt with
`debug_config.pinned_system_prompt=True`. MLC keeps that sequence resident (never
recycled, never evicted); real turns fork from it at the system-prompt boundary.
No per-turn re-warm, survives episode/`summarize()` prompt changes.

**Configuration intuition** — three load-bearing settings on the serve node
([`alfie_llm/mlc_llm_serve_node.py`](../alfie_llm/alfie_llm/mlc_llm_serve_node.py)),
each of which silently breaks the feature if wrong:

| Setting | Value | Why |
|---|---|---|
| `--enable-debug` | **on** | Without it the server *strips* `debug_config` from requests (a `server_context` gate), so the pin is silently dropped and every first turn re-prefills cold. This is why the pin "never worked" before and the earlier warm-parent hack existed. |
| `max_num_sequence` | **2** | rnn_state slots = `max_num_sequence + recycling_seqs`; the pinned parent counts in **neither**, so it permanently steals one. Reserve a slot (1 live stream + 1 pin) or the engine's background loop dies with `rnn_state GetFreeSlot: sequence slot is full` and requests hang. |
| `prefix_cache_max_num_recycling_seqs` | **0** | Do **not** hold finished turns. A held prior turn *preempts* the clean pin-fork and sends distinct first-turns down a slow reuse/rollback path — measured **~1.87 s vs ~0.31 s**. With 0, every turn forks the pin. (Follow-ups then fork the pin too and prefill the small growing history delta: ~0.3→0.5 s across several turns — fine for short voice chats.) Never `-1`: that sizes 0 KV slots and the engine reload deadlocks. |

`max_history_size=16` sizes the rnn_state history ring that bounds the fork's
rollback (the chat-template tail); 8 also works. **Pin the *base* prompt, not the
per-episode one** — there is no unpin API, so pinning a changing prompt each
episode would leak rnn_state slots until the engine runs out. Episodes that fold
in a recent-memory preamble still fork the base and prefill only the (small)
preamble.

**Measured (Orin, 35B-A3B q4f16_1, exact production serve command):**

| Case | TTFT |
|---|---|
| Cold first turn (no pin) | ~2.3 s |
| Pinned fork — first turn | **~0.31 s** |
| Pinned fork — flat across 15 distinct turns | ~0.31 s (no drift, no crash) |
| Growing conversation (fork pin + history delta) | 0.30 → 0.48 s over 4 turns |
| `recycling=1` regression (why it's 0) | ~1.87 s |

## Requirements

### Python / ROS (the node itself)
- ROS 2 Jazzy, `rclpy`, `std_msgs`, `alfie_msgs`
- `requests` (LLM stream and QMD client) and `yaml` (fact-file frontmatter)
- `ddgs` and `trafilatura` for the web tools, user-installed and pinned to the
  system's existing lxml / urllib3 / dateutil so nothing ROS uses is shadowed:
  ```bash
  python3 -c "import importlib.metadata as m; [print(f'{p}=={m.version(p)}') for p in ('lxml','urllib3','python-dateutil','requests','pytz','babel')]" > /tmp/pins.txt
  python3 -m pip install --user --break-system-packages -c /tmp/pins.txt ddgs trafilatura
  ```
- The **MLC-LLM server** must be up (`alfie_llm/mlc_llm_serve_node`); the node
  gates on its latched `llm/ready`.

### QMD — vault search daemon (external service)

`vault_search` and the prefetch's vault leg talk to **QMD**, a local hybrid
**BM25 (SQLite FTS5) + vector (embeddinggemma-300M)** search engine over the
vault. We run **lloyd's fork** —
[alansrobotlab2/qmd](https://github.com/alansrobotlab2/qmd), branch `lloyd`
(upstream tobi/qmd 2.8.3 plus lloyd's patches) — built from source in `~/qmd`
under Node 24 with node-llama-cpp's prebuilt linux-arm64 **CPU** binary. It is a
separate process; if it's down, `vault_search` returns a clean error, the
prefetch's vault leg is skipped, and the rest of the agent still works.

What the fork buys on the Orin (CPU-only, because MLC owns the GPU):
- **In-memory vector index** (`src/vecindex.ts`) instead of a sqlite-vec scan per
  query: warm hybrid query **~35 ms**, lex-only **~5 ms** (upstream 2.5.3 here
  measured ~121 ms).
- **`lexMode: "or"`** — OR the BM25 terms; upstream ANDs them, which drops most
  loose spoken queries. `qmd_search.py` always sends it.
- **`rerank: false` honoured**, and a `meta` block with per-phase timings
  (`fts`/`embed`/`vec`) on every response.
- The rerank cache survives a re-index; global fusion / `collectionFloor` for
  when the vault is split into several collections.

Contract: `POST http://127.0.0.1:8181/query`
```json
{"searches":[{"type":"lex","query":"..."},{"type":"vec","query":"..."}],
 "limit":5,"collections":["obsidian"],"rerank":false,"lexMode":"or"}
```
→ `{"results":[{"file","title","snippet","score"}, ...], "meta":{...}}`
(`file` is `qmd://obsidian/<path>`; `qmd_search.py` strips the scheme and
collection so the path lines up with `vault_read`, and strips the snippet's hunk
header and line numbers.)

- **Keep the reranker off.** The 0.6B cross-encoder takes ~18 s per query on CPU.
  `qmd_skip_rerank` (default `true`) controls it.
- **Separate indexes need `INDEX_PATH`.** `QMD_CONFIG_DIR` moves only the config:
  a `qmd update` with another config still rewrites `~/.cache/qmd/index.sqlite`.
  `eval/memory_eval.py` sets both.

#### Services (boot-persistent)
Unit + env files live in [`qmd/`](qmd/):
- `alfie-qmd-daemon.service` → `node ~/qmd/bin/qmd mcp --http --port 8181` (CPU, loopback)
- `alfie-qmd-watcher.service` → `qmd/qmd-watcher.sh` (`qmd update && qmd embed` on
  vault changes: inotify when `inotify-tools` is installed, else a 10 s poll)
- `qmd/qmd.env` — shared `EnvironmentFile`; `qmd/index.yml` — tracked copy of
  `~/.config/qmd/index.yml`

#### Install from scratch
```bash
# Node 24 (arm64) into ~/.local/node
V=v24.22.1; curl -sO https://nodejs.org/dist/$V/node-$V-linux-arm64.tar.xz
tar xf node-$V-linux-arm64.tar.xz -C ~/.local && mv ~/.local/node-$V-linux-arm64 ~/.local/node
export PATH=$HOME/.local/node/bin:$PATH
# lloyd's qmd fork
git clone -b lloyd https://github.com/alansrobotlab2/qmd ~/qmd && cd ~/qmd
npm install                                   # builds dist/
npm install-scripts approve node-llama-cpp esbuild && npm rebuild node-llama-cpp esbuild
# index the vault (CPU; first embed downloads embeddinggemma to ~/.cache/qmd/models)
mkdir -p ~/.config/qmd && cp ~/alfiebot_ws/src/alfie_agent/qmd/index.yml ~/.config/qmd/
QMD_FORCE_CPU=1 node ~/qmd/bin/qmd update && QMD_FORCE_CPU=1 node ~/qmd/bin/qmd embed
# services (needs sudo)
sudo apt-get install -y inotify-tools        # optional; the watcher polls without it
sudo cp ~/alfiebot_ws/src/alfie_agent/qmd/alfie-qmd-*.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now alfie-qmd-daemon alfie-qmd-watcher
```

### obsidian-cli (installed, unconfigured)

The Python [`obsidian-cli`](https://github.com/Bip901/obsidian-cli) (1.0.2) is
installed via `uv` (auto-provisions Python 3.11+, isolated from the ROS env):
```bash
uv tool install obsidian-cli      # executable: ~/.local/bin/obsidian
```
It is intentionally **left unconfigured** (no vault registered) — set up in
anticipation of future vault tooling.

## Build & test
```bash
colcon build --packages-select alfie_agent
colcon test --packages-select alfie_agent          # parser, vault, qmd_search, memory, facts, prefetch units
# against the live MLC server (sequential requests; not mid-conversation)
PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/memory_eval.py       # memory A/B
PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/tool_choice_eval.py  # tool selection
```
The unit tests are pure Python (no ROS/LLM/QMD needed); the harness/LLM/QMD are
verified live against the running servers.

## Deferred (not in this iteration)
Still deferred: recent-buffer consolidation and daily digests; lloyd's heavier
fact pipeline (entity resolution, contradiction handling, typed graph edges) and
read access to lloyd's `kg.sqlite` — that needs the vault shared between the two
machines (it is not today: `~/obsidian` here is Alfie's own), and a WAL-mode
SQLite file should arrive as a backup-API snapshot, not a file-sync copy; plus
autonomy/workers, and inner voice (email, calendar and Discord go
through `ask_lloyd`). Body: base motion (needs an `agent` source on the base in
the mux), stereo distance for `look`, and a scene-describing vision model. The tool-module
interface is kept MCP-shaped so these can be added incrementally.
