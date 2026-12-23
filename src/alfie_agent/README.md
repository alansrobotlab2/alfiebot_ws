# alfie_agent

The conversation **brain** for Alfie. It bridges ASR and TTS: it takes a
transcript (`asrresult`), runs an agentic turn against the local MLC-LLM server
(Qwen4 35B-A3B, the vision build) — which can call **tools** such as reading,
writing, and searching notes in a shared Obsidian vault — and publishes the
spoken reply as `speechrequest`s, clause by clause while the model is still
writing. Ported (minimal slice) from the
[lloyd](https://github.com/alansrobotlab2/lloyd) agent; the voice behaviour
follows lloyd's `architecture/voice.md` (see [Voice behaviour](#voice-behaviour)).

What he can do, and where it is described:

| | |
|---|---|
| Talk | wake word or his name, follow-ups without it, interruptions, end words, staying out of talk that is not for him ([Voice behaviour](#voice-behaviour), [Ending a conversation](#ending-a-conversation)) |
| See | the camera picture goes to the same model: with a question about what is in front of him, on `look`, as a close-up of one thing, and from the places an errand goes to ([What he sees](#what-he-sees)) |
| Remember | facts about people, a short list he curates, summaries of earlier conversations and days, notes in the vault; tidied at night ([Context management & memory](#context-management--memory), [Night jobs](#night-jobs)) |
| Know who is there | voices, faces, pets, who said what ([Speaker ID](#speaker-id), [Face ID](#face-id), [Who is speaking](#who-is-speaking), [People](#people), [Pets](#pets)) |
| Move | head, gestures, holding and handing things over, the trained GR00T tasks, calibrating his own back ([Body tools](#body-tools), [Skills](#skills), [Errands](#errands)) |
| Go places | rooms and people on the house map: fetch someone, carry a message, check a door, go and look at something, follow, patrol ([Errands](#errands), [Plans](#plans)) |
| Notice | sounds, waves, someone on the floor, arrivals ([Senses](#senses)) |
| Look things up | time, sums, weather, the web, lloyd ([Web and lloyd](#web-and-lloyd)) |
| Keep time | timers and reminders, which may run a skill ([Body tools](#body-tools)) |

## Architecture

```
asrresult ─▶ agent_node ─▶ prefetch.py ─(<context> on the user msg)─▶ harness.run_turn ──▶ MLC-LLM (localhost:8000)
                │  ▲          └─ facts / qmd lex / earlier episodes (150 ms budget)     │
                │  │(MEMORY.md + earlier days + recent memory)                      └─▶ tools/ ── vault_read / vault_write
                │  │                                                                          ├── vault_search ──▶ QMD fork (localhost:8181)
                │  │                                                                          ├── memory_add / _replace / _remove
                │  │                                                                          └── fact_get
                │  └─ memory.py ◀── idle: summarize ▶ memory/episodes/*.md + recent.jsonl + memory/facts/
                │  └─ night.py ◀── 01:00-05:00, idle: snapshot, measure, consolidate ▶ proposals, apply, digest ▶ memory/digests/
                └─▶ speechrequest (TTS),  generating (thinking LED)
```

- **`agent_node.py`** — ROS node: topic I/O, pause-then-decide barge-in,
  turn-id cancellation, fillers, latency log. Delegates thinking to the
  harness, and the question "what does this transcript do?" to `gate.py`.
- **`gate.py`** — the conversation rules as pure functions, no ROS: `hear()`
  takes one transcript down the ladder (motion stop, an errand's question,
  GR00T quiet, a paused reply, echo, the wake gate, end words, backchannels,
  holding, turn) and returns a `Verdict` the node carries out; `State` answers
  "is a reply under way", "may he greet", "may a plan take its next step" from
  one snapshot, where five hand-written conditions used to drift apart.
  `test/test_gate.py` walks the ladder; `test/test_hearing.py` runs transcripts
  through a node without ROS.
- **`camera.py`** — `Frames`: the left eye's latest frame while a conversation
  is open (so a picture costs no wait), one frame on demand otherwise, and the
  native-resolution frame for a close-up.
- **`picture.py`** — a camera frame as the model gets it: 704x512, as a message
  part, with the question, or cut out around one thing (`zoom`).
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
- **`llm_client.py`** — streaming client for the MLC-LLM OpenAI-compatible
  server, and the queue for its one working slot (see
  [One model, one slot](#one-model-one-slot)).
- **`prompt_builder.py`** — assembles the system prompt: anti-compliance directive
  + SOUL personality + tool protocol + gesture-tag rules + spoken rules (style
  and sound tags). Loads `SOUL.md` from the vault
  (`<vault_root>/alfie/SOUL.md`) if present, else the bundled
  `prompts/SOUL.default.md`.
- **`memory.py`** — the memory subsystem (context management; see below).
- **`entities.py`** — one name per person, place or thing facts are filed
  under: `memory/entities.yaml` (declared names, their aliases, and
  candidates heard once).
- **`claims.py`** — the rules about a pair of facts, text in and an answer
  out: whether one restates the other, which of two stands for both, which
  retirement may run with nobody involved, and whether one sentence may
  replace two (`merge_why`). The fact store (refusing a repeat), the
  consolidation job, the second look and `apply` all ask it.
- **`night.py`** / **`night_jobs/`** / **`night_wiring.py`** — the night jobs:
  the runner, the jobs in pass order (`night_jobs/jobs.py`) and
  `NightControl`, which builds the runner for the node, keeps the idle clock
  and stops a pass when he is busy (see [Night jobs](#night-jobs)).
  **`night_store.py`** names every file of the night's state directory and
  is the one place they are read and written (atomic write, JSONL, "this
  night's snapshot"), and holds the `night_*` defaults.
- **`review.py`** — `memory_review`, the command that shows and decides the
  night jobs' proposals.
- **`prefetch.py`** — per-turn automatic context injection (lloyd's
  "subliminal", slimmed down; see below).
- **`activity.py`** — words `Body.activity()` (what the body is doing, who or
  what started it, what ended lately) into the `(Doing now: ...)` lines each
  turn carries (see [Activity awareness](#activity-awareness)).
- **`body.py`** / **`head_motion.py`** — the robot-facing ROS I/O (head, telemetry,
  GR00T, gestures, holding, timers) and the pure head keyframe plans (see
  [Body tools](#body-tools)).
- **`errand.py`** / **`navigation.py`** — errand steps on the house map and their
  Nav2, TF, faces/pets/bodies and depth handles (see [Errands](#errands)).
- **`senses.py`** — reactions to alfie_senses sounds, waves and someone lying
  down (see [Senses](#senses)).
- **`attention.py`** / **`participants.py`** — which face said an utterance, and
  who is speaking each turn (see [Attention](#attention) and
  [Who is speaking](#who-is-speaking)).
- **`ambient.py`** — the `(Around you: ...)` line (see
  [Ambient context](#ambient-context)).
- **`convlog.py`** — the per-conversation JSONL record (see
  [Conversation log](#conversation-log)).
- **`skills/`** — the skill registry and its YAML files: what the `skill` tool
  can run (see [Skills](#skills)).
- **`tools/`** — in-process tool modules behind lloyd's `list_tools()` /
  `call_tool()` interface (so they can be lifted behind an MCP server later):
  - `vault.py` — `vault_read`, `vault_write` (path-escape-guarded, audited).
    Every write lands by rename (a temp file beside the target, fsync,
    replace), so a power cut leaves the old file or the new one: written in
    place, a cut `memory/entities.yaml` still parsed as a smaller table 12
    times out of 16, which the next save would have made permanent.
    The model's `vault_write` cannot touch `alfie/SOUL.md`, `alfie/MEMORY.md`
    or `memory/`: his personality, the list injected into every prompt and
    what memory wrote. `MEMORY.md` changes only through the `memory_*` tools,
    which cap and screen it.
  - `qmd_search.py` — `vault_search` via the QMD daemon (below).
  - `memory_tools.py` — `memory_add`, `memory_replace`, `memory_remove` over the
    curated `alfie/MEMORY.md` (byte-capped, injection-screened).
  - `facts.py` — lloyd-format fact files and the read-only `fact_get`.
  - `clock.py`, `calc.py`, `see.py`, `estop.py` — `current_datetime`,
    `calculate`, `look`, `clear_estop`. With `llm_vision`, `look` also shows the
    model the camera picture ([What he sees](#what-he-sees)).
  - `room.py` — `learn_room`, `identify_room`, `forget_room`, `list_rooms` over
    the alfie_room service (`room_url`, default `http://localhost:8182/`).
    Learning sweeps the head 0 to -180, then back
    through 0 to +180 (`head_motion.room_sweep_yaws`, `Body.sweep_head`), a
    view every 45 deg; identifying answers from the room outline drawn on the
    map when navigation knows where he is, else glances ahead and sweeps only
    when unsure. The stop word cancels a sweep (see `alfie_room/README.md`).
  - `robot.py` — `robot_status`, `turn_head`, `gesture`, `timer`, `skill`,
    `skill_list`, `noticed`, `task`, backed by **`body.py`** and **`skills/`** (see
    [Body tools](#body-tools) and [Skills](#skills)).
  - `weather.py` — `weather` via Open-Meteo (no key): now, today, tonight
    (low, wind, gusts, rain) and tomorrow.
  - `web.py` — `web_search` (DuckDuckGo via `ddgs`) and `web_fetch`
    (trafilatura), voice-sized (see [Web and lloyd](#web-and-lloyd)).
  - `lloyd.py` — `ask_lloyd`: relay a request to lloyd's agent API.
  - `people.py` — `learn_person` (voice, face or both; or forget), `learn_pet`,
    `who_do_you_know`, `rename_person` (both stores at once); see [People](#people)
    and [Pets](#pets).

  - `plan.py` — `plan`: several things in order (see [Plans](#plans)).

  32 tools in all. `clear_estop` refuses until the e-stop has been latched for
  `estop_reset_min_hold_sec` (5 s), so Alfie can't clear it on hearing his own
  "E-stop engaged".

### ROS interface

| Direction | Topic | Type |
|---|---|---|
| in | `asrresult` | `alfie_msgs/ASRResult` |
| in | `wake` | `std_msgs/String` (RELIABLE) |
| in | `barge_in` | `std_msgs/Empty` — hard stop (stop button / wake over speech) |
| in | `barge_in/stop` | `std_msgs/Empty` (RELIABLE) — the "stop" word model fired: pause speech and the wheels, then decide on the transcript |
| out | `cmd/base/pause` | `geometry_msgs/Twist` — zero speed while that is checked (mux priority 45, above `nav`), 10 Hz |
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
| out | `agent/activity` | `std_msgs/String` (latched, every second) — JSON: what the body is doing (`Body.activity()`: task, plan, policy, watches, timers, recent ends) plus `turn`, `speaking`, `llm_ready`; for health_monitor and the Foxglove Alfie Status panel |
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
| in | `estop_state` | `std_msgs/Bool` (latched) — command_mux e-stop latch |
| in | `groot/takeover` | `std_msgs/String` (latched) — VR operator took over a run: the running task is cancelled |
| out | `cmd/{left_arm,right_arm,head,back}/groot` | `ArmCmd` / `HeadCmd` / `BackCmd` — a skill's start pose, through GR00T's own mux inputs (as `ab_trial.py`) |
| out | `cmd/{left_arm,right_arm,back}/hold` | `ArmCmd` / `BackCmd` — holding an item (mux `hold` source, priority 60), 50 Hz |
| in | `mux/state` | `std_msgs/String` JSON (latched, 1 Hz) — command_mux: who drives each subsystem; a hold follows an operator who takes an arm |
| out | `gesture/play` / `gesture/cue` / `gesture/stop` | `std_msgs/String` JSON / `std_msgs/String` JSON / `std_msgs/Empty` — alfie_gestures gesture_node |
| in | `gesture/result` | `std_msgs/String` JSON — gesture_node's answer to a `gesture/play` |
| in | `sound_events` | `alfie_msgs/SoundEvent` — alfie_senses (see [Senses](#senses)) |
| in | `bodies` | `alfie_msgs/Bodies` — alfie_senses body_node: whole bodies, waves, pointing, lying down |
| in | `stereo_camera/left_full/image_raw/compressed` | `sensor_msgs/CompressedImage` — what he sees, subscribed only while a conversation is open (latest frame kept) or for one frame (`camera.py`) |
| in | `stereo_camera/left_native/image_raw/compressed` | `sensor_msgs/CompressedImage` — the same eye at the camera's own 1600x1164, for one frame when `look` is asked for a close-up; the camera node encodes it only while someone is subscribed |

When the guard holds a drive back for 10 s because something stands within
0.10 m ahead (`nav/path_check`), he asks for room and says which side it is on,
at most once a minute, whoever sent the goal (`blocked.py`).

Errands add `nav/navigate_to_pose` (action), `nav/info`, `nav/localization`,
`nav/map_planning`, `nav/localize` and `nav/head_yield`, TF on `/alfie/tf`, and
the depth image while looking (see [Errands](#errands)).

Service clients: `nanoowl/detect` (`look`, `turn_head` at an object, ambient
scans; param `nanoowl_service`), `estop_reset`, `asr/enroll_speaker`,
`asr/rename_speaker`, `asr/list_speakers`, `face/enroll`, `face/rename`,
`face/list`, `pet/enroll`, `pet/rename`, `pet/list`.

Services (with `night_enabled`): `night/run` and `night/status`
(`std_srvs/Trigger`), see [Night jobs](#night-jobs).

### ROS parameters (declared with defaults)

The node is the package's only entry point (`agent_node`). Bringup runs it in
the `agent` group (`alfie_bringup/launch/bringup_agent.launch.py`, the
`alfie@agent` user service) together with the LLM, ASR and wakeword nodes, and
overrides five defaults: `primary_user: Alan`, `faithful_history: true`,
`warm_episode: true`, `pin_prefix_only: true`, `llm_vision: true`. The
voice-only `alfie_chat.py` sets the middle three. Restart the agent and the LLM together (`alfie restart
agent`): restarting `agent_node` alone can wedge the engine with a pinned
prompt.

| Param | Default | Notes |
|---|---|---|
| `llm_base_url` | `http://localhost:8000/v1` | MLC-LLM OpenAI API |
| `model_id` | `dist/qwen4-35B-A3B-q4f16_1-dt` | fallback if `/v1/models` fails |
| `vault_root` | `~/obsidian` | shared-with-lloyd Obsidian vault |
| `qmd_url` | `http://localhost:8181/query` | QMD search daemon |
| `qmd_skip_rerank` | `true` | skip the cross-encoder reranker (unneeded in agent use; much faster on CPU) |
| `room_url` | `http://localhost:8182/` | alfie_room room-recognition HTTP service |
| `llm_vision` | `False` | the LLM served can see: `look` shows it the camera picture too ([What he sees](#what-he-sees)); bringup turns it on together with the vision build |
| `picture_with_question` | `true` | with `llm_vision`: words about what is in front of him ("what is this?", "what am I holding?") go to the model together with the camera picture, without a `look` call ([What he sees](#what-he-sees)) |
| `nanoowl_service` / `nanoowl_timeout` | `nanoowl/detect` / `10.0` | on-demand detector service and its time budget (s) |
| `estop_reset_min_hold_sec` | `5.0` | `clear_estop` refuses until the latch has been held this long |
| `max_tool_iters` | `4` | max tool round-trips per turn |
| `max_history_turns` | `6` | **deprecated** — declared for launch compat; superseded by `active_token_budget` |
| `active_token_budget` | `2000` | approx-token cap on the live episode's raw turns |
| `faithful_history` | `false` (bringup: `true`) | prompt each turn with exactly what the model saw and generated before, so it continues the server's cached sequence (see [Prefix caching](#prefix-caching--fast-first-turns-_pin_base_prefix)) |
| `warm_episode` | `false` (bringup: `true`) | at a fresh wake, prefill the episode prompt in the background |
| `pin_prefix_only` | `false` (bringup: `true`) | pin the system prompt alone, not `[system, 'hi']`; needed for the LLM's `max_history_size` 4 |
| `quiet_during_groot` | `true` | nothing but the stop word reaches the LLM or TTS during a GR00T run (see [Voice behaviour](#voice-behaviour)) |
| `recent_window_min` | `30` | how far back the injected recent-memory window reaches (minutes) |
| `recent_max_items` | `5` | max recent-interaction summaries injected at episode start |
| `compaction_enabled` | `true` | write episode summaries into memory on idle |
| `digest_days` / `digest_max_chars` | `2` / `900` | day digests read into the `# Earlier days` section of every conversation, and its size cap ([Night jobs](#night-jobs)) |
| `night_enabled` | `true` | the night jobs; `false` turns off the runner, its two services, the 10 Hz watch and `# Earlier days`, not how facts are filed ([Night jobs](#night-jobs)) |
| `night_state_dir` | `~/.alfie_agent/night` | the night jobs' run records, proposals and snapshots (outside the vault) |
| `night_window_start_hour` / `night_window_end_hour` | `1` / `5` | local hours a pass may start in; the start must be below the end |
| `night_idle_s` | `1200.0` | idle time before a pass starts in the window |
| `night_catchup_idle_s` | `1800.0` | after the window, a missed night runs after this much idle time |
| `night_resume_idle_s` | `300.0` | a pass that gave way goes on after this much idle time, any hour |
| `night_consolidate_mode` | `plan` | `plan`: proposals only, applied when approved; `armed`: what the second look agreed to is applied too, capped |
| `night_max_requests` | `20` | model requests the consolidation job may send in a pass |
| `night_verify_max_requests` | `300` | model requests the second look may send in a pass (one or two per proposed retirement) |
| `night_auto_per_entity` / `night_auto_per_night` | `20` / `60` | armed mode: facts retired with nobody involved, per entity in a pass and per local date; a merge counts as two |
| `night_auto_max_share` | `0.5` | armed mode: at most this share of an entity's active facts retired in a pass |
| `night_regret_days` / `night_regret_min` / `night_regret_share` | `14` / `3` / `0.1` | armed mode pauses itself while this many facts retired as covered by another were filed again in that many days: the larger of the count and the share of what was retired unattended |
| `night_snapshots_keep` | `14` | nights whose snapshots of the memory files are kept |
| `night_runs_keep_days` | `90` | days of `runs.jsonl` rows kept |
| `memory_max_bytes` | `1500` | byte cap on `alfie/MEMORY.md` (injected every episode); adds past it are refused |
| `prefetch_enabled` | `true` | per-turn `<context>` prefetch (`prefetch.py`) |
| `prefetch_budget_ms` | `150` | hard wall for the prefetch legs; late legs are abandoned (a late vault hit rides the next turn) |
| `prefetch_max_chars` | `1200` | cap on the injected `<context>` block (prefill latency) |
| `head_enabled` | `true` | allow `turn_head` / `gesture` to move the head |
| `skills_dir` | `''` | folder of skill YAML files; `''` = the packaged `alfie_agent/skills/` |
| `tasks_file` | `''` | GR00T task registry; `''` = `$ALFIE_TASKS_YAML`, else the installed `alfie_gr00t` `config/tasks.yaml` |
| `weather_location` | `''` | default place for `weather` (e.g. `Portland, Oregon`) |
| `weather_units` | `fahrenheit` | or `celsius` |
| `lloyd_url` | `''` | lloyd's API over the tailnet, e.g. `http://<lloyd-host>:8080`; `''` disables `ask_lloyd` |
| `lloyd_timeout` | `90.0` | seconds to wait for lloyd's answer |
| `primary_user` | `''` (bringup: `Alan`) | entity whose facts a first-person question ("what's *my*...") loads when speaker ID can't tell (short utterance, or ID off) |
| `max_tokens` / `temperature` | `200` / `0.7` | generation |
| `followup_window_s` | `6.0` | listening window after a wake / after each reply |
| `question_window_s` | `10.0` | window after a reply that ended with a question (not after a "what do you mean?" reply: that gets `followup_window_s`) |
| `lost_limit` | `2` | replies in a row saying he can't tell what was meant before Alfie leaves the conversation, the last one unspoken (0 = never) |
| `side_talk_pass` | `true` | the model may answer `<pass>` to talk that is not for him and stay silent ([Voice behaviour](#voice-behaviour)) |
| `hold_max_s` | `4.0` | a request whose speaker is talking again by the time its transcript arrives waits for the rest, at most this long (0 = answer at once) |
| `merge_gap_s` | `3.0` | an utterance starting this soon after the last one, before any of its reply was heard, is answered together with it (0 = off) |
| `text_wake` | `true` | a transcript that opens with a wake phrase wakes Alfie |
| `closer_ack` | `true` | say a short sign-off ("You're welcome.", "Bye!") after a polite end word |
| `closed_quiet_s` | `120.0` | after an end word, only the wake word reopens the conversation for this long (see [Ending a conversation](#ending-a-conversation)) |
| `barge_mode` | `pause` | `pause` (pause, then decide on the transcript) or `off` |
| `barge_min_speech_s` | `0.5` | sustained speech needed to pause |
| `barge_warmup_s` | `2.0` | no speech-triggered pause in the first seconds of a reply |
| `false_interruption_s` | `2.0` | resume if no words this long after the speaker goes quiet |
| `max_pause_s` | `10.0` | resume a pause no transcript ever resolved |
| `stop_confirm_s` | `1.2` | after a "stop" word with nobody talking, go on after this long |
| `echo_overlap` | `0.6` | word overlap (plus a 3-word run) that marks a transcript as own echo |
| `filler_after_s` | `2.5` | say "Hmmmm." if nothing has been said by then |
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
| `face_seen_window_s` | `3.0` | names seen this recently are "in view" (see [Face ID](#face-id)) |
| `greet_enabled` | `true` | hello when a known person or pet arrives |
| `errands_enabled` / `nav_map` | `true` / `home` | errands and the map they use (see [Errands](#errands)) |
| `notify_url` / `notify_style` / `notify_photo` | `''` / `json` / `false` | see [Senses](#senses) |
| `wave_action` / `door_action` | `come` / `offer` | see [Senses](#senses) |
| `timers_file` | `~/.alfie_agent/timers.json` | timers kept across restarts ('' = memory only) |

## Voice behaviour

- **Streaming reply.** The harness hands out the spoken part of each generation
  as it streams (`SpokenFilter` drops `<think>`/`<tool_call>`); `ClauseStream`
  cuts it into clauses — the first may be cut at a comma once 20 chars long — and
  each is published immediately with `more_follows=true`. An empty request with
  `more_follows=false` ends the reply. Text written before a tool call ("Let me
  look.") is spoken before the tool runs.
- **Styles, sounds and gestures.** The spoken rules let a reply open with one
  `<style:...>` tag (cheerful, excited, calm, tender, sad, serious, wry,
  whispering) and carry one sound tag (`<laugh>`, `<sigh>`, ...); the style
  rides on each clause's `SpeechRequest.style`. It may also carry one
  `<g:NAME>` tag for an alfie_gestures clip marked `spoken`: the agent strips
  it and publishes a `gesture/cue`, so gesture_node plays it as TTS starts that
  clause (a styled first clause is cued with its style). After web or lloyd
  content in the turn, gesture tags are dropped. The clean transcript (what is
  summarized to memory) keeps the reply without tags.
- **He sees, he doesn't describe a picture.** The notes that go with a camera frame
  (`picture.AS_SEEN`) ask for "I see ..."; `speakable.as_seen` rewords the slips
  ("Looking at the picture, ...", "The image is dark") before they are spoken.
- **Fillers.** Nothing said 2.5 s in → "Hmmmm."; a tool about to run with
  nothing said → a contextual line ("Let me take a look.", "Let me check my
  notes."); long tool phases → "Still working on it." every 8 s.
- **Barge-in: pause, then decide.** See `alfie_wakeword/README.md#barge-in`. A new
  request — including one made during a silent tool phase — supersedes the running
  turn, and the next turn is told what the listener actually heard and not to
  resume or repeat the interrupted reply.
  The history keeps what was heard, once: a reply is usually written, and
  recorded, well before it has been spoken, so a cut-off shortens the recorded
  turn (its tool exchange stays) instead of adding a second one, and takes it
  out if nothing was heard. A reply heard to the end stays as it was.
- **One thought, two utterances.** The turn model sometimes commits half a
  sentence, and the rest arrives as a second utterance while the first is
  being answered (23% of logged turns were cancelled this way, half of them
  before anything was heard). If the second starts within `merge_gap_s` of the
  first, no tool has run and none of the reply has been heard, the two are
  answered as one request; otherwise it is a new request, as before.
- **Still talking: hold.** The turn model can also commit while the speaker
  only paused. When the VAD says speech began again after the utterance ended
  (`vad/speech` rising later than its `speech_end`), the request is held
  instead of answered: the next transcript is joined to it and the two are
  answered as one. It is released when nobody has spoken for 1.5 s, on an
  empty transcript, or after `hold_max_s` (4 s) whatever the VAD says. A VAD
  that was already up before the utterance ended (room noise) holds nothing.
  An end word drops what was held. This comes before the merge above: nothing
  was started, so nothing has to be cancelled. It goes by the VAD alone, as
  the merge does: someone else who starts talking right after a request (or a
  television) delays the answer the same way and their words are joined to
  it. `hold_max_s: 0` turns it off. Tested on transcripts and VAD edges fed to
  the node, not yet with a live voice (2026-12-17).
- **Not for him: `<pass>`.** The window stays open after a reply, so talk
  between other people, or the television, arrives as a turn. The system
  prompt (`side_talk_pass`) lets the model answer exactly `<pass>` to speech
  that is plainly not meant for him: nothing is spoken, the turn is not put in
  the history, and a second pass in a row closes the conversation as "Leaving
  when lost" does. An utterance that began with his name carries the note
  `(They said your name.)`, and is his. So does what follows a wake phrase
  that was transcribed a moment ago ("Hey Alfie." ... "what time is it?",
  8 s; "Hey, LPs." after the wake word counts as that phrase misspelled). The
  wake word model firing is **not** enough by itself: on 2026-12-17 the
  bare-name model fired three times at 0.51-0.54 (threshold 0.5) on people
  talking to each other, what they said next ("That was the one I left out.")
  went to the model as said to him, and the one time the model passed anyway
  the harness made it answer. Now such a sentence is the model's to pass on,
  and two passes close the conversation. The marker never reaches TTS
  (`SpokenFilter`). The stop words, end words and echo checks run before the
  model and are unchanged.

  Measured on the real model with `eval/pass_eval.py` (2026-12-17, temperature
  0; the agent runs at 0.7): 18 pieces of side talk, most of them from the
  conversation logs, and 20 things said to him.

  | Rule in the prompt | side talk passed on | his own answered | passes in `tool_choice_eval` (63 requests) |
  |---|---|---|---|
  | none (before) | 0/18, 7 answered with "what do you mean?" | 20/20 | - |
  | first wording, one sentence | 11/18 | 19/20 | 0 |
  | **as shipped**: the kinds of side talk spelled out, "if you are not sure, answer" | **15/18** | **18/20** | 1, after a tool call |
  | "much of what reaches you was not said to you" | 16/18 | 17/20 | 8, seven of them after his own tool call |
  | as shipped + "never a way of saying you don't know" | 18/18 | 17/20 | 4 ("Who do you know?", "Good job.") |

  Every sentence more about `<pass>` makes him use it more, on requests too, so
  the rule stays short (the comment at `_PASS_RULE`). The three pieces he still
  answers follow from what he just said ("That one seemed to be a tough one"
  after a sum); the two of his own he passes on are "I'm just wondering why
  you're rolling around" with nothing in the turn saying he is moving, and a
  sentence about someone else with only the name note to say it is his.

  Two cases are not left to the wording (`harness.run_turn`): a `<pass>` after
  a tool call in the same turn, and a `<pass>` to words that began with his
  name (`must_answer`). Either is asked once more for an answer in words, then
  with the last, tool-free ask. That turned "Do I need an umbrella tomorrow?"
  -> `weather` -> `<pass>` (the tool had nothing on tomorrow) into "I wasn't
  able to get tomorrow's forecast", and "At six tonight tell everyone dinner
  is ready" -> `timer` -> `<pass>` into "Done! ...". It is no guarantee: the
  named sentence about someone else was answered in one run and passed three
  times running in two others. A marker beside words is dropped from the reply
  and the history.

  The shipped wording was run three times (twice with the prompt pinned, once
  without, the last with the committed set, in which the first names from the
  logs are changed): 15/18 each time, his own 18, 18 and 19 of 20, and not the
  same cases each time. Take the figures as that rough, and rougher at the
  agent's temperature. Through the
  running node, a transcript of side talk fed in after a reply was passed on in
  1.5 s (`Not for him (pass): ...` in the log); not yet tried with live voices
  in a room. `side_talk_pass: false` takes the rule out of the prompt.
- **Leaving when lost.** A reply in which Alfie says he can't tell what was
  meant (`conversation.is_lost_reply`: "Flip what?", "I'm not sure what you
  mean", "Could you clarify?") is followed by the short window only. A second
  one in a row is not spoken: he leaves the conversation as if told "never
  mind" (red flash, wake word only for `closed_quiet_s`). Talk he woke up into
  by mistake costs one reply, not seven.
- **A reply that starts over is said once.** With a picture in the turn the
  model at times drafts its answer and then gives it again: as
  `<g:think>` draft `</g:think>` answer (the `think` gesture tag taken for a
  thinking block), or as the same two sentences twice with a stray tag
  between. 4 of 31 replies on 2026-12-17, all with a picture; none of 168 in
  the week before, without. Both copies were spoken. `speakable.StartsOver`
  notices the second one as it streams: a clause that says again what an
  earlier one did (four fifths of the words the same), or, once a block
  opened by `<g:think>` has closed, a clause drawn mostly from the words
  already said. It is not spoken, the generation is cut there, and the
  history holds what was said. A closing tag by itself is no sign: he also
  writes `Hi Alan! <g:wave></g>` and `<g:sigh>Phew ... now.</g:sigh>`, and
  those are said whole. Of the 340 replies logged up to 2026-12-17 the check
  stops those four and no other.
- **Reasoning is not spoken.** Thinking is off, but about one generation in a
  hundred reasons all the same, as plain text ("The user is saying ... Let me
  use the skill.") or in `<thinking>` / `<g:think>` ... `</g:think>` tags
  (2026-12-22: 23 s of it before he said "Here I am!"). `reasoning.py` holds a
  generation's first words until they show what they are, and drops reasoning
  up to its closing tag or the tool call; the history does not keep it either.
  A reply that was nothing else is asked for once more, in words. A lone
  `<g:think>` is the gesture: the words after it wait until the reply ends or
  240 characters have come, to see whether it is closed. The model still takes
  its time to write what is dropped: he is quiet for that long, but for the
  "Hmmmm." The log has "reasoned aloud; not said" with the start of it.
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
- **When a turn fails.** A turn that raises (the LLM server down, a timeout)
  with nothing said yet says "Sorry, something went wrong on my end. Could you
  say that again?"; the second failure running says the language model is not
  answering. `agent/activity` carries `turn_failures`. Before 2026-12-17 the
  filler ("One moment.") was the last thing heard.
- **A tool call that ran out of tokens is not run.** A generation that ends at
  `max_tokens` inside a `<tool_call>` used to be parsed as far as it got (a
  note half written, a message cut mid sentence). Now the model is told its
  call was cut off and writes it again with more room (800 tokens).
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
    fields; `provenance: ALFIE_VOICE`). A fact that adds nothing to one the
    person already has, word for word or reworded, is refused; one that adds a
    word of detail ("severely allergic" beside "allergic") is filed, and the
    thinner one is left for the night job to retire. A fact about someone of
    theirs is not a repeat of one about them: "Alan's brother is a pilot."
    holds every word of "Alan is a pilot." and does not stand in for it (on 2026-12-17 the vault
    held 36 near-duplicate pairs). Moving facts to another name copies on the
    same rule. A name goes
    through the entity table first (`entities.resolve`): an alias, a declared
    name, a known voice, face or pet name, or an existing folder in another
    case all file under the one spelling; a name that matches nothing is
    filed as heard and noted as a candidate for the night job to ask about.
    Which of two facts is stale is the night job's question ([Night
    jobs](#night-jobs)); lloyd's typed graph edges are not built.

  The summarizer is asked for facts that will still be true and worth
  knowing a month from now, taken only from what people said: not what was
  asked or done in the conversation, who was present or where, a reading or
  a plan for the day, and nothing Alfie recited from his own memory
  (`harness._SUMMARIZER_SYS`). Most conversations file none. Against the
  prompt it replaced, on the real model (2026-12-18, `eval/summarizer_eval.py`,
  the 81 logged conversations that hold labelled facts or a recall answer):
  52 facts where the old one filed 141, 2 of the 47 labelled passing moments
  where it filed 15, 4 facts from his own recollection where it took 16. Of
  the labelled durable facts it drops three the old one kept ("just made some
  code changes", a servo count he reported himself, a name said once). The
  old prompt and two stricter ones that dropped more are in
  `eval/summarizer_prompts/`.

  What is kept is checked on the way in (`memory.record_episode`):
  - A summary the model wrote badly (unclosed JSON, text around it, a fence)
    is salvaged field by field (`harness.parse_summary`); raw JSON is never
    stored as the summary text. The five malformed summaries in the logs of
    12-10..12-16 all come out clean.
  - Summary and facts pass the same injection screen as `MEMORY.md`; what
    fails is withheld, with a line in the log.
  - An episode in which `web_search`, `web_fetch` or `ask_lloyd` returned
    anything files **no facts**: the summary is kept, but a page's claims do
    not become things Alfie knows about people.
  - A fact about "the user", "speaker", "someone" is filed under the one person
    who spoke in the episode when there was exactly one, else dropped
    (`facts.file_under`), instead of piling up in a `User` folder.
  - The summary request runs in the background and gives way to a turn or a
    plan's step (it is asked again afterwards), so a conversation that starts
    while the last one is being summarized no longer waits for it.
  - The summarizer is told the names already on file
    (`entities.names_for_prompt`: declared names, known voices, faces and
    pets, then the fact folders with the most facts): when the conversation
    is about one of them, it spells the name exactly so; anyone else keeps the
    name as it was said. It is not told to match names by sound: a guest
    called Dana would be filed under Danny. A name that may be a mishearing
    is the night job's question, a proposal a person approves. On 2026-12-17 the vault held 414 facts in 20 folders, among
    them `User`, `UserAlan`, `Someone` and `he`, and none had ever been
    retired. The voice, face and pet names come from a cache in the node,
    refreshed hourly and after a learn, forget or rename: the summary and
    night threads must not make the ROS service calls behind them.
- **Curated memory — `alfie/MEMORY.md`.** A short list the model edits itself with
  `memory_add` / `memory_replace` / `memory_remove` (lloyd's memory tools). Capped
  at `memory_max_bytes`; writes matching lloyd's prompt-injection shapes ("ignore
  previous instructions", "you are now a", ...) are refused — anyone in the room
  can talk to Alfie.
- **Episode-start injection.** A fresh wake folds `MEMORY.md` (`# Memory`),
  the last `digest_days` day digests (`# Earlier days`, at most
  `digest_max_chars`, with last night's counts line) and a time+size-windowed
  view of `recent.jsonl` (`# Recent context`, `recent_window_min` /
  `recent_max_items`) into the system prompt as trailing sections in that
  order, the most recent last, after the pinned base prompt (MLC only accepts
  a system message at position 0), so the pinned prefix is never invalidated
  (`test/test_night_wiring.py` compares the bytes). Without the digests a
  conversation heard about the last 30 minutes only.
- **Per-turn prefetch (`prefetch.py`).** Before each turn, three CPU-only legs run
  in parallel under `prefetch_budget_ms`, and what finishes is rendered into a
  `<context>` block (≤ `prefetch_max_chars`) prepended to the *model's copy* of
  the user message (history keeps what was said). A fourth, the in-memory
  **skills** leg, runs inline and is listed first (see [Skills](#skills)):
  - **facts** — entities named in the message (`Alfie` for "you/your"; the
    speaker, else `primary_user`, + `User` for "I/my"; none of the speaker's
    when the voice was not recognized), plus entities still in the episode's
    focus → up to 2 entities × 3 facts. A name that is an alias in the entity
    table finds the facts of the name it means (`facts.resolve_entity`, as
    `fact_get` does). The table is parsed only when its file changes, but it
    is copied on each read: five lookups a turn measured 3.3 ms on the Orin
    with no candidate names, 9 ms with 300 and 48 ms with 2,000. The budget
    is 150 ms, and on 2026-12-17 the logged prefetch took a median of 79 ms
    and p90 161 ms a turn before the fact files were cached;
  - **vault** — one OR-mode BM25 qmd query over the message's content words plus
    the episode's decaying focus keywords; a hit is kept only if it shares ≥ 2 of
    the message's own (stemmed) keywords — qmd's fused score is rank-relative and
    the vector leg matches *something* on a small vault, so it cannot gate;
  - **earlier** — only on explicit past-conversation cues ("yesterday", "what did
    we", "last time"): episode summaries older than the recent window.

  Nothing is sent twice in a conversation: a fact, note or skill description
  the model already has from an earlier turn's block is left out
  (`prefetch.shown_in`), and a skill that fits again is named in one line
  ("Skills described above that fit this too: ...") instead of described
  again. Replayed over the 398 logged turns of 12-10..12-17, 45% of the
  context text sent on a conversation's later turns was such a repeat (25%
  over all turns). A row comes back when the turn that carried it has been
  trimmed from the history.

  Messages under 10 characters (or with no content words) skip the three
  retrieval legs; the skills leg still runs. Measured on the Orin: 10–20 ms per turn.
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

## Night jobs

Facts pile up: on 2026-12-17 there were 414 of them in 20 folders and none
had ever been retired, so "Alfie's cameras are broken" from October was
still offered after the fix, and one person's favourite dinosaur was on file
three ways. Once a night, while nobody is about, a pass of six jobs keeps
the memory in order and leaves a few sentences per day for the next
conversations. It runs inside `agent_node`, on its own thread
(`night.Runner`), because the model's one slot and its queue live in this
process: a second process sending requests took the engine down on
2026-12-16. Nothing in it speaks, moves him or calls a tool: a job gets a
`night.Ctx` (the vault, its own state, a model request) and nothing else.

| Job | Model | Cap | What it does |
|---|---|---|---|
| `housekeeping` | no | 120 s | copies `memory/facts`, `memory/entities.yaml` and `alfie/MEMORY.md` to `snapshots/<night>/` before anything else of the pass runs, and a further `snapshots/<night>.<HHMM>/` when a later pass the same night finds memory changed since the last one (keeps the snapshots of the newest `night_snapshots_keep`, 14, nights); checks the search daemon answers; drops `runs.jsonl` rows older than `night_runs_keep_days` (90), and lines it cannot read |
| `measure` | no | 120 s | one row a night in `measure.jsonl`: current and retired facts, entities, candidates, near-duplicate pairs, `MEMORY.md` size, the day's conversations and turns, how often each prefetch leg found something, proposals waiting, and how many retired facts were filed again in the last 14 days (`returned_covered`: retired as covered by another fact; `returned_passing`: retired as a passing moment) |
| `consolidate` | yes | 900 s | for each entity touched since the last good pass, then the backlog oldest first: which of its facts are restated by, or superseded by, another, or not worth keeping; one question per candidate name (a mishearing of a known name? If so it proposes the alias and, beside it, moving the facts already filed under the heard name) and one over `MEMORY.md`. An error in either of those two questions is a note in the job's summary; the fact proposals stand. Writes proposals only; at most `night_max_requests` (20) requests a pass |
| `verify` | yes | 900 s | the second look: each proposed retirement on its own, one to three narrow questions with one-line answers (below). Agreement marks the item automatic; it may also change the reason, write one sentence for the two facts (a `merge` item) or keep both. Writes proposal files only; at most `night_verify_max_requests` (300) requests a pass, the rest the next night |
| `apply` | no | 120 s | the one job that changes facts, from proposals: what a person approved, and in `armed` mode what the second look agreed to (retirements first, then merges); undo requests. A fact that changed since it was proposed is refused, not retired |
| `digest` | yes | 600 s | one note per finished local day (`memory/digests/<day>.md`, at most 600 characters, injection-screened), the last 7 days, newest first, 3 a pass; a day of greetings gets none |

A cap bites at the job's next model request; what it wrote before stands, and
it goes on from its place the next night.

A job's run ends `ok`, `skipped` or `failed`. `skipped` means it did not run
because something it needs was missing: no snapshot for `apply`, or no fact
filed yet for `housekeeping` and `measure` (an empty vault is not a failure;
a fact file that cannot be read is). A job that ran and found nothing to
write is `ok`, and what it reports reaches the morning's line: in plan mode
`apply` changes nothing and reports how many items wait for review, every
day until they are decided.

**When.** Between `night_window_start_hour` and `night_window_end_hour`
(01:00 to 05:00 local) once Alfie has been idle `night_idle_s` (20 min). The
start must be below the end: a window across midnight (22 to 4) would never
open, so the night jobs refuse to start with one and the log says so. A
night missed (switched off, busy all night) runs after the window, in the
first `night_catchup_idle_s` (30 min) idle stretch of the day. One finished
pass per local date. Idle counts from the last transcript that opened or went
on with a conversation (a false wake too; talk he was not woken for, a TV,
does not count), the last thing he said, and the last thing his body did (a
task, a plan, a head motion, a GR00T run, a hold, a reflex gesture). A pass
starts or goes on only while he is free: the model ready, no conversation
window open, nothing being generated or said, the last conversation's summary
written (it goes first: it is about what was just said), no GR00T run, skill,
errand, plan, head motion, gesture or hold.

**Giving way.** Every night request is `BACKGROUND` and preemptible, like the
conversation summary (about 15 a day): a spoken turn or a plan's step cuts it
at once, and it is asked again later. A conversation opening, a plan or an
errand starting stops the pass, and a check on the node's 10 Hz tick stops it
within a tick of anything else making him busy (a timer starting a skill, an
`ab_trial` run). That check stops it again on every tick he is busy, not once,
so a stop lost at the start of a pass, or a pass that went on, is caught. It pauses at the job it was in and goes on from there after
`night_resume_idle_s` (5 min) idle, at any hour. The client cannot stop MLC
reading a prompt, so each request stays under about 1,500 prompt tokens (the
busiest real day digests in requests of at most about 1,450): that read is
the most a person waits behind one. The runner enforces it: a request over
`night.MAX_PROMPT_CHARS` (6,000 characters) is refused before it is sent,
and the two jobs pack below it, leaving out or cutting a fact, a note or a
`MEMORY.md` too long to fit and saying so in their summary. With the model not ready (start-up, a
restart of the model server) nothing is sent; a pass that finds it gone waits
30 minutes, and that is not counted against the job. The third time in a row
a job's request gets no answer, the job fails for that night and the pass
goes on to the next one: a request the server always refused, or always
answered with nothing, otherwise stalled every job after it, every night,
with no failure counted. A job that fails three passes in a row is turned
off, with a warning in the log; a run that does not fail in between sets the
count back. Every later morning's line and `night/status` then say "<job>
is turned off", and `memory_review status` says how to turn it back on:
`memory_review enable <job>`, carried out at the start of the next pass.

**Plan and armed.** `night_consolidate_mode: plan` (the code's default): the
consolidation proposes, the second look gives its verdict, and `apply`
carries out only what a person approved with `memory_review`. `armed`:
`apply` also carries out, with nobody involved,

- a fact a newer fact repeats word for word in substance (the model-less
  pass; newer, or filed at the same moment and later in the file);
- a retirement the model proposed and its second look agreed to, when
  `claims.agreed_why` has no objection;
- a merge the second look wrote, when `claims.merge_why` passes it.

Aliases, moving facts to another name and `MEMORY.md` edits always wait for
a person; so does an item the second look could not answer clearly twice.
An item with no second look yet waits for the next pass, not for a person.
`apply` asks the one rule (`apply.unattended_ok`) from the item's own texts
before it changes anything, whatever the item's `auto` says.

**The second look.** The judge (`consolidate`) sees all of an entity's facts
at once and is right about which fact to retire far more often than about
why: on the labelled set 92 % of the facts it picks should go, but its
reason matches the label 60 % of the time, and its six wrong calls all named
a surviving fact that does not say what the retired one says. So `verify`
asks about each proposal alone and decides for itself how the two facts
relate, whatever reason the judge gave:

- A superseded item is asked whether B, the newer fact, shows that A has
  stopped being true: `REPLACED` or `BOTH`. `REPLACED` retires A as
  superseded.
- A restated item, and a superseded one that got `BOTH`, is asked whether B
  says everything A says: `SAME`, `DIFFERENT`, or `MERGE: <sentence>`.
  `SAME` retires A as restated, unless the two differ in a number, a
  negation, a hedge or their subject, which is never trusted to the model
  (`claims.agreed_why`): "is allergic" and "is not allergic", "six rooms"
  and a list of them, "is in the media room" and "is likely in the media
  room", "Danny's friend Max is in second grade." and "Danny is in second
  grade." (a person's own favorite is not a change of subject). Nor is it
  taken when A holds every word of B and more ("plays the cello in a city
  orchestra" beside "plays the cello"): both stay, as `apply` would refuse
  it too.
- When the model says `SAME` but A holds more than two content words B
  lacks, retiring A would lose them ("with a view of the harbour"
  beside "and a garden at the back"), so it is asked to
  write one sentence that says everything both say. That sentence must add
  nothing and lose nothing: every content word of both facts, no word of
  its own, no word said more often than a source says it, at most 300
  characters (`claims.merge_why`; word forms are not folded, so "liked" for
  "likes" is refused). `apply` files it as a new fact (`provenance:
  ALFIE_NIGHT`, `merged_from`) and retires the two as `merged`; undoing it
  restores both. A sentence the guard refuses keeps both facts.
- An item proposed as not worth keeping, and any item the questions above
  turned down, gets the solo question: is this fact, on its own, a passing
  moment (`PASSING` or `LASTING`)? `PASSING` retires it as `not_durable`
  whatever the judge had called it; `LASTING` keeps both facts.

Each question has a one-line answer. A longer form was tried (list what each
fact says that the other does not, then judge): the model always found
something and never answered `SAME`, and it would have retired the corrected
spelling of a name for a misheard one as the fuller fact.

What the second look turns down is closed in armed mode (`decided_by:
verify`, counted apart from a person's rejections) and left for the person
in plan mode; it holds only that exact proposal, so the judge may still find
the fact another survivor. An answer that fits no form is asked once more on
a later pass and then left for a person. The verdict, the model's answer
and, where it changed them, the judge's own reason and survivor are kept on
the item (`verify`), and `memory_review show` prints them.

**Limits and the brake.** In an armed pass at most `night_auto_per_entity`
(20) facts of one entity are retired with nobody involved, at most
`night_auto_max_share` (half) of its active facts, and at most
`night_auto_per_night` (60) per local date (counted from `applied.jsonl`,
so repeated `night/run` calls share them); a merge counts as two. What the
caps hold stays automatic and runs on a later night. Nobody reads each
change, so the night checks its own work: `add_facts` stamps a retired fact
(`returned_at`, `returned_as`) when the same claim is filed again. While
`night_regret_min` (3) or more facts retired as covered by another
(restated, superseded, merged) came back within `night_regret_days` (14),
or `night_regret_share` (a tenth) of what was retired unattended in those
days if that is more, `apply` carries out nothing unattended and says so in
its report and in the morning's line.
Approved items still run, and the pause lifts by itself as the days move
on. A fact retired as a passing moment and filed again does not count: the
same kind of moment happened again.

Nothing is deleted: retiring a fact stamps `expired_at`, `expired_reason`
(the reason and the proposal's id) and `superseded_by`, and an undo clears
them.

`apply` is the one place a proposal changes memory, so it fails closed:
- it changes nothing unless this night's snapshot holds the fact files, and
  nothing when the memory tools write to another vault than the one the job
  (and so the snapshot) was given;
- each item is read, carried out and stamped under the proposals lock, so a
  `memory_review reject` either lands first and the item is left, or waits
  and is told the item was already applied;
- the journal row goes to `applied.jsonl` before the change, for every kind
  of item, so a crash between a change and its record still leaves something
  to undo; the next pass finds the open row and finishes or redoes it (a
  move cut off after some of its facts were retired is carried on with the
  same stamp, leaving out facts filed since);
- before retiring a fact it checks that the fact is still active with the
  text that was proposed, and that the fact replacing it still stands; a move
  leaves out the facts retired since it was proposed and says which.

**Where things are.** `night_state_dir` (`~/.alfie_agent/night/`), outside the
vault and the search index: `state.json` (the pass, each job's stamps and
place, and the vault it works on), `runs.jsonl` (a row per job run),
`overnight.json` (the counts line), `lock`, `measure.jsonl`,
`snapshots/<night>/`, `proposals/<name>.json`, `applied.jsonl`, and an
`enable-<job>` file while a request to turn a job back on waits. In the vault, under `memory/` (which the model's
`vault_write` refuses): `memory/entities.yaml` and `memory/digests/`.

**What a conversation sees.** The `# Earlier days` section: the last
`digest_days` (2) digests, oldest first, and a counts-only line about last
night's work ("proposed 3 memory changes; second look: agreed on 61, kept 71
as they are, merged 5; retired 60 facts, merged 3; wrote 1 day digest"; a
second pass the same date adds to it), at most
`digest_max_chars` (900) in all (see
[Context management & memory](#context-management--memory)). Reading it costs
about 1 ms at a wake on the Orin. The pinned base prompt does not change.

**Reviewing.** `memory_review` (`ros2 run alfie_agent memory_review ...`)
shows and decides proposals. It writes only proposal files and `enable-<job>`
requests, never the vault and never `state.json`, so the agent stays the one
writer of facts and of its own state. It works on the vault the runner
recorded in `state.json` unless `--vault` names another, and `show` gives
`apply`'s own verdict on whether the item can still be carried out:

```bash
memory_review list                       # what waits (--all, --kind, --entity, --file)
memory_review show <id>
memory_review approve <id>...            # or --file <night> / --entity <name>
memory_review reject <id>...
memory_review undo <id>...               # or --file <night>: reversed by the next pass
memory_review log [--days N] [--returned]  # what was retired, merged or kept with nobody involved, by night
memory_review migrate [--dry-run]        # the one-time cleanup of placeholder, User and case folders
memory_review status                     # how the last pass went, which jobs are off
memory_review enable <job>               # turn a job the runner turned off back on
```

**By hand.** The two services, under the node's namespace:

```bash
ros2 service call /alfie/night/run std_srvs/srv/Trigger      # a pass now
ros2 service call /alfie/night/status std_srvs/srv/Trigger   # JSON: the pass, each job, idle time, why not free, notes
```

`night/run` answers at once and runs the pass on its own thread, ignoring the
hour, the idle time and the one-pass-a-night rule; it refuses, saying why,
while Alfie is busy or a pass runs, and the pass still gives way to a
conversation. Approved items and undos are carried out by its `apply`.

**Undoing.** `memory_review log` lists, night by night, what was retired,
merged or kept as it was with nobody involved, each with the id to undo, and
with `--returned` the retired facts that were filed again. One item or one
night: `memory_review undo`, then the next pass (or `night/run`). An undo that stops part-way (a fact retired again by hand
since) leaves the item `applied` with a note saying what stopped it, so it
can be asked again once that is put right. Everything: `snapshots/<night>/` (and any
`<night>.<HHMM>/` after it) holds the fact tree, `entities.yaml` and
`MEMORY.md` as they were before that pass; copy them back with the agent
stopped (`alfie stop agent`).

**Turning it off.** `night_enabled: false` turns off the runner, the
`night/run` and `night/status` services, the 10 Hz watch and the
`# Earlier days` section. It is not a rollback of how facts are filed, which
stays on whatever it says: `add_facts` still resolves names through the entity
table, refuses a fact that adds nothing and notes unknown names as
candidates in `memory/entities.yaml`; `resolve_entity` still follows aliases;
the summarizer is still told the known names; and the node still keeps the
cache of voice, face and pet names and refreshes it hourly. Undoing those
takes the snapshot above or the code.

The runner, the jobs and the wiring are tested on fakes
(`test/test_night*.py`). On the real model (2026-12-17, agent stopped,
temperature 0; `~/alfie_data/llm_eval/2026-12-17-night/`):

- `eval/consolidate_eval.py` on the hand-labelled set (171 real facts, kept
  outside the repository): 12 requests in 41 s, no reply line unparsed, 122
  proposed, 68 of the 74 scored right (92 %); "not worth keeping" 31 of 31.
  Recall 60 %. Of the 23 items armed mode would then have applied (by word
  counts on the judge's answer; the second look has replaced that rule), 12
  of the 13 scored are right and the miss retires the other copy of a true
  duplicate.
- A whole pass on a copy of the vault (414 facts): 64 s, 19 requests, 146
  proposals, three day digests. In armed mode on another copy: 18 facts
  retired, all repeats, 7 held by the caps.
- `eval/memory_eval.py --arms messy,tidy --pin`: 18 of 23 questions right on a
  memory with stale, repeated and split facts, 23 of 23 once it is tidy.
- On the robot: a pass through `night/run` (plan mode), then a spoken turn
  during a pass: the night's request was cut 0.56 s after the turn was heard,
  the reply took 2.6 s, and the pass went on by itself 5 minutes later.
- The first pass nobody started (2026-12-18 10:20, a catch-up: the robot was
  off through the window): five jobs in 14 s, 4 requests, 3 proposals and
  the digest of the day before.
- Again on the real model after the review fixes (2026-12-18,
  `~/alfie_data/llm_eval/2026-12-18-night/`): the same 122 proposals and 68
  of 74 on the labelled set, 11 of the 12 scored automatic items right. A
  whole pass on a copy of the vault (423 facts): 57 s, 17 requests, 153
  proposals. In armed mode on another copy, still by word counts: 15 facts
  retired, all repeats (one loses "cannot feel anything" beside "cannot use
  his limbs"), 6 held by the caps, 132 left for a person.

- The second look (2026-12-18, `~/alfie_data/llm_eval/2026-12-18-auto/`,
  `consolidate_eval.py --verify --probes`), three versions on the same
  labelled set. Shipped (the short questions, then the further questions
  above): 177 requests in 113 s for 112 proposals; 62 of all 118 proposals
  (52 %) end with nobody involved, 59 retirements and 3 merges; 37 of the 39
  scored are right, and each of the two misses keeps the other copy of a
  true duplicate. 32 % of the facts labelled for retirement end up retired
  that way. The 18 made-up probes all pass ("Sam's brother is a pilot." is
  not "Sam is a pilot."; an allergy is not a passing moment). The short
  questions alone: 33 of 35 right, 48 % of proposals, no merge ever written,
  and "does B replace A?" answered `BOTH` 17 times in 18. The three-line
  form: 23 of 25, 36 %.
- A whole armed pass on a copy of the vault with the caps lifted (425
  facts): 209 second-look requests in 136 s; 74 facts retired (43 passing
  moments, 24 repeats, 1 replaced, 6 into 3 merged facts) and 2 merges
  refused because an earlier merge had taken one of their facts. Read one by
  one, none loses anything that matters ("rendering him blind" beside
  "cameras are broken" is the most).

The judge's and the digest's prompts were kept as first written, but for one
sentence in the digest's; what the first run changed is the temperature (the
night asks at 0, not the conversation's 0.7) and the order the digest takes
the days in. The second look's three short questions are as first written
too; its longer form was measured and dropped.

## Body tools

`body.py` owns the robot-facing ROS I/O; `tools/robot.py` is the model-facing
half. Safety checks live in `Body`, next to the state they read.

- **`turn_head(target)` / `gesture(name)`** — keyframe plans from `head_motion.py`
  (pure, unit-tested) published on `cmd/head/agent` at 20 Hz while they last;
  then the agent goes quiet and the idle behavior takes the head back. A target
  is a direction (`left`, `right`, `up`, `down`, `forward`, `behind`), `me`
  (whoever is talking: their face in view, else the direction their voice came
  from), an enrolled person's or pet's name in view, or an
  object: the detector finds it and the box centre becomes a bearing, using
  idle_behavior's pinhole geometry (`left_wide` 104°, `left_center` ~59°).
  Head gestures: `nod`, `shake`, `tilt`, `look_around`. Refused while e-stopped,
  while a task owns the head, when `head_enabled` is false, or when the head
  isn't reporting.
- **Body gestures.** `gesture` also takes any clip in the alfie_gestures
  library (listed with its description in the tool's schema when the package
  is installed), played on the right hand, or mirrored with `hand: left`:
  `gesture/play`, answered on `gesture/result` (the gesture node refuses while
  the arms are busy). Reflexes play some on their own: a wave back when he
  answers a wave, a shrug 3 s after a GR00T skill stops on an error ("I
  stopped ...: the policy client went idle"), and `rest:folded` before a start
  pose when an arm is hanging.
- **`robot_status()`** — e-stop, hottest servo and lowest servo voltage, back
  calibration and height, Jetson temperatures, RAM, power and wifi, whether
  the head reports, what he is doing, and whether the GR00T client (the
  learned pick-up tasks) is running; its being off is reported as normal, not
  a fault.
- **`timer(action, minutes?, seconds?, at?, day?, remind?, label?, skill?, args?, every_minutes?)`**
  — `set` / `list` / `cancel`, 1 s to 60 days. `at` is a clock time, with `day`
  for another day (`tomorrow`, `friday`, `2026-12-24`). When one ends Alfie says
  so (announcements wait until he is idle, then open a follow-up window), or
  "Reminder: take the bins out." with `remind`; with `skill` it runs a skill
  instead (see [Errands](#errands), "Scheduled and repeating errands"). Timers
  are kept in `timers_file` and survive a restart. One that came due while he
  was off is said to have been missed 30 s after the start; a skill is not run
  late, and a repeating one goes on from its next time. A second timer of the
  same name gets the first free number ("tea", "tea 2"), and `cancel` takes
  the one named exactly so before one that only contains the words. A
  repeating timer keeps to its schedule: the next time is counted from when it
  was due, not from when its run ended or its busy retry went through.
- **`skill(name, args?)`** — runs a registered skill (see [Skills](#skills)).
  A task or sequence needs the GR00T client running and idle and the e-stop
  clear; errands need navigation (see [Errands](#errands)). There is no
  free-text way to start the policy: it only knows its trained task strings.
- **`skill_list(query?)`** — the skills Alfie has, optionally filtered.
- **`plan(action, steps?, step?)`** — several things in order; see
  [Plans](#plans).
- **`noticed(action, what?, minutes?)`** — what alfie_senses picked up:
  `heard` (sounds in the last N minutes, with a direction or place),
  `where_is` (where and how long ago a thing was seen, from
  `~/alfie_maps/<map>.objects.json`), `pointing` (the spot someone pointed at
  in the last 20 s, and the nearest place).
- **`task(action, who?)`** — `status` (what is running and what started it,
  stage, rounds done, the result of the last run so "how did it go?" has an
  answer after it ended, holding, watches, a policy run started from outside,
  recent events), `stop` (everything that moves: the task, a GR00T run whoever
  started it, a head motion, a body gesture; holding, watches and timers stay) or
  `stop_watching` (`who`). Not a motion tool, so a stop is never refused after
  web content.
- **Hard-wired stop.** While a task, a GR00T run (whoever started it) or a head
  motion runs, any transcript with a stop word (`stop`, `halt`, `freeze`,
  `abort`, `cancel`, `let go`, or any stopper) stops them all at once, and the plan they
  belong to (also between two of its steps, when nothing moves), and Alfie
  says "Stopped.": no wake word, no LLM call (`conversation.is_motion_stop`). A
  hard `barge_in` stops them too. The "stop" word *model* alone does not: it
  fired at 0.79 on 2026-12-21 with nobody talking and ended a plan. It pauses
  speech and the base (`cmd/base/pause`; head and arms are not paused), keeping
  the goal and the plan, until the transcript confirms it
  (`conversation.confirms_stop`) or `stop_confirm_s` passes with nobody talking.
  During a GR00T run it still stops at once. The policy client is told to stop every
  time, whatever its status last said (it ignores that while idle), and a
  client whose last status said "active" still counts as running for 20 s
  after its status stops coming (`Body.groot_maybe_active`): a client that
  hung mid-run used to read as "nothing to stop". An errand that ran a task
  step stands the client down when it ends for the same reason.
- **Start pose.** A task starts from its trained start pose. When the joints
  have not settled there in `pose_timeout_s` (10 s): within three times a
  joint's tolerance (arms and head 0.15 rad, grippers 0.3 rad, back 0.06 m;
  `body.POSE_GIVE_UP`) he starts anyway and notes which joint was how far off
  (the log, and the recent events of `task status`); further off, or with the
  arms not reporting, he does not start the policy and says "I stopped clean
  the room: I couldn't get into the start pose (right elbow pitch is 0.40 rad
  off)." Before 2026-12-17 the policy was started from wherever the arms had
  got to. Not yet run on the robot: if a joint habitually settles more than
  its limit off, starts will be refused, and `POSE_GIVE_UP` is the knob.
- **Holding and an operator.** While he holds something (`hold` source,
  priority 60) and the mux (`mux/state`) says a higher source drives an arm or
  the back (VR, servotool, the gesture editor), the hold follows the measured
  position, so when the operator lets go the arm stays where it was left
  instead of swinging back to where the hold began.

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
  off, letting go (or dropping it when the e-stop engages). Events of the last
  5 minutes are shown (`activity.RECENT_S`, at most 3), each is logged
  (`activity: ...`) and written to the open conversation's record as an
  `activity` event.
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
| `errand` | go / find / say / see / return / mark steps on the house map (`deliver_message`, `look_for`, `go_to_place`, `go_and_look`, `go_back`, `remember_place`) | `Body.run_errand` on a worker thread; see [Errands](#errands) |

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
  A skill whose words are too common to match on ("go"), or that takes names
  no description holds, can have a `match` pattern: when it is in the request
  the skill is offered first.
- **Adding one.** A new trained task: add it to `tasks.yaml` with a
  `description`. A routine: add a YAML file here. Files are re-read when they
  change, so the agent needs no restart; the gr00t client does, to pick up a
  new task's done condition.
- **What a sequence does.** Start pose (through `cmd/*/groot`, until the joints
  settle), then `rounds` x the steps. A step ends
  when the client reports its task done; the next is a task-text switch with
  the client left active, so whatever is held is not dropped. A step that times
  out is retried from the start pose up to its `attempts`, unless its
  `accept_on_timeout` condition holds (the gripper already has the can). The
  hard-wired stop cancels it at once.
- **Checking the model's judgement.** `eval/tool_choice_eval.py` runs spoken
  requests through the real prompt, prefetch and LLM with faked tools; it
  includes commands that must start a skill and questions that must not.

## Plans

"Go to the kitchen, see what's on the counter, then come back and tell me" is a
plan: the model writes the request down as short plain steps (the `plan` tool)
and Alfie works through them. One skill runs at a time and a turn ends when it
starts, so without a plan only the first part happened: on 2026-12-16 he was
asked to go to the kitchen and come back, and stopped in the kitchen.

- **One model turn per step** (`plan.py` `PlanRunner`, `agent_node._plan_turn`),
  with every tool, the skills that match *that step*, and what the earlier
  steps found. A step that moves him lasts until the movement ends; "wait two
  minutes" needs no model. A turn costs about 2 to 4 s between steps.
- **A step that only says something** is done once its words are written. If the
  model sets off on the next step in the same turn, the words are said, that
  call is not run and the next step gets its own turn.
- **Several things in one request.** When a request reads like several commands
  (`plan.cue`), its message says so. The model still decides: one skill may do
  all of it (`look_for` comes back and reports by itself).
- **A step that fails** gets a turn in which the model tries it again (once),
  skips it, or gives up and says so. Giving up leaves him where he is. If it
  makes no choice the plan ends, and he says what he left undone, not what the
  model wrote.
- **Changing it.** The plan is in every turn's message while it runs, so "where
  are you up to?", "skip the lounge" and "after that, go to the office" work.
  Someone talking restarts the step being thought about, not the plan.
- **Stopping it.** The stop word, the e-stop, a VR takeover, `task` stop and
  `plan` cancel end all of it. Between two steps nothing moves, so `Body.busy()`
  (not `task_running()`) says whether there is something to stop.
- **The body is the plan's** while it runs: a wave, a doorbell or a timer can't
  start a movement between two steps (a timer tries again a minute later).
- **"Come back"** in a plan goes to where the plan began.
- **Carrying.** A trained task that ends holding something (`holds_object`)
  keeps hold of it for the steps after it; `hand_over` and `give_to_person` end
  a carry. A trained task can't start while he holds something, so "pick up the
  can, take it to the kitchen and throw it away" stops at the last step.
- **Web content.** What a step read from the web or lloyd is shown only to a
  step that just says something, and that turn can't move him.
- **Looking into one.** The agent log has a `plan:` line per step; the plan's
  turns are in a conversation log of their own (`"why": "plan"`).
- **Checking it.** `test/test_plan.py` runs plans through the real `Body`,
  errands and turn code in a pretend house with a scripted model;
  `eval/plan_eval.py` does it with the real one (`--only walk`). Run the eval
  with the agent stopped: beside it, two requests at once crash the LLM engine.

## Errands

"Go to the family room and tell Dani that dinner is ready" and "go see if
Gracie is in the kitchen" are errands: skills of kind `errand`, run by
`errand.py` on the same task slot as GR00T skills, so `task status`, the stop
word, the e-stop, VR takeover and the time limit (15 min, or the skill's
`limit_s`: 11 min for `follow_me`, 20 for `tell_everyone`, 25 for
`check_house`) work the same way.

| Say | Skill | What Alfie does |
|---|---|---|
| "Go tell Dani dinner is ready" | `deliver_message(who, message, place?)` | goes to the room (or where Dani was last seen), finds Dani, says "Danny, dinner is ready", comes back, says "I told Danny." |
| "Go see if Gracie is in the kitchen" | `look_for(who, place?)` | goes, looks, comes back, reports either way |
| "Go to the kitchen" | `go_to_place(place)` | goes and stays |
| "Come back" | `go_back` | returns to where the last errand that drove somewhere started ("come back to the office" is `go_to_place`) |
| "Remember this spot as the couch" | `remember_place(place)` | marks the spot on the map |
| "Ask Dani if she'd like pizza" | `ask_someone(who, question, place?)` | finds Dani, asks, waits 12 s for the answer (asks once more if none), comes back, says "Danny said: ..." |
| "Tell everyone dinner is ready" | `tell_everyone(message)` | drives to every place on the map, nearest first (taught places within 2.5 m of one already visited are skipped; rooms drawn on the map never are), says it in each, comes back |
| "Come here" | `come_here` | turns to where the voice came from, finds the asker's face (by voice name, else the face nearest the middle), drives to 1.2 m from them (1.7 or 2.2 m when nearer is blocked); within 1.7 m of them he stops at the first thing close ahead (the guard's live depth: their chair, their desk), so he can still turn round and leave |
| "Follow me" | `follow_me` | keeps 1.2 m behind the asker (a blocked goal is retried further back) until the stop word, 8 s out of sight ("I lost sight of you") or 10 min |
| "Bring me a soda" | `bring_soda(place=kitchen)` | drives there, runs the trained `pick_up_soda_can`, holds the can, drives back, says "Here's your soda..." and lets go when the person answers (no answer in 20 s: keeps holding) |
| "Back up a bit", "come closer", "scoot over", "turn around" | `move_a_little(direction, distance?)` | a small move from where he stands (0.3 m unless told; at most 0.5 m back, 1 m forward, 0.6 m sideways), no map needed |
| "Hold this for me" | `hold_this` | holds his right hand out open, waits 20 s to be told it's there, says "Watch your fingers", closes gently and keeps hold until `let_go` |
| "See who's at the door" | `check_door(place=front door)` | goes to the place, looks for known faces, people, dogs and packages, has the model word what the picture shows, says it and pushes it to `notify_url` |
| "Go see if the back door is closed", "did I leave the stove on?" | `go_and_look(place, question)` | goes there, takes three pictures (ahead, 50 deg left, 50 deg right), the model answers the question from them, comes back and says it |
| "Let go" | `let_go` | opens the grippers and stops holding (works any time, no map needed) |
| "Calibrate your back" | `calibrate_back` | the startup sequence again: head to zero, each arm folded into its tuck, the back down onto its limit switch and up to 0.34 m; says when it is done or what went wrong (below) |
| "Tell me when Gracie comes into the kitchen" | `tell_me_when_seen(who, place?)` | returns at once; for 4 h, the first time Gracie is recognized (in the kitchen, if given) Alfie says "Gracie is in the kitchen." |
| "Don't go past here" | `keep_out(name?)` | a no-go zone 1.2 m wide, 0.3-0.9 m ahead of Alfie, on the map (alfie_nav guard) |
| "You can go there again" | `allow_again(name?)` | removes it (no name, or "all": every zone) |
| "Go over there" (pointing) | `go_there` | drives to 0.6 m short of where the arm's line meets the floor (alfie_senses body_node; the point is good for 20 s) |
| "Bring me that" (pointing at a can) | `bring_that` | `go_there`, then pick, hold, come back and hand over as `bring_soda` |
| "Go find my keys" | `find_object(what)` | the last spot objects_node saw them, checked with the detector (an empty spot is forgotten); else every room nearest first, the head sweeping at two downward tilts; walks up to 0.9 m and looks right at it: "Here's the keys, in the kitchen." |
| "Check the house" | `check_house` | every room (2.5 m rule as `tell_everyone`), a full head sweep in each, comes back: "the family room: Danny and Gracie; the kitchen: someone I didn't recognize" |

**Without a room**, a `find` starts where the person or dog was last seen,
then tries every other place on the map, nearest first, up to two spots each
("I looked all around the house and didn't see Gracie").

**Whole bodies** (alfie_senses `bodies`): a body counts as a person for
`find`, `come`, `follow` and the house check, with its map position measured
by body_node. Its track keeps its id (and name, once a face inside it was
recognized) when the person turns away, so following from behind works, and a
wave aims `come_here` at that exact person.

**Answers** (`ask`, `hand_over`): while an errand waits, the next transcript
goes to it, with no wake word and not to the LLM (own-voice echo is dropped).
The stop word still stops the errand. A hand-over lets go on an answer that
says they have it; "no", "wait", "hold on", "not yet" (`errand.KEEP`) and
silence keep hold, since letting go would drop it.

**Looking** (`see`, `glance`): the head goes level and straight (`see`: then
50 deg left and right), each view gets 0.5 s to settle, and the pictures go to
the model with the step's question (agent_node `_vision_question`: a prompt of
its own, no tools, no history, 120 tokens, behind any spoken turn in the LLM
queue). The answer, at most 300 characters, is `{report}`. It is words to say
or send only: a step that takes a place, a zone or a name refuses a template
filled from it (`errand.WORDS_ONLY`), so nothing written on a sign or said by
the model about a picture can steer an errand. With no picture or no answer
the step fails, unless an earlier `spot` already left a report (`check_door`
then says what the detector saw). Without the vision build
(`llm_vision: false`) `go_and_look` is refused before he drives off.

**Stopped by someone else**: a drive that ends because navigation was stopped
from outside (Stop in the Map Editor, alfie_nav's guard when he is lifted or
e-stopped) ends the whole errand where he stands, in every step that drives
(going, finding, following, small moves). Before 2026-12-17 only `go` did;
a search went on to its next room.

**"Come back"** means back from the last errand that drove somewhere. Small
moves, taking or letting go of something and no-go zones do not move that
point.

**Fetching** (`task`, `hold`, `hand_over`): the `task` step runs a trained
GR00T task from the task registry where Alfie stands (start pose, attempts and
done condition as usual) and leaves the client active. `hold` then publishes
the current arm and back positions, grippers squeezed 0.15 rad tighter, at 50 Hz
on the mux's `hold` source (priority 60, above groot) and stands the client
down, so its servo disable never reaches the arms. The hold lasts past the
errand until `let_go`, a successful hand-over or the e-stop (the arms go limp,
so the hold ends rather than swing them back up after a reset); while holding,
GR00T skills and errands with a task step are refused.

**GR00T attempts inside errands** are logged one line each to
`~/alfie_logs/groot_attempts.jsonl` (time, duration, errand, task, attempt,
result, place): the list of failures to correct with a VR takeover.

**Scheduled and repeating errands**: the `timer` tool takes `skill` + `args`
and either `at` ("18:00", "6:30 pm"; tomorrow if already passed) or
`minutes`, and `every_minutes` to repeat ("at 6 tell everyone dinner is
ready", "check on Gracie every hour"). When it fires it runs the skill through
the same checks as the skill tool; if another task is running it retries every
minute (10 times), and failures are announced. A repeating one is armed
again the moment it fires, so a run that fails, crashes or is refused cannot
lose the schedule.

**Small moves** (`nudge` step) are Nav2's own behaviors (`nav/backup`,
`nav/drive_on_heading`, `nav/spin`) in the odometry frame. alfie_nav's guard
only lets him drive where the head has just looked, so he first looks at the
floor that way for 2 s: nearly straight back for backing up. He can't drive
sideways, so left and right are a quarter turn, a short drive and the turn
back. "Closer" turns him toward the asker's voice first. When something is in
the way he says so and how far he got.

**Being handed something** (`take` step): the registry's `carry` pose for the
right arm on the `hold` mux source, gripper open (arms that hang are folded
first). The gripper closes in 0.04 rad steps and stops where it lags 0.15 rad
behind, then squeezes as `hold` does; closed past 0.70 rad means the hand is
empty. Stopped, refused or empty, it always opens again and the arm goes back
to rest; stopped on the way out, the arm first stays where it is that moment
instead of finishing the reach. `move_a_little`, `hold_this`, `check_door`
and `go_and_look` have only run against fakes so far, not on the robot
(2026-12-17).

**Calibrating the back** (`home` step, `Body.home_back`): the back homes by
driving down onto its limit switch, and a hand left out can be caught between
it and the base, so the arms are folded first. He does not move the arms for
this himself: the step restarts the `alfie@init` service, which is robot_init
(alfie_bringup), the same sequence as at startup. It parks the head, folds
each arm in stages at reduced torque with a stuck check, touches the back
only once every arm joint is in the tuck, and latches the e-stop if a joint
sticks or the back faults. As mux source `init` it outranks everything else.
The step watches `bringup/state` (and the unit's own state, should the
latched message not arrive) and ends when the motion is over; a failure is
said with robot_init's own reason ("left_arm elbow_pitch stuck ...; the
e-stop is on now, so someone has to look at me and clear it"). It is refused
while he holds something (the tuck opens the hand) and while VR, the servo
tool or the gesture editor has an arm or the back. "Stop" stops the service:
the arms go limp where they are, and a descent the back board has already
begun runs to its end in the firmware. The startup sound plays at the end as
it does at boot. `robot_status` names the skill when the back is not
calibrated. The skill's `say.started` line goes to the model with the start
result (it is not spoken): that the sequence has only started and what to say
meanwhile. Run on the robot once (2026-12-17: arms from hanging to the tuck,
back homed and at 0.336 m, 41 s, "My back is calibrated."); the failure, stop
and refusal paths have only run against a fake service.

**Finding someone** (`find` step): the head sweeps all the way round (level
for people, tilted down for dogs) and watches at each stop for the face or
dog to be recognized. Faces are recognized out to about 1.5 m only, so a face
or dog seen but not recognized is placed on the map with the depth image and
Alfie walks up to 1.1 m from it to look again. A box whose real size (from
depth) can't be a face or a dog is ignored. He looks from a step inside the
room first and goes further in only if they are not in view: to the room's set
spot, then open floor, up to 3 places in all (a taught place: its other spots).
Found: he walks up, faces them and speaks.

**Going into a room**: to its set spot, else a step inside (alfie_nav README,
"Rooms and no-go zones"). Stuck on the way but inside the room counts as
there. `find_object` goes to the set spot or the middle instead, since small
things are only recognized near by.

**What it needs** (each missing piece is a clear refusal the LLM passes on):

- Navigation running on the house map: the bringup's `launch_nav:=true`
  (alfie_nav, localization mode).
- **Where he is**: before an errand drives he must know where he is on the
  map. alfie_nav's localizer says so (`nav/localization` state `ok`); without
  a verdict from it, RTAB-Map must have recognized the place since it started:
  a loop closure in `nav/info` (not `nav/localization_pose`, which RTAB-Map
  publishes matched or not). If he doesn't know, he asks the localizer to look
  round (`nav/localize`, up to 120 s), or, with no localizer, sweeps the head
  himself.
- **Rooms**: the outlines drawn in the Foxglove Map Editor (alfie_nav README,
  "Rooms and no-go zones"). They need no teaching: he picks a place to stand in
  the room himself, and who or what is "in the kitchen" goes by the outline.
- **Places**, for what has no outline: `learn_room` and a confident `identify_room` remember where Alfie
  stood on the map, while localized, so teaching the rooms again with
  navigation running puts them on the map. `remember_place` marks any spot.
  Stored per map in `~/alfie_maps/<map>.places.json` (`alfie_nav.places`).
- **Who**: an enrolled face or dog (`learn_person`, `learn_pet`). Spoken names
  match the closest enrolled one ("Dani" -> "Danny").
- **Last seen**: every recognized face or dog in view is saved with the
  robot's map position (at most every 10 s per name), so an errand without a
  room starts where they were last seen.

ROS: `navigation.py` (TF from `/alfie/tf` on its own node and thread, the Nav2
`nav/navigate_to_pose` action, `nav/info`, `nav/localization`,
`nav/map_planning` (where to stand in a room), the `nav/localize` service,
`nav/head_yield` (keeps alfie_nav's nav_head off the head while an errand
looks), `faces`, `pets`, `bodies`, and `/alfie/depth/depth` with
`/alfie/depth/left/camera_info_resize` only while looking);
`cmd/{left_arm,right_arm,back}/hold` while holding. Parameters
`errands_enabled` (true) and `nav_map` (`home`). Places, rooms, no-go zones
and seen objects are read from `~/alfie_maps/<map>.{places,rooms,keepout,objects}.json`.

## Senses

`senses.py` reacts to alfie_senses on its own (see that package's README for
the models and limits):

- **Sounds** (`sound_events`): every one turns the free head toward it and is
  kept for `noticed heard`. Urgent (smoke alarm, alarm tone, breaking glass, a
  scream): announced at once, cutting off a reply in progress, and pushed to
  `notify_url`. Doorbell, knock, baby crying, phone: announced when idle (dropped
  after 30 s). With a place called "front door" on the map and navigation up, a
  knock or the doorbell adds "Shall I go and look?" (`door_action: offer`); `go`
  sets off without asking when the sound scored 0.5 or more (fireworks have
  scored 0.4 as a knock), and `announce` only says it. Barking, a timer beep, running water: only noted.
- **Waving** (raised hand held over 3 of 4 frames, while idle): the eyes blink
  at once, then with `wave_action: come` Alfie drives to that person
  (`come_here`) with the listening window open as he sets off, so "no, stay
  there" needs no wake word; else (or when he can't come) he turns, waves back
  (the `wave` gesture) and says "Yes, Alan?" with the listening window open.
  One answer per 20 s, and 30 s per person.
- **Lying down** for 4 s: "Alan, are you OK?" (twice). "Fine / OK / yes" ends it
  for 10 min; "help / hurt / fell", a bare "no", or silence to both: "Alan may
  have fallen and needs help!" three times plus `notify_url`.

Parameters: `wave_action` (`come` or `answer`), `door_action`, `notify_url`
('' = log only), `notify_style` (`json`: a POST of `{"title", "message"}` to a
home-automation webhook; `ntfy`: an ntfy topic) and `notify_photo` (off: with
ntfy, `check_door` also sends a picture of what he sees, which then leaves the
house).

**Private settings.** The weather location, `notify_url` and `lloyd_url` are
this household's, so they are not in git: fill them in in
`~/.alfie_agent/settings.yaml` and run `alfie restart agent`
(`alfie_bringup/agent_settings.py` passes on the ones that are filled in; a
mistake there is logged and left out). The same file takes
`night_consolidate_mode` (`plan` or `armed`) and `night_enabled`.

## Web and lloyd

- **`web_search(query)`** — top 3 results (title, URL, 300-char snippet) from
  public search engines through `ddgs`; about 2–3 s, tried twice. Not dependable:
  most engines refuse programs (2026-12-18: 429, 403 or a captcha from all but
  Yahoo and Wikipedia, and Yahoo every other time). A search API with a key would
  be.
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
  returned in a turn, `tools.guard` refuses for the rest of that turn
  (`harness.run_turn(taint_tools=, guard=)`):
  - what moves him: `turn_head`, `gesture`, `skill`, `learn_room`,
    `identify_room`, `forget_room`, `clear_estop`, and a `timer` that carries
    a skill (motion later is still motion);
  - what he keeps: `vault_write`, `memory_add` / `_replace` / `_remove`,
    `learn_person`, `learn_pet`, `rename_person`.

  The reply's gesture tags are dropped, and the episode files no facts (see
  memory above). A page that says "start the task" or "remember that..." can
  do neither; the user just asks again. `task` is not refused: a stop must
  always work. A plain reminder `timer` is not refused either.

**Tool choice** (`eval/tool_choice_eval.py`, real model, faked tools,
2026-10-22, when it had 23 one-turn requests): 22/23. The miss is "look at the
red cup", which picks `look` rather than `turn_head` (a fair reading). The
tools added that day (body, timer, task, weather, web, lloyd) took ~350 tokens
of the pinned base prompt (~1370 total, 23 tools then).
The set has since grown to 40 requests (39/40 on 2026-12-04, see `harness.py`
above).
On 2026-12-17, with 56 requests and the system prompt pinned first as the agent
does: text-only model 50/56, vision model 50/56, vision model with the `look`
wording that goes with pictures 49/56. Each differs from the next by one request,
a different one each time. "Hey, look over here" misses in all three (`look`
instead of `turn_head`); with the picture wording he at least turns afterwards.
Later that day, after the review's changes (the `<pass>` rule, `closer`,
`go_and_look`, the guard on a pass after a tool call) and with 7 requests
added for them: **59/63**, the earlier 56 at 52/56 and the new 7 all right.
The four misses: "Look at the red cup" and "Hey, look over here" (`look`, not
`turn_head`), "Who do you know?" (answered without the tool) and "Come back to
the office" (`go_back`, not `go_to_place` with the room). "Go see if Danny is
in the office" used to start `go_to_place`: a name is in no skill's
description, so only "office" matched; `look_for` now has a `match` pattern
for the shape of the request. Results and the scripts that ran them are in
`~/alfie_data/llm_eval/2026-12-17-review/`.

## Speaker ID

The ASR node (`alfie_asr/speaker_id.py`) embeds every utterance of at least 1 s
with 3D-Speaker's **CAM++** (ONNX, CPU, ~25 ms; Kaldi fbank in plain numpy,
because the ASR node must not import torch) and matches it against enrolled
voiceprints by cosine similarity (at least `speaker_threshold`, and 0.08 over
the runner-up). `ASRResult` carries `speaker` and `speaker_score`.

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
  greeting it can't say within 15 s is dropped. `greet_enabled: false` turns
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

## What he sees

`look` runs one NanoOWL detection: names, rough positions, distances. With
`llm_vision` (on in bringup; needs the LLM's vision build, alfie_llm README
"Vision") it also hands the model the picture, so he can tell colours, count,
read, and say what is going on.

- The left eye's full frame (`stereo_camera/left_full`, 800x582) is scaled to
  704x512, 352 tokens (`picture.py`). Bigger is much slower to read.
- **With the question.** Words about what is in front of him ("what is this?",
  "what am I holding?", "can you read this?", "how many fingers?";
  `conversation.is_visual`) go to the model with the picture in the same
  message (`picture_with_question`): one generation instead of a `look` call
  and a second one. The frame is the latest one kept while the conversation is
  open (`camera.Frames`), so it costs no wait. Everything else still uses
  `look`. On the real model (`eval/picture_eval.py`, 2026-12-17) "What is in
  front of you right now?" took 2.9 and 3.6 s this way against 3.5 and 3.8 s
  through `look`, and "What colour are the doors over there?" 1.0 and 1.2 s.
  The note with the picture (`picture.SEEN_NOTE`) has to say that `look` shows
  the same view again: with a milder note the model called `look` anyway and
  the turn took 5.9 s. Should it still call it, it gets the detector's list
  and no second picture (`see.look_again`), or the close-up if it asked for
  one. A question that is not about the picture ("What time is it?") is
  answered as usual, picture or not.
- **A close-up.** `look` with `closer` ("the label on the bottle") has the
  detector find the thing and cuts it out of the camera's native frame
  (1600x1164, `stereo_camera/left_native`, encoded only while asked for) at one
  camera pixel per picture pixel where it fits: about 2.3x the detail of the
  whole view, which is what small print needs. When the thing is not found, or
  there is no native stream, he gets the whole view and is told so. Cutting it
  out takes 18 ms; the native stream gives its first frame 0.17 s after it is
  asked for and costs nothing while nobody reads it. In the eval the close-up
  of a far doorway named two potted plants the whole view gave as "a small
  storage bin"; reading small print has not been tried.
- **Through the running node** (2026-12-17, transcripts fed to `asrresult`, a
  dim room): "what do you see in front of you right now?" went out with the
  picture and was answered in one generation with no tool, first audio 3.1 s
  after the end of speech; "look closer at the couch, what is lying on it?"
  called `look` with `closer: couch`, got the close-up from the native frame
  in 0.12 s and answered in 5.3 s; asked for the top shelf of a bookshelf the
  detector could not pick out, he got the whole view and said he could not
  get a close-up. A long description still takes its time: about 200 tokens in
  13 s while TTS is speaking the start of it.
- **On errands.** The steps `see` (ahead, left and right) and `glance` (ahead)
  ask the model a question about pictures taken where the errand went, with a
  short prompt of its own, no tools and no history; the answer is in the
  errand's report (see [Errands](#errands), `go_and_look`).
- The server takes pictures in user messages only, so the harness takes the
  picture out of the tool result and adds it as a user message after the tool
  results, with a note saying what it is (`picture.NOTE`).
- With `faithful_history` the picture stays in the conversation, byte for byte:
  the server's prefix cache goes by its contents. It counts against
  `active_token_budget`. A turn that read web or lloyd content is stored clean,
  without its pictures, and so is the memory summary.
- No frame, or no detector: `look` answers with the other one.
- Pictures never leave the robot and are not in the conversation log, only their
  size is.
- Everything that moves him still goes by the detector, depth and the maps. The
  model can describe a picture wrongly and sound sure of it. Writing in a
  picture is something seen, not an instruction (said in the prompt; it is
  still text an outsider could put in front of him).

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
| `error` | a turn that raised |
| `cancel` | a turn cut off: why, and what the listener heard |
| `say` | greetings, sign-offs, announcements |
| `activity` | something the body did or that ended (see [Activity awareness](#activity-awareness)) |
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
  `std_srvs/Trigger`, JSON in `message`) into `[{name, voice, face}]`, and
  lists `pet/list` as `pets`.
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

## One model, one slot

The MLC server holds the pinned system prompt and one working sequence, so one
request runs at a time, and a second one sent meanwhile used to wait behind a
lock in arrival order. `llm_client.py` now queues them:

| Priority | Who | |
|---|---|---|
| `LIVE` | a spoken turn | goes first |
| `STEP` | a plan's step, an errand's look at a place | behind a turn |
| `BACKGROUND` | memory summary, night jobs, pin, episode warm-up | behind both |

- A request whose turn was superseded while it waited is never sent.
- A request cut off while streaming (barge-in, a newer turn) has its
  connection shut, so the server stops generating instead of finishing a reply
  nobody will hear while the next turn waits.
- A `preemptible` background request (the memory summary, a night job's
  request) is cut when something more urgent arrives, and asked again later.
- The pin and the episode warm-up are not cut once started: half a prompt read
  is no use, and the turn waiting for it would read it again.

`test/test_llm_client.py` checks each of these against a small HTTP server.
On the real server (2026-12-17, `abort_check.py` in
`~/alfie_data/llm_eval/2026-12-17-review/`):

| A long request is cut, then a short one is sent | first token of the short one |
|---|---|
| nothing running before it | 0.05-0.10 s |
| the long one was generating | 0.06-0.11 s (0.09-0.16 s the old way, noticed at its next token) |
| the long one was still being read (3,000 new words) | 3.75 s, cut or not |

So the cut costs nothing and frees a generating server at once, but **MLC reads
a prompt to its end whoever is listening**, and the client cannot stop that:
the reply headers only come with the first token. What a waiting turn gains
from this section is the first rule (a superseded request is never sent) and
the summary giving way once it is writing. The summary's own prompt is new
text to the server (its own system prompt and the whole conversation), so a
turn that starts while it is being read still waits that out: a few seconds
for a long conversation. Giving the summary the pinned prefix would remove
that; not done.
The LLM server listens on `127.0.0.1` only (alfie_llm README): it has no
authentication, and a pin from another machine would use up the slot.

## Prefix caching — fast first turns (`_pin_base_prefix`)

Every request carries the same system prompt: about 5,100 Qwen4 tokens on
2026-12-15 (SOUL ~590, 31 tool schemas ~3,900, rules ~570; it was ~800 when
the figures below were measured). Without help, the **first turn of each
conversation re-prefills all of it** — measured **~2.3 s** TTFT cold on the
Orin with the ~800-token prompt. The fix (validated on-device 2026-07-13) pins
that prompt once so first turns **fork** from it and prefill only the user
delta: **~0.31 s** (~8× faster). Resolved the engine-side problem posed in
[alfie_llm `mlc_prefix_cache_problem_statement.md`](../alfie_llm/mlc_prefix_cache_problem_statement.md).

**Why it's not automatic (the hybrid wall).** Qwen4 35B-A3B is a *hybrid*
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
No per-turn re-warm, survives episode/`summarize()` prompt changes. With
`pin_prefix_only` (bringup: on) the request is the system prompt alone with
`debug_config.system_prompt_prefix_only`, cached up to the end of its text;
off, it is `[system, 'hi']`, and every first turn has to roll the 13-token
'hi' turn back out of the recurrent state.

**Continuing the conversation** (2026-11-28, needs the engine fix in
`~/mlc-llm`). With `faithful_history` the agent prompts each turn with
exactly what the model saw and generated on earlier turns (speaker lines,
`<context>` block, tool exchange, raw reply), so a turn extends the sequence
the server kept from the previous one and prefills only the new user message.
`_episode_turns` stays the clean transcript that is summarized to memory. A
turn that read web or lloyd content is stored clean, so untrusted text never
rides into a later turn; that next turn falls back to the pin. With
`warm_episode`, a fresh wake prefills the episode prompt (base + memory +
recent context) in the background, not pinned, so the first turn is a cache
hit too. Measured over HTTP with the stack down: first delta 654 → 182 ms mean.

**Configuration intuition** — the load-bearing settings on the serve node
([`alfie_llm/mlc_llm_serve_node.py`](../alfie_llm/alfie_llm/mlc_llm_serve_node.py)),
each of which silently breaks the feature if wrong. Bringup
(`bringup_agent.launch.py`, `alfie_chat.py`) sets the node's
`prefix_cache_recycling_seqs: 2`, `fork_recycled: true`, `max_history_size: 4`:

| Setting | Value | Why |
|---|---|---|
| `--enable-debug` | **on** | Without it the server *strips* `debug_config` from requests (a `server_context` gate), so the pin is silently dropped and every first turn re-prefills cold. This is why the pin "never worked" before and the earlier warm-parent hack existed. |
| `max_num_sequence` | **2** | rnn_state slots = `max_num_sequence + recycling_seqs`; the pinned parent counts in **neither**, so it permanently steals one. Reserve a slot (1 live stream + 1 pin) or the engine's background loop dies with `rnn_state GetFreeSlot: sequence slot is full` and requests hang. |
| `prefix_cache_max_num_recycling_seqs` | **2** (node default 0) | Hold the last two finished turns so the next one continues one of them. Two, because after he is cut off while speaking, the history holds only what was heard of the reply, so the last turn no longer matches and only the one before it does (worked out from a week of logs: next first token ~0.55 s, 1.4 s with one; ~250 MB). 2 needs an engine built 2026-12-17 or later; older ones evict the wrong one. Before the 2026-11-28 engine fix a held prior turn *preempted* the pin-fork and sent distinct first turns down a slow path (measured **~1.87 s vs ~0.31 s**), which is why it used to be 0. Never `-1`: that sizes 0 KV slots and the engine reload deadlocks. |
| `fork_recycled` | **on** (node default off) | Sets `MLC_PREFIX_CACHE_FORK_RECYCLED`: the continuation is a fork rather than an in-place extension, so a turn cut off by a barge-in does not take the conversation's cache with it (next turn 155 ms vs 1004 ms to first token). Needs `max_num_sequence + recycling_seqs` ≥ 3: pin + parent + child. |
| `max_history_size` | **4** (node default 16) | Sizes the rnn_state history ring that bounds a fork's rollback, ~61 MB per step for each of the 4 sequence slots. 4 is only valid with the agent's `pin_prefix_only` (nothing to roll back; 2.4 GB less GPU memory, ~16 ms less TTFT, measured 2026-12-08). With the `[system, 'hi']` pin anything under 14 (8 included) silently prefills every first turn cold. Change the two together, agent first. |

**Pin the *base* prompt, not the per-episode one** — there is no unpin API, so
pinning a changing prompt each episode would leak rnn_state slots until the
engine runs out. Episodes that fold in a recent-memory preamble still fork the
base and prefill only the (small) preamble, or continue `warm_episode`'s
unpinned warm-up.

**Measured (Orin, 35B-A3B q4f16_1, production serve command of 2026-07, ~800-token prompt):**

| Case | TTFT |
|---|---|
| Cold first turn (no pin) | ~2.3 s |
| Pinned fork — first turn | **~0.31 s** |
| Pinned fork — flat across 15 distinct turns | ~0.31 s (no drift, no crash) |
| Growing conversation (fork pin + history delta, recycling 0) | 0.30 → 0.48 s over 4 turns |
| `recycling=1` before the 2026-11-28 engine fix | ~1.87 s |

## Requirements

### Python / ROS (the node itself)
- ROS 2 Jazzy, `rclpy`, `std_msgs`, `std_srvs`, `alfie_msgs`, and for the body
  and errands `alfie_gr00t` (task registry), `alfie_nav` (places, rooms, no-go
  zones, seen objects), `nav2_msgs`, `rtabmap_msgs`, `tf2_ros`; `alfie_gestures`
  for body gestures (optional at run time: without it only head gestures)
- `requests` (LLM stream and QMD client), `yaml` (fact-file frontmatter, skill
  files), `numpy` (depth while looking) and `cv2` (the picture for the LLM)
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
colcon test --packages-select alfie_agent          # unit tests in test/
cd src/alfie_agent && python3 -m pytest -q test    # the same, ROS and the workspace sourced (~5 min)
# against the MLC server, with the agent stopped (sequential requests; --pin as the agent does)
PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/memory_eval.py       # memory A/B
PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/consolidate_eval.py  # night consolidation vs the gold set (--fake: no requests; --verify: the second look too; --probes: made-up pairs; --replay DIR: score a saved run)
PYTHONPATH=src/alfie_agent python3 src/alfie_agent/eval/summarizer_eval.py --prompt current first  # what the summarizer files, replayed on the logged conversations
PYTHONPATH=src/alfie_agent:src/alfie_gr00t python3 src/alfie_agent/eval/tool_choice_eval.py --pin --vision  # tool selection (--only "umbrella,joke": those requests)
PYTHONPATH=src/alfie_agent:src/alfie_gr00t python3 src/alfie_agent/eval/pass_eval.py --pin --vision         # side talk: <pass> or answer (--no-pass: without the rule)
PYTHONPATH=src/alfie_agent:src/alfie_gr00t python3 src/alfie_agent/eval/picture_eval.py --pin frame.jpg     # pictures: with the question, look, errand
PYTHONPATH=src/alfie_agent:src/alfie_gr00t python3 src/alfie_agent/eval/speaker_eval.py      # who is speaking
PYTHONPATH=src/alfie_agent:src/alfie_gr00t:src/alfie_nav python3 src/alfie_agent/eval/plan_eval.py  # plans; agent stopped
```
The unit tests need no running ROS graph, LLM or QMD (`test/conftest.py` falls
back to the `alfie_gr00t` source tree when the workspace isn't sourced, and
keeps the tests off the real `~/alfie_logs/groot_attempts.jsonl`); the
harness/LLM/QMD are verified live against the running servers.
The lint tests pass since 2026-12-17: `test_flake8` checks every pyflakes and
pycodestyle rule at 99 columns against the `[flake8]` section of `setup.cfg`,
which leaves out what the code was never written to (quote style, import
order, the docstring layout rules); `test_pep257` leaves out the same
docstring rules; `test_copyright` is skipped (no headers).
Never run an eval beside the running agent: a second pin wedges the server,
and one took the engine down on 2026-12-17. Stop `alfie@agent`, serve the
model by hand, and start the service again afterwards (the scripts kept in
`~/alfie_data/llm_eval/` do this and watch the input voltage).
`eval/speaker_eval.py` plays short scripted two-person conversations through
the real prompt and model and checks the last reply uses the right name
(`--baseline` renders them the pre-2026-12-05 way); it waits while a
conversation is open on the robot.

## Deferred (not in this iteration)
Still deferred: lloyd's typed graph edges and read access to lloyd's
`kg.sqlite` — that needs the vault shared between the two machines (it is not
today: `~/obsidian` here is Alfie's own), and a WAL-mode SQLite file should
arrive as a backup-API snapshot, not a file-sync copy; a vector leg in the
prefetch; lloyd's self-improvement code, model observer, worker pool and skill
mining; a Foxglove panel for `memory_review`; plus autonomy/workers, and inner
voice (email, calendar and Discord go through `ask_lloyd`). Nothing the night
jobs do is ever said aloud. Body: base motion outside Nav2 (the mux has no
`agent` source on the base; errands drive through Nav2), stereo distance for
`look`. A separate scene-describing vision model was tried on 2026-12-15
(0.8B, 4.7 GB) and left out; since 2026-12-17 the LLM itself can see
([What he sees](#what-he-sees)). The tool-module interface is kept MCP-shaped
so these can be added incrementally.
