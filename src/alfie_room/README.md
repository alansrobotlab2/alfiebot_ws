# alfie_room

Teachable, appearance-based room recognition, and a first guess of where on the
map a picture was taken. Without a map, or where no rooms are drawn on it,
"which room am I in?" is answered by comparing what the cameras see with rooms
he has been shown. (With navigation running and the rooms drawn in the Map
Editor, the agent answers from the map instead: alfie_nav README, "Rooms and
no-go zones".) `room_node` embeds views of the left wide eye with DINOv2 ViT-S/14 (ONNX,
CUDA) and matches them against a JSON store of learned rooms. The conversation
agent drives it over local HTTP and owns the head motion; alfie_nav's
explore_node also classifies its look-rounds while it maps, and its localizer
uses the map routes below.

## Using it

It starts with bringup. Talk to Alfie:

| Say | Tool | What happens |
|---|---|---|
| "This is the kitchen" | `learn_room` | The head sweeps all the way around and every view is saved as *kitchen*. With navigation running, the spot is also remembered on the map as a place called *kitchen*. |
| "Learn the kitchen again from here" | `learn_room` | Another sweep is added to the room (more reliable). |
| "Relearn the kitchen from scratch" | `learn_room(replace)` | The room's old views are dropped first. |
| "Which room are we in?" | `identify_room` | The room drawn on the map, when he knows where he is. Otherwise a glance straight ahead; if that isn't a confident match, a sweep that stops as soon as the views agree. |
| "Look around, which room is this?" | `identify_room(look_around)` | Straight to the sweep. |
| "What rooms do you know?" | `list_rooms` | Names and view counts. |
| "Forget the garage" | `forget_room` | The room is deleted. |

"Stop" during a sweep halts the head at once (the agent's hard-wired motion
stop). Views taken before the stop are still learned; if none were, nothing is.

Learn each room from 2-3 different spots (the middle and a corner or two):
recognition compares views, so the more of the room's positions it has seen,
the less it matters where Alfie stands when asked.

The known rooms are mirrored to `~/obsidian/alfie/rooms.md`.

## The sweep

`head_motion.room_sweep_yaws()` in alfie_agent: servo yaw 0, -45, -90, -135,
-180, then back through 0 (no stop) to 45, 90, 135, 180, at level pitch. The
wide eye's 104 deg FOV overlaps neighbouring stops by more than half.
`Body.sweep_head` holds each stop until the head reports it within 0.05 rad for
0.15 s, waits 0.3 s, then the room tool calls `/capture`, which embeds the first
frame to arrive after the request. The head returns to centre afterwards. A
sweep takes about 15 s. It is refused while a task (a GR00T run or an errand)
runs, on e-stop, with the head disabled or not reporting its position;
`learn_room` then learns only the current view and says so.

## HTTP API (127.0.0.1:8182)

All bodies are JSON; all fields optional unless noted.

| Route | Body | Returns |
|---|---|---|
| `POST /capture` | `fresh` (default true), `label` | `{"capture": id}`; the last 64 are kept |
| `POST /classify` | `captures: [ids]`, or `fresh` for the current view; `interim` (no log line, no `/alfie/room`) | `room` (null when unknown), `unknown`, `score`, `best_guess`, `runner_up`, `runner_up_score`, `scores`, `views`, `known_rooms` |
| `POST /teach` | `name` (required), `captures` or `fresh`, `replace` | `taught`, `views_added`, `exemplars`, `replaced`, `known_rooms` |
| `POST /forget` | `name` (required) | `forgotten` (null if no such room) |
| `GET /rooms` | | `{"rooms": {name: views}, "known_rooms": [names]}` |
| `POST /view` | | `view` (an id), `stamp`, `stamp_ns`, `brightness`: the current view from the navigation camera |
| `POST /check` | `view`, `pose: [x, y, yaw]` of the camera | `agrees`, `known` (the map has a view from there), `here` (similarity there), `similarity`, `best` |
| `POST /locate` | `views: [{view, from_base: [x, y, yaw]}]` | `pose` of the base, `score`, `lead`, `views` |

The last three need the map's views (below); while they are being read the
answer is `{"error": ..., "building": true}`.

Room names match case- and space-insensitively ("Living Room" = "living room").

```bash
curl -s -X POST localhost:8182/classify -d '{"fresh":true}'
curl -s localhost:8182/rooms
```

Each classify also publishes the result on the latched `/alfie/room` (String,
"unknown" when unsure).

## Where on the map

`map_views.py` embeds the views RTAB-Map stored with the map
(`~/alfie_maps/<map>.db`, read-only) with the same encoder, and finds where a
new view fits. alfie_nav's localizer uses it at start-up and after Alfie has
been carried. It gives a first guess, to about a metre; RTAB-Map does the rest.

The first request after a start reads the views (1086 in 34 s, 2026-12-15) and
keeps them in `<map>.views.npz`; later only new ones are read. How good it is:
module doc of `map_views.py`.

## Scoring

Per room: for each query view, its best cosine similarity to the room's views,
averaged over the query views. A match is *unknown* when the best room scores
below `sim_threshold` (0.6) or leads the runner-up by less than `margin` (0.08).

First data, six rooms learned with one sweep each (2026-11-28):

| Situation | Best | Runner-up |
|---|---|---|
| glance, kitchen | kitchen 0.78 | office 0.51 |
| glance, office (same spot it was learned from) | office 0.86-0.89 | |
| sweep, office | office 0.72 | entryway 0.58 |
| glance, an unlearned room | lounge 0.41 | kitchen 0.41 |
| sweep, an unlearned room | lounge 0.47 | office 0.44 |

Within one room, views facing different ways score only 0.2-0.76 against each
other, so a glance only matches if that direction was learned; the identify
sweep covers the rest. Same view, same spot: ~0.95. Every non-interim classify
is logged by room_node with its best and runner-up scores; keep adding rows.

`identify_room` stops its sweep early once at least 3 views agree on a room
with a lead of 0.1 or more (`EARLY_MIN_VIEWS`, `EARLY_MARGIN` in
alfie_agent `tools/room.py`).

## Parameters

| Param | Default | |
|---|---|---|
| `left_topic` | `stereo_camera/left_wide/image_raw/compressed` | |
| `http_port` | 8182 | |
| `model_path` | `~/alfiebot_ws/models/dinov2_vits14.onnx` | Downloaded once in the background from `onnx-community/dinov2-small` if missing and online; or export it with `scripts/export_dinov2_onnx.py --out <path>` (torch.hub). alfie_face's pet_node and alfie_senses' body_node load the same file |
| `input_width` x `input_height` | 350 x 252 | Multiples of 14; the 352x256 frame is center-cropped, not squashed |
| `store_path` | `~/alfiebot_ws/data/rooms/rooms.json` | Records the encoder and input size; a mismatch is warned at startup (re-learn) |
| `sim_threshold`, `margin` | 0.6, 0.08 | Can be set live (`ros2 param set /alfie/room_node sim_threshold ...`) |
| `max_exemplars_per_room` | 45 | Last 5 sweeps; oldest dropped |
| `vault_root` | `~/obsidian` | |
| `map`, `map_dir` | `nav_map` of the launch, `~/alfie_maps` | The map whose views `/check` and `/locate` use |
| `nav_image_topic` | `/alfie/depth/left/image_resize` | What the map was built from; subscribed only while used |

## Tests

```bash
cd src/alfie_room && python3 -m pytest -q test/test_room_store.py test/test_encoder_fit.py test/test_map_views.py
cd src/alfie_agent && python3 -m pytest -q test/test_room_tools.py   # with install/setup sourced
```
