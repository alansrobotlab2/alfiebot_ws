# alfie_face

Face recognition for Alfie. It uses OpenCV's **YuNet** detector and **SFace**
recognizer, both on the CPU, so it takes no GPU time from the LLM, ASR or
GR00T. It publishes who is in view, announces known people when they arrive,
and learns faces when asked or from a recognized voice.

## How it works

`face_node` processes the latest left-eye frame 4 times a second
(`process_hz`):

- **Full** (`left_full`, the whole eye, about 104°, at 800x582; since the
  1600x1200-per-eye camera mode of 2026-12-11 that is the eye's 1600x1164
  crop scaled by half, bringup's `full_width`/`full_height`):
  YuNet finds every face on the frame scaled to `detect_width` (640). Every
  face at least `min_face_px` (36, full pixels) wide and `recog_score` (0.8)
  confident is aligned on its 5 landmarks and embedded by SFace from the
  full-resolution frame (128-d, about 18 ms), up to 3 per frame. A face 1 m
  away is about 45 px anywhere in view, so people are recognized off to the
  side too, not only in the middle. Faces are found down to about 12 px
  (several metres).
- **Fallback**: when no full frame has arrived for 1 s (the camera's
  `publish_full:=false`), it uses the 352x256 streams as before: `left_wide`
  (same view) to find faces, where a face 1 m away is only about 20 px, and
  `left_center` (the eye's middle, about 59°, at the same scale as full) to
  recognize them. The log says which it uses (`faces from ...`).
- Published boxes are normalized over the whole eye, the same for full and
  wide, and the frame idle_behavior tracks faces in.
- Cost (CPU, 2 threads, measured 2026-12-06): YuNet 28 ms at 640 wide (51 ms
  at 800), against about 20 ms for wide plus center; the node used 39% of a
  core against 26%. Stored faces carry over: they were embedded from the
  center view, which has the same pixels.
- **Tracks** (`tracker.py`) follow faces from frame to frame. A track's name
  comes from its last 5 recognitions and needs at least 2 votes and more than
  any other name, so one bad frame can't rename anyone. The name stays while
  the face is too small to check again: someone who walks back keeps their name
  for as long as the track follows them.
- **Facing** (`tracker.facing_from_landmarks`): how far the nose sits from
  the midpoint of the eyes, along the eye line. 1.0 means looking straight at
  Alfie; 0.0 means the nose is 0.35 eye-distances off, i.e. side-on. It is
  taken from the frame the face was found in (in the fallback, from the center
  view when the face is there), and smoothed per track.
  The agent uses it to tell whether someone talking is talking *to* Alfie.
- **Matching** (`face_store.py`): each person keeps up to 40 samples. A face
  matches the person with the nearest sample if the similarity is at least
  `match_threshold` (0.42) and `match_margin` (0.05) ahead of the next person.
  Near-duplicate samples (≥ 0.93) are skipped.

## Learning faces

- **By voice:** "Alfie, remember my face, I'm Sam" → the agent's
  `learn_person` tool → `face/enroll` (`alfie_msgs/EnrollFace`). The agent
  names the face the asking voice came from (`track_id`: by microphone
  direction, as in "face: Sam by doa", or the only face in view when no
  direction was heard); when the direction matches no face it refuses instead,
  since the face in view is someone else's. When it can't tell which face it
  was, it sends -1 and the face node takes the face nearest the middle of the
  view.
  Either way it learns from that face's views over the last 10 s, at least 3 of
  them, waiting up to 4 s.
  - A face it already recognizes as someone else is refused, so forget that
    person first. The exception is a face that was only ever learned from a
    voice label, which can be wrong: being told who it is takes it over,
    renaming it.
  - A face that doesn't resemble the face already taught under that name
    (best similarity below `learn_plausible`, 0.3) is refused too; forget the
    name first if it was taught wrong. Only taught samples count here, not
    voice-linked ones. If the name's face was only ever guessed from a voice,
    the guess is replaced.
  - Asking again later, at another angle or in other light, adds views.
    `forget=true` deletes a face.
- **From a recognized voice** (`autolink_enabled`): when alfie_asr recognizes
  a voice as X, and exactly one face is in view within 0.2 of the middle, that
  face's recent views are added to X. When a direction was heard for the
  utterance (`speaker_bearing`), it must be within `bearing_match_deg` (20°) of
  the face.
  - If X has no face yet, it takes two such utterances, at least 5 s apart and
    within 10 min, whose faces agree (similarity ≥ 0.5).
  - If X already has a face, views are only added when they resemble X's taught
    face (≥ 0.3), at most once a minute.
  - A face recognized as someone else is never relabelled.
  - Weak spot: someone talking off camera with no direction heard while a
    single other person sits in the middle of the view, twice in a row.

## Topics and services (namespace `/alfie`)

| Name | Type | |
|---|---|---|
| `faces` | `alfie_msgs/Faces` | every processed frame with faces, plus one empty message when the last face leaves; each face carries `facing` |
| `faces/arrived` | `std_msgs/String` | a known person seen for the first time in `greet_after_sec` (30 min) |
| `face/enroll` | `alfie_msgs/EnrollFace` | learn / forget a face |
| `face/rename` | `alfie_msgs/RenamePerson` | rename (or merge) a face |
| `face/list` | `std_srvs/Trigger` | JSON `{name: samples}` in `message` |
| `asrresult` (sub) | `alfie_msgs/ASRResult` | voice ID for auto-linking |
| `speaker_bearing` (sub) | `std_msgs/Float32` | where voices come from (idle_behavior), for auto-linking |

## Who uses it

- **alfie_agent:**
  - Each turn gets `(Seeing: Alan, and 1 face you haven't recognized.)` for
    faces in view in the last 3 s (`face_seen_window_s`).
  - When the voice isn't recognized, the known face the speech is matched to
    (by microphone direction, or the only face in view) decides whose facts
    are prefetched.
  - `faces/arrived` makes Alfie say a short time-of-day greeting, but only
    when it is idle: no turn or speech, nobody talking, no task or GR00T run,
    no e-stop. A greeting it can't say within 15 s is dropped
    (`greet_enabled`).
- **idle_behavior:** when it picks a new face to look at, a recognized face
  wins over a larger, unknown one.

## Pets

`pet_node` recognizes the household's dogs, reusing the tracker and gallery
code above with its own thresholds:

- **Find:** about once a second (`detect_hz`, 3 Hz while learning) it calls
  alfie_nanoowl's `nanoowl/detect` with `prompt` "a dog" (threshold 0.15,
  ~10 ms on the GPU). It pauses while the agent is generating or speaking and while a
  GR00T policy runs.
- **Tell apart:** each box at least `min_box_px` (28) across is cut, padded
  to a square, out of the exact frame the detector used (matched by stamp).
  pet_node and nanoowl both read the full-resolution left eye (`left_full`,
  `PET_IMAGE_TOPIC` in the bringup launch); they must read the same topic,
  since every camera stream stamps its own frames. It
  is embedded by alfie_room's DINOv2 ViT-S/14
  (`~/alfiebot_ws/models/dinov2_vits14.onnx`, ~9 ms on CUDA, ~300 ms on the
  CPU). The encoder loads on the first dog seen.
- **Name:** tracks named by vote as for faces, but looser for ~1 Hz
  detections: lost after 3.5 s, embeddings kept 20 s. Gallery:
  `~/.alfie_face/petprints.json`, up to 60 samples per pet. A dog matches at
  `match_threshold` 0.6, `match_margin` 0.05 ahead of the next.
- **Learn:** `pet/enroll` (`EnrollFace`, the agent's `learn_pet` tool) learns
  the dog nearest the middle of the view, needing 3 views from the last 20 s
  and waiting up to 8 s (detecting at 3 Hz meanwhile, even while the agent
  generates). A dog already recognized as another is refused. Also
  `pet/rename`, `pet/list`, `pets` (`alfie_msgs/Pets`) and `pets/arrived`.

**Tuning:** 0.6 is a starting guess for DINOv2 features of small, often dim
crops. Run with `verbose:=true` and watch the `best <score> <name>` lines:

- If one dog gets the other's name, raise `match_threshold` and teach each dog
  from more angles. "this is Biscuit" again adds views.
- If a known dog stays unnamed, lower it.

Two dogs of the same breed and colour may stay hard to tell apart. Dogs
taught from the old 352x256 frames are matched against full-resolution crops
now: if a known dog stops being named, teach it again.

## Storage

- `~/.alfie_face/faceprints.json` (mode 600) holds the embeddings, outside the
  vault: they are biometric data, and the vault may be shared.
- `~/.alfie_face/presence.json` holds when each person was last seen, so a
  restart doesn't greet everyone again.
- `~/.alfie_face/petprints.json` and `pet_presence.json` are the same for
  pets (pet_node).

## Models (offline)

Alfie must work without the internet, so the node **never downloads**. It loads
two ONNX files from `~/face_models/` (`model_dir`), and if either is missing it
logs an error and stays idle. Fetch them once while online; each file is
sha256-checked:

```bash
ros2 run alfie_face fetch_face_models          # [--dir ~/face_models]
```

- `face_detection_yunet_2022mar.onnx` (345 kB): the version OpenCV 4.6 can load.
  idle_behavior uses the same file.
- `face_recognition_sface_2021dec.onnx` (39 MB, Apache-2.0).

The models are not in git because of their size. Copy `~/face_models/` along
with `~/.alfie_face/` when moving to a new robot.

## Tuning

`verbose:=true` logs every recognition's best score per track. Start from these
numbers:

- OpenCV's published SFace threshold is 0.363, measured on LFW, which has
  larger, sharper faces.
- `match_threshold` 0.42 is a guess for Alfie's small, JPEG-compressed faces
  and has not been checked against real faces yet.
- Raise it if strangers get names; lower it if known people stay unnamed.
- A higher `min_face_px` gives fewer but more reliable recognitions.

```bash
ros2 topic echo /alfie/faces --field faces
ros2 service call /alfie/face/enroll alfie_msgs/srv/EnrollFace "{name: Sam}"
ros2 service call /alfie/face/enroll alfie_msgs/srv/EnrollFace "{name: Sam, forget: true}"
```
