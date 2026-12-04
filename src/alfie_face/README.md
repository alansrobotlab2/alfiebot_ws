# alfie_face

Face recognition for Alfie. It uses OpenCV's **YuNet** detector and **SFace**
recognizer, both on the CPU, so it takes no GPU time from the LLM, ASR or
GR00T. It publishes who is in view, announces known people when they arrive,
and learns faces when asked or from a recognized voice.

## How it works

`face_node` processes the latest left-eye frames 4 times a second
(`process_hz`):

- **Wide** (`left_wide`, the whole eye, about 104°): YuNet finds every face.
  Tracks and published boxes use this image's normalized coordinates, the same
  frame idle_behavior tracks faces in.
- **Center** (`left_center`, a 1:1 pixel crop of the eye's middle, about 59°):
  the same faces at about 2.3x the pixels. A face here that is at least
  `min_face_px` (36) wide and `recog_score` (0.8) confident is aligned on its
  5 landmarks and embedded by SFace (128-d, about 18 ms). Large wide-view faces
  that are off to the side are embedded from the wide frame.
- All camera streams are 352x256. In the wide view a face 1 m away is only
  about 20 px, too small to recognize; in the center view it is about 45 px.
  idle_behavior turns to whoever is talking and centres their face, so that
  person is usually the one in the center view.
- **Tracks** (`tracker.py`) follow faces from frame to frame. A track's name
  comes from its last 5 recognitions and needs at least 2 votes and more than
  any other name, so one bad frame can't rename anyone. The name stays while
  the face is too small to check again: someone who walks back keeps their name
  for as long as the track follows them.
- **Matching** (`face_store.py`): each person keeps up to 40 samples. A face
  matches the person with the nearest sample if the similarity is at least
  `match_threshold` (0.42) and `match_margin` (0.05) ahead of the next person.
  Near-duplicate samples (≥ 0.93) are skipped.

## Learning faces

- **By voice:** "Alfie, remember my face, I'm Sam" → the agent's
  `learn_person` tool → `face/enroll` (`alfie_msgs/EnrollFace`). The face node learns from the
  face it has tracked nearest the middle of the view over the last 10 s, using
  at least 3 views; it waits up to 4 s for them. A face it already recognizes
  as someone else is refused, so forget that person first. The exception is a
  face that was only ever learned from a voice label, which can be wrong: being
  told who it is takes it over, renaming it. Asking again later,
  at another angle or in other light, adds views. `forget=true` deletes a face.
- **From a recognized voice** (`autolink_enabled`): when alfie_asr recognizes
  a voice as X, and exactly one face is in view within 0.2 of the middle, that
  face's recent views are added to X.
  - If X has no face yet, it takes two such utterances, at least 5 s apart and
    within 10 min, whose faces agree (similarity ≥ 0.5).
  - If X already has a face, views are only added when they resemble X
    (≥ 0.3), at most once a minute.
  - A face recognized as someone else is never relabelled.
  - Weak spot: someone talking off camera while a single other person sits in
    the middle of the view, twice in a row.

## Topics and services (namespace `/alfie`)

| Name | Type | |
|---|---|---|
| `faces` | `alfie_msgs/Faces` | every processed frame with faces, plus one empty message when the last face leaves |
| `faces/arrived` | `std_msgs/String` | a known person seen for the first time in `greet_after_sec` (30 min) |
| `face/enroll` | `alfie_msgs/EnrollFace` | learn / forget a face |
| `face/rename` | `alfie_msgs/RenamePerson` | rename (or merge) a face |
| `face/list` | `std_srvs/Trigger` | JSON `{name: samples}` in `message` |
| `asrresult` (sub) | `alfie_msgs/ASRResult` | voice ID for auto-linking |

## Who uses it

- **alfie_agent:**
  - Each turn gets `(Seeing: Alan, and 1 face you haven't recognized.)` for
    faces in view in the last 3 s (`face_seen_window_s`).
  - When the voice isn't recognized and exactly one known face is in view,
    with no others, that person's facts are prefetched.
  - `faces/arrived` makes Alfie say a short time-of-day greeting, but only
    when it is idle: no turn or speech, nobody talking, no task or GR00T run,
    no e-stop. A greeting it can't say within 15 s is dropped
    (`greet_enabled`).
- **idle_behavior:** when it picks a new face to look at, a recognized face
  wins over a larger, unknown one.

## Storage

- `~/.alfie_face/faceprints.json` (mode 600) holds the embeddings, outside the
  vault: they are biometric data, and the vault may be shared.
- `~/.alfie_face/presence.json` holds when each person was last seen, so a
  restart doesn't greet everyone again.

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
