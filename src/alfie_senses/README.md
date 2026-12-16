# alfie_senses

What Alfie notices on his own, beyond faces and dogs (alfie_face):

| node | publishes | what |
|---|---|---|
| `body_node` | `bodies` (alfie_msgs/Bodies) | people tracked by their whole body, from the front or behind, with 17 pose keypoints, map position, and gestures: **pointing** (and where the arm's line meets the floor), a **raised / waving hand**, **lying down** |
| `sound_node` | `sound_events` (alfie_msgs/SoundEvent) | household sounds with a direction: doorbell, knock, barking, smoke alarm (plus a 2.8–3.6 kHz alarm-tone detector), breaking glass, a baby crying, a scream, a ringing phone, an appliance beep, running water |
| `objects_node` | `~/alfie_maps/<map>.objects.json` | where everyday things were last seen on the map (keys, phone, wallet, glasses, remote, soda can, cup, bottle, bag, laptop, shoes, ...), and forgets a spot it can clearly see is empty; `objects/scan` (std_srvs/Trigger) scans now |

Bringup runs all three in one process, `senses_node` (`launch_senses:=true`,
the default), so their models share one torch/CUDA context. That saves about
0.8 GB per node in the Orin's shared memory, which is tight with the LLM and
GR00T loaded. The single nodes (`ros2 run alfie_senses body_node`, ...) are
there for testing. `senses_node` takes `enable_body`, `enable_sound` and
`enable_objects` (all true by default) to turn a node off.

body_node and objects_node pause while a GR00T policy runs; `objects_node`
also pauses while the agent is generating or speaking and scans only while the
head is still. body_node slows to 1.5 Hz (`replying_rate_hz`) while Alfie
replies standing still (alfie_bringup README, "Sharing the GPU"). sound_node keeps listening during a GR00T run; it is silent while Alfie
speaks and for 1 s after. body_node and objects_node call alfie_nanoowl's
`nanoowl/detect`, and must use the same eye as nanoowl: each camera branch
stamps its own frames, and frames are matched by stamp. Bringup passes
`PET_IMAGE_TOPIC` (the full left eye) to both.

## Models (offline)

```bash
ros2 run alfie_senses fetch_models     # once, while online
```

The models are fetched into `~/alfiebot_ws/models/<name>/` and the weights'
sha256 is checked against the hub (`fetch_models vitpose` fetches one). The
nodes only load from there. If a model is missing, the node logs this command
and keeps running without that feature: body_node still tracks people with no
gestures, and sound_node publishes nothing.

- `vitpose`: usyd-community/vitpose-base-simple (Apache-2.0). 17 COCO keypoints per person box, fp16, about 10 ms a person. The crop and heatmap decoding are in `pose.py` (4.5 ms, against about 45 ms for transformers' processor).
- `ast`: MIT/ast-finetuned-audioset-10-10-0.4593 (BSD-3). The 527 AudioSet classes, about 25 ms for 3 s of audio padded to its 10 s input.
- The re-identification embeddings use alfie_room's DINOv2 ONNX (`~/alfiebot_ws/models/dinov2_vits14.onnx`).

## How the agent uses them

These live in alfie_agent, in `senses.py` and `errand.py`.

**Sounds:**
- Every sound is kept for the `noticed` tool (action `heard`), and the head turns toward it when it's free.
- Announced at once, and pushed to `notify_url` if it is set: smoke alarm, alarm beeping, breaking glass, a scream.
- Announced when Alfie is free: doorbell, knock, a crying baby, a ringing phone.
- With a map, the direction is given as a place ("toward the kitchen").

**Waving:** a raised or waving hand while Alfie is free gets "Yes, Alan?" with the listening window open. With `wave_action: come` (the default), he first drives over to that person (the come_here errand, aimed at that track), with the listening window open as he sets off, so "no, stay there" needs no wake word.

**Lying down:** someone lying down for 4 s is asked "are you OK?", and asked again if there is no clear answer. "Help", or no clear answer to both, raises the alarm: it is announced three times and sent to `notify_url`.

**Pointing:** the `go_there` and `bring_that` skills (`go: pointed`), and `noticed` with action `pointing`.

**Objects:** `noticed` with action `where_is` answers "where are my keys?". The `find_object` skill (the `seek` step) checks the last spot with the detector, and forgets it if the thing isn't there. Otherwise it searches every room, with the head tilted down to cover tables and the floor.

**House check:** the `check_house` skill (the `patrol` step) reports who is in each room, using whole bodies, so people who aren't facing him count too. Use the timer's `every_minutes` for regular checks.

**Follow and come:** these use body tracks, which keep their id when the person turns away. A track lost for under 90 s is revived when it reappears with a matching appearance.

## Limits

- Depth comes from the stereo pair: about 0.3–8 m, and worst on plain walls. A pointing ray gives the spot where it meets the floor within 6 m; one that doesn't (pointing level or up) gives the point 3 m along it.
- "Lying" means the torso is more than 55° from vertical and the hips are below 0.45 m (without depth: the box is wider than it is tall). Someone on a sofa can trigger it. The recheck waits 10 minutes after "I'm fine".
- A "person" box only becomes a body once ViTPose finds a person in it (9 of 17 confident points with a shoulder) and it has been matched for 3 frames; two boxes whose poses coincide are one person. Photos and screens showing people still pass.
- A raised hand means the wrist a quarter of a torso above the shoulder for about 1.5 s, on a box at least 110 px tall (`gesture_min_box_px`, about 4.5 m for someone standing). The agent answers one wave per 20 s, whoever it is.
- OWL-ViT confuses small things: a phone and a remote, keys and jewellery. The object store keeps the 4 newest spots of each kind.
- The reSpeaker holds its last direction between sounds, so a sound only gets a bearing if the direction moved during it.
- The smoke-alarm classes rarely fire on a real T3 pattern, so the tone detector carries it. Test with your own alarm (README "Testing").

## Testing

```bash
python3 -m pytest src/alfie_senses/test          # gestures, tracker, gate, alarm tone
ros2 topic echo /alfie/bodies --field bodies     # stand in view; point, wave
ros2 topic echo /alfie/sound_events              # knock on a door, press a smoke alarm's test button
ros2 service call /alfie/objects/scan std_srvs/srv/Trigger
cat ~/alfie_maps/home.objects.json
```

The `verbose` parameter on any node logs every frame or window.
