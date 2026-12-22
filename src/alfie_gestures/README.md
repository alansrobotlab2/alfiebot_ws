# alfie_gestures

Expressive gestures and idle arm postures for Alfie: a library of keyframed
gesture clips, the **gesture node** that plays them on the robot, and the
**gesture editor** where they are made.

## Pieces

| | |
|---|---|
| `clips/*.yaml` | The gesture library: one clip per file, in git. The editor saves here; the gesture node reads here on every play (no rebuild, no restart). |
| `config/postures.yaml` | The rest postures, `folded` (the GR00T start pose) and `hanging` (arms down at the sides). How the arms get there is the clip `rest_<posture>`. |
| `config/planner.yaml` | How the arms travel to a clip's first key and back to rest: how straight the hand goes (`hand_line`) and how the move speeds up (`profile`). Read again by both nodes whenever it changes. |
| `gesture_node` | Runtime player, in the `hw` service group. Plays clips for the agent, its reply tags and reflexes; keeps the arms in an idle posture; catches an arm a task or VR lets go of. |
| `gesture_editor` | The editor's backend (HTTP API on port 7890) for the **Gesture Editor** panel in Foxglove (`alfie_foxglove_extension`): 3D view from the URDF meshes, timeline, key values, play on the robot. A bench tool like servotool. |
| `alfie_gestures/{model,geometry,clip,handpath,trajectory,library,performer}.py` | The shared core: both nodes plan and check with the same code, so what the editor shows is what runs. |

## Clips

```yaml
name: wave
description: "Wave hello or goodbye with the right hand."   # the agent reads this
tags: [social, greeting]
spoken: true          # replies may carry <g:wave>
end: start            # arms finish in: start (their posture before) | folded | hanging
while_driving: false
lead: 0.8             # optional: s to reach the first key (longer if the joints can't)
return: 0.9           # optional: s back to rest after the last key (the same)
tracks:
  right_arm:          # absolute, ArmCmd order: shoulder_yaw, shoulder_pitch,
    keys:             # elbow_pitch, wrist_pitch, wrist_roll, gripper (rad)
      - {t: 0.000, q: [-0.45, -1.2, -0.35, 0.0, 0.0, 0.5], ease: ease}
      - {t: 0.350, q: [-0.75, -1.2, -0.35, 0.0, 0.3, 0.5]}
  head:               # relative to the gaze when it starts: yaw, pitch, roll
    keys: [{t: 0.0, q: [0.0, 0.0, 0.1]}]
  back:               # relative height (m)
    keys: [{t: 0.35, q: [0.01], ease: ease}]
  eyes:               # absolute PWM duty
    keys: [{t: 0.0, q: [6, 6], ease: step}]
```

Eases (how a key is reached from the one before): `smooth` (the default) passes
through keys between their neighbours and stops on peaks (monotone cubic, never
overshoots); `ease` stops on the key; `linear`; `step` jumps at the key's time.
Arm tracks are always absolute; head and back are relative unless the track says
`relative: false`.

A played clip is: a lead-in from wherever the robot is to the first key, the
keys, then a return: arms to their end posture, head and back to where they
started. Eyes are not returned: the gesture node stops publishing them and the
idle glow comes back.

### The lead-in and the return

In both, an arm's wrist travels on a straight line (`handpath.py`). Joint by
joint, an arm raised from `hanging` unfolds its forearm while the shoulder is
half way up, and the hand sweeps 0.2-0.4 m out in front before it comes back
in. On the line the hand rises along the body: the elbow goes back first (to
at most 5 cm behind the base's rear edge, at hip height), then swings forward
under the shoulder.

Only moves that swing are changed: those whose hand would go more than 4 cm
farther out than where it starts or ends. From `hanging` that is every clip
that raises a hand to the chest or higher, and the change between the two
rest postures. A point, a handshake or a beckon reaches out anyway and is
left alone, and so is every clip from `folded`, where the hand is already
close in.

The straight way is about twice the joint travel, and a move is timed by its
joint travel: it takes the clip's `lead` / `return`, or as long as the joints'
top speed (4 rad/s) needs. From `hanging`, a hand to the head takes about 2 s
to get there instead of 1 s. Two settings in `config/planner.yaml` trade that
off; both nodes read the file again whenever it changes:

| | |
|---|---|
| `hand_line` | 0 to 1, how straight. `1` (shipped): the hand within 6 cm of the line. `0.5`: half the swing for about half the extra time. `0`: joint by joint. |
| `profile` | `smooth` (shipped): minimum-jerk, top speed 1.9x the average. `brisk`: a quarter of the time speeding up, a quarter slowing down, top speed 1.3x the average, so a move the top speed limits takes 0.7x as long (and starts and stops harder). |

`salute` from `hanging`, seconds to the first key: 1.0 joint by joint, 1.5 at
`hand_line: 0.5`, 2.2 at `1`; with `brisk` 0.7, 1.1 and 1.6.

Measured on the robot (2026-12-18): the arms follow the command 0.2-0.35 s
behind, without overshoot, and the hand stays within about 5 cm of the planned
line. `brisk` gets the hand to the first pose only about 0.25 s sooner than
`smooth`, because the servos fall further behind it. From `hanging` the hand
went 41-45 cm out in front joint by joint, 32-37 cm at `hand_line: 0.5`, and
no further than the pose itself (18-27 cm) on the line.

A straightened move that would collide is planned again at half the strength,
then joint by joint, the lead-in and the return each on their own
(`trajectory.plan`). The moves that can't wait (the catch, the back watch, a
stop) stay direct joint moves.

Clips are authored at the back's rest height, 0.34 m: the gesture node puts
the back there before a gesture when nothing else holds it (see the gesture
node below), and the shipped clips are checked there.

Joint conventions (useful when typing values): shoulder pitch 0 hangs the
upper arm down, negative swings it forward (−1.48 is horizontal, its limit);
elbow −1.5 folds the forearm fully, 0 is a right angle, +1.5 is a straight arm;
shoulder yaw swings the arm's plane out (right arm negative, left positive).
Head: + yaw turns right, + pitch looks down. The back only lifts the
shoulders: it rests at 0.34 m, tops out at 0.35 m and moves at most
0.048 m/s, so it suits small moves like a shrug or a sigh.

### Checks

Every plan is checked against the URDF meshes: joint limits (clamped and
reported), speeds, an arm into the body, head, wheels or base, the two arms
touching, and anything going near the floor. Collisions and floor contact are
refused on the robot. Limits and speeds are only reported, because the servos
just lag.

`hanging` needs the back at 0.285 m or higher; below that the hands reach the
wheels and the floor. The gesture node folds a hanging arm when the back
heads below that.

## The library

`clips/` holds 33 clips. *Reply tag* marks the ones with `spoken: true`: the agent offers those to the model as `<g:NAME>`.
All of them can be played by name through the agent's `gesture` tool or `gesture/play`.
Clips that use only the right arm play on the left when mirrored.

| Group | Clip | Reply tag | What it is |
|---|---|---|---|
| Conversation | `beckon` | yes | Palm up, curl the forearm in twice: come here. |
|  | `bow` | yes | A small bow: head down, back down a little. Thank you, at your service. |
|  | `clap` | yes | Clap the hands in front of the chest: well done, bravo. |
|  | `facepalm` | yes | Hand to the face, head down, slow head shake: oh no, how silly. |
|  | `halt` | yes | Palm out, arm forward: stop, wait, hold on. |
|  | `hands_on_hips` | yes | Hands at the hips, elbows back, head tilted: well then? I am waiting. |
|  | `high_five` | yes | Hand up, palm out, waiting for a high five: up top! |
|  | `offer_handshake` | yes | Hold out the right hand to shake: nice to meet you. |
|  | `open_arms` | yes | Arms open to the sides, palms up: welcome, here you go. |
|  | `point_forward` | yes | Point straight ahead with the right arm: over there. |
|  | `salute` | yes | Hand to the brow, then snapped away: yes sir, at your command. |
|  | `scratch_head` | yes | Scratch the side of the head, head tilted: hmm, I am puzzled. |
|  | `shrug` | yes | Shrug: forearms out, palms up, head tilted. I don't know / who knows. |
|  | `shush` | yes | Finger to the lips, lean in: shh, quiet please. |
|  | `sigh` | yes | Sink a little and drop the head: oh well, that's a shame. |
|  | `so_so` | yes | Hand flat, rocking side to side: so-so, kind of, maybe. |
|  | `think` | yes | Hand to chin, head tilted up and aside: let me think. |
|  | `this_big` | yes | Hands held apart in front: this big, about so much. |
|  | `wave` | yes | Wave hello or goodbye with the right hand. |
| Reactions and play | `celebrate` | yes | Both arms up, pumping: we did it. |
|  | `dance` |  | A little dance: arms pumping in turn, head bobbing, eyes pulsing. |
|  | `doze` |  | Head slowly sinks, eyes fade, then snaps up awake: nodding off. |
|  | `peekaboo` | yes | Hands over the face, then thrown open: peekaboo! |
|  | `shiver` | yes | Arms hugged in, trembling: brr, it is cold. |
|  | `startle` |  | Flinch at a sudden noise: arms jerk up, head back, eyes wide. |
|  | `yawn_stretch` |  | Arms up and apart, head back, eyes squeezed: a big yawn and stretch, sleepy. |
| Tasks | `flex` | yes | Both arms up in a muscle flex: strong, proud, I did it. |
|  | `oops` | yes | Both hands to the head: oops, oh no, that went wrong. |
|  | `shade_eyes` |  | Hand flat over the brow, head scanning left and right: looking for something far away. |
|  | `ta_da` | yes | Arms sweep down and open toward something: ta-da, here it is. |
|  | `wipe_brow` | yes | Wipe the brow with the back of the hand, then sag: phew, that was hard. |
| Rest | `rest_folded` |  | Forearms folded up in front: the quiet rest posture and the GR00T task start pose. Played for idle posture changes and rest:folded. |
|  | `rest_hanging` |  | Arms hanging relaxed at the sides: the rest posture while people are around. Played for idle posture changes and rest:hanging. |

## The editor

The editor is the **Gesture Editor** panel in Foxglove (`alfie_foxglove_extension`,
0.5.0 or later); this package's `gesture_editor` node is its backend and serves
no page of its own.

```bash
alfie start gesture_editor        # or the Alfie Services panel; then add the Gesture Editor panel
```

The node runs as the `alfie@gesture_editor` user service (systemd/README.md).
It sleeps until a panel connects: no robot-state subscriptions and no 50 Hz
tick until then, and again `idle_after_s` (30 s) after the last panel leaves,
once it holds nothing. By hand, with the service stopped:
`ros2 run alfie_gestures gesture_editor`.

The panel finds the node over the Foxglove bridge (`/alfie/gesture_editor/urls`),
or through `https://<robot>:8082/gestures/` from the Foxglove web app (the
nginx route in `systemd/foxglove-proxy.conf`). The node answers cross-origin
calls only from `allowed_origins` (default `https://app.foxglove.dev`); it logs
a refused origin once, so add the desktop app's from that line if needed.

- **Library:** open, new, duplicate, delete; Save writes `clips/<name>.yaml`.
- **Timeline:**
  - Click to move the playhead, click a key to select it, drag to retime (0.05 s snap).
  - Double-click a lane to add a key, taken from the planned motion at that time.
  - `+` adds a track, `×` removes one.
  - Problems show as red (collision) or amber (limit, speed) bands. Click one in the list to jump there.
- **Key panel:**
  - Sliders in degrees (the back in cm, the eyes in PWM), the ease, and relative/absolute.
  - Postures: set the key to `folded` or `hanging`.
  - `→ other arm` copies the key onto the other arm, mirrored.
  - `From robot` copies the measured pose into the key.
- **Preview:** play, pause and loop, starting from `folded`, `hanging` or the live pose. A faint overlay shows the real robot.
- **Robot**, after *Take control* (mux source `editor`, priority 105: above VR, below servotool):
  - *Play on robot*: plays from the live pose and ends at rest.
  - *Pose at playhead* or *Pose robot*: moves there and holds.
  - *Limp left/right*: torque off now, to pose the arm by hand, then *From robot*.
  - *Release*: to rest, then limp.
  - Deadman: the panel heartbeats. If it stops (panel closed, Foxglove hidden long
    enough for its timers to be throttled), the editor releases (rest, then limp).
  - E-stop is on the panel.

Shortcuts, while the panel has focus: Space play/pause, Del or Backspace delete key, Ctrl+Z /
Ctrl+Shift+Z (or Ctrl+Y) undo/redo, Ctrl+C / Ctrl+V copy/paste key values, Ctrl+S save, ←/→ step
the playhead 0.05 s, Home back to the start.

## The gesture node

Mux source `gesture`, priority 35: below every task source (`groot`, `hold`)
and Nav2's look-ahead (`nav`), above the agent's head looks and the idle
behavior. It backs off a track the moment a higher source publishes there,
sends the rest of that gesture home, and never resumes it.

| Topic | |
|---|---|
| `gesture/play` (String JSON `{id, name, mirror, speed, amplitude, origin}`) → `gesture/result` (`{id, ok, message, duration, play_id}`) | Play a clip, `rest:folded` / `rest:hanging`, or `stop`. |
| `gesture/cue` (String JSON `{turn, text, gesture \| style}`) | Play when TTS starts saying `text` (`tts/clause_start`). |
| `gesture/stop` (Empty) | Send everything home (the voice stop). |
| `gesture/status` (String JSON, latched) | What plays, each arm's posture, the last refusal. |

It refuses a gesture when:
- the e-stop is latched or a GR00T task runs;
- a track the gesture needs is held by a higher source;
- it moves the arms while the base drives or a Nav2 goal runs, even while
  Nav2 waits (unless `while_driving`);
- it would collide from where the robot is.

Arms are only let go of at a rest posture. The postures are limp-stable, so
after `rest_hold_s` the node stops publishing and the arm board's watchdog
turns the torque off: no holding current, no heat.

- **Idle postures** (`idle_postures_enabled`): `active_posture` (hanging) once
  someone has spoken or Alfie has, `quiet_posture` (hanging too, since 2026-12-21)
  after `quiet_after_s` (15 min) of quiet and from boot on: the arms go from
  robot_init's fold to hanging about a minute after it. Folded sags once the torque
  is off, and the arms were folded again over and over; it is only used while the
  back is too low to hang (`back_watch_margin` included). Changes
  wait until the arms have been free for `idle_holdoff_s` (60 s), the base is
  still, no Nav2 goal has run for `idle_holdoff_s`, and the gesture editor holds nothing (it says so on
  `gesture/editor/alive` while it holds control or moves the arms).
- **Nav posture** (`nav_posture`, hanging; `''` to leave the arms alone):
  while a Nav2 goal runs, free arms go there through the `rest_hanging` clip
  (played while driving) and stay. Folded forearms reach past the footprint
  Nav2 plans with and into the camera's view of the floor ahead, and they sag
  under the base's stops. A goal counts only while nav's base commands keep
  coming (30 s), so a Nav2 that died mid-goal doesn't freeze the idle postures.
- **Catch:** when VR, a held item or GR00T lets go of an arm that is still
  torqued away from rest (`catch_sources`), the arm is taken before its board's
  watchdog drops it and settled to the nearest posture. servotool and the editor
  are excluded: their release means limp.
- **Back watch:** a hanging arm is folded when the back (measured or
  commanded) heads below what hanging needs plus `back_watch_margin` (0.03 m).
  A fold that would collide is retried every tick and logged once. While the
  back reports itself uncalibrated (after a board reboot it reads 0 m wherever
  it is), the back watch, back rest and idle postures all wait.
- **Rest clips:** idle posture changes and `rest:folded` / `rest:hanging` play
  the clips `rest_folded` / `rest_hanging`, so how Alfie settles is edited in
  the editor like any gesture (an arm the clip leaves out goes straight
  there). The catch and the back watch move directly: they can't wait.
- **Back rest** (`back_rest_enabled`, `back_rest` 0.34 m, robot_init's
  `back_height`): while a task, VR, servotool, the editor or a held item
  drives the back, it is left alone and a gesture plays from there if that is
  collision-free. Once nothing has driven it for `idle_holdoff_s` (60 s) it
  goes back to rest. A gesture asked for before then takes the back to rest
  in its lead-in (about 1 s per 4 cm, so it starts later) and leaves it there.

## Triggers

- **Agent tool** `gesture`: head gestures (`nod`, `shake`, `tilt`, `look_around`)
  or any clip by name; `hand: left` mirrors it.
- **Reply tags:** clips with `spoken: true` are offered to the model as
  `<g:NAME>`. The agent strips the tag and the gesture plays as TTS starts that
  clause. Tags are dropped in a turn that read web or relayed content, as motion
  tools are refused there.
- **Reply style** (`style_gestures`, default `sad:sigh`): the voice style of a
  reply's first clause, at most once per `style_cooldown_s` (300 s). A tag in the
  same reply wins.
- **Reflexes:** waving back when Alfie answers a wave where he stands; a shrug
  after a task fails.
- **Tasks:** before a task whose start pose is folded, a hanging arm is folded
  through the gesture node first.

## Tests

`python3 -m pytest test/` from the package directory, with ROS sourced (one
test imports `gesture_node`; no running nodes needed; about half a minute): the
clip format, interpolation, planning and checks, the posture back limits, the
hand line (the swing it removes, its timing and top speed, the fallback when
it collides), and every shipped clip (and its mirror) clean from `folded` and
`hanging` at 0.34 m at every `hand_line` and `profile`.
