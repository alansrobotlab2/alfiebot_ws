# alfie_nav

Map building, localization and autonomous driving for Alfie.

- **RTAB-Map** does visual SLAM on the stereo depth (Fast-FoundationStereo checked by ESS by default). It uses the left image and depth from `alfie_depth`, plus wheel odometry. It builds a persistent, loop-closed map and publishes `map -> odom`.
- **Nav2** plans on that map. It avoids live obstacles from nvblox and drives the mecanum base through the command mux.

```
bringup     cameras, odom -> base_footprint (wheels), robot TF, command mux
alfie_depth depth, nvblox      -> /alfie/depth/{depth, left/image_resize, nvblox_node/static_map_slice}
alfie_nav   rtabmap            -> map -> odom TF, /alfie/nav/map (2D), cloud_map + octomap_* (3D)
            Nav2               -> /alfie/cmd/base/nav (mux source "nav", priority 40)
```

## Running it

The nav launch needs the bringup and the depth pipeline running (the bringup's
`depth` group, or `ros2 run alfie_depth depth`; see the
[alfie_depth README](../alfie_depth/README.md)). By hand:

```bash
ros2 run alfie_depth depth                                      # supervised depth + nvblox
ros2 launch alfie_nav nav.launch.py                             # map "home", extend it
ros2 launch alfie_nav nav.launch.py map:=garage fresh:=true     # start a new map
ros2 launch alfie_nav nav.launch.py mode:=localization          # fixed map, localize only
ros2 launch alfie_nav nav.launch.py use_nav2:=false             # SLAM only, drive by VR/joystick
```

Maps are stored as RTAB-Map databases in `~/alfie_maps/<map>.db`. Each database holds the pose graph, images and local grids.

- **`mapping`** (the default) adds to the database and localizes in what is already there. A restart in a known room re-localizes as soon as a view matches.
- **`localization`** never changes the database. Use it once a map is good.
- **`fresh:=true`** deletes the map first (mapping mode only).

The bringup starts this in `localization` mode by default: the `nav` group,
the `alfie@nav` user service (`launch_nav:=true`, map `nav_map`, default
`home`; `alfie_bringup/launch/bringup_nav.launch.py`). Without
`~/alfie_maps/<map>.db` it logs one line and starts nothing, so it comes up by
itself once the first map exists. To build or extend a map, stop the group
(`alfie stop nav`), start the mapping launch by hand, and `alfie start nav`
when done.

**Startup.** RTAB-Map starts at once; Nav2 and `nav_helpers` wait until the
system clock has synced (`/run/systemd/timesync/synchronized`, at most 90 s,
then they start anyway). The Orin keeps no time while off, and the clock's jump
at the first NTP answer made Nav2's lifecycle manager give up the bringup
while the global costmap waited for RTAB-Map's map frame (`after_clock_sync`
in `launch/nav.launch.py`).

**Processes.** Nav2's servers share one `component_container_isolated`
(`nav2_container`), except `controller_server`: in the shared container the
MPPI controller used until 2026-12-16 segfaulted, so it runs alone.
`guard`, `nav_head`, `view_frame`, `map_filter` and `localizer` share one
Python process (`nav_helpers`) with one TF buffer; with `use_nav2:=false` only
`view_frame` runs, as its own node. `guard`, `nav_head`, `view_frame` and
`map_filter` also have executables of their own (`ros2 run alfie_nav guard`,
...; namespace `/alfie/nav` and the `/alfie/tf` remaps are up to you); the
localizer runs only inside `nav_helpers`. Measured
idle on the Orin, that's 0.81 GB and ~1 core over 5 processes, down from
1.24 GB and ~1.35 cores over 13.

**A Nav2 crash.** `controller_server` and `nav2_container` restart together:
when either exits (crash, out of memory, killed by hand), the launch kills the
other, both respawn, the servers are loaded into the new container and its
lifecycle manager brings everything up. Nav2 is back in about 10 s (8.5 to
12.5 s over eight kills of either or both, 2026-12-12); the base stops
meanwhile, because the mux drops the `nav` velocity 0.5 s after the last
command. A goal that was running is lost: send it again. Restarting only the
process that died does not work, and neither does resetting Nav2 through its
lifecycle manager: NVIDIA's nvblox costmap layer cannot be configured twice in
one process, so the server that stayed up never activates again
(`nav2_servers` in `launch/nav.launch.py`). To restart Nav2 by hand, kill
either process, or `alfie restart nav` (that also restarts RTAB-Map, which
needs ~40 s to load the map).

## Building a map

1. Turn the lights on. The depth filter drops what it cannot trust in dark parts of the image, so a dark floor stays unknown in the map instead of free.
2. Launch with `use_nav2:=false`. Drive slowly (under 0.2 m/s, turn gently) with VR or the joystick, head level and looking forward.
3. Cover each room from a few positions. Come back through places you have already mapped, so RTAB-Map can close loops. End the drive where it started, facing the same way: a far end that is never driven back from stays tied to the start only by odometry, and nothing corrects it.
4. Watch `/alfie/nav/info` in Foxglove: `loop_closure_id` is non-zero on a closure. Each closure snaps the accumulated drift out. (The launch runs RTAB-Map's ROS log at WARN, so its per-update lines do not print.)
5. Stop the launch. The database is saved when it exits.

RTAB-Map adds a view every 10 cm of travel or 6° of turn. It tracks `view_footprint` (published by `view_frame`), which is the camera's heading flattened onto the floor. Turning the head therefore counts as turning: a head sweep from one spot (for example during `learn_room`) adds a view every 6°. Images taken while the head moves fast are blurry and give fewer features, so pausing at each stop helps.

To export the 2D grid for other tools:

```bash
ros2 run nav2_map_server map_saver_cli -t /alfie/nav/map -f ~/alfie_maps/home \
  --ros-args -r /tf:=/alfie/tf -r /tf_static:=/alfie/tf_static
```

## Letting Alfie map on his own

`explore` needs alfie_nav in **mapping** mode. It has two modes. Like every
TF user here it needs the `/alfie/tf` remaps:

```bash
ros2 launch alfie_nav nav.launch.py map:=home                     # mapping + Nav2
ros2 run alfie_nav explore --ros-args -p mode:=look_around \
  -r /tf:=/alfie/tf -r /tf_static:=/alfie/tf_static               # "map this room"
ros2 run alfie_nav explore --ros-args \
  -r /tf:=/alfie/tf -r /tf_static:=/alfie/tf_static               # explore
```

- **`look_around`** ("map this room") does not drive. The head sweeps all the way around twice, holding still at every 45° stop:
  - level, for walls and furniture, and the visual features RTAB-Map localizes with;
  - pitched 0.35 rad down, for the floor within about 1 m, which a level gaze misses.

  It has 18 stops and takes about 40 s. Each stop at a new heading adds a view, because RTAB-Map tracks `view_footprint`.
- **`explore`** looks around, then repeats a cycle:
  1. Pick the best reachable frontier in `/alfie/nav/map`. A frontier is free space bordering unknown space. Frontiers are scored by size against path length, must have 0.25 m clearance from obstacles, and must be at least 0.4 m wide. The map's no-go zones (`-p map:=<name>`, default `home`) count as walls: no goal in or within 0.25 m of one, no path through one, and a zone drawn while it runs is picked up at the next goal.
  2. Drive there with Nav2, with the head down along the path.
  3. Look around.

  After every look-around the level views go to alfie_room (`/capture`, then
  `/classify`, `room_url` http://localhost:8182). A confident room (0.1 ahead
  of the runner-up) becomes a place on the map (`src: explore`), so rooms
  taught once by name get labeled wherever explore finds them. `-p label_rooms:=false`
  turns it off; without alfie_room it just warns.

  It stops when no frontier is left, after `max_minutes` (20), after `max_goals` (40), or after `max_failures` (4) failed goals in a row. Then it drives back to the start (`return_home`), which also closes RTAB-Map's loop. A goal is never retried, whether it succeeded or failed; one still running after `goal_timeout_s` (120) is cancelled and counts as failed.

Supervise the first runs:
- VR, the joystick and GR00T outrank Nav2 in the mux. Taking the controls stalls the goal, which then fails and is skipped.
- Ctrl+C (or SIGTERM) cancels the goal and stops. So does the e-stop (`/alfie/estop_state`).
- Drop-offs are only partly covered (see "Safety"): block stairs or a step off with a no-go zone before he gets there. A zone can only be drawn on floor that is already on the map, so drive past the step by hand first.

Progress is published on `/alfie/nav/explore/status`, and the current target on `/alfie/nav/explore/goal`.

## Navigating

Send a goal in the `map` frame to `/alfie/nav/goal_pose` (Foxglove "Publish pose"). You can also use the `/alfie/nav/navigate_to_pose` action:

```bash
ros2 action send_goal /alfie/nav/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

Alfie sees only where the head points, and nvblox forgets what he saw about
40 s later (see "Known limits"), so he drives the way he looks:

- **Turn, look, then drive.** With a new goal (when the path leads off more
  than 0.6 rad) the base turns in place to face the path, then follows it
  forward (`RegulatedPurePursuitController`: toward the point 0.4 m ahead on
  the plan). Sharp corners are turned in place too. At the goal it turns in
  place to the goal's heading.
- **Forward only.** No strafing, no reversing. Up to 0.25 m/s, slower in tight
  bends and over the last 0.5 m, and 0.6 rad/s for turns in place.
  Only Nav2's backup recovery reverses (0.15 m at 0.08 m/s; the velocity
  smoother caps reverse at 0.10 m/s), after the head has looked behind.
- **The head leads** (`nav_head`). Standing or turning, it looks along the
  path, as far round as the neck goes, so it is on the new direction before
  the base is: level before he first drives, and still 23° down in a pause of
  under 8 s after driving, so he drives on without waiting for the head.
  Driving, it looks where the base moves, 23° down (the floor shows from 0.5 m
  ahead), with a level glance of 0.8 s every 4 s.
- **The guard checks the live depth** before any translation passes (see
  "Safety"). So setting off takes about a second after the turn: the head tips
  down, two frames show the floor ahead, then he goes.
- **He keeps to the plan.** He does not bend round something that is not in it: he stops (the costmap says the next second would touch it, or the guard sees it), and a new plan goes round it. If there is none within 3 s (`failure_tolerance`), the recoveries start.
- **The path is kept until something blocks it.** A goal is planned once and replanned only when an obstacle lands on the path (checked every second) or the goal changes (`behavior_trees/`). Replanned every second, the planner flipped between two routes of nearly equal length round the furniture, and he turned back and forth until the progress checker gave up. Within 0.25 m of the goal (`goal_reached_tol`) the path is kept even if it is blocked, unless the controller fails on it: beside furniture the plan's end shifts a few centimetres with every replan, and he turned back and forth at the goal. Waypoints (navigate_through_poses) still replan every 3 s.
- **Giving up.** Nav2 ends an attempt when he has neither moved 0.3 m nor turned 0.5 rad in 15 s (`PoseProgressChecker`), then tries its recoveries. Until 2026-12-15 only distance counted, and over half of those aborts came in the middle of a turn.
- **Recoveries**, in turn: back up 0.15 m, clear both costmaps, wait 3 s (the head looks again along the path). Backing up is first because the controller only drives forward: nose-in to furniture he needs room to turn. There is no Spin: the stock one turns 90° left whichever side the path is on (`behavior_trees/`, see the comment in each).
- VR, joystick and GR00T all outrank `nav` in the mux. Taking the controls stops Nav2 driving, and the mux's e-stop gate applies as usual.

Until 2026-12-16 the controller was MPPI, behind a rotation shim. From a
standstill near furniture, and within 0.5 m of the goal, it often chose to
stay where it was until the backup recovery moved him: 13 stalls in half an
hour of goals, 258 s. Replayed in simulation (the recorded costmaps and plans,
the real controller_server), MPPI reached 11 of 27 goals, pure pursuit all 27.

Until 2026-12-12 MPPI ran the Omni model: it strafed and reversed at up to
0.10 m/s toward wherever the path led, with the head (limited to ±0.8 rad)
unable to follow, and over 8 goals the recoveries ran 12 backups and 15 spins.

To cancel, cancel the action, or drive with VR or the joystick (the mux takes over immediately).

### Rooms and no-go zones

Both are outlines on the map, drawn in the Foxglove **Map Editor** panel
(alfie_foxglove_extension README): corner by corner or as a box, named, saved
with the Save button.

- **Rooms** (`rooms.py`) are kept in `~/alfie_maps/<map>.rooms.json`. Nobody
  has to teach them. Names errands use as words (`all`, `everything`,
  `start`, `previous`, `pointed`) are refused.
- **Where he stops in a room** (`arrive`), worked out when he is sent:
  - At the spot set in the panel, if there is one, and nowhere else (unless a
    no-go zone covers it).
  - Otherwise a step inside: about 1 m (0.7-1.6 m) in from where his way there
    enters the outline, facing on into the room. The way is searched on the
    planning map with the costs Nav2's planner uses. If that place is taken, or
    the room is too shallow for it, open floor near the middle (`pick_spots`).
    In the room already, he stays where he is.
  - Looking for someone: the step inside first, even with a spot set, then the
    spot, then open floor further in, at least 1.2 m apart.

  Every place but a set spot is 0.35 m clear of walls and furniture (0.22 m if
  there is nothing better), outside the no-go zones and on floor connected to
  where he is.
- **Stuck on the way** (`progress.py`): a drive is given up when the path left
  has not become 0.25 m shorter for 60 s, however long it has taken so far. If
  he is inside the room by then, he has arrived and stays there. This goes for
  the agent's drives and for **Go** in the panel, not for goals sent from
  elsewhere (the 3D panel, RViz): those end when Nav2's retries do.
- The agent has rooms and taught places as one list (`MappedPlaces`): "go to
  the kitchen", patrols, "is Gracie in the kitchen", where things and people
  were last seen, and "which room are we in?" all go by the outlines. A point
  up to 0.5 m outside one (in a doorway) still counts as in it. Call a room
  what you say when you talk to him. A room wins over a taught place of the
  same name.
- **Several names**: type them with commas ("family room, living room, den").
  Asking for any of them means that room; the first is the one he says, and
  the one patrols, sightings and "where am I" use, so the room is visited and
  listed once. The file keeps the others under `also`. No two rooms may share
  a name.
- **No-go zones** are the keepout polygons (see "Safety"), so one drawn in the
  panel and one made by voice are the same thing.
- **After a map rebuild** the outlines may be off. Each file keeps a summary of
  the grid it was drawn on; if the new one doesn't match, the rooms are not
  used and the zones stay in force where they were. The panel says so. Check
  them and save again.

### Named places and errands

Places are names on the map ("kitchen", "the couch"), kept next to the map in
`~/alfie_maps/<map>.places.json` (`alfie_nav/places.py`), with where each known
person or dog was last seen. The agent fills them in: teaching a room
(`learn_room`) or recognizing one while localized records the spot, and
"remember this spot as ..." marks any other. Its errands (alfie_agent README,
"Errands") then drive there: "go to the kitchen", "go tell Dani dinner is
ready", "go see if Gracie is in the kitchen".

Things (keys, phone, remote, ...) are kept the same way in
`~/alfie_maps/<map>.objects.json` (`alfie_nav/objects.py`): up to 4 recent
spots per kind with height and nearest place, written by alfie_senses'
objects_node and read by the agent's `where_is` and `find_object`. Spoken
names map onto the stored ones ("car keys" -> keys, "the tv remote" -> remote).

### Does he know where he is? (localizer)

`localizer` (in `nav_helpers`, localization mode only) checks his position with
alfie_room's help. RTAB-Map is exact, but looks for him near where it thinks he
is. The room camera tells roughly where a picture was taken, anywhere on the
map, from the views the map was built from (alfie_room README, "Where on the
map"). So the camera says where to look and RTAB-Map settles it.

- **When**: at every start, after he has been carried (the gyro feels him turn
  or tilt over 0.1 rad/s for a second with the wheels still, then 2 s of rest),
  and when asked: `ros2 service call /alfie/nav/localize std_srvs/srv/Trigger`,
  or **Check position** in the Map Editor.
- **One look** first. If it fits the pose he has, that is all; nothing moves.
- **Otherwise he looks all the way round** (head only, never the base). If the
  views put him where he thought, fine. If elsewhere, RTAB-Map is started
  there and he keeps looking until it has matched something nearby.
- The answer is on `/alfie/nav/localization` (latched JSON `{"state", "by",
  "why", "room", "pose"}`; states `starting`, `moved`, `checking`, `looking`,
  `ok`, `lost`, and `off` in mapping mode). Until it is `ok` the agent
  starts no errand that needs the map, and the Map Editor's Go is refused.
  Picked up on the way somewhere, his goal is cancelled. When `lost`, an
  RTAB-Map loop closure (or a match near where the camera put him) has him
  check again, at most every 10 s.
- It waits while a GR00T task or a Nav2 goal runs or the e-stop is on.

Measured 2026-12-15 by locating views of the map of 2026-12-07 on the one of
2026-12-11: a look-round of 8 views was within 1 m and 25° 76 % of the time and
within 2 m 98 %. A single look accepts the right pose 70 % of the time, a wrong
place 2 % and a wrong heading 6 %. Not measured: being carried for real (the
threshold comes from recordings of him standing and working with his arms).

### After carrying him

The localizer handles this; what follows is what RTAB-Map does by itself.

Carried, the wheels do not turn: odometry says he never moved, so the map keeps
him where he was picked up until RTAB-Map recognizes the new place.

- It checks one view a second and takes the new place only after two matches
  that agree (the first logs "Localization was good, but waiting for another
  one"). Standing still with a fixed gaze it tries the same view over and
  over: 2026-12-12, the same candidate failed with 0 inliers every second
  until the head moved.
- A look-around gives it views all round, without driving: 12 matches in 41 s
  (2026-12-12).

  ```bash
  ros2 run alfie_nav explore --ros-args -p mode:=look_around -p label_rooms:=false \
    -r /tf:=/alfie/tf -r /tf_static:=/alfie/tf_static
  ```
- The guard logs the jump when it happens, a line like
  `localization: RTAB-Map moved Alfie 5.82 m, 3 deg on the map, to (0.44, 0.03, -2 deg)`.
  A jump with nobody having carried him is a wrong match, or odometry that
  slipped.
- `alfie restart nav` leaves him without a map position for about 35 s while
  RTAB-Map loads. The guard then puts him back where he stood when nav stopped
  (`~/alfie_maps/<map>.pose.json`, localization mode only): the pose RTAB-Map
  keeps itself is of `view_footprint`, so with the head turned another way than
  at shutdown it turned the whole map by the difference (60 deg, 2026-12-14).
  The log says `localization: back where he stood when nav stopped`. A move
  made while nav was down (the idle body turn facing a talker, a push) is added
  from odometry, which the file also keeps (same boot, under 1.5 m; the log
  says `he moved ... while nav was down`). Carried while nav was down, the
  wheels see nothing: the localizer's check at the start finds that out.

## Visualizing (Foxglove)

| What | Topic | Frame |
|---|---|---|
| 2D map (RTAB-Map) | `/alfie/nav/map` | map |
| 2D map the planner uses (cleaned, see "Map editor") | `/alfie/nav/map_planning` | map |
| 3D map, colored points | `/alfie/nav/cloud_map` | map |
| 3D map, obstacles only | `/alfie/nav/cloud_obstacles` | map |
| Trajectory / graph | `/alfie/nav/mapPath`, `/alfie/nav/mapGraph` | map |
| Costmaps | `/alfie/nav/{local,global}_costmap/costmap` | odom / map |
| Plan | `/alfie/nav/plan` | map |
| Live depth points (filtered: what the map is given) | `/alfie/depth/points` | camera |

Set the 3D panel's display frame to `map`.

`cloud_map` is the whole map, re-sent on every map update (about 1 Hz). On a big map, subscribe only while you look at it.

## Safety: no-go zones, drop-offs, blocked ways

`guard` (in `nav_helpers`) does these, besides the localization log and the
pose restore of "After carrying him":

- **No-go zones**: polygons in `~/alfie_maps/<map>.keepout.json`
  (`keepout.py`), published as the mask for Nav2's KeepoutFilter on both
  costmaps (`keepout_mask`, `costmap_filter_info`, latched; re-read at 1 Hz).
  Draw them in the Map Editor panel (see "Rooms and no-go zones"), or in
  Foxglove's 3D panel with "Publish point" (corners in order), then
  `ros2 service call /alfie/nav/keepout/save std_srvs/srv/Trigger`
  (`keepout/undo` drops the corners). The agent adds them too: "don't go past
  here" (`keep_out`) / "you can go there again" (`allow_again`).
- **Drop-offs** (`drops.py`): depth points more than 0.35 m below the floor,
  0.3-1.6 m away, at least 6 per 10 cm cell, seen in 3 frames within 2 s, are
  drops. They are published on `drops` (an obstacle source in both costmaps,
  remembered 10 s) and gate the velocity.
- **Look before driving** (`lookahead.py`): every depth frame (7.5 Hz) is kept
  for 2.5 s as where the camera looked and which 5 cm cells held something
  0.10-1.25 m tall within 1.5 m. A translation passes only if
  - a steady frame (camera turning under 1 rad/s) in the last 0.8 s looked
    within 40° of the direction of travel,
  - two such frames in the last 2.5 s were pitched at least 0.2 rad down, so
    the floor ahead was in the image,
  - and the strip the base sweeps (0.36 m wide) is empty. With something in
    it the speed allowed is (distance - 0.10 m) per second: he slows from
    0.35 m and stops 0.10 m short.

  `/alfie/nav/path_check` says `clear`, `not looking`, `not looked down`,
  `no depth`, `no odometry` or `obstacle 0.42 m ahead, on the left` (`behind` when he backs
  up; no side when it is in the middle), and the guard logs each change. While
  the agent has the head (`head_yield`, follow-me) nothing is asked of where
  it looks; what the frames show still stops him. `look_enabled:=false` turns
  the check off. Checked on the robot 2026-12-12 with the base held by the mux:
  head level, forward was refused; head down, forward passed and reverse and
  strafe were refused; head turned back and down, reverse passed. It costs
  6 ms a frame.
- **Velocity gate**: Nav2's smoothed velocity (`cmd_vel_smoothed`) goes
  through the guard to `/alfie/cmd/base/nav`. Translation toward a drop within
  0.8 m (and 60° of the direction of travel) is zeroed; one the look-ahead
  does not clear is slowed or stopped together with its turn, so a held arc
  stays an arc and does not become a turn on the spot. Turning in place always
  passes. If the guard dies Nav2 can't drive.
- **E-stop**: when the mux's e-stop latches (`/alfie/estop_state`) every Nav2
  goal is cancelled, and so is one that starts driving while it is latched,
  so Nav2 does not drive on the moment the latch clears. Meanwhile the guard
  passes only zero.

A goal that fails (a closed door, a blocked hallway) is reported by the agent
as "the way was blocked, maybe a closed door, or I got stuck", unless he is in
the room he was sent to (see "Rooms and no-go zones").

One step (0.15-0.18 m) is not caught: the 0.35 m threshold is two stair steps.
It cannot simply be lowered. Re-measured 2026-12-07 on the full-resolution
calibration (dark glossy floor, evening light): the floor reads about 6 cm low
with the head down and a patch of it moves 2-4 cm between frames, so at 0.15 m
flat floor produced 69 false drop cells in 74 s, at 0.20 m 14, at 0.35 m none
(details at `DROP_Z` in `drops.py`). No-go zones are the real protection at a
step or at stairs, and they only bind Nav2: VR, joystick and GR00T driving
ignore them.

## Map editor: the planning map

RTAB-Map's grid holds stereo specks (about 130 single occupied cells in `home`,
each inflated into a 0.3 m blob that narrows passages) and furniture that
moves. `map_filter` (in `nav_helpers`; `map_filter_node.py`, logic in
`mapedit.py`) republishes it for the planner as `/alfie/nav/map_planning`
(latched), with two changes:

1. **Speck filter**: occupied 8-connected blobs of at most `speck_max_cells`
   cells become free (0 = off; `home`: 1 removes 130 cells, 3 removes 250 in
   183 blobs).
2. **Hand edits**, drawn in the Foxglove **Map Editor** panel, which override
   everything, later over earlier: **free** (erase), **wall** (100, lethal),
   **soft** (`soft_value`, 70: furniture, a cost the planner avoids when there
   is room) and **raw** (RTAB-Map's own value, speck filter undone: keep a real
   chair leg, or un-edit).

The edits live in `~/alfie_maps/<map>.mapedits.json` (written atomically, with
the speck size), as rectangles and brush strokes in map-frame metres; the
database is never touched, and they go on again whenever RTAB-Map republishes.
The file also records the grid they were drawn on: a grid that moved or resized
gets a warning (in the log and the panel) and the edits stay at their map
coordinates; a grid whose walls no longer match (under 60 % of the saved wall
blocks, i.e. the map was rebuilt) gets the speck filter only until the edits
are saved again. Localization is visual, so none of this affects it, and the
local costmap (depth only) ignores it: it only steers global planning.

Soft cells need the global costmap's static layer to read costs, not just
lethal/free. These are costmap parameters, beside `track_unknown_space`, not
under `static_layer`:

```yaml
/alfie/nav/global_costmap/global_costmap:
  ros__parameters:
    trinary_costmap: false          # value v < 100 -> cost v/100*254 (default true: all free)
    lethal_cost_threshold: 100      # the default: only 100 is lethal
    static_layer:
      map_topic: /alfie/nav/map_planning
```

With those, free 0 -> 0, soft 70 -> 177, wall 100 -> 254 (lethal), unknown -1
-> NO_INFORMATION as before. RTAB-Map writes only 0, 100 and -1, so nothing
else changes. Inflation only spreads from lethal cells, so a soft cell is a
cost of its own: NavFn plans through it at 50 + 0.8 * 177 = 192 per cell
against 50 for free floor, about a 4x detour. The keepout filter is unaffected.

The panel talks to the node over the Foxglove bridge (no HTTP), in the node's
namespace: `map_editor/state` (std_msgs/String JSON, latched: edits, speck
size, soft value, rev, grid, warnings, and `areas`: the rooms and no-go zones
with their revs), `map_editor/request` (std_msgs/String JSON, `{"id",
"action", ...}`), `map_editor/reply` (`{"id", "ok", "error"?, "rev"?,
"goal"?}`) and `map_editor/pose` (PoseStamped, map -> base_footprint at 2 Hz,
only while subscribed). The actions:

| `action` | Does |
|---|---|
| `save` | the edits and speck size (`edits`, `speck_max_cells`, `base_rev`; a stale `base_rev` is refused) |
| `save_areas` | all rooms and no-go zones at once (`rooms`, `zones`, `rooms_rev`, `zones_rev`) |
| `go` | a Nav2 goal in the room (`room`), on `goal_pose`. Cancelled when he stops getting closer; if he is not in the room then, `areas.warnings` says so |
| `stop` | every Nav2 goal cancelled |
| `localize` | the localizer checks where he is |

Idle the node stats the edits, rooms and no-go zone files once a second (a hand
edit, or a zone the agent added, is picked up) and does nothing else.
Parameters: `map`, `map_dir`, `speck_max_cells` (until the file sets it;
default 0), `soft_value` (70), `occupied_threshold` (50), `pose_rate_hz` (2).
`ros2 run alfie_nav map_filter --ros-args -r __ns:=/alfie/nav -r
/tf:=/alfie/tf -r /tf_static:=/alfie/tf_static` runs it on its own, without
the localizer: then `localize` is refused and `go` does not wait for a
position check.

## Parameters

- **`config/rtabmap.yaml`** (sensor topics are in the launch)
  - The grid is built from the depth image at 5 cm cells, out to 2 m.
  - Points below 0.10 m count as floor. This matches nvblox's slice floor and absorbs stereo floor error.
  - Obstacles count up to 1.3 m.
  - Every view that saw a cell of the 2D map votes on it: "obstacle" weighs 0.85, "free" 0.71 (`GridGlobal/ProbHit` 0.7, `ProbMiss` 0.33). At RTAB-Map's defaults (0.7 / 0.4) one obstacle outweighed two free views, and wrong stereo depth filled the open floor: in the house map of 2026-12-11, two thirds of the occupied cells had been seen free more often than occupied. Assembled again with these values, the same views give 7700 occupied cells instead of 14300, the walls stay, and the floor that is connected and 0.25 m clear of obstacles grows from 32 to 46 m². The table of settings tried is in the file.
  - The 2D grid is built from the views at every start. RTAB-Map saves its grid on exit and would take it back unchanged, so the launch drops the saved one first (`forget_grid` in `launch/nav.launch.py`). A change to the voting therefore reaches a map that is already recorded, at the next `alfie restart nav`.
  - Odometry comes from TF, with `odom_tf_angular_variance` raised because mecanum wheels slip in yaw.
  - In localization mode the launch sets `Rtabmap/LoopThr` 0.05 (default 0.11) and `Vis/MinInliers` 20 (12 in the file), so the best candidate is checked at every update and wrong ones are kept out (relocalizing after being carried or restarted elsewhere).
- **`config/nav2.yaml`**
  - Nav2 Jazzy, starting from the `nav2_bringup` defaults.
  - Footprint is 0.26 × 0.29 m, from the URDF chassis, wheels and tucked shoulders. Arms reaching forward are not covered.
  - Both costmaps take nvblox's ESDF slice through `nvblox::nav2::NvbloxCostmapLayer`. The global costmap adds RTAB-Map's map through the static layer.
  - Each nvblox layer is told its costmap's frame (`nav2_costmap_global_frame`: `odom` local, `map` global). The layer does not read it from the costmap. Left at its default (`odom`) in the global costmap, the obstacles were drawn as if `map` and `odom` were one frame: right only while Alfie was started where the map began (2026-12-12).
  - Both costmaps add `drop_layer` (the guard's `drops`) and the `keepout_filter`.
  - The controller is `RegulatedPurePursuitController` (forward only); see "Navigating". The velocity smoother allows no sideways motion and 0.10 m/s in reverse, for the backup recovery.

## Cost (measured 2026-12-05, idle)

| | RAM | CPU |
|---|---|---|
| rtabmap | 310 MB | ~0.2 core |
| Nav2 (7 servers + lifecycle manager) | ~500 MB | ~0.15 core |

## Known limits

- **One forward camera, and a short memory.** nvblox keeps 5 m around Alfie, but its map decays: a spot is forgotten about 40 s after it was last seen (measured 2026-12-12: a look behind put 2055 lethal cells in the local costmap, all there after 28 s, none after 43 s). The local costmap has no other source, so to the controller everything he has not looked at lately is free; only the planner also has RTAB-Map's saved map. That is why the base only moves where the camera points.
- **The head must look where the base goes.** The guard enforces it for Nav2: no translation along a direction the camera has not just looked at. If a source above `nav` in the mux holds the head elsewhere (GR00T, VR, a Foxglove tool panel), Nav2 turns but does not drive. The agent ranks below `nav`; it gets the head only through `head_yield` (follow-me), and then nothing is asked of where the head looks.
- **Low things close in.** With the head down the floor shows from 0.5 m ahead of the base. Something under 0.10 m tall, or thinner than about 3 pixels (a chair leg), is not seen by the depth at all.
- **Head pitch alone adds nothing.** Only the heading counts. Looking up or down from the same heading does not trigger a new view, and looking within about 17° of straight up or down holds the last heading.
- **Odometry.** The bringup fuses the wheels with the BNO085 gyro by default (`use_ekf`, alfie_bringup README "Odometry"): yaw from the gyro, distance from the wheels (calibrated to about 1-2 %; strafing not measured). RTAB-Map corrects the remaining drift visually between nodes and at loop closures.
- **Dark parts of the view are not seen.** Where the image is nearly black (a dark floor in a room lit by monitors, under a desk at night) the stereo network invents surfaces. The depth filter keeps only depth that a second network, ESS, confirms ([alfie_depth README](../alfie_depth/README.md), "depth_filter"), and in the dark ESS is mostly empty, so nvblox and the costmaps get little from those parts: neither phantom obstacles nor real ones. Light the room to navigate.
- **Stereo range.** nvblox maps depth out to 2.5 m (alfie_depth README, "nvblox"), RTAB-Map's 2D grid out to 2 m, its visual features out to 4 m; the look-ahead checks 1.5 m. Featureless walls give little depth or visual matching, and long bare corridors can fail to localize.
