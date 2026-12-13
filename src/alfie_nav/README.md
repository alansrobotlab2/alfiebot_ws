# alfie_nav

Map building, localization and autonomous driving for Alfie.

- **RTAB-Map** does visual SLAM on the ESS stereo depth. It uses the left image and depth from `alfie_depth`, plus wheel odometry. It builds a persistent, loop-closed map and publishes `map -> odom`.
- **Nav2** plans on that map. It avoids live obstacles from nvblox and drives the mecanum base through the command mux.

```
bringup     cameras, odom -> base_footprint (wheels), robot TF, command mux
alfie_depth ESS depth, nvblox  -> /alfie/depth/{depth, left/image_resize, nvblox_node/static_map_slice}
alfie_nav   rtabmap            -> map -> odom TF, /alfie/nav/map (2D), cloud_map + octomap_* (3D)
            Nav2               -> /alfie/cmd/base/nav (mux source "nav", priority 40)
```

## Running it

Start the bringup and the depth pipeline first, then the nav launch:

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

The bringup starts this in `localization` mode by default (`launch_nav:=true`,
map `nav_map`, default `home`). Without `~/alfie_maps/<map>.db` it logs one line
and starts nothing, so it comes up by itself once the first map exists. To
build or extend a map, run the bringup with `launch_nav:=false` and start the
mapping launch by hand.

**Processes.** Nav2's servers share one `component_container_isolated`
(`nav2_container`), except `controller_server`: loaded into the shared
container, MPPI segfaults while it creates its critics, so it runs alone.
`guard`, `nav_head` and `view_frame` share one Python process (`nav_helpers`)
with one TF buffer; with `use_nav2:=false` only `view_frame` runs. Measured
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
- **`fresh:=true`** deletes the map first.

## Building a map

1. Turn the lights on. The depth filter drops what it cannot trust in dark parts of the image, so a dark floor stays unknown in the map instead of free.
2. Launch with `use_nav2:=false`. Drive slowly (under 0.2 m/s, turn gently) with VR or the joystick, head level and looking forward.
3. Cover each room from a few positions. Come back through places you have already mapped, so RTAB-Map can close loops. End the drive where it started, facing the same way: a far end that is never driven back from stays tied to the start only by odometry, and nothing corrects it.
4. Watch `/alfie/nav/info` in Foxglove, or the `rtabmap` log for "loop closure". Each closure snaps the accumulated drift out.
5. Stop the launch. The database is saved when it exits.

RTAB-Map adds a view every 10 cm of travel or 6° of turn. It tracks `view_footprint` (published by `view_frame`), which is the camera's heading flattened onto the floor. Turning the head therefore counts as turning: a head sweep from one spot (for example during `learn_room`) adds a view every 6°. Images taken while the head moves fast are blurry and give fewer features, so pausing at each stop helps.

To export the 2D grid for other tools:

```bash
ros2 run nav2_map_server map_saver_cli -t /alfie/nav/map -f ~/alfie_maps/home \
  --ros-args -r /tf:=/alfie/tf -r /tf_static:=/alfie/tf_static
```

## Letting Alfie map on his own

`explore` needs alfie_nav in **mapping** mode. It has two modes:

```bash
ros2 launch alfie_nav nav.launch.py map:=home                     # mapping + Nav2
ros2 run alfie_nav explore --ros-args -p mode:=look_around        # "map this room"
ros2 run alfie_nav explore                                        # explore
```

- **`look_around`** ("map this room") does not drive. The head sweeps all the way around twice, holding still at every 45° stop:
  - level, for walls and furniture, and the visual features RTAB-Map localizes with;
  - pitched 0.35 rad down, for the floor within about 1 m, which a level gaze misses.

  It has 17 stops and takes about 40 s. Each stop adds a view, because RTAB-Map tracks `view_footprint`.
- **`explore`** looks around, then repeats a cycle:
  1. Pick the best reachable frontier in `/alfie/nav/map`. A frontier is free space bordering unknown space. Frontiers are scored by size against path length, must have 0.25 m clearance from obstacles, and must be at least 0.4 m wide. The map's no-go zones (`-p map:=<name>`, default `home`) count as walls: no goal in or within 0.25 m of one, no path through one, and a zone drawn while it runs is picked up at the next goal.
  2. Drive there with Nav2, with the head down along the path.
  3. Look around.

  After every look-around the level views go to alfie_room (`/capture`, then
  `/classify`, `room_url` http://localhost:8182). A confident room (0.1 ahead
  of the runner-up) becomes a place on the map (`src: explore`), so rooms
  taught once by name get labeled wherever explore finds them. `label_rooms:=false`
  turns it off; without alfie_room it just warns.

  It stops when no frontier is left, after `max_minutes` (20), after `max_goals` (40), or after `max_failures` (4) failed goals in a row. Then it drives back to the start, which also closes RTAB-Map's loop. A goal is never retried, whether it succeeded or failed.

Supervise the first runs:
- VR, the joystick and GR00T outrank Nav2 in the mux. Taking the controls stalls the goal, which then fails and is skipped.
- Ctrl+C (or SIGTERM) cancels the goal and stops.
- Drop-offs are only partly covered (see "Safety"): block stairs or a step off with a no-go zone before he gets there. A zone can only be drawn on floor that is already on the map, so drive past the step by hand first.

Progress is published on `/alfie/nav/explore/status`, and the current target on `/alfie/nav/explore/goal`.

## Navigating

Send a goal in the `map` frame to `/alfie/nav/goal_pose` (Foxglove "Publish pose"). You can also use the `/alfie/nav/navigate_to_pose` action:

```bash
ros2 action send_goal /alfie/nav/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

Speeds are kept low because Alfie sees only where the head points:

- 0.25 m/s forward, 0.10 m/s sideways or backwards, 0.8 rad/s.
- The MPPI controller (Omni model) prefers driving forward.
- VR, joystick and GR00T all outrank `nav` in the mux. Taking the controls stops Nav2 driving, and the mux's e-stop gate applies as usual.

To cancel, cancel the action, or drive with VR or the joystick (the mux takes over immediately).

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

## Visualizing (Foxglove)

| What | Topic | Frame |
|---|---|---|
| 2D map (RTAB-Map) | `/alfie/nav/map` | map |
| 3D map, colored points | `/alfie/nav/cloud_map` | map |
| 3D map, obstacles only | `/alfie/nav/cloud_obstacles` | map |
| Trajectory / graph | `/alfie/nav/mapPath`, `/alfie/nav/mapGraph` | map |
| Costmaps | `/alfie/nav/{local,global}_costmap/costmap` | odom / map |
| Plan | `/alfie/nav/plan` | map |
| Live depth points (filtered: what the map is given) | `/alfie/depth/points` | camera |

Set the 3D panel's display frame to `map`.

`cloud_map` is the whole map, re-sent on every map update (about 1 Hz). On a big map, subscribe only while you look at it.

## Safety: no-go zones, drop-offs, blocked ways

`guard` (started by nav.launch.py) does three things:

- **No-go zones**: polygons in `~/alfie_maps/<map>.keepout.json`
  (`keepout.py`), published as the mask for Nav2's KeepoutFilter on both
  costmaps (`keepout_mask`, `costmap_filter_info`, latched; re-read at 1 Hz).
  Draw one in Foxglove with "Publish point" (corners in order), then
  `ros2 service call /alfie/nav/keepout/save std_srvs/srv/Trigger`
  (`keepout/undo` drops the corners). The agent adds them too: "don't go past
  here" (`keep_out`) / "you can go there again" (`allow_again`).
- **Drop-offs** (`drops.py`): depth points more than 0.35 m below the floor,
  0.3-1.6 m away, at least 6 per 10 cm cell, seen in 3 frames within 2 s, are
  drops. They are published on `drops` (an obstacle source in both costmaps,
  remembered 10 s) and gate the velocity.
- **Velocity gate**: Nav2's smoothed velocity (`cmd_vel_smoothed`) goes
  through the guard to `/alfie/cmd/base/nav`. Translation toward a drop within
  0.8 m is zeroed; turning in place passes. If the guard dies Nav2 can't drive.

A goal that fails (a closed door, a blocked hallway) is reported by the agent
as "the way was blocked, maybe a closed door, or I got stuck", and errands try
the place's other spots.

One step (0.15-0.18 m) is not caught: the 0.35 m threshold is two stair steps.
It cannot simply be lowered. Re-measured 2026-12-07 on the full-resolution
calibration (dark glossy floor, evening light): the floor reads about 6 cm low
with the head down and a patch of it moves 2-4 cm between frames, so at 0.15 m
flat floor produced 69 false drop cells in 74 s, at 0.20 m 14, at 0.35 m none
(details at `DROP_Z` in `drops.py`). No-go zones are the real protection at a
step or at stairs, and they only bind Nav2: VR, joystick and GR00T driving
ignore them.

## Parameters

- **`config/rtabmap.yaml`** (sensor topics are in the launch)
  - The grid is built from the depth image at 5 cm cells, out to 2 m.
  - Points below 0.10 m count as floor. This matches nvblox's slice floor and absorbs stereo floor error.
  - Obstacles count up to 1.3 m.
  - Every view that saw a cell of the 2D map votes on it: "obstacle" weighs 0.85, "free" 0.71 (`GridGlobal/ProbHit` 0.7, `ProbMiss` 0.33). At RTAB-Map's defaults (0.7 / 0.4) one obstacle outweighed two free views, and wrong stereo depth filled the open floor: in the house map of 2026-12-11, two thirds of the occupied cells had been seen free more often than occupied. Assembled again with these values, the same views give 7700 occupied cells instead of 14300, the walls stay, and the floor that is connected and 0.25 m clear of obstacles grows from 32 to 46 m². The table of settings tried is in the file.
  - The 2D grid is built from the views at every start. RTAB-Map saves its grid on exit and would take it back unchanged, so the launch drops the saved one first (`forget_grid` in `launch/nav.launch.py`). A change to the voting therefore reaches a map that is already recorded, at the next `alfie restart nav`.
  - Odometry comes from TF, with `odom_tf_angular_variance` raised because mecanum wheels slip in yaw.
- **`config/nav2.yaml`**
  - Nav2 Jazzy, starting from the `nav2_bringup` defaults.
  - Footprint is 0.26 × 0.29 m, from the URDF chassis, wheels and tucked shoulders. Arms reaching forward are not covered.
  - Both costmaps take nvblox's ESDF slice through `nvblox::nav2::NvbloxCostmapLayer`. The global costmap adds RTAB-Map's map through the static layer.
  - Each nvblox layer is told its costmap's frame (`nav2_costmap_global_frame`: `odom` local, `map` global). The layer does not read it from the costmap. Left at its default (`odom`) in the global costmap, the obstacles were drawn as if `map` and `odom` were one frame: right only while Alfie was started where the map began (2026-12-12).
  - Both costmaps add `drop_layer` (the guard's `drops`) and the `keepout_filter`.

## Cost (measured 2026-12-05, idle)

| | RAM | CPU |
|---|---|---|
| rtabmap | 310 MB | ~0.2 core |
| Nav2 (7 servers + lifecycle manager) | ~500 MB | ~0.15 core |

## Known limits

- **One forward camera.** Obstacles behind or beside Alfie are only known from earlier views (nvblox keeps 5 m around him). Behaviors that reverse (backup) rely on that memory.
- **The head must look ahead while driving.** Other nodes (idle behavior, room sweeps) can steer the head away. The map stays correct because the TF follows the head, but the robot is blind ahead.
- **Head pitch alone adds nothing.** Only the heading counts. Looking up or down from the same heading does not trigger a new view, and looking within about 17° of straight up or down holds the last heading.
- **Odometry.** The bringup fuses the wheels with the BNO085 gyro by default (`use_ekf`, alfie_bringup README "Odometry"): yaw from the gyro, distance from the wheels (calibrated to about 1-2 %; strafing not measured). RTAB-Map corrects the remaining drift visually between nodes and at loop closures.
- **Dark parts of the view are not seen.** Where the image is nearly black (a dark floor in a room lit by monitors, under a desk at night) the stereo network invents surfaces. The depth filter drops depth there unless the two eyes confirm it (alfie_depth `depth_filter`, dark filter), so nvblox and the costmaps get nothing from those parts: neither phantom obstacles nor real ones. Light the room to navigate.
- **Stereo range.** Depth is trusted to 3 m. Featureless walls give little depth or visual matching, and long bare corridors can fail to localize.
