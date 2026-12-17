# alfie_depth

Stereo depth and the obstacle map from Alfie's head cameras. The pipeline takes
the two full-resolution eyes from the camera node, runs a stereo network on the
GPU (C-Fast-FoundationStereo, checked pixel by pixel against Isaac ROS ESS by
default; either alone as an option), cleans the depth up, and feeds it to
nvblox, which builds a 3D reconstruction in `odom` and the 2D slice Nav2 avoids
obstacles with. Everything it publishes is under
`/alfie/depth`. alfie_nav (RTAB-Map, Nav2, the guard), alfie_senses, alfie_room,
the agent's navigation and `odom_check` read it; see "Who reads it".

The package also holds the headless stereo calibration that the depth is
computed from (`stereo_calibrate`), and the install scripts for Isaac ROS,
nvblox and the network models.

## Running it

It starts with bringup: the `depth` group (`bringup_depth.launch.py` in
alfie_bringup) runs the supervisor as the `alfie@depth` user service, and
`alfie_bringup.py` includes it unless `launch_depth:=false`. It layers on the
running bringup, which provides the camera streams, `odom -> base_footprint` and
the robot TF on `/alfie/tf`.

```bash
alfie restart depth                                    # the service (alfie_bringup README)
alfie logs depth

ros2 run alfie_depth depth                             # supervised; restarts after a crash or stall
ros2 run alfie_depth depth rate_hz:=4.0                # launch arguments pass through
ros2 launch alfie_depth depth.launch.py                # one run; ends if the container dies
ros2 launch alfie_depth depth.launch.py model:=fast_foundationstereo   # Fast-FS alone (no ESS gate)
ros2 launch alfie_depth depth.launch.py model:=ess     # the ESS network alone
ros2 launch alfie_depth depth.launch.py model:=ess stream:=wide       # 352x256 GR00T stream
ros2 launch alfie_depth depth.launch.py allow_uncalibrated:=true      # smoke test, NOT metric
```

Don't run a manual copy next to the service (`alfie stop depth` first).

Bringup gives the depth process the lowest GPU priority (`gpu_priority_env('fss')`,
a 1 ms timeslice; alfie_bringup `gpu_priority.py`): it takes what GR00T, TTS
and the LLM leave over. It also follows alfie_bringup's `gpu_mode` (see "Rate").

A start normally has depth in 10-20 s. nvblox_ros ships its CUDA kernels for
sm_75 only, so the driver compiles them for the Orin at load and caches them;
the container has its own cache (`~/.nv/ComputeCache_depth`, 2 GB) because the
shared one was full and evicted them. An uncached start (the first one, or after
a CUDA driver update) took 156 s on 2026-12-11.

## The pipeline

```
/alfie/stereo_camera/{left,right}_full/image_raw/compressed   (JPEG, 800x582, 30 fps)
  -> stereo_decode        pair by stamp, throttle to rate_hz, decode, calibrated CameraInfo
  -> rectify x2           Isaac ROS RectifyNode (GPU)
  -> per eye              format (rgb8) -> resize to the model size -> normalize
                          -> tensor -> planar -> reshape
  -> tensor_rt            the stereo network (TensorRT engine)
  -> dnn_stereo_decoder   disparity
  -> disparity_to_depth   depth_raw (32FC1, metres)
     (gated model, from the same resized pair: normalize ... -> light ESS -> depth_raw_ess)
  -> depth_filter         ESS gate or dark filter, edge, self, floor band   -> depth, points
                          + motion gate                                     -> depth_mapped
  -> nvblox               TSDF in odom -> ESDF slice, occupancy grid
```

`stereo_decode` and `depth_filter` are Python nodes in their own processes.
Everything from rectify to nvblox is a composable node in one container,
`/alfie/depth/depth_container` (`component_container_mt`).

**An image that two nodes of the container read needs a reader outside it.**
Isaac ROS 4.6 creates an image's read state at the first read, without a lock,
and two nodes reading at once free it under each other. Both networks take the
same resized pair, and on 2026-12-16 that segfaulted the container in the middle
of a drive (~20 s without depth). For a subscriber in another process the
publisher reads the image first, on its own, so `depth_filter` subscribes to
every shared image (`shared_images()` in the launch file, checked by
`test/test_launch.py`). A separate chain for ESS was tried instead and lost
more pairs (`shared_images()` has the numbers).

`stereo_decode` restamps the right eye with the left eye's stamp (the camera
node stamps each eye on its own GStreamer branch, ~1 ms apart) because Isaac ROS
syncs on exact stamps. It throttles here, not downstream, so decode, the network
and nvblox only work at `rate_hz` while the camera keeps running at 30 fps for
GR00T. Every output is stamped `stamp_offset_s` (0.03 s) earlier than the
camera's stamp: the camera stamps a frame late compared with the joint states,
and nvblox and RTAB-Map look up the camera pose at the depth stamp (see
`scripts/camera_lag.py`).

The resize to the model size does not keep the aspect ratio. ResizeNode scales
fx and fy separately, so the depth stays metric; the network sees a slightly
stretched image.

### Models

| `model:=` | Network | Model size | Streams | `rate_hz` | During GR00T (`groot_rate_hz`) |
|---|---|---|---|---|---|
| `fast_foundationstereo_gated` (default) | C-Fast-FoundationStereo, kept where ESS agrees (`depth_filter` "ESS gate") | 480x288, light ESS 480x288 | full | 5 | 0.1 |
| `fast_foundationstereo` | C-Fast-FoundationStereo, disparity only | 480x288 | full | 8 | 0.1 |
| `fast_foundationstereo_960` | the same at full size | 960x576 | full | 2 | 0.1 |
| `ess` | Isaac ROS ESS (`dnn_stereo_disparity` v4.1.0), disparity + confidence | 960x576 (full), light ESS 480x288 (wide) | full, wide | 10 | 0 (= `rate_hz`) |

`groot_rate_hz` only applies when `pause_during_groot` is off; by default depth
stops completely during a GR00T run (see "During GR00T runs").

Why Fast-FS over ESS, from the launch file's measurements on the same 30
recorded pairs (2026-12-11; per-pixel std over 30 frames at 1-1.5 / 1.5-2 /
2-3 m):

| | 1-1.5 m | 1.5-2 m | 2-3 m | Floor RMS | Time per pair |
|---|---|---|---|---|---|
| ESS 960x576 | 2.9 cm | 6.6 cm | 11.3 cm | 1.5 cm | |
| Fast-FS 480x288 | 1.4 cm | 2.1 cm | 6.4 cm | 0.3 cm | 61 ms (GPU to itself) |
| Fast-FS 960x576 | 0.7 cm | 1.3 cm | 6.7 cm | | 225 ms |

With ESS the floor came out rolled 5-6 degrees and 2-5 cm high in TF; with
Fast-FS within about 1.3 degrees and 2 cm. Fast-FS runs at about 6 Hz live
against ESS's 10. Fast-FS 960x576 failed on a far hallway at this source
resolution.

Fast-FS has no confidence output, so `threshold` (ESS confidence, 0.4) does
nothing for it, and in the dark it invents surfaces. The dark filter in
`depth_filter` covers part of that; the ESS gate does it better and replaces it.

Measured again 2026-12-16 (6 head poses, 30 pairs each, dusk with 40-63 % of
each image dark; current camera mode and calibration; the floor from TF as the
reference):

| | ESS 960x576 | Fast-FS 480x288 | Fast-FS 960x576 |
|---|---|---|---|
| Time per pair (GPU to itself) | 11 ms | 70 ms | 247 ms |
| GPU memory | 0.3 GB | 0.8 GB | 2.1 GB |
| Noise at 1-1.5 / 1.5-2 / 2-3 m | 2.4 / 4.8 / 6.3 cm | 0.9 / 1.9 / 2.3 cm | 1.0 / 2.9 / 3.4 cm |
| Floor height out to 2.5 m | -2 to -4 cm | -2 to -3 cm | -2 to -3 cm |
| Floor height at 2.5-5 m | -1 to -3 cm | -8 to -12 cm | far hallway collapsed |
| Open floor put in nvblox's obstacle slice, after filters | 0.01-0.24 % | 0.01-0.85 %; 21 % in the darkest view | 0.3-3.5 % |

In the darkest view (head down and to his left, at dark shelves) Fast-FS turned
the whole image into a surface about 75 cm above the floor, and the dark filter
did not catch it on the floor, which reflects enough light not to count as
dark. ESS left those pixels empty. The glossy floor in front of a lit doorway
measured 10-14 cm below the floor with every network: the reflection is matched
correctly, so no network fixes it (the guard's drop-off limit is 35 cm).

The gated model runs both and keeps a Fast-FS pixel only where ESS agrees
within 10 %. Which ESS, and whether to keep the dark filter, on those 6 views
(means; "real" is the share of real obstacle pixels kept):

| | Pixels kept | Real | Open floor in the obstacle slice (worst view) | ESS time per pair |
|---|---|---|---|---|
| Fast-FS + dark filter, no gate | 61.0 % | 61.7 % | 3.76 % (21.34 %) | |
| ESS 960x576 + dark filter | 45.3 % | 45.0 % | 0.04 % (0.11 %) | 9.7 ms |
| ESS 960x576 | 61.2 % | 51.4 % | 0.11 % (0.32 %) | 9.7 ms |
| light ESS + dark filter | 47.7 % | 50.8 % | 0.08 % (0.15 %) | 3.5 ms |
| **light ESS (default)** | 65.9 % | 61.3 % | 0.18 % (0.50 %) | 3.5 ms |

The dark filter on top of the gate only cost coverage: 16 % of all pixels were
ones ESS had confirmed, and Fast-FS at 960x576 agreed with 95 % of those. With
light ESS an agreement of 8 % instead of 10 % gave 0.13 % (worst 0.28 %) on the
floor for 57.2 % of the real obstacles.

Live on the same frames (2026-12-16 evening, 5 Hz), a strip of floor known to
be clear (0.5-2 m ahead, 0.6 m wide), judged by the guard's own rule
(alfie_nav `lookahead.obstacle_cells`):

| Head pose (pitch, yaw) | Frames with an obstacle there: Fast-FS + dark filter | gated | Pixels kept: Fast-FS + dark filter | gated |
|---|---|---|---|---|
| level, ahead | 0 of 273 | 0 | 73 % | 75 % |
| 15 down | 0 of 269 | 0 | 65 % | 83 % |
| 30 down | 0 of 414 | 0 | 54 % | 83 % |
| 20 down, 40 right | 0 of 283 | 0 | 66 % | 84 % |
| 20 down, 40 left (dim) | 3 of 421 | 0 | 55 % | 63 % |
| 35 down, 60 left (dark shelves) | 263 of 271 | 1 | 33 % | 12 % |

Fast-FS alone varies from run to run: counting any 20 pixels in the strip, it
had them in 0-11 % of frames 30 degrees down, 0-9 % in the dim view and 41-93 %
in the dark corner. By that count light ESS let 2 frames of 579 through in the
dim view (a patch of floor half a metre away read 8 % near), the 960x576 ESS
none of 561. In the dark corner the gate also drops real shelf edges and a bin
lid that ESS could not confirm (unknown to nvblox, not occupied). Not checked:
whether it hides a dark stairwell from the guard's drop-off check.

Dropping only what ESS contradicts does not work: in the dark corner ESS is
empty, not contradicting, and phantoms stayed in 79 % of the frames.

The rate: 12 minutes at 5 Hz with the rest of the stack up held 4.8 Hz, 145-153 ms
from the camera stamp (median; about 60 ms more in the dark corner), and after
startup no frame went without its ESS depth. At 8 Hz with the 960x576 ESS the
container backed up after a few minutes (0.4-0.8 s latency, a third of the frames
without their ESS depth); light ESS has not been tried at 8. Fast-FS alone at
8 Hz drops pairs too (`TensorPairSyncNode` "unsynchronized tensor pair", 4407 on
2026-12-16): 8 is more than it keeps up with.

Why the full stream: depth error grows as z^2 / (f * baseline) per pixel of
disparity error. On the 352-wide stream (f about 130 px, 6 cm baseline) 2 m is
only about 4 px of disparity, and the floor measured 0.2 m high there
(2026-12-05). The full eyes have 2.3x the focal length in pixels.

### Memory

Isaac ROS 4.x nodes preallocate an output pool, by default 40 blocks sized for
a 1920x1200 RGBA frame: about 3 GB for this pipeline (measured 2026-12-05). The
launch sizes each node's blocks to what it really emits (`pool()`). Outputs that
nvblox, the point cloud and RTAB-Map hold on to (the resized colour image, the
depth) keep 40 blocks: 10 ran out on the live cameras within 27 s and the
container aborted. Tensors the next node consumes at once get 12.

The gated model's container measures 3.4 GB resident (2026-12-16); with the
960x576 ESS (`gate_model:=ess`) and its resize nodes it was 4.4 GB.

The container runs under `choom -n 1000`, first in line for the OOM killer
(on 2026-12-05 it pushed the stack past 64 GB and the kernel killed the LLM
server instead), and `prlimit --core=unlimited` so a crash leaves a core dump
for apport.

## Topics

All under `/alfie/depth`.

| Topic | Type | From | |
|---|---|---|---|
| `left/image_raw`, `right/image_raw` | sensor_msgs/Image (bgr8) | stereo_decode | decoded pair, one stamp |
| `left/camera_info`, `right/camera_info` | sensor_msgs/CameraInfo | stereo_decode | from the calibration YAMLs |
| `left/image_rect`, `right/image_rect` (+ `camera_info_rect`) | Image | rectify | |
| `left/image_resize`, `right/image_resize` | Image (rgb8) | resize | rectified colour at the model size |
| `left/camera_info_resize`, `right/camera_info_resize` | CameraInfo | resize | intrinsics of the depth image; the right eye's `P[0,3] = -fx * baseline` |
| `depth_raw` | Image (32FC1, m) | disparity_to_depth | unfiltered |
| `depth_raw_ess` | Image (32FC1, m) | disparity_to_depth_ess | gated model: ESS's depth of the same pair (480x288; 960x576 with `gate_model:=ess`), confident pixels only; its chain uses `{left,right}/ess/...`, `ess/tensor_pub`, `ess/tensor_sub`, `ess/disparity` |
| `depth` | Image (32FC1, m) | depth_filter | filtered; every frame (gated model: every frame ESS has checked), never out of order. Invalid pixels are 0 |
| `depth_mapped` | Image (32FC1, m) | depth_filter | `depth` minus the frames taken while turning or without a dark-filter check: nvblox only |
| `points` | sensor_msgs/PointCloud2 | depth_filter | coloured, one point per 5 cm cube out to 3 m, camera frame |
| `nvblox_node/static_map_slice` | nvblox_msgs/DistanceMapSlice | nvblox | the ESDF slice Nav2's costmap layers read |
| `occupancy_grid` | nav_msgs/OccupancyGrid | nvblox | floor-plan grid in `odom` (remapped `static_occupancy_grid`) |
| `nvblox_node/...` | | nvblox | mesh and layer visualization |

stereo_decode also subscribes to `/alfie/groot_client/activate` (Bool) and
`/alfie/groot_client/status` (String). depth_filter and the container read TF
from `/alfie/tf` and `/alfie/tf_static`.

QoS: the multi-megabyte images are published and read RELIABLE. Between
processes, best-effort subscribers lost most of the 2.2 MB ESS depth frames
(2.9 of 7.2 Hz, as low as 0.1 of 3.3 Hz under load, 2026-12-11), so
depth_filter reads `depth_raw` reliable and nvblox reads `depth_mapped` with
`input_qos: "DEFAULT"` (reliable). The Isaac ROS rectify nodes subscribe
reliable too, which is why stereo_decode publishes reliable. A new subscriber
to these topics from another process should be RELIABLE with KEEP_LAST 1-2.
`ros2 topic hz` subscribes best-effort and under-reports them; use
`ros2 topic echo --qos-reliability reliable --field header.stamp` or the
depth_filter stats line instead.

### Who reads it

| Topic | Reader |
|---|---|
| `depth` | RTAB-Map (alfie_nav `nav.launch.py`), the guard (alfie_nav `guard_node.py`), alfie_senses `DepthLocator` (`common.py`), alfie_agent `navigation.py`, the depth supervisor |
| `left/image_resize` | RTAB-Map, alfie_room `room_node` (`nav_image_topic`), `odom_check turns` |
| `left/camera_info_resize` | RTAB-Map, the guard, alfie_senses, alfie_agent `navigation.py`, `odom_check` |
| `nvblox_node/static_map_slice` | Nav2 local and global costmaps (`NvbloxCostmapLayer`, alfie_nav `nav2.yaml`) |
| `points` | Foxglove (alfie_nav README, "Visualizing") |

How navigation uses the map, its decay and its blind spots are in the
[alfie_nav README](../alfie_nav/README.md) ("Known limits").

## depth_filter

Between `depth_raw` and everything that reads depth. The filters, in order
(each has an on/off parameter; the gated model turns the ESS gate on and the
dark filter off, the others the reverse):

- **ESS gate** (`ess_gate`). Fast-FS has no confidence output and in the dark
  invents whole surfaces; ESS is noisier but leaves a pixel empty when it cannot
  match it. A Fast-FS pixel is kept only where ESS has a depth too and the two
  agree within `ess_gate_rel` (10 %); at 5 % a quarter of the pixels went, at
  20 % phantoms came back in a dim view. The numbers are in "Models". The two
  depths are paired by stamp, in either order of arrival (`StampPairer`). A
  Fast-FS frame that never gets its ESS depth is dropped, from `depth` too,
  because the guard brakes for what it sees there; the stats line counts them.
  If ESS dies, `depth` stops and the supervisor restarts the pipeline (tested by
  unloading `tensor_rt_ess`: no unchecked frame, depth back after 62 s).
- **Dark filter.** Where the image is nearly black the network has nothing to
  match and invents a smooth surface. Measured 2026-12-12 in a room lit by
  monitors: the dark floor came out at about half its distance, 0.4-0.7 m above
  the ground, and nvblox mapped a solid obstacle over free floor. A pixel whose
  window mean is below `dark_below` (40 of 255) is kept only if the two eyes
  confirm it: the left window and the right window its depth points to must
  correlate (ZNCC >= `dark_min_match`, 0.6). On 6 frames of that scene it
  dropped 93 % of the wrong obstacle-height pixels and 18 % of the right ones.
  Lit pixels are left alone. Off with the ESS gate. Without the image pair for a frame the check
  cannot run: the frame still goes out on `depth`, but not to nvblox.
- **Edge filter.** A learned stereo network smooths depth across an object's
  silhouette, leaving "flying pixels" between the object and what is behind
  it. Two neighbouring pixels whose depths differ by more than `edge_rel` (5 %)
  of the nearer one are both dropped, grown by `edge_dilate_px` (1).
- **Self filter.** Points inside Alfie's body column (`body_box` around
  `base_footprint`) and within `arm_radius` (9 cm) of capsules along each arm
  (`arm_chains`, link origins from TF at the frame's stamp) are Alfie himself
  and are dropped. One such cell once put his own spot inside an obstacle and
  Nav2 refused every goal (2026-12-11); the folded rest posture held the guard
  for tens of seconds (2026-12-14) before the arm capsules were added.
- **Floor band.** The floor's measured height rose with range (+3 cm at 0.6 m,
  +17 cm at 3.4 m, 2026-12-13), so beyond about 1.8 m it cleared nvblox's
  0.10 m obstacle slice. A point above the floor but lower than
  `floor_band_m + floor_band_per_m * ground range` (4 cm + 6.5 cm per m: 7 cm at
  0.5 m, 14 at 1.5 m, 24 at 3 m) is moved onto the floor along its ray, so
  nvblox sees floor there and clears what it had marked. Points below the floor
  are left alone (the guard's drop-off check reads them).
- **Motion gate.** While the head pans or the base turns the frame is blurred,
  and any stamp error puts it in the map at the wrong angle. The camera's
  rotation rate in `odom` over `gate_window_s` (0.1 s), head and base together,
  is read from TF; above `max_map_rate` (1.0 rad/s) the frame goes on `depth`
  but not on `depth_mapped`.

The self filter and floor band need TF at the frame's stamp; without it the
frame passes unchanged, and the motion gate lets it through. Every
`stats_period_s` (30 s) the node logs how much each filter removed, how many
frames were held back from the map and why (turning, no image pair, no ESS
depth).

## nvblox

`config/nvblox.yaml` overrides the nvblox_ros defaults (reference:
`nvblox_examples_bringup/config/nvblox/nvblox_base.yaml`, release-4.6):

| Setting | Value | Why (from the file) |
|---|---|---|
| `global_frame` | `odom` | |
| `voxel_size` | 0.05 m | |
| `mapping_type`, `esdf_mode` | `static_tsdf`, `2d` | |
| `projective_integrator_max_integration_distance_m` | 2.5 | stereo error grows as z^2; far readings roughened surfaces mapped up close |
| `workspace_bounds_min/max_height_m` | -0.25 / 1.95 | maps up to 2.0 m: walls, not the ceiling (bounds act on 0.4 m blocks) |
| `esdf_slice_min_height` / `max_height` | 0.1 / 1.2 m | a cell is occupied when anything in its column is between these; lower paints the floor |
| `esdf_integrator_min_weight` | 0.5 | one bad frame was enough to box the planner in (2026-12-14); 0.5 is one frame at 1 m, two at 2 m |
| `map_clearing_radius_m` | 5.0 around `base_footprint` | |
| `integrate_depth_rate_hz` | 10 | |
| `input_qos` | `DEFAULT` (reliable) | see Topics |

## Rate

`rate_hz` is the rate while Alfie drives. Otherwise `stereo_decode` follows
alfie_bringup's `gpu_mode` (README there, "Sharing the GPU"):

| Mode | Parameter | Hz | Why not less |
|---|---|---|---|
| attending (someone in view) | `attending_rate_hz` | 4 | alfie_senses places people with it: from a frame within 0.25 s, or 0.45 s for someone holding still |
| idle | `idle_rate_hz` | 2 | object memory, the map around him |
| replying | `replying_rate_hz` | 0.5 | after 15 s without RTAB-Map updates the agent forgets it is localized; after 45 s the supervisor restarts the pipeline |

Driving brings the full rate back with the next camera frame, as nothing is
unloaded. At 0.5 Hz nvblox holds obstacles only to about 1.5 m (its weights
decay); two to four frames bring the rest back. `follow_gpu_mode:=false`
(launch argument, or `ros2 param set` while running) keeps `rate_hz`
throughout, and so does a `gpu_mode` that is not running.

## During GR00T runs

The stereo network and the GR00T policy share the GPU. Measured 2026-12-11,
GR00T round trips (median / p90) were 131 / 157 ms with no depth, 170 / 189 ms
beside ESS at 10 Hz, and 151 / 247 ms beside Fast-FS at only 1 Hz
(alfie_bringup `groot_busy.py`).

So with `pause_during_groot` (stereo_decode parameter, default true)
stereo_decode publishes nothing while a GR00T run is in progress, and nothing
downstream runs. It logs `GR00T run started: depth paused` and
`GR00T run over: depth back to full rate`. With the pause off it slows to
`groot_rate_hz` instead (0 = no change). The launch does not set
`pause_during_groot`, so the pause is what runs; the launch's start-up line
still prints the `groot_rate_hz` figure.

`GrootBusy` decides what counts as a run: `/alfie/groot_client/activate`
starts or stops one at once; `/alfie/groot_client/status` (JSON, 1 Hz,
`"active"`) also ends it when the run stops by itself (task done, e-stop,
takeover). A status saying inactive within 2.5 s of an activation is ignored,
and with no status for 5 s the client is taken to be gone. The agent goes
quiet during runs too (alfie_agent README, `quiet_during_groot`).

While depth is paused the guard, nvblox and RTAB-Map get no new frames.

## Supervision

`ros2 run alfie_depth depth` (`supervise.py`) runs `depth.launch.py` and starts
it again whenever it ends or stalls. Ctrl+C or SIGTERM stops it for good.

- **Crash.** If the component container dies, the launch shuts itself down
  (launch_ros respawn would bring the container back empty). The supervisor
  restarts it after 5 s; a run shorter than 60 s doubles the wait, up to 120 s.
  The nvblox map starts over. Cores go to apport (`/var/lib/apport/coredump`).
- **Stall.** A launch that is up without producing depth is interrupted and
  started again. On 2026-12-09 a new container loaded 3 of its 21 nodes and the
  launch waited for good: no depth for 3 hours with every process alive. A
  stall is: the launch up for the grace period (180 s), camera frames arriving
  without a 2 s gap for 45 s, and no message on `/alfie/depth/depth` in that
  time. Each stalled start in a row doubles the grace, up to 900 s; a depth
  message resets it.
- A camera outage restarts nothing, and neither does a GR00T run: the 45 s
  wait starts over when the run ends.

The supervisor watches `/alfie/stereo_camera/left_<stream>/image_raw/compressed`
and `/alfie/depth/depth` as raw bytes (no decode) from a node named
`/alfie/depth/depth_supervisor`. To stop, it sends SIGINT, then SIGTERM, then
SIGKILL, 30 s apart.

## Stereo calibration

Depth is computed from the calibrated baseline and intrinsics in
alfie_bringup `config/stereo_calibration/`: `left_full.yaml` /
`right_full.yaml` for the full stream, `left.yaml` / `right.yaml` for the wide
one. stereo_decode loads them from alfie_bringup's install share, refuses to
start without them (unless `allow_uncalibrated`), and logs an error if the
calibration size differs from the stream. The procedure, step by step, is in
[alfie_bringup/config/stereo_calibration/README.md](../alfie_bringup/config/stereo_calibration/README.md).
In short:

1. Print the chessboard (9x6 squares of 27 mm, 8x5 inner corners) on US Letter
   at 100 %: `python3 scripts/make_chessboard.py chessboard_letter.pdf` (a copy
   is in the calibration directory). Glue it flat and measure the pattern,
   outer edge to outer edge (nominal 243 x 162 mm).
2. With bringup running:

   ```bash
   ros2 run alfie_depth stereo_calibrate --ros-args \
       -p board_width_mm:=243.0 -p board_height_mm:=162.0 -p hold_head:=true
   ```

   Alfie says where to hold the board, from where it is now and in his own
   left/right, and counts each accepted view aloud (`calib_guide.py`). The order
   is every part of his view, four tilts, close-ups (25 cm), far views (75 cm);
   the rest at about 40 cm. Live view with coverage:
   `/alfie/depth/stereo_calibrate/preview/compressed`.
3. When the view is covered (or at `max_views`) it solves, prints the checks
   and, only if all pass, writes the YAMLs into the calibration directory in
   the source tree, keeping the old ones as `.bak`.
4. `colcon build --packages-select alfie_bringup`, then `alfie restart depth`.

```bash
ros2 service call /alfie/depth/stereo_calibrate/undo  std_srvs/srv/Trigger   # drop the last view
ros2 service call /alfie/depth/stereo_calibrate/solve std_srvs/srv/Trigger   # solve now (12+ views)
ros2 run alfie_depth stereo_calibrate --solve ~/alfiebot_ws/data/stereo_calibration/<session>
```

Every accepted pair is saved as PNGs with `board.json` in
`~/alfiebot_ws/data/stereo_calibration/<session>/`, so a session can be solved
again. The checks (`calib_core.LIMITS`): at least 20 views, stereo RMS 0.5 px,
held-out row misalignment 0.4 px, held-out scale error 1.5 %, boards covering
60 % of the image, focal length agreeing within 6 % between fits on two halves
of the views, baseline 30-150 mm and within 2.5 % of the URDF's (59.2 mm, from
`urdf_geometry.py`). Pixel limits are for 352-wide images and scale with the
width. The URDF check is what catches a wrong board measurement;
`cad_baseline_check:=false` (`--no-cad-check` with `--solve`) skips it.

The node speaks through `/alfie/speechrequest` and listens to `/alfie/speaking`
so prompts don't overlap. `hold_head` centres the head through the agent's mux
input (`/alfie/cmd/head/agent`) so idle face tracking does not move it.

## Parameters

### Launch arguments (`depth.launch.py`, also passed through `ros2 run alfie_depth depth`)

| Argument | Default | |
|---|---|---|
| `stream` | `full` | `full`: 800x582 eyes; `wide`: 352x256 GR00T stream (ESS only) |
| `model` | `fast_foundationstereo_gated` | `fast_foundationstereo_gated`, `fast_foundationstereo`, `fast_foundationstereo_960` or `ess` |
| `rate_hz` | the model's (5 / 8 / 2 / 10) | stereo pairs per second into the network and nvblox |
| `groot_rate_hz` | the model's (0.1 / 0.1 / 0.1 / 0) | pairs per second during a GR00T run when the pause is off; 0 = `rate_hz` |
| `allow_uncalibrated` | false | fabricate CameraInfo without calibration YAMLs (not metric) |
| `threshold` | 0.4 | ESS confidence threshold (the gated model's ESS too) |
| `gate_model` | `light_ess` | gated model: the ESS that checks Fast-FS, `light_ess` (480x288) or `ess` (960x576) |
| `ess_gate_rel` | 0.10 | gated model: agreement, as a fraction of the ESS depth |
| `stamp_offset_s` | 0.03 | stamp depth this much earlier than the camera did |
| `dark_filter`, `dark_below`, `dark_min_match` | the model's (gated: false, else true), 40.0, 0.6 | |
| `edge_filter`, `edge_rel` | true, 0.05 | |
| `motion_gate`, `max_map_rate` | true, 1.0 rad/s | |
| `use_nvblox` | true | |
| `use_points`, `points_leaf_m` | true, 0.05 m | the live cloud; 3 cm cubes were 4.5 MB/s over WiFi and stuttered Foxglove |

### stereo_decode (set only in the node)

| Param | Default | |
|---|---|---|
| `pause_during_groot` | true | publish nothing during a GR00T run; overrides `groot_rate_hz` |
| `groot_client` | `/alfie/groot_client` | |
| `left_frame_id`, `right_frame_id` | `left_camera_optical_frame`, `right_camera_optical_frame` | |
| `uncalibrated_hfov_deg` | 100.0 | fabricated CameraInfo only |
| `uncalibrated_baseline_m` | 0 (= the URDF's) | fabricated CameraInfo only |

### depth_filter (set only in the node)

| Param | Default | |
|---|---|---|
| `ess_gate` | false | set by the launch for the gated model; reads `depth_raw_ess` |
| `dark_window_px` | 9 | ZNCC window, tuned at 480x288 |
| `edge_dilate_px` | 1 | |
| `self_filter`, `body_frame` | true, `base_footprint` | |
| `body_box` | [-0.18, 0.18, -0.20, 0.20, 0.03, 1.3] | x, y, z bounds in `body_frame` |
| `arm_filter`, `arm_radius` | true, 0.09 m | |
| `arm_chains` | shoulder to gripper link names, per arm | |
| `floor_band`, `floor_band_m`, `floor_band_per_m` | true, 0.04, 0.065 | |
| `gate_window_s`, `fixed_frame` | 0.1, `odom` | |
| `points_max_range` | 3.0 m | |
| `stats_period_s` | 30.0 | |

### stereo_calibrate

| Param | Default | |
|---|---|---|
| `board_width_mm`, `board_height_mm` | none (required) | measured; must be within 6 % of 243 x 162 |
| `stream` | `full` | picks the topics and the YAML names |
| `left_topic`, `right_topic` | from `stream` | |
| `hold_head` | false | |
| `speak` | true | |
| `min_views`, `max_views` | 35, 60 | |
| `still_px` | 0.5 | corner motion between frames for a still board, in 352-wide px |
| `cad_baseline_check` | true | |
| `output_dir` | `~/alfiebot_ws/src/alfie_bringup/config/stereo_calibration` | |
| `data_dir` | `~/alfiebot_ws/data/stereo_calibration` | |

## Setup

The Isaac ROS and nvblox packages, the models and engines live outside the
workspace. Scripts in `setup/`, in this order:

1. `sudo setup/install_isaac_ros.sh`: the Isaac ROS 4.6 apt repo, the
   isaac-ros CLI in venv mode, `libnvshmem3` fetched once from the CUDA SBSA
   repo (the repo is not kept), ESS, image/stereo proc, `nvblox_ros` and
   `nvblox_nav2`. It installs `00-alfie-isaac-ros.pref` into
   `/etc/apt/preferences.d/`: only Isaac ROS / nvblox packages come from
   NVIDIA's repo (it ships `ros-jazzy-launch` 99.0.0 and newer `python3-*`
   that would replace the ROS and Ubuntu ones), and JetPack's OpenCV 4.8 dev
   package stays. It does not remove OpenCV (that would take out `cv_bridge`
   and `nvidia-jetpack`) and skips the `isaac-ros-nvblox` metapackage
   (examples and Triton, about 2 GB). Log out and in afterwards.
2. `setup/install_ess_models.sh` (as your user): downloads ESS and light ESS
   and builds their engines into
   `~/isaac_ros/isaac_ros_assets/models/dnn_stereo_disparity/dnn_stereo_disparity_v4.1.0_onnx_trt10.16/`
   (`ISAAC_ROS_WS` overrides `~/isaac_ros`).
3. `setup/install_fast_foundationstereo.sh` (as your user, GR00T server
   stopped): downloads the C-Fast-FoundationStereo ONNX (dynamic size; NVIDIA
   Open Model Agreement, from `huggingface.co/nvidia/c-fast-foundationstereo`)
   into `~/isaac_ros/isaac_ros_assets/models/fast_foundationstereo/` and builds
   `fast_foundationstereo_576x960.engine`. The default model needs
   `fast_foundationstereo_288x480.engine`, which the script does not build;
   the one on the robot was built with the same `trtexec` call at
   `1x3x288x480` (its log is `trtexec_build_288x480.log` in that directory).
4. `colcon build --packages-select alfie_depth`.

`sudo setup/restore_ess.sh` puts ESS and the Isaac TensorRT node back after an
`apt dist-upgrade` removed them (JetPack 7.2.2 pulls TensorRT 11.4; Isaac ROS
4.6 needs 10.16), and holds the packages. It simulates first and stops if apt
would remove anything.

## Diagnostic scripts

- `scripts/head_pose.py`: holds the head at a fixed pose for looking at depth
  in Foxglove, on a command_mux head input (default `agent`, below nav, GR00T
  and VR). Pitch is positive down, yaw positive to his right.

  ```bash
  python3 src/alfie_depth/scripts/head_pose.py                       # 15 deg down, straight ahead
  python3 src/alfie_depth/scripts/head_pose.py --pitch 25 --yaw -20 --duration 60
  ```

- `scripts/camera_lag.py`: measures how late the camera stamps frames against
  the joint states, from recorded bags (the data_recorder's `left_wide` images
  and `/alfie/robotlowstate`), by cross-correlating the image yaw rate with the
  head and gyro yaw rate. A positive lag is what `stamp_offset_s` takes back.
  On 218 demo bags (2026-12-11) the head-gyro median was +19.9 ms; the launch's
  0.03 s comes from head-pan bags in the 3200x1200 mode (+28 / +30 ms).
  `FX` is the wide stream's (131.5 px).

  ```bash
  python3 src/alfie_depth/scripts/camera_lag.py "~/alfie_data/raw/*/demonstrations/*/*.mcap" out.json
  ```

- `scripts/make_chessboard.py`: the calibration board PDF (see above).

Useful checks on the live pipeline:

```bash
alfie logs depth                                    # depth_filter stats every 30 s, GR00T pause, restarts
ros2 topic echo --qos-reliability reliable --field header.stamp /alfie/depth/depth
ros2 component list /alfie/depth/depth_container    # all components loaded?
```

## Tests

```bash
source install/setup.bash        # test_calib.py imports alfie_bringup
python3 -m pytest -q src/alfie_depth/test
```

| File | Covers |
|---|---|
| `test_depth_filter.py` | ESS gate (agreement, size matching), pairing by stamp (late, missing and dead ESS), edge, dark, body, arm and floor-band masks, motion rate, voxel cloud |
| `test_calib.py` | detection and solve against a rendered board with known cameras (`synthetic_board.py`), checks, YAML round trip |
| `test_calib_guide.py` | what Alfie says for boards at known poses |
| `test_supervise.py` | when a running launch counts as stalled, GR00T runs included |
| `test_stereo_rate.py` | how many pairs get through in each GPU mode |
| `test_urdf_geometry.py` | the URDF baseline (59.2 mm) |

The rest take seconds; `test_calib.py` and `test_calib_guide.py` solve real
calibrations and took 6.5 minutes on the Orin with the stack running.
