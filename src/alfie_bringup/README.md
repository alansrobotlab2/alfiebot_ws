# Alfie Bringup Package

This package contains the launch files and configuration for bringing up the Alfie robot system.

## Overview

The `alfie_bringup` package orchestrates all the necessary nodes and components to run the Alfie robot, including:

- Micro-ROS agents for the five Pico boards
- Board status, the command mux and its e-stop, the USB link monitor
- Text-to-Speech (TTS) system
- Audio capture and publishing
- Automatic Speech Recognition (ASR)
- Large Language Model (LLM) integration
- Camera and sensor drivers, odometry
- GR00T, perception, stereo depth and navigation (from their own packages)
- Foxglove bridge for visualization, and the backends of the Foxglove panels

## Running Alfie

Alfie's bringup runs as fifteen user services, one per group of nodes, all
under `alfie.target` and started at boot (no login, no sudo). Control them
with `alfie`:

```bash
alfie status                    # every group: enabled at boot, state, since
alfie restart depth             # one group; the rest keeps running
alfie stop agent                # frees ~27 GB, mostly GPU, for depth/nav/GR00T work
alfie logs camera               # follow one group's log (no group = all)
alfie stop / alfie start        # everything
alfie disable agent             # not started at boot or by `alfie start`
```

| Group | Launch file | What runs |
|---|---|---|
| `hw` | `bringup_hw.launch.py` | 5 micro-ROS agents, robot_state_publisher, master_low_status, pico_link_monitor, command_mux, idle_behavior, gesture_node (alfie_gestures), jetson_stats, health_monitor |
| `init` | `bringup_init.launch.py` | robot_init, once (head zero, arm tuck, back calibration) |
| `camera` | `bringup_camera.launch.py` | stereo camera (gstreamer_camera_node), calibrated CameraInfo (stereo_camera_info_pub) |
| `odom` | `bringup_odom.launch.py` | imu_bridge, odom_covariance_relay + EKF (or, `use_ekf:=false`, the plain odom_tf_broadcaster) |
| `audio` | `bringup_audio.launch.py` | TTS, audio publisher, reSpeaker control, LED ring |
| `foxglove` | `bringup_foxglove.launch.py` | foxglove_bridge, service_manager (backend of the Alfie Services panel) |
| `groot_server` | `bringup_groot_server.launch.py` | GR00T inference server (1-4 min to load) |
| `groot` | `bringup_groot.launch.py` | GR00T client, episode recorder, VR teleop |
| `agent` | `bringup_agent.launch.py` | MLC LLM, agent, ASR, wakeword (restarted together: see the MLC note in alfie_llm) |
| `perception` | `bringup_perception.launch.py` | room, face, pet, NanoOWL, senses |
| `depth` | `bringup_depth.launch.py` | stereo depth + nvblox, via its supervisor |
| `nav` | `bringup_nav.launch.py` | RTAB-Map localization + Nav2 |
| `episode_manager` | `bringup_episode_manager.launch.py` | GR00T episode manager, backend of the Foxglove Episode Manager panel |
| `servotool` | `bringup_servotool.launch.py` | servotool (alfie_tools), backend of the Foxglove Servo Tool panel |
| `gesture_editor` | `bringup_gesture_editor.launch.py` | gesture editor (alfie_gestures), backend of the Foxglove Gesture Editor panel |

`alfie restart` (everything), `alfie restart init` and `alfie start` after
`alfie stop` run robot_init, which moves the arms and the back; `alfie start`
while things run leaves a completed init alone.
The services, the `alfie` command and how to install them are in
[systemd/README.md](../../systemd/README.md).

### Manual launch

With the services stopped (`alfie stop`), everything in one terminal:

```bash
ros2 launch alfie_bringup alfie_bringup.py
```

It includes the same fifteen group launch files. Its arguments switch groups
or parts off: `launch_agent`, `launch_init`, `launch_groot_server`,
`launch_groot`, `launch_recorder`, `launch_episode_manager`,
`launch_servotool`, `launch_gesture_editor`, `launch_depth`,
`launch_senses`, `launch_nav`, plus `use_ekf`, `nav_map`, `tts_voice` and
`dataset`. Every `launch_*` and `use_ekf` default to true, `nav_map` to `home`
(`~/alfie_maps/<nav_map>.db`), `tts_voice` to `sam`, and `dataset` to empty
(the recorder's session for today, under `~/alfie_data/raw`). The startup
sound waits for the GR00T client only when `launch_groot` is true.
`alfie_bringup_noagent.py` is `launch_agent:=false`. A single group
by hand: `ros2 launch alfie_bringup bringup_<group>.launch.py`.

## Odometry

Either way the result is the `odom -> base_footprint` TF and `/alfie/odom`,
which Nav2 reads (RTAB-Map takes the TF):

- `use_ekf:=false`: `odom_tf_broadcaster` passes the drive board's own pose
  (`low/odom`) through.
- `use_ekf:=true` (default): robot_localization's EKF (`config/ekf.yaml`) fuses the
  wheels' vx and vy with the BNO085 gyro's yaw rate. `odom_covariance_relay`
  stamps covariances onto `low/odom` and relabels its twist to
  `base_footprint` (the firmware's +x is forward; the URDF's `base_link` is
  turned 90 degrees), giving `low/odom_cov`.

Yaw comes from the gyro. The wheels' yaw rate is weighted at under 0.2 %, so
it only holds yaw while the IMU is missing. The BNO085 reads 0.48 % low about
z (its own fused heading too): measured 2026-12-08 against the camera over 5
turns in place at 0.3 and 0.6 rad/s, both directions. `imu_bridge` multiplies
the yaw rate by `yaw_rate_scale` (1.0048) to correct it. A single turn against
a floor mark cannot show an error this size (1.7 degrees); over a mapping
drive with 34 net turns it was 52 degrees.

`odom_check turns` is the check for that scale: it turns him 5 times on the
spot by the gyro and measures with the camera and the stereo depth where he
really ended up (`camera_turn.py`). It needs the depth pipeline running and
something with detail 0.3 to 4 m in front of him. With the correction he ends
within 1.6 degrees of where he started (0.1 %), and it prints the factor to
multiply `yaw_rate_scale` by when he does not. In those runs he also ended 5
to 7 cm to one side after 5 turns, the same side whichever way he turned, and
the wheels reported under 1 cm of it (a floor that is not level is suspected,
not confirmed).

Commands (`low/mecanumdrive`) and odometry (`low/odom`) are real metres and
radians, and nothing in ROS rescales either. The scale is calibrated in the
drive board's firmware (picomecanumdriver `config.h`: wheel diameter, rotation
lever arm, the controller's speed gain) with `odom_check`:

    ros2 run alfie_bringup odom_check spin      # wheels against the gyro
    ros2 run alfie_bringup odom_check drive     # wheels against a tape
    ros2 run alfie_bringup odom_check steady    # settled speed against the command
    ros2 run alfie_bringup odom_check turns     # gyro, wheels and EKF against the camera

Every ratio they print should be near 1.00, and each says which constant to
change when it is not. As calibrated 2026-12-06: wheel odometry against the
gyro 1.006 (360 degrees each way), against a tape 0.991 and 1.015 (0.55 m
each way), and settled speed against the command 0.99 to 1.03 between 0.1
and 0.3 m/s and 1.00 to 1.01 at 0.3 and 0.6 rad/s. The board's speed targets
are whole encoder counts per 10 ms, which is steps of 6.6 mm/s per wheel:
that is the 3 % at 0.1 m/s, and it is a larger share of slower commands.

Before 2026-12-06 the firmware had the wrong gearing (169:1 for a 90:1
gearbox): the base moved 1.98x what it was told, in every direction measured,
and its odometry reported 60 % of a real turn and 61 % to 67 % of a real
distance, reading 8 % to 26 % fast besides, differently on every run. Anything
recorded before that date (the GR00T demonstrations, bags) has base velocity
commands at 1/1.98 of the real motion. Speed settings tuned on the old
firmware were doubled so the motion stays the same: the command mux's base
limits, VR teleop's and the joystick's stick scaling, the GR00T client's base
limits. Nav2's limits were already real.

Strafing has not been measured against a tape.

`ros2 run alfie_bringup odom_check spin` measures the real turn (by the
gyro) against the wheel odometry and the command. `odom_check drive` drives
by the wheel odometry; check the distance with a tape. Both need room around
the robot, and the joystick or VR can override them at any time.

`imu_bridge` and the relay publish RELIABLE. robot_localization's RELIABLE
subscriptions never match a BEST_EFFORT publisher, and before this change the
EKF got no gyro at all.

## Package Contents

- `launch/bringup_<group>.launch.py` - one per bringup group (the table above); each is also a service
- `launch/alfie_bringup.py` - all groups in one launch (manual fallback)
- `launch/alfie_bringup_noagent.py` - the same without the agent group
- `launch/alfie_chat.py` - the conversation stack only (LLM, agent, ASR,
  wakeword, TTS, mic, reSpeaker control, LED ring), no boards or cameras; run
  it with the `audio` and `agent` groups stopped
- `launch/foundations.launch.py` - older nav-foundations launch: imu_bridge,
  odometry (`use_ekf` defaults to false here) and the calibrated CameraInfo,
  the same nodes the `odom` and `camera` groups run; not used by bringup, and
  not to be run next to those groups
- `config/command_mux.yaml` (mux sources, priorities, limits, e-stop),
  `config/ekf.yaml`, `config/robot_init.yaml`, `config/stereo_calibration/`
  ([README](config/stereo_calibration/README.md))
- `resource/*.mp3` - robot_init's startup and error sounds
- Services: `systemd/` at the workspace root (`alfie@.service`, `alfie.target`, `alfie`, `install.sh`)

Nodes (`ros2 run alfie_bringup <name>`):

| Node | Group | Does |
|---|---|---|
| `master_low_status` | hw | merges the boards' state into `robotlowstate` and `joint_states`, republishes the drive board's state as `low/odom`, runs the health checks ([watchdog_checks.md](alfie_bringup/watchdog_checks.md)) and the servo-fault and tilt auto e-stops, and announces e-stop changes |
| `command_mux` | hw | per-subsystem priority mux from `cmd/<subsystem>/<source>` to the boards, latched e-stop (`estop`, `estop_reset`, `estop_state`), base speed limits; which source drives each subsystem on `mux/state` (latched JSON) |
| `pico_link_monitor` | hw | USB-resets a silent Pico or a stuck hub (Troubleshooting); each board's link on `low/pico_links` (latched JSON, 1 Hz) |
| `idle_behavior` | hw | lowest-priority eye glow, head "attend" (turn to voices, centre faces) and base turn toward who the head found |
| `jetson_stats` | hw | Jetson temperatures, load, memory, disk and WiFi on `low/jetsonstate`, 1 Hz |
| `health_monitor` | hw | rolls the stack's state into one latched `status` (JSON, 1 Hz): a verdict, open issues, what he's doing, an event log (transitions and every WARN/ERROR on `/rosout`); the Foxglove Alfie Status panel's backend |
| `robot_init` | init | startup sequence: head zero, arm tuck, back calibration, startup sound |
| `gstreamer_camera_node` | camera | the stereo USB camera: `left/right_wide`, `left/right_center` (352x256) and `left/right_full` (800x582) JPEG streams; `left_native` (the left wide crop unscaled, 1600x1164, quality 90, ~400 KB a frame) only while it has a subscriber (a valve in the pipeline; `publish_native`, `native_quality`), for the agent's close-up `look` |
| `stereo_camera_info_pub` | camera | calibrated CameraInfo from `config/stereo_calibration/left.yaml` / `right.yaml` on `stereo_camera/{left,right}/camera_info` |
| `imu_bridge` | odom | the back board's BNO085 block -> `/alfie/imu`, yaw rate scaled by `yaw_rate_scale` |
| `odom_covariance_relay` | odom | `low/odom` with covariances -> `low/odom_cov` for the EKF |
| `odom_tf_broadcaster` | odom | `low/odom` as the `odom -> base_footprint` TF and `/alfie/odom` (`use_ekf:=false`) |
| `gpu_mode` | depth | says what Alfie is doing, so GPU work that can wait steps back ("Sharing the GPU") |
| `service_manager` | foxglove | the Alfie Services panel's backend (systemd/README.md) |
| `odom_check` | - | odometry calibration checks (Odometry, above) |
| `doa_calibrate` | - | measures the reSpeaker DOA sign and offset for idle_behavior and sets them live |

Modules without an entry point: `camera_turn.py` (odom_check's camera
measurement), `gpu_priority.py` (GPU timeslices for groot, tts, llm and depth,
used by the group launch files), `groot_busy.py` (whether a GR00T run is in
progress), `spin.py` (rclpy events executor),
`watchdog_checks.py`. `test_gstreamer_hw.sh` and `test_nvjpegenc.sh` are
by-hand GStreamer checks of the camera pipeline.

## Sharing the GPU

Two things work together:

- **Timeslices** (`gpu_priority.py`): each process's share while several are
  busy: GR00T, TTS, LLM, then depth. Set when a process starts. It is a share,
  not a queue: depth at the bottom still took about a sixth from a busy LLM.
- **Modes** (`gpu_mode`, in the `depth` group): what Alfie is doing, so work
  that can wait steps back. The first that applies:

| Mode | When | Depth | Bodies | Dogs, object memory |
|---|---|---|---|---|
| `groot` | a GR00T run | paused | paused | paused |
| `driving` | a Nav2 goal, VR or the joystick moving the base, localizing, an errand looking for something; and 5 s after | 8 Hz | 3 Hz | on, waiting while he also talks (unless the errand is looking) |
| `replying` | generating or speaking; and 2 s after | 0.5 Hz | 1.5 Hz | waiting |
| `attending` | someone in view | 4 Hz | 3 Hz | on |
| `idle` | nothing of that | 2 Hz | 3 Hz | on |

`/alfie/gpu/mode` (latched JSON, on change and every second) has the mode, why,
and `driving` / `replying` / `looking` separately. A node follows it with
`gpu_mode.ModeFollower`. Without `gpu_mode` (or 3.5 s after it dies) everything
runs as it did before there were modes, and each node still watches GR00T
itself. What the LLM asks to see (`look`, `turn_head`, room checks) never waits.

```bash
ros2 topic echo /alfie/gpu/mode --field data --full-length
ros2 param set /alfie/depth/stereo_decode follow_gpu_mode false   # depth at 8 Hz again, to compare
```

## Troubleshooting

### A group won't start

1. `alfie status`, then `alfie logs <group>` (or `journalctl --user -u alfie@<group> -n 200`)
2. Run the group by hand to see it fail in the terminal:
   `alfie stop <group>; ros2 launch alfie_bringup bringup_<group>.launch.py`
3. Verify the build: `cd ~/alfiebot_ws && colcon build`

A group that crash-loops gives up after 5 starts in 5 minutes and shows
`failed`; `alfie start <group>` tries again.

### What the e-stop does

However it is engaged (stop button, joystick, a tool, a fault trip), command_mux
latches it: the arms, grippers and head go limp, the base stops and the back
holds its height. The arms fall, and an item in hand is dropped. The back is not
relaxed on purpose: its gearbox back-drives, so without power the whole upper
body would come down. `estop_hold: true` in `config/command_mux.yaml` makes the
arms and head hold their pose instead. After a reset every source starts again
from where the arms and head are, not from where they were before the stop.

### robot_init failed

`alfie@init` shows `failed` and the e-stop is latched. Inspect the robot,
call `ros2 service call /alfie/estop_reset std_srvs/srv/Trigger`, then
`alfie restart init`.

### Permission issues

The services run as alfie with alfie's groups:
```bash
sudo usermod -a -G video,dialout,i2c,gpio $USER
# The services run under the user manager, which keeps the groups it started
# with (a daemon-reexec does not change them): reboot.
```

### A Pico goes silent (link wedge)

`pico_link_monitor` watches the state topic of all five Picos (drive, back,
head, left arm, right arm). If a board has published since the node started,
then goes quiet for 5 s (the back: 25 s, since it publishes nothing while
robot_init homes it, up to 20 s) while its `/dev/ttyAlfie<X>` is still present, the
node USB-resets that one device (`USBDEVFS_RESET`, no sudo: the Pico udev rule
opens `/dev/bus/usb` to vendor 2e8a). The firmware keeps running, so the
board keeps its calibration and reconnects within about ten seconds (the head:
20 s). Retries back off from 30 s up to 300 s, counted from when the last
reset finished, and the node gives up after 6 resets in a row. Its log says
when it reset a board and when the board came back. It resets a board only
while that board's hub is calm (**Hub first**, below).

Why: on 2026-12-07 the back Pico's link wedged for 13 h. The board stayed
enumerated, its LED showed dim blue (waiting for the agent, so its firmware
was alive), and the kernel logged `tegra-xusb: WARN Event TRB ... no TDs
queued?`. Restarting the agent did not help; a USB reset did.

Reading the board LED when one is silent: dim blue = the firmware is running
but can't reach the agent (a link problem, which the reset fixes); orange =
agent session just dropped; frozen green or off = firmware hang (needs a
power cycle). To only log and never reset:
`ros2 param set /alfie/pico_link_monitor enabled false`.

**Hub level.** On 2026-12-08 tilting the robot by hand rebooted the back and
head boards, and afterwards neither would enumerate even after a power cycle
(`device descriptor read/64, error -110`, `not accepting address`; their hub
ports sat at `default`). The ReSpeaker and stereo camera on the same hub
(1-4.1) kept working: they are high-speed, the Picos are full-speed, and a
USB 2.0 hub carries full-speed traffic through its Transaction Translator, so
a wedged TT strands only the Picos. Resetting the hub fixed both at once. The
monitor learns each board's hub port and, when a port stays attached but not
configured for 10 s, USB-resets that hub (retry 60 s after the last one
finished, doubling to 600 s, at most 3 in a row; `hub_reset_enabled:=false`
to log only). Empty
ports (`not attached`) never trigger it. Resetting hub 1-4.1 drops the
ReSpeaker and stereo camera for about a second. The hub reset needs the
214b:7250 line of `alfie_firmware/99-alfie-pico.rules` installed:

```bash
sudo cp ~/alfiebot_ws/src/alfie_firmware/99-alfie-pico.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**Hub first.** On 2026-12-17 at 18:24 the hub disabled the back's port
(`usb 1-4.1-port3: disabled by hub (EMI?)`) and the head went silent in the
same second. The monitor reset the head 6 s later. A reset sent through a
stuck hub cannot work: it hung for 128 s, failed, and left the head as a
second port for the kernel to retry. The kernel then took the two ports in
turn, about 68 s each, and the hub reset waited behind that for 452 s (it
needs the hub's lock, which the kernel holds while it retries a port). When it
ran, everything was back within a second; 20 s later the monitor reset the
still silent head again and the whole thing ran a second time. Since then:

- A board is reset only while its hub is calm: every watched port on it
  configured (or empty for 10 s, an unplugged board) and no other reset in
  flight there. Otherwise the log says why it is left alone
  (`head: silent 5.0 s, not resetting it: back's port 1-4.1.3 is not configured`).
- Two boards of one hub that go silent together, or a board reset still in
  the kernel after 5 s (a healthy one returns in 0.2 s), reset the hub
  instead; after that the boards are reset one at a time.
- A reset that is waiting in the kernel is not asked for again, not counted
  and not given up on (`hub 1-4.1: its reset has been waiting in the kernel
  for 120 s`); `pending` in `low/pico_links` is how long.

The wait itself is the kernel's: each failing enumeration or reset takes it
about 68 s (four descriptor reads of 15.6 s, which is three tries of
`usbcore.initial_descriptor_timeout`, 5 s, then two short attempts), and the
hub reset runs in the first gap.

**After a re-enumeration.** A board whose USB device has just appeared anew
(it rebooted or re-attached, or its hub was reset) needs 7 to 16 s to reach
its agent again, the head 20 s and more, so the monitor leaves it alone for
`reenum_grace_sec` (60 s). Before 2026-12-09 it reset such a board one second
after a hub reset had brought it back, and at 08:41 that day the reset failed
in the kernel and cost another four and a half minutes; on 2026-12-17 the
20 s it then had was one second too short for the head. The monitor logs every
re-enumeration, and for the back what it came back with:

```
back: USB device re-enumerated (/dev/bus/usb/001/013 -> /dev/bus/usb/001/014)
back: publishing again 8.6 s after its USB device re-enumerated; calibration kept; IMU streaming
```

`calibration LOST` in that line means the board itself rebooted (run
robot_init or `low/calibrate_back` again); `calibration kept` means only its
USB link was re-attached.

**Firmware side.** Every Pico runs `shared_lib/usb_guard`, with two steps.
First, a stuck USB controller: the board is still configured and the bus is
not idle, yet it has seen no start-of-frame for 1 s. The guard then drops the
USB pull-up for 250 ms, the Orin sees an unplug and a plug and enumerates the
board again, and the firmware keeps running, calibration and IMU included
(one retry 3 s later). This is what happened to the back three times on
2026-12-09; the kernel logs nothing, or `WARN Event TRB ... no TDs queued?`
and `comp_code 6` on the board's bulk IN endpoint. Second, as before: if the
link is not configured by the host (or still sees no start-of-frame while not
suspended) for 10 s, the board reboots itself (backing off 10 s -> 300 s
across consecutive guard reboots). That covers a board that reboots and then
fails to enumerate on its own. It never reboots for a missing agent. A guard
reboot costs the back board its calibration, like any reboot.
`shared_lib/usb_guard/test/run.sh` runs the guard's logic on the host.

**IMU.** The back board's BNO085 is started with retries and restarted when
it stops sending reports (`picobackdriver/lib/imu/imu.cpp`). While it has no
data the board sends the IMU block all-zero, and `imu_bridge` then publishes
nothing on `/alfie/imu` and says so every 30 s, so the EKF runs on wheel
odometry instead of fusing a yaw rate of zero. The tilt e-stop is off for
that time as well.

## Support

For issues or questions, check:
1. Service logs: `alfie logs [group]`
2. Per-node logs in `~/.ros/log`
3. The group launched by hand (see Troubleshooting)
