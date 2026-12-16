# alfie_tools

Bench and teleop tools for Alfie's body: driving him with a USB gamepad,
bringing up and tuning the bus servos, and setting a servo's ID. None of them
is part of the autonomous stack. The two ROS nodes (`joydrive`, `servotool`)
command the robot only through command_mux (alfie_bringup), as their own mux
sources, so the mux's priorities, limits and e-stop apply to them like to
everything else.

| tool | how to run | what it is for |
|---|---|---|
| `servotool` | `alfie start servotool` (service `alfie@servotool`) | Backend of the **Servo Tool** Foxglove panel: per-servo joint control, the register map, e-stop, back calibration. [servotool/README.md](alfie_tools/servotool/README.md) |
| `joydrive` | `ros2 launch alfie_tools joydrive.launch.py` | Drive the mecanum base and set the eye brightness from a USB gamepad, with e-stop and reset buttons |
| `servo_id.py` | `python3 alfie_tools/servo_id.py`, after editing its constants | Set the ID of one ST/SMS bus servo through a USB serial adapter, outside the robot |
| `servo_memory_reader` | `ros2 run alfie_tools servo_memory_reader` | Gen1 leftover; does not run on gen2 (see [Leftovers](#leftovers)) |

## servotool

The servo bring-up and diagnostics tool for gen2. The node serves an HTTP API
and a state stream on port 7870 and no page of its own; the front end is the
**Servo Tool** panel in `alfie_foxglove_extension` (`src/servoTool/`). The
panel finds the node through the latched `/alfie/servotool/urls` topic over
the Foxglove bridge, or through the nginx route
`https://<robot>:8082/servotool/` (`systemd/foxglove-proxy.conf`).

```bash
alfie start servotool        # or the Alfie Services panel; then add the Servo Tool panel in Foxglove
```

Bringup runs it as the `alfie@servotool` user service
(`alfie_bringup/launch/bringup_servotool.launch.py`, namespace `alfie`,
respawned after 5 s); `alfie_bringup.py` includes it with `launch_servotool`
(default true). It sleeps until a panel connects: no subscriptions, command
timer or register polling until the first API request, and again
`idle_after_s` (30 s) after the last one, once it holds nothing.

What it does, in short:

- It publishes only to the mux, as source `tool` (priority 110 on the arms,
  head, back and eyes; only robot_init's `init` is higher), and only for a
  subsystem the operator has taken control of. It never drives the base.
- Taking control seeds the targets from live feedback. The panel heartbeats;
  after `control_timeout` (1.5 s) without one, everything held is released.
  Released servos go limp (the firmware watchdog), so a held arm falls.
- When the mux's e-stop engages, from anywhere, it releases everything it holds.
- Commands are clamped server-side to the URDF joint limits (read from
  alfie_urdf at startup, +/-pi if it is not installed) and to `max_speed` (6 rad/s).
- The register map of one physical servo at a time is read through each
  module's `ServoService` (`/alfie/low/left_arm/servoservice`,
  `/alfie/low/right_arm/servoservice`, `/alfie/low/headservoservice`) at
  `memory_poll_hz` (2 Hz). EEPROM registers can be written once the servo's
  write lock is cleared.

There is no authentication, and the default bind is `0.0.0.0`: anyone who can
reach port 7870 can move the arms. Cross-origin POSTs are refused unless the
origin is in `allowed_origins` (default `https://app.foxglove.dev`).

Topics, the full parameter table, the HTTP API, the safety model and
troubleshooting are in [servotool/README.md](alfie_tools/servotool/README.md).

| file | |
|---|---|
| `servotool/servotool_node.py` | entry point: node, executor thread, HTTP server, URL advertisement, clean release on SIGINT/SIGTERM |
| `servotool/ros/servo_bridge.py` | subscriptions, mux publishing, control ownership and deadman, register reads and writes, sleep/wake |
| `servotool/ros/joint_config.py` | joint and bus-servo tables, URDF limits, register map, status-bit decode |
| `servotool/server/http_server.py` | stdlib HTTP: JSON API, SSE stream (at most 8 open), CORS |

## joydrive

`joydrive_node` turns `/joy` (from the `joy` package's `joy_node`) into base
velocity and eye commands for the mux. The launch file starts both nodes:

```bash
ros2 launch alfie_tools joydrive.launch.py
```

Bringup does not start it. The launch file takes no launch arguments; change
parameters in `launch/joydrive.launch.py` or run the node by hand
(`ros2 run joy joy_node` and `ros2 run alfie_tools joydrive --ros-args -p ...`).

Controls (axis and button indices are the defaults, for an Xbox-style pad):

| input | default index | does |
|---|---|---|
| left stick Y | axis 1 | forward / back, `linear.x` |
| left stick X | axis 0 | strafe, `linear.y` |
| right stick X | axis 3 | turn, `angular.z` |
| right trigger | axis 5 | eye brightness: PWM 1 released, 255 fully pressed, both eyes |
| B | button 1 | e-stop: publishes the latched `/alfie/estop` |
| Start / Menu | button 7 | e-stop reset: calls `/alfie/estop_reset` |

Full stick is `max_linear_velocity` (0.6 m/s) or `max_angular_velocity`
(3.0 rad/s), the mux's base limits, in real units since the drive board's
2026-12-06 firmware. Stick values below `deadzone` count as zero. The node
still reads the right stick Y (`head_pitch_axis`, 4) and the left trigger
(`head_roll_axis`, 2) and computes a head pitch and roll, but publishes no head
command: head teleop is disabled.

### Topics

| topic | type | direction |
|---|---|---|
| `/joy` | `sensor_msgs/Joy` | subscribed, best effort |
| `/alfie/cmd/base/joy` | `geometry_msgs/Twist` | mux source `joy`, base, priority 90, timeout 0.2 s |
| `/alfie/cmd/eyes/joy` | `alfie_msgs/EyeCmd` | mux source `joy`, eyes, priority 90, timeout 0.2 s |
| `/alfie/estop` | `std_msgs/Empty` | latched (transient local), on the e-stop button's press |
| `/alfie/estop_reset` | `std_srvs/Trigger` | service call, on the reset button's press |

A Twist and an EyeCmd go out for every `/joy` message, sticks centred or not,
and the launch file sets `joy_node`'s `autorepeat_rate` to 100 Hz. While
joydrive runs, `joy` therefore holds the base above `groot` (50), `nav` (40)
and `idle` (10), and the eyes above the gesture, agent and idle sources, at
PWM 1 with the trigger released. Stop it when you are done driving. VR (100)
still outranks it.

### Parameters

| param | default | launch file |
|---|---|---|
| `linear_x_axis`, `linear_y_axis`, `angular_z_axis` | 1, 0, 3 | |
| `head_pitch_axis`, `head_roll_axis` | 4, 2 | 4, 2 (read, not commanded) |
| `eye_trigger_axis` | 5 | 5 |
| `max_linear_velocity` | 0.6 m/s | |
| `max_angular_velocity` | 3.0 rad/s | |
| `deadzone` | 0.25 | 0.05 |
| `invert_linear_x`, `invert_linear_y`, `invert_angular_z`, `invert_head_pitch` | false | |
| `estop_button`, `estop_reset_button` | 1, 7 | |

The launch file also passes `throttle_axis`, `steering_axis`, `head_yaw_axis`,
`max_pwm`, `invert_throttle`, `invert_steering` and `invert_head_yaw`, which
the node does not declare; they are ignored. `joy_node` gets `device_id` 0,
`deadzone` 0.01 and `autorepeat_rate` 100.

Full parameter table, mux priorities and troubleshooting:
[joydrive/README.md](alfie_tools/joydrive/README.md).

## servo_id.py

A standalone script, not a ROS node and not installed as an entry point. It
talks the ST/SMS serial bus protocol directly (1 Mbaud) to a servo on a USB
serial adapter, so use it on a servo off the robot, not on a Pico's bus. Set
`DEVICE` (default `/dev/ttyACM0`), `CURRENT_ID` and `NEW_ID` at the top of the
file, then:

```bash
python3 src/alfie_tools/alfie_tools/servo_id.py      # needs pyserial
```

It pings `CURRENT_ID`, clears the EEPROM lock (register 55), writes the new
ID (register 5), sets the position offset (registers 31-32) to 0, locks the
EEPROM, checks that the servo answers on the new ID and not the old one, then
**moves the servo to position 2048 (centre)**. The firmware utilities
`alfie_firmware/picosetservoid` and `picoservoping` do the same job through a
Pico (servotool/README.md).

## Leftovers

- `servo_memory_reader` is a gen1 tool. It calls `GDBServoService` on
  `/alfie/driver0servoservice`; neither exists on gen2, and the class is not
  even imported, so it fails with a `NameError` at the first call. Its
  arguments are hard-coded (servo 8). The register map is in servotool now.
- `REFACTORING_COMPLETE.md` and `REFACTORING_NOTES.md` record the
  October 2025 split of the old PyQt5 servotool into `gui/`, `ros/servo_client.py` and
  `servotool.ui`. None of those files exists any more: servotool was
  rewritten in 2026 (servotool3, renamed servotool on 2026-08-02) and is now
  an HTTP backend for the Foxglove panel. Read them as history.

## Build and tests

```bash
colcon build --packages-select alfie_tools
python3 -m pytest src/alfie_tools/test          # with install/setup sourced
```

`test_servotool_estop.py` creates a ServoBridge on `ROS_DOMAIN_ID` 79 and
checks that an engaged e-stop releases every held subsystem. The other tests
are the ament copyright, flake8 and pep257 checks.
