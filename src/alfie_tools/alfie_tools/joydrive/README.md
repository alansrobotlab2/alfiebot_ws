# joydrive

Drive Alfie's mecanum base and set his eye brightness from a USB gamepad, with
an e-stop button and a reset button. `joydrive_node` turns `/joy` (from the
`joy` package's `joy_node`) into commands for command_mux (alfie_bringup) as
the mux source `joy`, so the mux's priorities, base limits and e-stop apply
to it like to everything else. It never commands the arms, back or head.

## Running

```bash
ros2 launch alfie_tools joydrive.launch.py
```

The launch file starts `joy_node` and `joydrive_node`. Bringup does not start
either. The launch file takes no launch arguments: change parameters in
`launch/joydrive.launch.py`, or run the two nodes by hand:

```bash
ros2 run joy joy_node
ros2 run alfie_tools joydrive --ros-args -p deadzone:=0.1 -p invert_angular_z:=true
```

Run by hand, both nodes use their own defaults: `joy_node` without the launch
file's `deadzone` and `autorepeat_rate`, and `joydrive` with deadzone 0.25
instead of the launch file's 0.05.

## Controls

Axis and button indices are the defaults, for an Xbox-style pad.

| input | default index | does |
|---|---|---|
| left stick Y | axis 1 | forward / back, `linear.x` |
| left stick X | axis 0 | strafe, `linear.y` |
| right stick X | axis 3 | turn, `angular.z` |
| right trigger | axis 5 | eye brightness, both eyes: PWM 1 released, 255 fully pressed |
| B | button 1 | e-stop: publishes the latched `/alfie/estop` |
| Start / Menu | button 7 | e-stop reset: calls `/alfie/estop_reset` |

Full stick is `max_linear_velocity` (0.6 m/s) on both linear axes or
`max_angular_velocity` (3.0 rad/s), the same as the mux's base limits, in real
units since the drive board's 2026-12-06 firmware. Stick values below
`deadzone` count as zero; above it the speed is proportional to the stick, so
the first step past the deadzone jumps straight to that fraction of full
speed. The mux then slews the base at its own acceleration limits.

The trigger is read as 1.0 released and -1.0 fully pressed. The eye PWM is
`1 + 254 * (1 - trigger) / 2`, so 1 to 255. The head board's eye scale is
0..4095 (`alfie_msgs/EyeCmd`), so a fully pressed trigger is about 6% duty.

The buttons act on the press (rising edge), not while held. The reset button
does nothing, apart from a warning in the log, if the mux's `estop_reset`
service is not up.

The node still reads the right stick Y (`head_pitch_axis`, 4) and the left
trigger (`head_roll_axis`, 2) and computes a head pitch (+/-90 degrees) and
roll (+/-45 degrees), but publishes no head command: head teleop is disabled.
They show only in the debug log line.

## Topics

| topic | type | direction |
|---|---|---|
| `/joy` | `sensor_msgs/Joy` | subscribed, best effort |
| `/alfie/cmd/base/joy` | `geometry_msgs/Twist` | published, best effort; mux source `joy` on the base, priority 90, timeout 0.2 s |
| `/alfie/cmd/eyes/joy` | `alfie_msgs/EyeCmd` | published, best effort; mux source `joy` on the eyes, priority 90, timeout 0.2 s |
| `/alfie/estop` | `std_msgs/Empty` | published, latched (reliable, transient local), on the e-stop button's press |
| `/alfie/estop_reset` | `std_srvs/Trigger` | service call, on the reset button's press |

A Twist and an EyeCmd go out for every `/joy` message, sticks centred or not,
and the launch file sets `joy_node`'s `autorepeat_rate` to 100 Hz. While
joydrive runs, `joy` therefore holds the base above `groot` (50), `nav` (40)
and `idle` (10), and the eyes above the `gesture`, `agent` and `idle` sources,
at PWM 1 with the trigger released. Stop it when you are done driving. VR
(100) still outranks it on the base, and servotool (`tool`, 110) and the
gesture editor (`editor`, 105) on the eyes.

## Parameters

| param | default | launch file |
|---|---|---|
| `linear_x_axis`, `linear_y_axis`, `angular_z_axis` | 1, 0, 3 | |
| `head_pitch_axis`, `head_roll_axis` | 4, 2 | 4, 2 (read, not commanded) |
| `eye_trigger_axis` | 5 | 5 |
| `max_linear_velocity` | 0.6 m/s | |
| `max_angular_velocity` | 3.0 rad/s | |
| `deadzone` | 0.25 | 0.05 |
| `invert_linear_x`, `invert_linear_y`, `invert_angular_z`, `invert_head_pitch` | false | `invert_head_pitch` false |
| `estop_button`, `estop_reset_button` | 1, 7 | |

The launch file also passes `throttle_axis`, `steering_axis`, `head_yaw_axis`,
`max_pwm`, `invert_throttle`, `invert_steering` and `invert_head_yaw`, left
from the old tank-drive version. The node does not declare them, so they are
ignored. `joy_node` gets `device_id` 0, `deadzone` 0.01 and `autorepeat_rate`
100.

## Troubleshooting

Check that the pad is seen and what it sends (move each stick and trigger, and
press the buttons, to find their indices):

```bash
ls -l /dev/input/js*
ros2 topic echo /joy
```

- **"Not enough axes in Joy message"**: the pad reports fewer axes than the
  highest of `linear_x_axis`, `linear_y_axis`, `angular_z_axis` and
  `head_pitch_axis`, plus one (5 with the defaults). Nothing is published
  then, but the e-stop and reset buttons still work.
- **He doesn't move**: check `ros2 topic echo /alfie/cmd/base/joy`. If the
  Twist is there, a higher mux source (VR) holds the base, or the e-stop is
  latched: press reset (Start / Menu). A stick inside `deadzone` sends zero.
- **A direction is reversed**: set the matching `invert_*` parameter.
- **Debug log**: `ros2 run alfie_tools joydrive --ros-args --log-level debug`
  prints the commanded velocities, head pitch / roll and eye PWM for every
  `/joy` message.
