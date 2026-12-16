# picomecanumdriver

micro-ROS firmware for the Alfiebot mecanum drive base.

## Hardware

- **MCU board:** Waveshare RP2040-Zero (`board = waveshare_rp2040_zero`)
- **Motor driver:** Hiwonder 4-channel encoder motor driver over I2C
  - I2C1 (`Wire1`): **GP10 = SDA**, **GP11 = SCL**, 400 kHz, address `0x34`
  - The controller runs its own per-channel closed-loop velocity PID; the RP2040
    writes target speeds (pulses/10 ms, reg `51`) and reads accumulated encoder
    counts (reg `60`).
  - Motor type: JGB37-520 (`MOTOR_TYPE = 3`)
- **Status LED:** single onboard WS2812 RGB on GP16 (Adafruit NeoPixel)

## Software architecture

Dual-core (earlephilhower Arduino-Pico core):

- **Core 0** (`setup()`/`loop()`): peripheral management — reads encoders, runs
  inverse mecanum kinematics, pushes closed-loop speed targets to the Hiwonder
  controller over I2C, integrates odometry, and drives the WS2812 status LED.
- **Core 1** (`setup1()`/`loop1()`): micro-ROS communications and the
  agent-reconnect state machine.

The I2C bus to the Hiwonder controller is owned exclusively by Core 0; Core 1
only exchanges data through the shared (`volatile`) velocity command / odometry.

## ROS 2 interface

- **Node:** `mecanum_drive_controller`
- **Subscribes:** `/alfie/low/mecanumdrive` (`geometry_msgs/msg/Twist`, best
  effort) — body velocity command (`linear.x`, `linear.y` in m/s; `angular.z`
  in rad/s). command_mux publishes it.
- **Publishes:** `/alfie/low/mecanumstate` (`alfie_msgs/msg/MecanumState`, best
  effort): pose, body velocity (both real distances) and board temperature at
  50 Hz
- **Transport:** micro-ROS serial over USB. The agent runs on `/dev/ttyAlfieD`
  at `1000000` baud (`alfie_bringup/launch/bringup_hw.launch.py`).
- Wheel order everywhere is **[FL, FR, RL, RR]**.
- **Watchdog:** if no command arrives for `WATCHDOG_TIMEOUT_MS` (500 ms) the
  velocity command is zeroed and the wheels stop.

## Calibration (must be done on hardware)

Commands and odometry are both real distances: a commanded 0.1 m/s is 0.1 m/s
on the floor and is reported as 0.1 m/s. Three measured constants in
`include/config.h` make it so, each checked with `alfie_bringup`'s
`odom_check` (every ratio it prints should be near 1.00, and it says which
constant to change by how much when one is not):

- **`WHEEL_DIAMETER_MM`** (78.2): the rolling diameter, which with
  `COUNTS_PER_WHEEL_REV` (44 counts x 90:1 = 3960) gives the distance per
  encoder count, 6.20e-5 m. Check: `odom_check drive` with a tape.
- **`ROTATION_LEVER_MM`** (170.8): wheel travel per radian the base turns.
  The geometry (half wheelbase + half track) says 176.75; the base turns 3.5 %
  further than that. Check: `odom_check spin` (wheels against the gyro).
- **`HIWONDER_SPEED_GAIN`** (1.03): the controller's closed loop holds slightly
  more than the speed target it is given, by the same factor at every speed;
  the targets are divided by this. Check: `odom_check steady`, after the
  other two.

Checked on the robot with these values (2026-12-06): wheel odometry against
the gyro 1.006 over 360 degree turns, against a tape 0.991 and 1.015 over
0.55 m, and settled speed against the command 0.99 to 1.03 from 0.1 to
0.3 m/s and 0.3 to 0.6 rad/s. That last spread is the whole-count step
described below, not the gain.

Until 2026-12-06 this firmware assumed 169:1 gearing and 80 mm wheels: the
base moved 1.98x what it was told and reported 60 % of it.

The speed target is a whole number of counts per 10 ms, so a wheel's speed
comes in steps of 6.4 mm/s (a turn in place: 0.037 rad/s). A command past the
register's +/-100 (0.64 m/s of wheel speed) slows all four wheels together, keeping the direction; the
motors top out below that (about 0.45 m/s unloaded).

- **Channel map & direction** (`src/hiwonder_driver.cpp`): `MOTOR_CHANNEL_MAP`
  and `MOTOR_DIR_SIGN` map logical [FL, FR, RL, RR] onto the physical Hiwonder
  channels and fix each wheel's spin/count direction. `HIWONDER_ENCODER_POLARITY`
  in `config.h` flips the controller's global encoder sign.

## Build / flash

```
pio run -e mecanum              # build
pio run -e mecanum -t upload    # flash /dev/ttyAlfieD; `alfie stop` first
```

Flash with the bringup stopped: `alfie stop` (everything), then `alfie start`
afterwards. The micro-ROS agent holds the port, and uploads on a busy USB hub
have left boards unable to enumerate until a power cycle, so a quiet bus is
safer than stopping only the agents (`alfie stop hw`).

## Commands and odometry

`include/wheel_command.h` turns a body velocity into the four speed targets;
`include/wheel_odometry.h` is its inverse (neither has Arduino dependencies,
and the host test drives one from the other). The pose is accumulated
from the encoder counts themselves, so no time step enters it; the velocity is
the distance over the last 24 reads (~65 ms) divided by the microseconds they
took. A read that fails, or that shows more counts than a wheel can make, is
skipped; three implausible reads in a row are taken as the controller having
restarted its counters. Test on the host against a simulated controller:

```
g++ -std=c++17 -O1 -Wall -I include test/native/test_wheel_odometry.cpp -o /tmp/t && /tmp/t
```

The first version divided each 2-3 ms count difference by a millis() step; its
velocity read 8-26 % fast on the robot, differently on every run (the test
reproduces 10-16 %).

Like the other driver boards it builds against `../shared_lib`
(`lib_extra_dirs`): `uros_clock` (the micro-ROS clock fix, enabled by
`-DALFIE_UROS_CLOCK_WRAP -Wl,--wrap=clock_gettime` in `platformio.ini`),
`usb_guard` (recovers or reboots the board when its USB link is gone) and
`heartbeat_sync` (the status LED blinks in step with the other boards).

`fix_atomic.py` (pre-build) strips micro-ROS's conflicting 64-bit atomic object;
`reboot_after_upload.py` (post-upload) jumps the board out of BOOTSEL into the app.

> Serial is the micro-ROS transport — **no `Serial.print` debugging**.

## References

- https://arduino-pico.readthedocs.io/en/latest/platformio.html
- https://docs.platformio.org/en/latest/core/installation/udev-rules.html
