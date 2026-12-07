# picomeccanumdriver

micro-ROS firmware for the Alfiebot mecanum drive base.

## Hardware

- **MCU board:** Waveshare RP2040-Zero (`board = waveshare_rp2040_zero`)
- **Motor driver:** Hiwonder 4-channel encoder motor driver over I2C
  - I2C0: **GP12 = SDA**, **GP13 = SCL**, 400 kHz, address `0x34`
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
- **Subscribes:** `/mecanumdrive` (`geometry_msgs/msg/Twist`) — body velocity
  command (`linear.x`, `linear.y` in m/s; `angular.z` in rad/s)
- **Publishes:** `/alfie/low/mecanumstate` (`alfie_msgs/msg/MecanumState`):
  pose, body velocity (both real distances) and board temperature at 50 Hz
- **Transport:** micro-ROS serial. The agent runs on `/dev/ttyAlfieD` at
  `1500000` baud (see `alfie_bringup`).
- Wheel order everywhere is **[FL, FR, RL, RR]**.
- **Watchdog:** if no command arrives for `WATCHDOG_TIMEOUT_MS` (500 ms) the
  velocity command is zeroed and the wheels stop.

## Calibration (must be done on hardware)

- **`COUNTS_PER_WHEEL_REV`** (`include/config.h`): encoder counts reported by
  reg `60` per full wheel-output revolution. Sets the commanded speed and the
  top-speed headroom against the ±100 pulses/10 ms register limit. It is an
  estimate (169:1 x 44) and it is wrong: the base moves 1.95x further per count.
  **Do not correct it**: the command path keeps it on purpose, because the
  GR00T demonstrations and teleoperation were recorded with a commanded
  0.1 m/s being a real ~0.2 m/s.
- **`ODOM_DISTANCE_SCALE`** (`include/config.h`, 1.95): the measured correction,
  applied to the odometry only, so the published pose and velocity are real
  distances. Measured with `ros2 run alfie_bringup odom_check spin` / `drive`
  (gyro and tape); after a change those should read wheel/gyro and real/wheel
  near 1.00. With 1.95 flashed they read 1.025 and 0.94, so the best figures
  for the next flash are a scale of 1.83 and a lever arm of 170 mm (now
  176.75); until then `alfie_bringup`'s odom_covariance_relay trims it
  (`twist_scale`, which must go back to 1.0 with that flash).
- **Channel map & direction** (`src/hiwonder_driver.cpp`): `MOTOR_CHANNEL_MAP`
  and `MOTOR_DIR_SIGN` map logical [FL, FR, RL, RR] onto the physical Hiwonder
  channels and fix each wheel's spin/count direction. `HIWONDER_ENCODER_POLARITY`
  in `config.h` flips the controller's global encoder sign.

## Build / flash

```
pio run -e mecanum              # build
pio run -e mecanum -t upload    # flash /dev/ttyAlfieD; stop the bringup first
```

Flash with the bringup stopped (the micro-ROS agent holds the port, and
uploads on a busy USB hub have left boards unable to enumerate until a power
cycle).

## Odometry

`include/wheel_odometry.h` (no Arduino dependencies). The pose is accumulated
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

`fix_atomic.py` (pre-build) strips micro-ROS's conflicting 64-bit atomic object;
`reboot_after_upload.py` (post-upload) jumps the board out of BOOTSEL into the app.

> Serial is the micro-ROS transport — **no `Serial.print` debugging**.

## References

- https://arduino-pico.readthedocs.io/en/latest/platformio.html
- https://docs.platformio.org/en/latest/core/installation/udev-rules.html
