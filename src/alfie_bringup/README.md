# Alfie Bringup Package

This package contains the main launch file and configuration for bringing up the Alfie robot system.

## Overview

The `alfie_bringup` package orchestrates all the necessary nodes and components to run the Alfie robot, including:

- Micro-ROS agents for firmware communication
- Master status and command nodes
- Text-to-Speech (TTS) system
- Audio capture and publishing
- Automatic Speech Recognition (ASR)
- Large Language Model (LLM) integration
- Camera and sensor drivers
- Foxglove bridge for visualization

## Manual Launch

To manually start all Alfie systems:

```bash
cd ~/alfiebot_ws
source install/setup.bash
ros2 launch alfie_bringup alfie_bringup.py
```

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

Yaw comes from the gyro. The demonstration bags show real turns at about 1.95x
the commanded rate, and the gyro's integral matches the BNO085's own
quaternion to within 1 %. The wheels' yaw rate is weighted at under 0.2 %, so
it only holds yaw while the IMU is missing.

Measured on the robot (2026-12-06). `odom_check spin`, 360 degrees each way,
ending on the tape mark: the gyro is right, real turns are 1.98x the command,
and the wheel odometry reports 60 % of a real turn. `odom_check drive` over
0.5 m with a tape: real distance is 1.97x (forward) and 1.98x (back) the
command, and 1.65x and 1.50x the wheel odometry.

So the base moves 1.98x what it is told, in every direction measured. The
firmware is left as it is, because GR00T and teleoperation were recorded at
that scale (their base velocities are commands: the real speed is double).
Instead:

- the nav guard multiplies Nav2's commands by 0.505 (`cmd_scale_linear`,
  `cmd_scale_angular`), so Nav2's speeds are real speeds;
- the drive board's firmware reports odometry in real distances
  (`ODOM_DISTANCE_SCALE` 1.95 in picomecanumdriver's `config.h`, applied to
  the odometry only). The relay's `twist_scale` (0.94, 0.94, 0.975) trims the
  residual measured afterwards, without flashing again.

That firmware also replaced how the odometry is computed: the old one read
8 % to 26 % fast, differently on every run. With the new one the two turn
directions agree to 0.5 % (wheel/gyro 1.022 and 1.027) and the two straight
legs to 1.5 % (real/wheel 0.934 and 0.948 over 0.5 m). The trim applies on
the EKF path only: with `use_ekf:=false` the board's own pose is used, which
reads 6 % long. Strafing has not been measured.

`ros2 run alfie_bringup odom_check spin` measures the real turn (by the
gyro) against the wheel odometry and the command. `odom_check drive` drives
by the wheel odometry; check the distance with a tape. Both need room around
the robot, and the joystick or VR can override them at any time.

`imu_bridge` and the relay publish RELIABLE. robot_localization's RELIABLE
subscriptions never match a BEST_EFFORT publisher, and before this change the
EKF got no gyro at all.

## Automatic Startup on Boot

For production use, you can configure Alfie to start automatically when the Jetson boots.

### Installation

Navigate to the systemd directory and run the installer:

```bash
cd ~/alfiebot_ws/src/alfie_bringup/systemd
./install.sh
```

The installer will:
- Add your user to required groups (video, dialout, i2c, gpio)
- Install the systemd service
- Configure it to start on boot with a 10-second delay
- Optionally start the service immediately

### Quick Control

Use the control script for easy service management:

```bash
cd ~/alfiebot_ws/src/alfie_bringup/systemd

# Show status
./alfie-control.sh status

# Start/stop/restart
./alfie-control.sh start
./alfie-control.sh stop
./alfie-control.sh restart

# View logs
./alfie-control.sh logs      # Live logs
./alfie-control.sh recent    # Recent logs

# Enable/disable autostart
./alfie-control.sh enable
./alfie-control.sh disable
```

### Service Management

Standard systemd commands:

```bash
# Check status
sudo systemctl status alfiebot.service

# Start/stop/restart
sudo systemctl start alfiebot.service
sudo systemctl stop alfiebot.service
sudo systemctl restart alfiebot.service

# Enable/disable autostart
sudo systemctl enable alfiebot.service
sudo systemctl disable alfiebot.service

# View logs
sudo journalctl -u alfiebot.service -f
```

### Uninstallation

To remove the autostart service:

```bash
cd ~/alfiebot_ws/src/alfie_bringup/systemd
./uninstall.sh
```

## Detailed Documentation

For complete documentation on the systemd service, including:
- Troubleshooting
- Configuration options
- Log management
- Security settings

See: [systemd/README.md](systemd/README.md)

## Package Contents

- `launch/alfie_bringup.py` - Main launch file
- `systemd/` - Autostart service files
  - `alfiebot.service` - Systemd service unit file
  - `install.sh` - Installation script
  - `uninstall.sh` - Uninstallation script
  - `alfie-control.sh` - Quick control script
  - `README.md` - Detailed systemd documentation

## Requirements

- ROS2 Jazzy
- Built workspace with all Alfie packages
- User account with access to required hardware groups
- Network connectivity (for remote features)

## Troubleshooting

### Service won't start

1. Check logs: `sudo journalctl -u alfiebot.service -n 200`
2. Test manually: `ros2 launch alfie_bringup alfie_bringup.py`
3. Verify build: `cd ~/alfiebot_ws && colcon build`

### Permission issues

Ensure your user is in required groups:
```bash
sudo usermod -a -G video,dialout,i2c,gpio $USER
# Log out and back in for changes to take effect
```

### Hardware not ready

If USB devices aren't ready at startup, increase the delay in the service file:
```bash
sudo nano /etc/systemd/system/alfiebot.service
# Change: ExecStartPre=/bin/sleep 10
# To:     ExecStartPre=/bin/sleep 20
sudo systemctl daemon-reload
sudo systemctl restart alfiebot.service
```

## Support

For issues or questions, check:
1. Service logs: `sudo journalctl -u alfiebot.service -f`
2. Individual node logs in the journal
3. Manual launch to identify specific problems
