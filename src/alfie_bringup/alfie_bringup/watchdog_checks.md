# Watchdog Health Checks

The watchdog health checks are integrated into the Master Status Node (`master_low_status.py`) to monitor the health of critical subsystems. The health check classes are defined in `watchdog_checks.py` and use the existing subscriptions in `master_low_status.py` to minimize load on the Pico boards and micro-ROS.

## Architecture

The watchdog functionality is split across two files:

- **`watchdog_checks.py`** - Contains all health check classes and configuration
- **`master_low_status.py`** - Integrates health checks using its existing topic subscriptions

This design allows the Master Status Node to:
1. Subscribe to the Pico boards' state topics and the Jetson state once (not duplicated)
2. Update health monitors in the same callbacks that process state data
3. Run health checks at 1Hz via a separate timer

## Watched Properties and Allowable Values

### Pico Board Monitoring

The gen2 boards stream their state at about 50 Hz. The drive board (`low/mecanumstate`) is watched for its temperature only.

| Property | Check Type | Expected/Threshold | Notes |
|----------|------------|-------------------|-------|
| **Left Arm / Right Arm / Head / Back Rate** | Rate | 50Hz ± 15Hz | Messages counted between two checks |
| **Left Arm / Right Arm / Head Voltage** | Voltage | 12.0V ± 1.0V | Every servo, trimmed mean over 1 s |
| **Board Temp** (left arm, right arm, head, back, mecanum) | Temperature | Warning ≥ 60°C, critical ≥ 70°C | RP2040 die temperature; rated to 85°C, ~50°C idle in the enclosure |

### Servo Health Monitoring

Each servo on the two arm boards and the head board is monitored for the following conditions:

| Property | Warning Threshold | Notes |
|----------|-------------------|-------|
| **Temperature** | ≥ 50°C | Per-servo temperature, trimmed mean over 1 s |
| **Status Code** | ≠ 0 | Any non-zero status is an error; bits decoded as voltage, sensor, temperature, current, angle, overload |
| **Current Draw** | ≥ 3000mA (3A) | Current consumption |

#### Arm Servos (left arm board, right arm board)

The arm firmware already merges the derived shoulder-pitch servo, so each arm reports 6 joints. Names are prefixed `L` or `R`.

| Index | Servo Name |
|-------|------------|
| 0 | Shoulder Yaw |
| 1 | Shoulder Pitch |
| 2 | Elbow Pitch |
| 3 | Wrist Pitch |
| 4 | Wrist Roll |
| 5 | Gripper |

#### Head Servos (head board)
| Index | Servo Name |
|-------|------------|
| 0 | Head Yaw |
| 1 | Head Pitch |
| 2 | Head Roll |

### Jetson Health Monitoring

#### Temperature Monitors

| Property | Warning | Critical | Notes |
|----------|---------|----------|-------|
| **CPU Temp** | ≥ 75°C | ≥ 85°C | Jetson CPU temperature; 70°C is only the Orin's hot-surface alert, it throttles at 99°C |
| **GPU Temp** | ≥ 75°C | ≥ 85°C | Jetson GPU temperature; 70°C is only the Orin's hot-surface alert, it throttles at 99°C |
| **Thermal Junction** | ≥ 85°C | ≥ 95°C | jtop's `tj` zone |

#### Resource Monitors

| Property | Warning | Critical | Notes |
|----------|---------|----------|-------|
| **RAM Usage** | ≥ 95% | ≥ 98% | System memory usage; the full stack sits near 88-92% by design |
| **Swap Usage** | ≥ 50% | ≥ 80% | Swap memory usage |
| **Disk Usage** | ≥ 80% | ≥ 95% | Root filesystem usage |
| **CPU Load** | ≥ 90% | ≥ 98% | Overall CPU utilization |

#### WiFi Monitor

| Property | Threshold | Notes |
|----------|-----------|-------|
| **Connection** | Must be connected | Reports CRITICAL if disconnected |
| **Signal Strength** | ≥ -75 dBm | Reports WARNING if signal is weaker |

## Subscribed Topics

All topics are subscribed by the Master Status Node (`master_low_status.py`), which shares the data with the watchdog health checks:

| Topic | Message Type | QoS | Used By |
|-------|--------------|-----|---------|
| `low/left_arm/armstate` | `alfie_msgs/ArmState` | BEST_EFFORT | Status + Watchdog + auto e-stop |
| `low/right_arm/armstate` | `alfie_msgs/ArmState` | BEST_EFFORT | Status + Watchdog + auto e-stop |
| `low/headstate` | `alfie_msgs/HeadState` | BEST_EFFORT | Status + Watchdog + auto e-stop |
| `low/backstate` | `alfie_msgs/BackState` | BEST_EFFORT | Status + Watchdog + tilt e-stop |
| `low/mecanumstate` | `alfie_msgs/MecanumState` | BEST_EFFORT | Status (republished as `low/odom`) + Watchdog |
| `low/jetsonstate` | `alfie_msgs/JetsonState` | BEST_EFFORT | Watchdog only (published at 1Hz by `jetson_stats`) |

## Check Rate

The watchdog performs health checks at **1 Hz** (once per second), while the Master Status Node publishes robot state at **50 Hz**.

## Diagnostic Timing

`DiagnosticTimingMonitor` is left from the gen1 servo driver boards (GDB), which reported their poll and update durations. The gen2 Pico boards report none, and `create_health_checks()` does not create it.

## Health Check Types

### RateMonitor
Monitors message reception rate for a topic. Reports error if rate deviates from expected by more than the tolerance.

### ServoVoltageMonitor
Monitors voltage levels for ALL servos on a board (the gen2 firmware reports volts). Reports error if any servo's trimmed-mean voltage over the last second deviates from expected by more than the tolerance.

### DiagnosticTimingMonitor
Gen1 only, not in use (see Diagnostic Timing).

### TemperatureMonitor
Monitors temperature values. Reports WARNING if above warn threshold, CRITICAL if above critical threshold.

### ThresholdMonitor
Monitors percentage values (0-100%). Reports WARNING if above warn threshold, CRITICAL if above critical threshold.

### WifiMonitor
Monitors WiFi connection status and signal strength. Reports CRITICAL if disconnected, WARNING if signal strength is below minimum.

### ServoMonitor
Monitors individual servo health including temperature, status codes, and current draw. Reports warnings for any servos exceeding thresholds. Its spike-rejected temperature (`filtered_temp()`) also feeds the auto e-stop.

## Auto E-stop

Separate from the logged checks, `master_low_status.py` publishes `estop` (latched, to the command_mux) on a servo fault or a tilt, and says why through TTS:

| Trigger | Trips | Warns first |
|---------|-------|-------------|
| Servo overload bit | held 3 s (`auto_estop_overload_sec`); grippers only warn | at 0.5 s |
| Servo firmware overtemperature bit | 3 messages in a row | - |
| Servo temperature (ServoMonitor's filtered value) | ≥ 65°C for 10 s | ≥ 60°C for 2 s |
| Torso tilt (back board's BNO085) | ≥ 5° for 0.1 s | ≥ 4° |

The thresholds are `auto_estop_*` parameters; `auto_estop_enabled` switches the servo checks off and `auto_estop_tilt_enabled` the tilt check (settable at runtime, e.g. to drive off a ramp after a trip).

## Module Structure

### `watchdog_checks.py`

Contains:
- `HealthCheck` - Abstract base class for all health checks
- `RateMonitor` - Message rate monitoring
- `ServoVoltageMonitor` - Per-servo voltage monitoring
- `DiagnosticTimingMonitor` - Gen1 GDB timing diagnostics (unused)
- `TemperatureMonitor` - Temperature threshold monitoring
- `ThresholdMonitor` - Percentage threshold monitoring
- `WifiMonitor` - WiFi connection and signal monitoring
- `ServoMonitor` - Per-servo health monitoring
- `LEFT_ARM_SERVO_NAMES` / `RIGHT_ARM_SERVO_NAMES` / `HEAD_SERVO_NAMES` - Servo name configurations
- `SERVO_STATUS_*` - Servo status bits (also used by the auto e-stop)
- `create_health_checks()` - Factory function to create all configured health checks

### `master_low_status.py`

Integrates watchdog by:
1. Importing `create_health_checks()` and `HealthCheck` from `watchdog_checks.py`
2. Initializing health checks in `__init__`
3. Updating health checks in the board and Jetson callbacks
4. Running `run_health_checks()` at 1Hz via timer

## Usage

The watchdog is now integrated into the Master Status Node, which runs in the `hw` bringup group:

```bash
ros2 run alfie_bringup master_low_status
```

All health check failures are logged as errors to the ROS2 logging system, every second while they last.

## Deprecated

The standalone `master_watchdog.py` node is deprecated. Its functionality has been merged into `master_low_status.py` to reduce duplicate topic subscriptions and system load.
