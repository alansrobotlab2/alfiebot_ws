# Alfie services

Alfie's bringup runs as **user services**, one per group of nodes, all under
`alfie.target`. They start at boot without a login (linger is on for alfie)
and need no sudo to start, stop or read logs. Each group can be restarted on
its own while the rest keeps running.

## Daily use: the `alfie` command

```bash
alfie status                  # every group: enabled at boot, state, since
alfie start | stop | restart  # everything (alfie.target)
alfie restart depth camera    # just those groups
alfie logs                    # follow all groups' logs; `alfie logs agent` for one
alfie disable agent           # don't start it at boot or with `alfie start`
alfie enable agent            # back on
```

`alfie restart` (everything) and `alfie restart init` rerun robot_init, which
moves the arms and the back. The agent's `calibrate_back` skill ("calibrate
your back") restarts `alfie@init` the same way. So does `alfie start` after `alfie stop`, as a
fresh bringup always did; `alfie start` while things run leaves a completed
init (shown "active (exited)") alone. `alfie stop` waits until every group
has stopped (about 20 s; depth is the slowest).

Plain systemd works too: `systemctl --user restart alfie@depth`,
`journalctl --user -u alfie@depth -f`.

## Groups

| Group | What runs |
|---|---|
| `hw` | 5 micro-ROS agents, robot_state_publisher, master_low_status, pico_link_monitor, command_mux (e-stop), idle_behavior, gesture_node, jetson_stats, health_monitor |
| `init` | robot_init, once: head zero, arm tuck, back calibration |
| `camera` | stereo camera, calibrated CameraInfo |
| `odom` | imu_bridge, EKF |
| `audio` | TTS, audio publisher, reSpeaker control, LED ring |
| `foxglove` | foxglove_bridge, service_manager (the Foxglove Alfie Services panel's backend) |
| `groot_server` | GR00T inference server (1-4 min to load) |
| `groot` | GR00T client, episode recorder, VR teleop |
| `agent` | MLC LLM (~25 GB GPU), agent, ASR, wakeword |
| `perception` | room, face, pet, NanoOWL, senses |
| `depth` | stereo depth + nvblox, via its supervisor; gpu_mode |
| `nav` | RTAB-Map localization + Nav2 |
| `episode_manager` | GR00T episode manager, backend of the Foxglove Episode Manager panel |
| `servotool` | servotool, backend of the Foxglove Servo Tool panel; asleep until a panel connects |
| `gesture_editor` | gesture editor, backend of the Foxglove Gesture Editor panel; asleep until a panel connects |

Each group is `src/alfie_bringup/launch/bringup_<group>.launch.py`. Why some
things share a group: the LLM and the agent are restarted together (a lone
agent restart can wedge the LLM engine); the GR00T server is apart from the
client because it takes minutes to load. Order between groups doesn't matter:
nodes wait for each other over ROS (robot_init waits for the boards, the
startup sound for the GR00T client). The one ordering in the units: init
starts after hw (`After=alfie@hw.service`), and its startup sound waits for
the GR00T client only while `alfie@groot` is enabled.

The three tool groups at the end are Foxglove panels' backends. They're
separate groups so a tool can be restarted (or disabled) without touching the
robot. servotool and the gesture editor hold no subscriptions or timers until
a panel connects, and drop them again 30 s after the last panel leaves; they
move the robot only after "Take control" in their panel.

## The Alfie Services panel

The Foxglove extension's **Alfie Services** panel shows every group (boot,
state, since, CPU, memory, restarts) and starts, stops and restarts them, and
shows a group's recent log. Its backend is `service_manager`, in the
`foxglove` group, which runs the same `systemctl --user` commands as `alfie`
(with `--no-block`, so a job finishes even when it restarts the panel's own
connection). Group names and descriptions come from `alfie` and the table
above, so a new group shows up without changing either. From the panel you
can't stop `foxglove` itself or everything at once: either would cut the panel
off. Do those in a shell.

## Files

| File | |
|---|---|
| `user/alfie@.service` | template for every group: sources `alfie_env.sh`, runs `ros2 launch alfie_bringup bringup_<group>.launch.py` |
| `user/alfie@init.service.d/init.conf` | init runs once, never auto-restarts, shows `failed` when robot_init fails |
| `user/alfie.target` | all groups; wanted by the user manager's `default.target`, so it starts at boot |
| `alfie` | the control command (linked into `~/.local/bin`) |
| `install.sh` / `uninstall.sh` | install or remove the above |

How a group runs:
- **Environment:** a service gets none of the login shell's settings.
  `alfie_env.sh` (workspace root) sources ROS 2 Jazzy and the workspace and
  sets what every process must share (DDS discovery: SUBNET); the unit adds
  `~/.local/bin` to `PATH`.
- **Stopping:** SIGINT to `ros2 launch`, as Ctrl+C does; it stops its nodes
  within their own timeouts (depth: 20 s). Whatever is left after 30 s is
  killed, so GPU memory comes back.
- **Crashes:** single nodes respawn inside their launch (as before). If a
  whole launch dies, systemd restarts it after 10 s, and gives up after 5
  starts in 5 minutes (`failed`; `alfie start <group>` tries again).
- **Logs:** the journal (`alfie logs`), and per-node files in `~/.ros/log` as
  before.

## Installing

```bash
~/alfiebot_ws/systemd/install.sh
```

Copies the units into `~/.config/systemd/user`, links `alfie` into
`~/.local/bin`, and enables `alfie.target` and every group. It starts
nothing, so stop a manual bringup first, then `alfie start`. The units are
copied, not linked: **rerun `install.sh` after editing anything in
`user/`**. Changing a launch file or node only needs `colcon build` and
`alfie restart <group>`.

Starting at boot needs linger, once: `sudo loginctl enable-linger alfie`
(install.sh says so if it's off).

`uninstall.sh` stops and removes everything; bringup then runs only by hand.

## Manual bringup

With the services stopped, everything in one terminal as before:

```bash
alfie stop
ros2 launch alfie_bringup alfie_bringup.py [launch_agent:=false ...]
```

Don't run both: two copies of every node fight over the boards and the camera.

## Troubleshooting

- **A group is `failed`:** `alfie logs <group>` or
  `journalctl --user -u alfie@<group> -n 200`. To watch it fail in a terminal:
  `alfie stop <group>; ros2 launch alfie_bringup bringup_<group>.launch.py`.
- **robot_init failed:** `alfie@init` is `failed` and the e-stop is latched.
  Inspect the robot, `ros2 service call /alfie/estop_reset std_srvs/srv/Trigger`,
  then `alfie restart init`.
- **Nothing started after a reboot:** `loginctl show-user alfie -P Linger`
  must say `yes`; `systemctl --user is-enabled alfie.target` must say
  `enabled`.
- **Changed a unit file and nothing happened:** rerun `install.sh`.

## Other services here

- `foxglove-proxy.conf`: nginx in front of Foxglove, the episode manager,
  the servo tool and the gesture editor on https port 8082 (`FOXGLOVE-PROXY.md`).
- `zram-swap/`, `nvme-irq-heartbeat/`: system services with their own
  `install.sh` (sudo).
- `dds-buffers/`: 8 MB UDP receive buffers (sysctl), own `install.sh` (sudo).
  Without them rtabmap loses packets, gets TF late and logs "Could not convert
  rgb/depth msgs!". Drops per socket: last column of `/proc/net/udp`.
