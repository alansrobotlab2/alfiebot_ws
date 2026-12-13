# Alfie's ROS environment: ROS 2 Jazzy, the alfiebot_ws overlay, and the
# settings every Alfie process must share. Source it from zsh or bash:
#   ~/.zshrc:       source ~/alfiebot_ws/alfie_env.sh
#   systemd unit:   ExecStart=/bin/bash -c 'source /home/alfie/alfiebot_ws/alfie_env.sh && exec ros2 launch ...'
# Every process must agree on these settings, or nodes will not discover
# each other.

_alfie_ws="${ALFIE_WS:-$HOME/alfiebot_ws}"
if [ -n "$ZSH_VERSION" ]; then _alfie_sh=zsh; else _alfie_sh=bash; fi

source "/opt/ros/jazzy/setup.$_alfie_sh"
if [ -f "$_alfie_ws/install/setup.$_alfie_sh" ]; then
  source "$_alfie_ws/install/setup.$_alfie_sh"
else
  echo "alfie_env: $_alfie_ws/install not built yet; ROS 2 Jazzy only" >&2
fi

# DDS discovery range. NOT LOCALHOST: with Fast DDS that drops multicast and
# probes only the first few localhost participant ports, so with Alfie's ~40
# processes the later ones (arm agents, camera, depth) never discover each
# other (tried 2026-12-12: robot_init timed out on the arms, no depth).
# Exported explicitly so re-sourcing resets a shell that has another value.
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

unset _alfie_ws _alfie_sh
