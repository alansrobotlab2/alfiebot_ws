#!/usr/bin/env bash
# Download the ESS / light ESS ONNX models and build their TensorRT engines.
# Run as your normal user after install_isaac_ros.sh (takes a few minutes).
#
# Models land in $ISAAC_ROS_WS/isaac_ros_assets/models/dnn_stereo_disparity/,
# default ~/isaac_ros. The upstream script calls `python3` for an onnx graph
# fix-up; onnx only exists in the Isaac ROS venv, so put that python first.
set -euo pipefail

export ISAAC_ROS_WS="${ISAAC_ROS_WS:-$HOME/isaac_ros}"
VENV=/var/lib/isaac-ros-cli/isaac-ros
mkdir -p "$ISAAC_ROS_WS"

set +u
source /opt/ros/jazzy/setup.bash
set -u
PATH="$VENV/bin:$PATH" ros2 run isaac_ros_ess_models_install install_ess_models.sh --eula

ls -la "$ISAAC_ROS_WS/isaac_ros_assets/models/dnn_stereo_disparity/"*/
