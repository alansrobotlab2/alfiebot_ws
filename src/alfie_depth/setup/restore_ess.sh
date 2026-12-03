#!/usr/bin/env bash
# Put ESS + the Isaac TensorRT node back after an `apt dist-upgrade` removed them
# (2026-11-20: JetPack 7.2.2 pulls TensorRT 11.4; Isaac ROS 4.6 needs 10.16), then
# hold the packages so it can't happen again. Models/engines in ~/isaac_ros stay.
# Simulates first and stops if apt would REMOVE anything. To undo the holds:
# apt-mark unhold <the packages below>.
#
# Usage: sudo ./restore_ess.sh
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo "run with sudo" >&2; exit 1; }

V=10.16.2.10-1+cuda13.2
TRT=(tensorrt libnvinfer-bin libnvinfer-dev libnvinfer-lean-dev libnvinfer-plugin-dev
     libnvinfer-vc-plugin-dev libnvinfer-dispatch-dev libnvonnxparsers-dev
     python3-libnvinfer python3-libnvinfer-dev libnvinfer-headers-dev
     libnvinfer-headers-plugin-dev libnvinfer-headers-python-plugin-dev
     libnvinfer-safe-headers-dev)
ISAAC=(ros-jazzy-isaac-ros-ess ros-jazzy-isaac-ros-tensor-rt
       ros-jazzy-isaac-ros-dnn-stereo-decoder)
OPTS=(install --allow-downgrades --no-install-recommends "${ISAAC[@]}" "${TRT[@]/%/=$V}")

plan="$(apt-get -s "${OPTS[@]}")"
grep -E '^(Inst|Remv)|upgraded' <<<"$plan"
if grep -q '^Remv' <<<"$plan"; then
    echo "apt would remove packages; stopping without changes" >&2
    exit 1
fi
apt-get "${OPTS[@]}"
apt-mark hold "${ISAAC[@]}" "${TRT[@]}" libnvinfer10
