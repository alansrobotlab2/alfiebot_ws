#!/usr/bin/env bash
# Install Isaac ROS 4.6 ESS (DNN stereo depth) + nvblox natively on Alfie
# (Jetson AGX Orin, JetPack 7.2, ROS 2 Jazzy) in the CLI's "venv" mode.
#
# Deviations from the upstream getting-started guide, on purpose:
#  - 00-alfie-isaac-ros.pref allow-lists only Isaac ROS / nvblox packages from
#    the Isaac repo. Unpinned, it would replace ros-jazzy-launch (ships 99.0.0)
#    and several Ubuntu python3-* packages on the next `apt upgrade`.
#  - No `apt-get remove libopencv* opencv*`: that would take out cv_bridge and
#    nvidia-jetpack. Isaac ROS links the Ubuntu OpenCV 4.6 runtime, which is
#    already installed next to JetPack's 4.8 dev package; the pref keeps 4.8.
#  - The CUDA SBSA repo is NOT added. Only libnvshmem3 is needed from it, so
#    it is fetched once through a throwaway apt config. Leaving the repo
#    enabled makes apt want to swap ~26 installed CUDA libs for Jetson builds.
#  - isaac-ros-nvblox (metapackage) is skipped: it drags in the examples and
#    Triton (~2 GB). nvblox_ros + nvblox_nav2 are all we need.
#
# Usage: sudo ./install_isaac_ros.sh
set -euo pipefail

if [[ $EUID -ne 0 || -z "${SUDO_USER:-}" ]]; then
    echo "run with sudo from your normal user (isaac-ros init needs SUDO_USER)" >&2
    exit 1
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RELEASE="release-4.6"
KEYRING=/usr/share/keyrings/nvidia-isaac-ros.gpg
LIST=/etc/apt/sources.list.d/nvidia-isaac-ros.list

echo "== Isaac ROS apt repo ($RELEASE) + Alfie pin"
install -m 0644 "$HERE/00-alfie-isaac-ros.pref" /etc/apt/preferences.d/00-alfie-isaac-ros.pref
if [[ ! -s $KEYRING ]]; then
    curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | gpg --dearmor -o "$KEYRING"
fi
echo "deb [signed-by=$KEYRING] https://isaac.download.nvidia.com/isaac-ros/$RELEASE noble-jetpack main" > "$LIST"
apt-get update

echo "== Isaac ROS CLI (venv mode)"
apt-get install -y --no-install-recommends isaac-ros-cli
isaac-ros init venv --yes

echo "== libnvshmem3 from the CUDA SBSA repo (one-off, repo not kept)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
mkdir -p "$TMP/lists/partial" "$TMP/debs"
# apt fetches as the sandboxed _apt user
chmod 0755 "$TMP"
chown -R _apt "$TMP/lists" "$TMP/debs"
curl -fsSL -o "$TMP/keyring.deb" \
    https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/sbsa/cuda-keyring_1.1-1_all.deb
dpkg-deb -x "$TMP/keyring.deb" "$TMP/keyring"
echo "deb [signed-by=$TMP/keyring/usr/share/keyrings/cuda-archive-keyring.gpg] https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/sbsa/ /" > "$TMP/cuda.list"
CUDA_APT=(-o Dir::Etc::SourceList="$TMP/cuda.list" -o Dir::Etc::SourceParts=/dev/null
          -o Dir::State::Lists="$TMP/lists")
apt-get "${CUDA_APT[@]}" update
(cd "$TMP/debs" && apt-get "${CUDA_APT[@]}" download libnvshmem3-cuda-13 libnvshmem3-dev-cuda-13)

echo "== ESS + nvblox"
apt-get install -y --no-install-recommends \
    "$TMP"/debs/*.deb \
    ros-jazzy-isaac-ros-ess \
    ros-jazzy-isaac-ros-ess-models-install \
    ros-jazzy-isaac-ros-image-proc \
    ros-jazzy-isaac-ros-stereo-image-proc \
    ros-jazzy-nvblox-ros \
    ros-jazzy-nvblox-nav2 \
    ros-jazzy-compressed-image-transport

echo
echo "Done. Next, as $SUDO_USER (not root), fetch the ESS models + build engines:"
echo "  $HERE/install_ess_models.sh"
echo "Log out/in once so the isaac-ros-cli group membership applies."
