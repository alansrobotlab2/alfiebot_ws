# 🛠️ Alfiebot Setup Guide

<div align="center">

**Complete installation and configuration guide for Alfiebot on NVIDIA Jetson**

[![Jetson](https://img.shields.io/badge/Platform-Jetson%20Orin-76B900.svg)](https://developer.nvidia.com/embedded/jetson-orin)
[![JetPack](https://img.shields.io/badge/JetPack-7.2-76B900.svg)](https://developer.nvidia.com/embedded/jetpack)
[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange.svg)](https://ubuntu.com/)

</div>

---

## 📋 Table of Contents

1. [Prerequisites](#-prerequisites)
2. [Initial System Configuration](#-initial-system-configuration)
3. [Development Tools](#-development-tools)
4. [JetPack Upgrade](#-jetpack-upgrade)
5. [ROS2 Installation](#-ros2-installation)
6. [Alfiebot Workspace Setup](#-alfiebot-workspace-setup)
7. [Hardware Configuration](#-hardware-configuration)
8. [AI/ML Models](#-aiml-models)
9. [Optional Components](#-optional-components)

---

## 🎯 Prerequisites

- **Hardware**: NVIDIA Jetson Orin device ([Seeed Studio reComputer](https://wiki.seeedstudio.com/recomputer_jetson_mini_getting_started) recommended)
- **OS**: Ubuntu 24.04 via JetPack 7.2 (pre-installed on Jetson)
- **Network**: Internet connection for downloads
- **Storage**: At least 64GB free space (128GB+ recommended)

---

## 🚀 Initial System Configuration

### 1. System Update

Update all packages to the latest versions:

```bash
sudo apt update
sudo apt install -y git git-lfs nano net-tools curl btop cmake htop stress-ng
sudo apt dist-upgrade -y
```

### 2. WiFi Configuration

Set WiFi to 2.4GHz band for better compatibility (optional):

```bash
sudo nmcli connection modify "ShoppingCart" 802-11-wireless.band bg
```

### 3. Disable Desktop Environment

Alfie runs headless. The login greeter (GDM, Xorg, a GNOME session and a second
PipeWire for the `gdm` user) otherwise holds about 0.3-0.6 GB:

```bash
sudo systemctl set-default multi-user.target   # later boots: no desktop
sudo systemctl stop gdm                        # now: stop the greeter and X
# back to the desktop: sudo systemctl set-default graphical.target && sudo systemctl start gdm
```

`systemctl disable gdm` does nothing on Ubuntu 24.04: `gdm.service` has no `[Install]`
section and is started through the `display-manager.service` link by `graphical.target`.
Nothing in the stack connects to X, and the NVIDIA services follow `default.target`, so
they start under either target.

### 4. Add Swap (zram)

JetPack 7 no longer sets up zram (the `nvzramconfig` service of earlier releases is
gone). Its only provision is a 2 GB `/swapfile` from a first-boot service, and on Alfie
that file was never made, so the robot ran with no swap at all (`swapon --show` prints
nothing). With the full stack up only about 5 GB stays available, so any spike ends in an
OOM kill, usually of the depth container or the LLM server. This adds 8 GB of compressed
swap in RAM with `vm.swappiness` 10, as a safety net: GPU memory cannot be swapped, and
sustained swapping stalls the control loops. Install it once the workspace is cloned
(see [Alfiebot Workspace Setup](#-alfiebot-workspace-setup)):

```bash
~/alfiebot_ws/systemd/zram-swap/install.sh   # asks for sudo; active at once and at boot
swapon --show; zramctl                       # check
# remove: ~/alfiebot_ws/systemd/zram-swap/install.sh --remove
```

Size and compressor are `ZRAM_SIZE` / `ZRAM_ALGO` in `alfie-zram-swap.service`.

### 5. Disable Suspend

Prevent system from sleeping during operation:

```bash
sudo systemctl mask suspend.target
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-timeout 0
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-timeout 0
```

### 6. NVMe Lost-Interrupt Heartbeat

The Orin's NVMe drive sometimes loses a completion interrupt (a known Jetson issue,
NVIDIA forum thread 380388). The kernel log shows
`nvme nvme0: I/O tag ... timeout, completion polled`. When it happens, a read hangs for up
to 30 s, and the root filesystem is on that drive. A small user service keeps every CPU's
NVMe queue busy with one 4 KiB `O_DIRECT` read every 50 ms, so a lost interrupt now costs
about 50 ms instead. It uses about 1% of one core. Install it once the workspace is cloned
(see [Alfiebot Workspace Setup](#-alfiebot-workspace-setup)):

```bash
sudo loginctl enable-linger $USER           # user services start at boot
~/alfiebot_ws/systemd/nvme-irq-heartbeat/install.sh
systemctl --user status nvme-irq-heartbeat  # check
# remove: ~/alfiebot_ws/systemd/nvme-irq-heartbeat/install.sh --remove
```

---

## 🔧 Development Tools

### Jetson Stats (jtop)

Monitor Jetson performance and status ([GitHub](https://github.com/rbonghi/jetson_stats)):

```bash
sudo apt install python3-pip
sudo pip3 install -U jetson-stats
sudo reboot
```

After reboot, run `jtop` to monitor CPU, GPU, memory, and power usage.

### Modern Shell Tools

#### eza (Modern ls replacement)

```bash
sudo apt update
sudo apt install -y gpg
sudo mkdir -p /etc/apt/keyrings
wget -qO- https://raw.githubusercontent.com/eza-community/eza/main/deb.asc | sudo gpg --dearmor -o /etc/apt/keyrings/gierens.gpg
echo "deb [signed-by=/etc/apt/keyrings/gierens.gpg] http://deb.gierens.de stable main" | sudo tee /etc/apt/sources.list.d/gierens.list
sudo chmod 644 /etc/apt/keyrings/gierens.gpg /etc/apt/sources.list.d/gierens.list
sudo apt update
sudo apt install -y eza
```

#### fastfetch (System information tool)

```bash
sudo add-apt-repository ppa:zhangsongcui3371/fastfetch
sudo apt update
sudo apt install fastfetch
```

### Oh My Zsh Configuration

Enhanced shell experience with autocompletion and syntax highlighting:

- [Oh My Zsh](https://ohmyz.sh/#install)
- [zsh-autosuggestions](https://github.com/zsh-users/zsh-autosuggestions)
- [zsh-syntax-highlighting](https://github.com/zsh-users/zsh-syntax-highlighting)
- [fast-syntax-highlighting](https://github.com/zdharma-continuum/fast-syntax-highlighting)

```bash
# Install and set Zsh as default shell
sudo apt install zsh
chsh -s /bin/zsh
exec zsh

# Install Oh My Zsh
rm -f ~/.zshrc
sh -c "$(curl -fsSL https://raw.githubusercontent.com/ohmyzsh/ohmyzsh/master/tools/install.sh)"

# Install plugins
git clone https://github.com/zsh-users/zsh-autosuggestions ${ZSH_CUSTOM:-~/.oh-my-zsh/custom}/plugins/zsh-autosuggestions
git clone https://github.com/zsh-users/zsh-syntax-highlighting.git ${ZSH_CUSTOM:-~/.oh-my-zsh/custom}/plugins/zsh-syntax-highlighting
git clone https://github.com/zdharma-continuum/fast-syntax-highlighting.git \
  ${ZSH_CUSTOM:-$HOME/.oh-my-zsh/custom}/plugins/fast-syntax-highlighting

# Configure theme and plugins
sed -i 's|robbyrussell|gnzh|g' ~/.zshrc
sed -i '/^plugins=(git)$/c\plugins=(\n    git\n    zsh-autosuggestions\n    zsh-syntax-highlighting\n    fast-syntax-highlighting\n)' ~/.zshrc

# Add aliases and autocomplete
echo "alias ls='eza -a --icons=always'" >> ~/.zshrc
echo 'eval "$(register-python-argcomplete3 ros2)"' >> ~/.zshrc
echo 'eval "$(register-python-argcomplete3 colcon)"' >> ~/.zshrc

source ~/.zshrc
```

---

## 🚀 JetPack Upgrade

> **JetPack 6 only.** JetPack 7.2 (L4T r39, Ubuntu 24.04) already ships the CUDA / cuDNN /
> TensorRT stack, so current units skip this. These steps upgraded a JetPack 6 (r36.4)
> install and are kept for Gen1 (Orin NX) units still on JetPack 6.

Upgrade to JetPack 6.2 for latest CUDA and compute capabilities ([Docs](https://docs.nvidia.com/jetson/jetpack/install-setup/index.html#upgradable-compute-stack)):

```bash
# Remove old CUDA dev packages
sudo apt remove -y nvidia-cuda-dev

# Clean apt cache
sudo apt clean
sudo rm -rf /var/lib/apt/lists/*

# Add JetPack 6.2 (r36.4) repositories
echo "deb https://repo.download.nvidia.com/jetson/common r36.4 main" | sudo tee -a /etc/apt/sources.list.d/nvidia-l4t-apt-source.list
echo "deb https://repo.download.nvidia.com/jetson/t234 r36.4 main" | sudo tee -a /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

# Install JetPack 6.2
sudo apt update
sudo apt install -y nvidia-jetpack nvidia-cuda-dev nvidia-cudnn

# Remove temporary repositories
sudo sed -i '/deb https:\/\/repo.download.nvidia.com\/jetson\/common r36.4 main/d' /etc/apt/sources.list.d/nvidia-l4t-apt-source.list
sudo sed -i '/deb https:\/\/repo.download.nvidia.com\/jetson\/t234 r36.4 main/d' /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

# Clean apt cache again
sudo apt clean
sudo rm -rf /var/lib/apt/lists/*

# Pin packages to prevent downgrades
sudo apt-mark hold nvidia-cuda-dev nvidia-cudnn

# Verify held packages
apt-mark showhold

# Verify repository configuration
cat /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

sudo reboot
```

---

## 🤖 ROS2 Installation

Install ROS2 Jazzy ([Official Docs](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)):

### 1. Configure Locale

```bash
locale  # Check for UTF-8

sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

locale  # Verify settings
```

### 2. Add ROS2 Repository

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y

# Get latest ROS apt source
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

### 3. Install ROS2 Jazzy

```bash
sudo apt update
sudo apt upgrade -y

# Install ROS2 Desktop (includes RViz, demos, tutorials)
sudo apt install ros-jazzy-desktop

# Install development tools
sudo apt install ros-dev-tools
```

### 4. Install Jetson Containers

Useful for containerized ML workloads ([GitHub](https://github.com/dusty-nv/jetson-containers)):

```bash
cd ~
git clone https://github.com/dusty-nv/jetson-containers
bash jetson-containers/install.sh
```

---

## 📦 Alfiebot Workspace Setup

### 1. Clone and Configure Workspace

```bash
cd ~
git clone https://github.com/alansrobotlab2/alfiebot_ws.git

# ROS2 Jazzy, the workspace and the ROS settings every Alfie process shares
# (alfie_env.sh; the bringup services source the same file)
echo '' >> ~/.zshrc
echo '# ROS2 Jazzy, alfiebot_ws and the shared ROS settings' >> ~/.zshrc
echo 'source ~/alfiebot_ws/alfie_env.sh' >> ~/.zshrc

source ~/.zshrc
```

### 2. Install Dependencies

```bash
cd ~/alfiebot_ws

# Install system dependencies
sudo apt-get install -y \
  portaudio19-dev \
  python3-pyaudio \
  python3-venv \
  python3-alsaaudio \
  hostapd \
  ros-jazzy-foxglove-bridge \
  ros-jazzy-depthai-ros \
  tmux \
  gcc-arm-none-eabi

# Install Python packages
pip3 install \
  pyusb \
  spidev \
  piper-tts \
  onnx \
  onnx-asr \
  silero-vad \
  pyqtdarktheme \
  pyserial

# Initialize rosdep
sudo rosdep init

# Register local rosdep rules for pip packages missing from upstream rosdistro
# (e.g. piper-tts, pyalsaaudio — used by alfie_tts)
echo "yaml file://$HOME/alfiebot_ws/rosdep/alfiebot-pip.yaml" | \
  sudo tee /etc/ros/rosdep/sources.list.d/50-alfiebot.list
rosdep update
```

### 3. Build Workspace

```bash
cd ~/alfiebot_ws

# Install ROS dependencies
rosdep install --from-paths src --ignore-src -y

# Build all packages
colcon build

source ~/.zshrc
```

### 4. Install micro-ROS

```bash
cd ~/alfiebot_ws

# Remove old micro-ROS if present
rm -rf ~/alfiebot_ws/src/micro_ros_setup
rm -rf ~/alfiebot_ws/src/uros

# Clone micro-ROS setup
git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup

# Update dependencies
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y

# Install pip (if not already installed)
sudo apt-get install python3-pip

# Build micro-ROS tools
colcon build
source install/setup.zsh

# Create and build micro-ROS agent
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

### 5. Install the Bringup Services

Bringup runs as user services, one per group of nodes, started at boot
without a login ([systemd/README.md](systemd/README.md)):

```bash
# Let user services run at boot without a login (once; headless robot)
sudo loginctl enable-linger $USER

# Copy the units, link the `alfie` command, enable every group
~/alfiebot_ws/systemd/install.sh
```

Start them once the hardware and models below are set up: `alfie start`,
then `alfie status`. From then on they start at every boot.

---

## 🔌 Hardware Configuration

### Seeed Studio ReSpeaker USB

Configure USB permissions for the ReSpeaker microphone array:

```bash
echo 'SUBSYSTEM=="usb", MODE="0666"' | sudo tee /etc/udev/rules.d/99-usb-all.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### Waveshare General Driver Board

Add user to dialout group for serial access to servo controllers:

```bash
sudo usermod -aG dialout $USER
# Log out and back in for changes to take effect
```

---

## 🧠 AI/ML Models

### LLM Model Conversion (MLC-LLM)

Convert language models for efficient inference on Jetson:

```bash
# Copy conversion script
cp ~/alfiebot_ws/src/alfie_llm/scripts/convert.sh ~/jetson-containers/data/

# Run MLC-LLM container
jetson-containers run dustynv/mlc:0.20.0-r36.4.0
```

> `r36.4` is a JetPack 6 image. On JetPack 7.2 `alfie_llm` serves from a custom mlc-llm build
> in `~/mlc-llm`.

Inside the container:

```bash
cd /data
# Convert your model (example: Qwen3-1.7B)
./convert.sh "Qwen/Qwen3-1.7B" "q4f16_1-MLC"
```

### Parakeet ASR Setup

Install ONNX Runtime with TensorRT support for speech recognition:

> **JetPack 7.2 / Python 3.12:** the alfiebot unit runs `onnxruntime-gpu` 1.24.0 (user site,
> `TensorrtExecutionProvider` + `CUDAExecutionProvider`). The 1.18.0 `cp310` wheel below is
> for JetPack 6 / Python 3.10 and will not install on JetPack 7.

```bash
# Downgrade NumPy for compatibility
pip3 install "numpy<2" huggingface_hub

# Remove incompatible versions
pip3 uninstall onnxruntime onnxruntime-gpu -y

# Download and install JetPack 6 wheel
wget https://nvidia.box.com/shared/static/48dtuob7meiw6ebgfsfqakc9vse62sg4.whl \
  -O onnxruntime_gpu-1.18.0-cp310-cp310-linux_aarch64.whl
pip3 install onnxruntime_gpu-1.18.0-cp310-cp310-linux_aarch64.whl

# Test installation
python3 -c "import onnxruntime as ort; print(ort.get_available_providers())"
```

**Expected output:**
```
['TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider']
```

---

## 🔧 Optional Components

> **Note**: The following components are not currently required for Alfiebot operation but may be useful for advanced development.

### Docker

Install Docker for containerized development ([Guide](https://www.digitalocean.com/community/tutorials/how-to-install-and-use-docker-on-ubuntu-22-04)):

```bash
sudo apt update
sudo apt install apt-transport-https ca-certificates curl software-properties-common

# Add Docker's official GPG key
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /usr/share/keyrings/docker-archive-keyring.gpg

# Add Docker repository
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/docker-archive-keyring.gpg] https://download.docker.com/linux/ubuntu $(lsb_release -cs) stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

# Install Docker
sudo apt update
apt-cache policy docker-ce
sudo apt-get install -y docker-ce=5:27.5\* docker-ce-cli=5:27.5\* --allow-downgrades

# Enable and start Docker
sudo systemctl enable docker
sudo systemctl start docker
sudo systemctl status docker

# Add user to docker group
sudo usermod -aG docker $USER
```

### uv (Python Package Manager)

Fast Python package installer ([Docs](https://docs.astral.sh/uv/)):

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

### Distrobox

Run different Linux distributions in containers ([Guide](https://nathanaelgandhi.com/computing/linux/2023/03/16/Setting-Up-Distrobox-on-Ubuntu-22.04.html)):

```bash
sudo add-apt-repository ppa:michel-slm/distrobox
sudo apt update
sudo apt install distrobox -y
```

Configure container registries:

```bash
sudo nano /etc/containers/registries.conf
```

Add:

```toml
unqualified-search-registries = ["docker.io", "quay.io", "ghcr.io", "nvcr.io"]
```

---

## ✅ Verification

After completing the setup, verify your installation:

```bash
# Check ROS2 installation
ros2 doctor

# Check Jetson status
jtop

# Check CUDA
nvcc --version

# List Alfiebot packages
ros2 pkg list | grep alfie

# Test workspace build
cd ~/alfiebot_ws
colcon build
```

---

## 🆘 Troubleshooting

### Common Issues

**Issue**: `colcon build` fails with missing dependencies
- **Solution**: Run `rosdep install --from-paths src --ignore-src -y` again

**Issue**: micro-ROS agent not building
- **Solution**: Ensure all ROS2 tools are installed: `sudo apt install ros-dev-tools`

**Issue**: ONNX Runtime not finding TensorRT
- **Solution**: Verify the JetPack CUDA/TensorRT installation and reboot

**Issue**: USB devices not accessible
- **Solution**: Check udev rules and ensure user is in correct groups (dialout, audio)

---

## 📚 Additional Resources

- [ROS2 Jazzy Documentation](https://docs.ros.org/en/jazzy/)
- [NVIDIA Jetson Documentation](https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit)
- [micro-ROS Documentation](https://micro.ros.org/)
- [Dusty-NV Jetson Containers](https://github.com/dusty-nv/jetson-containers)

---

## 🔄 Next Steps

After completing this setup:

1. **Test Hardware**: Verify all sensors and actuators
2. **Start Alfie**: `alfie start` (and from then on at every boot); `alfie status` to check
3. **Configure Models**: Download and convert your preferred LLM
4. **Calibrate Servos**: Use ServoTool to configure motor ranges
5. **Test Voice Pipeline**: Verify microphone → ASR → LLM → TTS flow

---

<div align="center">
  <sub>Setup guide last updated: October 2025</sub>
</div>
```
sudo systemctl mask suspend.target
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-timeout 0  
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-timeout 0
```


#### eza
```
sudo apt update  
sudo apt install -y gpg
sudo mkdir -p /etc/apt/keyrings
wget -qO- https://raw.githubusercontent.com/eza-community/eza/main/deb.asc | sudo gpg --dearmor -o /etc/apt/keyrings/gierens.gpg
echo "deb [signed-by=/etc/apt/keyrings/gierens.gpg] http://deb.gierens.de stable main" | sudo tee /etc/apt/sources.list.d/gierens.list
sudo chmod 644 /etc/apt/keyrings/gierens.gpg /etc/apt/sources.list.d/gierens.list
sudo apt update
sudo apt install -y eza
```


#### fastfetch
```
sudo add-apt-repository ppa:zhangsongcui3371/fastfetch
sudo apt update
sudo apt install fastfetch
```

#### oh my zsh
https://ohmyz.sh/#install
https://github.com/zsh-users/zsh-autosuggestions/blob/master/INSTALL.md
https://github.com/zsh-users/zsh-syntax-highlighting/blob/master/INSTALL.md
https://github.com/zdharma-continuum/fast-syntax-highlighting?tab=readme-ov-file#installation

```
sudo apt install zsh
chsh -s /bin/zsh
exec zsh

rm ~/.zshrc

sh -c "$(curl -fsSL https://raw.githubusercontent.com/ohmyzsh/ohmyzsh/master/tools/install.sh)"
git clone https://github.com/zsh-users/zsh-autosuggestions ${ZSH_CUSTOM:-~/.oh-my-zsh/custom}/plugins/zsh-autosuggestions
git clone https://github.com/zsh-users/zsh-syntax-highlighting.git ${ZSH_CUSTOM:-~/.oh-my-zsh/custom}/plugins/zsh-syntax-highlighting
git clone https://github.com/zdharma-continuum/fast-syntax-highlighting.git \
  ${ZSH_CUSTOM:-$HOME/.oh-my-zsh/custom}/plugins/fast-syntax-highlighting
# update theme to gnzh
sed -i 's|robbyrussell|gnzh|g' ~/.zshrc
# enable the plugins
sed -i '/^plugins=(git)$/c\plugins=(\n    git\n    zsh-autosuggestions\n    zsh-syntax-highlighting\n    fast-syntax-highlighting\n)' ~/.zshrc
# add alias for eza
echo "alias ls='eza -a --icons=always'" >> ~/.zshrc

# enable arg autocomplete for zsh
echo 'eval "$(register-python-argcomplete3 ros2)"' >> ~/.zshrc
echo 'eval "$(register-python-argcomplete3 colcon)"' >> ~/.zshrc
```


#### Upgrade Jetpack compute to 6.2 (JetPack 6 / Gen1 only — not needed on JetPack 7.2)
https://docs.nvidia.com/jetson/jetpack/install-setup/index.html#upgradable-compute-stack

```
sudo apt remove -y nvidia-cuda-dev

# let's clean out the apt lists details
sudo apt clean                       # drop any stale partials
sudo rm -rf /var/lib/apt/lists/*

sudo echo "deb https://repo.download.nvidia.com/jetson/common r36.4 main" | sudo tee -a /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

sudo echo "deb https://repo.download.nvidia.com/jetson/t234 r36.4 main" | sudo tee -a /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

sudo apt update

sudo apt install -y nvidia-jetpack nvidia-cuda-dev nvidia-cudnn

# now take out those r36.4 lines so you don't bunk anything else up
sudo sed -i '/deb https:\/\/repo.download.nvidia.com\/jetson\/common r36.4 main/d' /etc/apt/sources.list.d/nvidia-l4t-apt-source.list
sudo sed -i '/deb https:\/\/repo.download.nvidia.com\/jetson\/t234 r36.4 main/d' /etc/apt/sources.list.d/nvidia-l4t-apt-source.list

# let's clean out the apt lists details again
sudo apt clean                       # drop any stale partials
sudo rm -rf /var/lib/apt/lists/*

# pin these packages 
# as the version number format changed
# and they'll get downgraded during apt upgrade
sudo apt-mark hold nvidia-cuda-dev
sudo apt-mark hold nvidia-cudnn
apt-mark showhold

cat /etc/apt/sources.list.d/nvidia-l4t-apt-source.list 
```


#### ROS2 Jazzy (24.04)
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
```
locale  # check for UTF-8

sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

locale  # verify settings

sudo apt install software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update

sudo apt upgrade

sudo apt install ros-jazzy-desktop

sudo apt install ros-dev-tools
```

#### jetson-containers
https://github.com/dusty-nv/jetson-containers
```
# install the container tools
cd ~
git clone https://github.com/dusty-nv/jetson-containers
bash jetson-containers/install.sh
```


#### set up alfiebot_ws
```
cd ~
git clone https://github.com/alansrobotlab2/alfiebot_ws.git

echo '' >> ~/.zshrc
echo '# sourcing for ros2 jazzy and alfiebot_ws packages' >> ~/.zshrc
echo 'source /opt/ros/jazzy/setup.zsh' >> ~/.zshrc
echo 'source ~/alfiebot_ws/install/setup.zsh' >> ~/.zshrc

source ~/.zshrc

cd ~/alfiebot_ws
colcon build
source ~/.zshrc

# some more installs
sudo apt-get install portaudio19-dev python3-pyaudio python3-venv hostapd ros-jazzy-foxglove-bridge ros-jazzy-depthai-ros tmux gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
 
pip3 install pyusb spidev piper-tts pyalsaaudio onnx onnx-asr silero-vad pyqtdarktheme pyserial esptool

sudo rosdep init
rosdep update

rm -rf ~/alfiebot_ws/src/micro_ros_setup
rm -rf ~/alfiebot_ws/src/uros

cd ~/alfiebot_ws
git clone -b $ROS_DISTRO https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup

# Update dependencies using rosdep
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y

# Install pip
sudo apt-get install python3-pip

# Build micro-ROS tools and source them
colcon build

ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

#### seeedstudio respeaker usb setup
```
echo 'SUBSYSTEM=="usb", MODE="0666"' | sudo tee /etc/udev/rules.d/99-usb-all.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

#### set up access to usbserial for the Waveshare General Driver Board
```
sudo usermod -aG dialout $USER
```

#### convert your llm model of choice to mlc_llm
```
cp ~/alfiebot_ws/src/alfie_llm/scripts/convert.sh ~/jetson-containers/data/

jetson-containers run \
  dustynv/mlc:0.20.0-r36.4.0
```
(`r36.4` is a JetPack 6 image. On JetPack 7.2 `alfie_llm` serves from a custom mlc-llm build in `~/mlc-llm`.)
then...
```
cd /data
./convert.sh "Qwen/Qwen3-1.7B" "q4f16_1-MLC"
```

#### set up for parakeet asr
> **JetPack 7.2 / Python 3.12:** the alfiebot unit runs `onnxruntime-gpu` 1.24.0 (user site,
> `TensorrtExecutionProvider` + `CUDAExecutionProvider`). The 1.18.0 `cp310` wheel below is
> for JetPack 6 / Python 3.10 and will not install on JetPack 7.
```
# Downgrade to NumPy 1.x (compatible with the pre-built wheel) 
pip3 install "numpy<2" huggingface_hub

# Remove the wrong version
pip3 uninstall onnxruntime onnxruntime-gpu -y

# Download and install the Python 3.10 wheel for JetPack 6
wget https://nvidia.box.com/shared/static/48dtuob7meiw6ebgfsfqakc9vse62sg4.whl -O onnxruntime_gpu-1.18.0-cp310-cp310-linux_aarch64.whl
pip3 install onnxruntime_gpu-1.18.0-cp310-cp310-linux_aarch64.whl

# Test it
python3 -c "import onnxruntime as ort; print(ort.get_available_providers())"
```

You should now see:
```
['TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider']
```
## Everything below is not currently necessary

#### docker
https://www.digitalocean.com/community/tutorials/how-to-install-and-use-docker-on-ubuntu-22-04
```
sudo apt update
sudo apt install apt-transport-https ca-certificates curl software-properties-common
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /usr/share/keyrings/docker-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/docker-archive-keyring.gpg] https://download.docker.com/linux/ubuntu $(lsb_release -cs) stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt update
apt-cache policy docker-ce
sudo apt-get install -y docker-ce=5:27.5\* docker-ce-cli=5:27.5\* --allow-downgrades
sudo systemctl enable docker
sudo systemctl start docker
sudo systemctl status docker
sudo usermod -aG docker $USER 
```

#### uv
https://docs.astral.sh/uv/getting-started/installation/
```
curl -LsSf https://astral.sh/uv/install.sh | sh
```


#### distrobox
https://nathanaelgandhi.com/computing/linux/2023/03/16/Setting-Up-Distrobox-on-Ubuntu-22.04.html
```
sudo add-apt-repository ppa:michel-slm/distrobox
sudo apt update
sudo apt install distrobox -y
```

sudo nano /etc/containers/registries.conf
add
```
unqualified-search-registries = ["docker.io", "quay.io", "ghcr.io", "nvcr.io"]
```

