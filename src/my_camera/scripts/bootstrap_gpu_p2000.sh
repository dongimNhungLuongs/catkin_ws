#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

echo "== [0] Check GPU/driver =="
if command -v nvidia-smi >/dev/null 2>&1; then
  nvidia-smi || true
  echo "NOTE: For CUDA 11.8 (cu118) you need NVIDIA driver >= 520.61.05."
else
  echo "WARNING: nvidia-smi not found. Install NVIDIA driver first."
fi

echo "== [1] Install system deps =="
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config git \
  python3-pip python3-venv python3-dev \
  libzbar0 libzbar-dev \
  software-properties-common

# Snap7 system library (required by python-snap7) :contentReference[oaicite:2]{index=2}
sudo add-apt-repository -y ppa:gijzelaar/snap7
sudo apt update
sudo apt install -y libsnap7-1 libsnap7-dev
  
echo "== [2] ROS deps via rosdep =="
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y

echo "== [3] Python venv (must see ROS python packages) =="
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip setuptools wheel

echo "== [4] Install PyTorch GPU cu118 =="
pip install -r requirements/torch-cu118.txt

echo "== [5] Install project pip deps =="
pip install -r requirements/base.txt

echo "== [6] Build catkin =="
source /opt/ros/${ROS_DISTRO:-noetic}/setup.bash
catkin_make

echo "DONE."
echo "Next run:"
echo "  source /opt/ros/${ROS_DISTRO:-noetic}/setup.bash"
echo "  source $WS_DIR/devel/setup.bash"
echo "  source $WS_DIR/.venv/bin/activate"
