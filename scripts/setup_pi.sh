#!/usr/bin/env bash
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Set up OmniBot on a Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy.
# Safe to run again. See docs/pi-setup.md.
#
#   ./scripts/setup_pi.sh            base, cameras, mapping, tablet gateway
#   ./scripts/setup_pi.sh --arm      also LeRobot for the SO-101 arm (about 2 GB)
#   ./scripts/setup_pi.sh --no-astra skip the depth camera driver
set -eo pipefail

ARM=false
ASTRA=true
for arg in "$@"; do
  case "$arg" in
    --arm) ARM=true ;;
    --no-astra) ASTRA=false ;;
    *) echo "Unknown option: $arg" >&2; exit 2 ;;
  esac
done

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ASTRA_WS="${ASTRA_WS:-$HOME/astra_ws}"
LEROBOT_VENV="${LEROBOT_VENV:-$HOME/lerobot-venv}"
WORKERS="${WORKERS:-2}"
ASTRA_COMMIT=f7e71d9ce806e788cb48d8580aac2c778fba4214
SUDO=""
[ "$(id -u)" -eq 0 ] || SUDO=sudo

step() { printf '\n== %s\n' "$*"; }

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy is not installed in /opt/ros/jazzy. Install it first:" >&2
  echo "https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html" >&2
  exit 1
fi
if [ -n "${VIRTUAL_ENV:-}" ]; then
  echo "Run 'deactivate' first: ROS must be built outside a virtual environment." >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

step "System packages"
$SUDO apt-get update
$SUDO apt-get install -y python3-colcon-common-extensions python3-rosdep \
  python3-pip python3-venv git openssl
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || $SUDO rosdep init
rosdep update
rosdep install --from-paths "$REPO/src" --ignore-src -y --rosdistro jazzy

step "Tablet gateway"
python3 -m pip install --user --break-system-packages -e "$REPO/ohho-gateway"

if $ASTRA; then
  step "Astra depth camera driver"
  $SUDO apt-get install -y libgflags-dev libgoogle-glog-dev nlohmann-json3-dev \
    libusb-1.0-0-dev libuvc-dev libeigen3-dev ros-jazzy-cv-bridge \
    ros-jazzy-image-geometry ros-jazzy-camera-info-manager \
    ros-jazzy-image-transport ros-jazzy-image-publisher \
    ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-eigen
  src="$ASTRA_WS/src/ros2_astra_camera"
  if [ ! -d "$src/.git" ]; then
    mkdir -p "$ASTRA_WS/src"
    git clone https://github.com/orbbec/ros2_astra_camera.git "$src"
    git -C "$src" checkout --detach "$ASTRA_COMMIT"
  fi
  # This commit targets older ROS 2 releases. Jazzy renamed two headers and a
  # type, and GCC 13 no longer pulls in <cstdint>. Each edit is safe to repeat.
  grep -rlE '(image_geometry/pinhole_camera_model|cv_bridge/cv_bridge)\.h[>"]' "$src/astra_camera" |
    xargs -r sed -i -E 's#(image_geometry/pinhole_camera_model|cv_bridge/cv_bridge)\.h([>"])#\1.hpp\2#'
  grep -rl OnParametersSetCallbackType "$src/astra_camera" |
    xargs -r sed -i 's/OnParametersSetCallbackType/OnSetParametersCallbackType/g'
  constants="$src/astra_camera/include/astra_camera/constants.h"
  grep -q '<cstdint>' "$constants" || sed -i '0,/#pragma once/s//#pragma once\n#include <cstdint>/' "$constants"
  grep -q '<cstdint>' "$constants" || { echo "Could not patch $constants" >&2; exit 1; }
  (cd "$ASTRA_WS" && colcon build --parallel-workers 1 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release)
  $SUDO install -D -m 644 "$src/astra_camera/scripts/56-orbbec-usb.rules" \
    /etc/udev/rules.d/56-orbbec-usb.rules
  $SUDO udevadm control --reload-rules 2>/dev/null || true
  $SUDO udevadm trigger 2>/dev/null || true
fi

step "OmniBot"
(cd "$REPO" && colcon build --symlink-install --base-paths src --parallel-workers "$WORKERS")

if $ARM; then
  step "LeRobot for the arm"
  # A separate environment: installed system-wide, pip stops at Ubuntu's own
  # 'packaging'. --system-site-packages lets the arm driver still see ROS.
  # numpy stays below 2 because ROS Jazzy is built against 1.x.
  [ -d "$LEROBOT_VENV" ] || python3 -m venv --system-site-packages "$LEROBOT_VENV"
  "$LEROBOT_VENV/bin/python" -m pip install 'lerobot[feetech]==0.3.3' 'numpy<2'
  "$LEROBOT_VENV/bin/python" -c 'import lerobot.motors.feetech'
fi

step "Device access"
$SUDO usermod -aG dialout,video,input "$(id -un)"

step "Done"
echo "Log out and in again once, so the serial and camera permissions apply."
echo "Then, in every terminal:  source $REPO/scripts/robot_env.sh"
