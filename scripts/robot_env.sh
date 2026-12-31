# shellcheck shell=bash
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Source this in every terminal on the robot, after scripts/setup_pi.sh:
#   source scripts/robot_env.sh
_omnibot_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ ! -f "$_omnibot_repo/install/setup.bash" ]; then
  echo "Not built yet. Run $_omnibot_repo/scripts/setup_pi.sh first." >&2
  unset _omnibot_repo
  return 1
fi
source /opt/ros/jazzy/setup.bash
[ -f "${ASTRA_WS:-$HOME/astra_ws}/install/setup.bash" ] &&
  source "${ASTRA_WS:-$HOME/astra_ws}/install/setup.bash"
source "$_omnibot_repo/install/setup.bash"
source "$_omnibot_repo/omnibot-ros2/omnibot_bringup/config/ros_domain.env"
# LeRobot for the arm driver, when setup_pi.sh --arm installed it.
[ -f "${LEROBOT_VENV:-$HOME/lerobot-venv}/bin/activate" ] &&
  source "${LEROBOT_VENV:-$HOME/lerobot-venv}/bin/activate"
unset _omnibot_repo
echo "OmniBot environment ready (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)."
