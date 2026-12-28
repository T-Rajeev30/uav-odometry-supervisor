#!/usr/bin/env bash
# Installs dependencies and builds the workspace. Target: Ubuntu 20.04 + ROS Noetic.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"

if [ ! -f /opt/ros/noetic/setup.bash ]; then
  echo "ROS Noetic not found in /opt/ros/noetic. Install it, or use the Dockerfile." >&2
  exit 1
fi
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
need=()
for p in build-essential python3-yaml python3-pytest ros-noetic-rosbag ros-noetic-roslaunch \
         ros-noetic-sensor-msgs ros-noetic-nav-msgs ros-noetic-message-generation ros-noetic-tf; do
  dpkg -s "$p" >/dev/null 2>&1 || need+=("$p")
done
if [ ${#need[@]} -gt 0 ]; then
  $SUDO apt-get update
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${need[@]}"
fi

source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
echo "Done. Start with ./run.sh [bag] [log_path]"
