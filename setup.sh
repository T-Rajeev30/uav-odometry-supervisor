#!/usr/bin/env bash
# Installs dependencies and builds the workspace.
#   ROS Noetic installed (Ubuntu 20.04): native catkin build.
#   Otherwise (e.g. Ubuntu 22.04, which has no Noetic packages): the same build inside Docker.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"

if [ ! -f /opt/ros/noetic/setup.bash ]; then
  echo "ROS Noetic not found, building the Docker image instead."
  if ! command -v docker >/dev/null; then
    $SUDO apt-get -o Acquire::Retries=5 update
    $SUDO env DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=5 install -y docker.io
  fi
  DOCKER="docker"; docker info >/dev/null 2>&1 || DOCKER="$SUDO docker"
  $DOCKER build -t uav-supervisor .
  echo "Done. Start with ./run.sh [bag] [log_path]"
  exit 0
fi

need=()
for p in build-essential python3-yaml python3-pytest ros-noetic-rosbag ros-noetic-roslaunch \
         ros-noetic-sensor-msgs ros-noetic-nav-msgs ros-noetic-message-generation ros-noetic-tf; do
  dpkg -s "$p" >/dev/null 2>&1 || need+=("$p")
done
if [ ${#need[@]} -gt 0 ]; then
  $SUDO apt-get -o Acquire::Retries=5 update
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=5 install -y --no-install-recommends "${need[@]}"
fi

source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
echo "Done. Start with ./run.sh [bag] [log_path]"
