#!/usr/bin/env bash
# ./run.sh                       start the node, play the bag yourself
# ./run.sh flight.bag [log]      also play the bag (with /clock)
# LOG_PATH=/some/file ./run.sh   change the log without giving a bag
# RATE=5 ./run.sh flight.bag     play faster
# Uses ROS Noetic if it is installed, otherwise the Docker image made by setup.sh.
set -eo pipefail
here="$(dirname "$(readlink -f "$0")")"
bag="${1:-}"
if [ -n "$bag" ]; then
  [ -f "$bag" ] || { echo "Bag not found: $bag" >&2; exit 1; }
  bag="$(readlink -f "$bag")"
fi
log="$(realpath -m "${2:-${LOG_PATH:-/tmp/supervisor_log.jsonl}}")"
mkdir -p "$(dirname "$log")"

if [ -f /opt/ros/noetic/setup.bash ]; then
  [ -f "$here/devel/setup.bash" ] || "$here/setup.sh"
  source "$here/devel/setup.bash"
  exec roslaunch uav_supervisor supervisor.launch bag:="$bag" log_path:="$log" rate:="${RATE:-1}"
fi

command -v docker >/dev/null || "$here/setup.sh"
DOCKER="docker"; docker info >/dev/null 2>&1 || DOCKER="sudo docker"
$DOCKER image inspect uav-supervisor >/dev/null 2>&1 || "$here/setup.sh"
# Host network: the topics are visible to any ROS master or recorder on this machine.
args=(--rm --init --network host --user "$(id -u):$(id -g)" -e HOME=/tmp -e "RATE=${RATE:-1}"
      -e "ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}" -v "$(dirname "$log"):/logs")
[ -n "$bag" ] && args+=(-v "$bag:/bags/input.bag:ro")
exec $DOCKER run "${args[@]}" uav-supervisor "${bag:+/bags/input.bag}" "/logs/$(basename "$log")"
