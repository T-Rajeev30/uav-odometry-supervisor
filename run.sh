#!/usr/bin/env bash
# ./run.sh                       start the node, play the bag yourself
# ./run.sh flight.bag [log]      also play the bag (with /clock)
# LOG_PATH=/some/file ./run.sh   change the log without giving a bag
# RATE=5 ./run.sh flight.bag     play faster
set -eo pipefail
here="$(dirname "$(readlink -f "$0")")"
bag="${1:-}"; [ -n "$bag" ] && bag="$(readlink -f "$bag")"
log="${2:-${LOG_PATH:-/tmp/supervisor_log.jsonl}}"
source "$here/devel/setup.bash"
exec roslaunch uav_supervisor supervisor.launch bag:="$bag" log_path:="$log" rate:="${RATE:-1}"
