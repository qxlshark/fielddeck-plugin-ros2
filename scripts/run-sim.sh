#!/usr/bin/env bash
set -eo pipefail
umask 077
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
selected_domain=${ROS_DOMAIN_ID:-72}
selected_localhost=${ROS_LOCALHOST_ONLY:-0}
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
export ROS_DOMAIN_ID="$selected_domain"
export FIELDDECK_MODE=${FIELDDECK_MODE:-simulation}
if [[ $FIELDDECK_MODE == simulation ]]; then
    export ROS_LOCALHOST_ONLY=1
else
    export ROS_LOCALHOST_ONLY="$selected_localhost"
fi
set -u
exec /usr/bin/python3 -B "$root/sim/sim.py" "$@"
