#!/usr/bin/env bash
# Read-only probe for the Mode Manager: print "<pid> <launch command line>" of the running ROS launch
# (the same PID file check as hsmibot-launch.sh) and exit 0, or exit 1 when no launch is running.
set -uo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"

exec docker exec "$ROS_CONTAINER" bash -c \
    "test -s $LAUNCH_PID && pid=\$(cat $LAUNCH_PID) && kill -0 \"\$pid\" && echo \"\$pid \$(tr '\\0' ' ' < /proc/\$pid/cmdline)\"" 2>/dev/null
