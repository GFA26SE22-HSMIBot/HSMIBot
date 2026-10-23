#!/bin/sh
set -eu
umask 077
. /opt/ros/humble/setup.sh
exec python3 -B -m robot_mqtt_gateway "$@"
