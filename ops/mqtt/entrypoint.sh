#!/bin/sh
set -eu
umask 077
# ROS setup reads optional variables without nounset guards.
set +u
. /opt/ros/humble/setup.sh
set -u
exec python3 -B -m robot_mqtt_gateway "$@"
