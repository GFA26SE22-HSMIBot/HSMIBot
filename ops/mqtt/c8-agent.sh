#!/bin/bash
# Execute only inside the existing, independently verified benign ROS container.
# No workspace setup, normal Agent, launch file or optional hardware imports.
set -eu
umask 077
test "${HSMIBOT_C8_LIVE_APPROVED:-}" = YES
test "${ROS_DOMAIN_ID:-}" = 78
test "${RMW_IMPLEMENTATION:-}" = rmw_cyclonedds_cpp
test "${CYCLONEDDS_URI:-}" = file:///tmp/hsmibot-c8-cyclonedds.xml
test -r /tmp/hsmibot-c8-cyclonedds.xml
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
set +u
source /opt/ros/humble/setup.bash
set -u
export PYTHONPATH=/tmp/hsmibot-c8-agent-source:${PYTHONPATH:-}
export PYTHONDONTWRITEBYTECODE=1
exec python3 -B -c 'from robot_agent.wait_only_test_node import main; main()'
