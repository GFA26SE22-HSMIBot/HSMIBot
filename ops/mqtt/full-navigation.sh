#!/usr/bin/env bash
# Run INSIDE the retained ROS container, from its bind-mounted ros2_ws.
set -eo pipefail
if [[ $# -lt 1 ]]; then
  echo 'usage: full-navigation.sh check CONFIG | gateway CONFIG | bridge | rrc | inspect' >&2
  exit 2
fi
action=$1
shift
if [[ ! -f src/robot_mqtt_gateway/robot_mqtt_gateway/full_runtime.py ]]; then
  echo 'Run from /home/ubuntu/ros2_ws inside the existing ROS container' >&2
  exit 2
fi
full_source_pythonpath="$PWD/src/robot_mqtt_gateway:$PWD/src/robot_agent:$PWD/src/driver/controller:$PWD/src/driver/ros_robot_controller"
export PYTHONPATH="$full_source_pythonpath${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$action" == check ]]; then
  exec python3 -B -m robot_mqtt_gateway.full_runtime --config "${1:?CONFIG required}" --check-config
fi
if [[ ${HSMIBOT_FULL_LIVE_APPROVED:-} != YES ]]; then
  echo 'Separate explicit live approval is required; nothing started' >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$full_source_pythonpath${PYTHONPATH:+:$PYTHONPATH}"
case "$action" in
  gateway) exec python3 -B -m robot_mqtt_gateway.full_runtime --config "${1:?CONFIG required}" --run-full-navigation ;;
  bridge) exec flock -n -F /tmp/hsmibot-full-bridge.lock python3 -B -m controller.minimal_motor_bridge ;;
  rrc) exec flock -n -F /tmp/hsmibot-full-rrc.lock python3 -B -m ros_robot_controller.ros_robot_controller_node --ros-args -p full_navigation_only:=true -r /ros_robot_controller/set_motor:=/full/set_motor ;;
  inspect)
    ros2 node list
    ros2 topic info /full/set_motor --verbose
    ros2 topic info /full/cmd_vel_smoothed --verbose
    ros2 topic info /full/cmd_vel_safe --verbose
    ros2 lifecycle get /collision_monitor
    ros2 topic echo /full/motor_status --once
    ;;
  *) echo 'Unknown action; stop each owned foreground component with Ctrl-C (Gateway first)' >&2; exit 2 ;;
esac
