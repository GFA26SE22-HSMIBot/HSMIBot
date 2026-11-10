#!/usr/bin/env bash
# systemd ExecStart for hsmibot-robot.service: device aliases, ROS container, then the FULL launch (or the
# MAPPING launch when the Mode Manager selected it) in the foreground (its exit ends the service so systemd
# restarts the whole stack).
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
LAUNCH=$(mode_launch)
echo "HSMIBOT_LAUNCH $LAUNCH" >&2

for _ in $(seq 1 60); do
    [ -e /dev/lidar ] && [ -e /dev/rrc ] && [ -e /dev/arduino ] && break
    sleep 1
done
"$REPO/start_hsmibot.sh"

if docker exec "$ROS_CONTAINER" bash -c "test -s $LAUNCH_PID && kill -0 \$(cat $LAUNCH_PID)" 2>/dev/null; then
    echo "HSMIBOT_FULL_LAUNCH_ALREADY_RUNNING pid=$(docker exec "$ROS_CONTAINER" cat "$LAUNCH_PID")" >&2
    exit 1
fi

exec docker exec -w /home/ubuntu/ros2_ws -e need_compile=False "$ROS_CONTAINER" bash -c \
    "source /opt/ros/humble/setup.bash && source install/setup.bash && echo \$\$ > $LAUNCH_PID && exec ros2 launch $LAUNCH"
