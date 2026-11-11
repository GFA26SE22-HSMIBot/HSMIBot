#!/usr/bin/env bash
# systemd ExecStart for hsmibot-robot.service: device aliases, ROS container, then the FULL launch (or the
# MAPPING launch when the Mode Manager selected it) in the foreground (its exit ends the service so systemd
# restarts the whole stack, which is how a mode switch relaunches in the new mode).
#
# This service is the single owner of the ROS launch, but it never decides to run on its own: it starts only
# from a session robot-up opened, and it launches exactly the capabilities that session froze at preflight.
# Without that session file it refuses, so neither a stray `systemctl start` nor a reboot can bring up a
# robot nobody asked for, and no mode switch can silently relaunch a reduced one.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"

if [ ! -f "$SESSION_ENV" ] || [ -L "$SESSION_ENV" ]; then
    echo "HSMIBOT_NO_MANAGED_SESSION $SESSION_ENV missing; start the robot with ./scripts/robot-up" >&2
    exit 78
fi
# Written by robot-up only, read-only here: capability flags and container paths, never a command.
# shellcheck disable=SC1090
. "$SESSION_ENV"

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

# The capabilities robot-up froze. Unset means off: a missing flag never enables a subsystem.
EXEC=(-u ubuntu -w /home/ubuntu/ros2_ws -e need_compile=False
      -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
      -e "HSMIBOT_CAPTURE_ENABLED=${HSMIBOT_CAPTURE_ENABLED:-false}")
if [ "${HSMIBOT_CAPTURE_ENABLED:-false}" = true ]; then
    EXEC+=(-e "HSMIBOT_CAPTURE_ROOT=${HSMIBOT_CAPTURE_ROOT:-}"
           -e "HSMIBOT_CAPTURE_SSD_MOUNT=${HSMIBOT_CAPTURE_SSD_MOUNT:-}"
           -e "HSMIBOT_CAPTURE_HOST_FS_UUID=${HSMIBOT_CAPTURE_HOST_FS_UUID:-}")
fi
# The motor bridge enforces the same opt-in ceiling the Gateway admits and telemetry reports
# (hsmibot-containers.sh); without it the bridge stays at its 0.20 default whatever the Web App offers.
if [ -n "${HSMIBOT_MAX_LINEAR_SPEED:-}" ]; then
    EXEC+=(-e "HSMIBOT_MAX_LINEAR_SPEED=$HSMIBOT_MAX_LINEAR_SPEED")
fi
if [ -n "${HSMIBOT_EFFECTS_ENV:-}" ] && [ -f "${HSMIBOT_EFFECTS_ENV}" ]; then
    EXEC+=(--env-file "$HSMIBOT_EFFECTS_ENV")
fi

# Same overlays and launch arguments as the session's own start, so a mode switch keeps the camera and the
# Aurora overlay instead of quietly relaunching without them. MAPPING drops only the Vision Worker: its
# inference load next to slam_toolbox delayed odometry past the motor bridge's 350 ms ODOM_TF_STALE limit.
VISION=true
[ "$LAUNCH" = "$MAPPING_LAUNCH" ] && VISION=false
#
# `setsid --wait`: the launch leads its own process group inside the container, which is what lets
# robot-down and hsmibot-stop-launch.sh find every child it spawned; --wait keeps this in the
# foreground, so the launch exiting still ends the service and systemd relaunches for a mode switch.
exec docker exec "${EXEC[@]}" "$ROS_CONTAINER" setsid --wait bash -c \
    "set +u; (umask 077; mkdir -p /tmp/hsmibot-full; : > $LAUNCH_LOG) && \
     source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash && \
     { [ ! -f /home/ubuntu/deptrum_ws/install/setup.bash ] || source /home/ubuntu/deptrum_ws/install/setup.bash; } && \
     echo \$\$ > $LAUNCH_PID && exec ros2 launch $LAUNCH camera:=true vision:=$VISION >> $LAUNCH_LOG 2>&1"
