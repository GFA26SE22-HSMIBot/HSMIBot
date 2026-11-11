# Shared settings for the HSMIBot host bring-up scripts (sourced, not executed).
ENV_FILE="${HSMIBOT_BRINGUP_ENV:-/etc/hsmibot-full/bringup.env}"
if [ -r "$ENV_FILE" ]; then
    # shellcheck disable=SC1090
    . "$ENV_FILE"
fi
REPO="${HSMIBOT_REPO:-/home/hsmibot/GFA26SE22-HSMIBot}"
ROS_CONTAINER="${HSMIBOT_ROS_CONTAINER:-gfa26se22-hsmibot-ros}"
GATEWAY_IMAGE="${HSMIBOT_GATEWAY_IMAGE:-hsmibot-robot-mqtt-gateway:full01e-local}"
FULL_DIR="${HSMIBOT_FULL_DIR:-/etc/hsmibot-full}"
TELEMETRY_DIR="${HSMIBOT_TELEMETRY_DIR:-/etc/hsmibot-telemetry}"
BROKER_CA="${HSMIBOT_BROKER_CA:-/etc/ssl/certs/ca-certificates.crt}"
JOURNAL_DIR="${HSMIBOT_JOURNAL_DIR:-/var/lib/hsmibot-v2/journal}"
GATEWAY=hsmibot-full-gateway
TELEMETRY=hsmibot-robot-telemetry
LAUNCH=/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_full.launch.py
MAPPING_LAUNCH=/home/ubuntu/ros2_ws/src/bringup/launch/hsmibot_mapping.launch.py
LAUNCH_PID=/tmp/hsmibot-full-launch.pid
# Inside the ROS container. Same path robot-status tails, so one log covers both modes.
LAUNCH_LOG=/tmp/hsmibot-full/launch.log
# Mapping Studio: mode file written only by the host Mode Manager (ops/robot_ops/mode_manager.py).
MODE_DIR="${HSMIBOT_MODE_DIR:-/var/lib/hsmibot-mode}"
# Manual bringup: robot-up writes the capabilities it froze at preflight here, and hsmibot-launch.sh
# refuses to start without it. The file lives in the session's own /tmp directory, so a reboot clears
# it and the service cannot relaunch a robot nobody asked for. Same uid as the service User=.
SESSION_ENV="${HSMIBOT_SESSION_ENV:-/tmp/hsmibot-full-$(id -u)/launch.env}"

# The launch for the current mode: MAPPING only for a regular file containing exactly MAPPING;
# a missing, unreadable, symlinked or any other content keeps FULL navigation (today's default).
mode_launch() {
    local mode=""
    if [ -f "$MODE_DIR/mode" ] && [ ! -L "$MODE_DIR/mode" ]; then
        mode=$(head -c 16 "$MODE_DIR/mode" 2>/dev/null || true)
    fi
    if [ "$mode" = MAPPING ]; then echo "$MAPPING_LAUNCH"; else echo "$LAUNCH"; fi
}
