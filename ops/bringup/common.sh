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
LAUNCH_PID=/tmp/hsmibot-full-launch.pid
