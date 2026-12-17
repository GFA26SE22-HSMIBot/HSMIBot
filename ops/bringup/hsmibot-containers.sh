#!/usr/bin/env bash
# FULL Gateway and telemetry containers. `--restart no`: robot-up starts them and robot-down stops them,
# so an unexpected reboot leaves them down like the two systemd units, instead of reconnecting the Robot
# to the Broker with no ROS stack behind it. The Broker and the Face AI container keep their own policies.
#   hsmibot-containers.sh create   # (re)create both from $FULL_DIR / $TELEMETRY_DIR; refuses if running
#   hsmibot-containers.sh start|stop
#   hsmibot-containers.sh restart-gateway   # Mode Manager after Apply Map / Rollback (Gateway only)
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"

DDS=(-e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/run/mqtt/fastdds-udp-only.xml
     -e HOME=/tmp -e ROS_LOG_DIR=/tmp -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0
     -v "$FULL_DIR/fastdds-udp-only.xml:/run/mqtt/fastdds-udp-only.xml:ro"
     -v "$BROKER_CA:/run/mqtt/broker-ca.pem:ro")
HARDENED=(--restart no --network host --read-only --cap-drop ALL --security-opt no-new-privileges
          --tmpfs /tmp:rw,nosuid,nodev,size=32m,mode=1777 --entrypoint /bin/bash)

require() {
    for file in "$@"; do
        [ -e "$file" ] || { echo "HSMIBOT_BRINGUP_MISSING $file" >&2; exit 2; }
    done
}

create() {
    for name in "$GATEWAY" "$TELEMETRY"; do
        if [ "$(docker inspect -f '{{.State.Running}}' "$name" 2>/dev/null)" = true ]; then
            echo "HSMIBOT_BRINGUP_REFUSED $name is running; run robot-down first" >&2
            exit 2
        fi
    done
    require "$FULL_DIR"/{gateway.full.json,fastdds-udp-only.xml,robot-password} \
            "$TELEMETRY_DIR"/{telemetry.json,password} "$BROKER_CA" "$JOURNAL_DIR"
    # Optional private config, reused by the FULL process; never printed or sourced as shell.
    CONFIG_SYNC=()
    if [ -f "$FULL_DIR/config-sync.env" ]; then
        [ "$(stat -c %a "$FULL_DIR/config-sync.env")" = 600 ] || { echo "config-sync.env must have mode 600" >&2; exit 2; }
        CONFIG_SYNC=(--env-file "$FULL_DIR/config-sync.env")
        if [ -f "$FULL_DIR/backend-ca.pem" ]; then
            CONFIG_SYNC+=(-v "$FULL_DIR/backend-ca.pem:/run/mqtt/backend-ca.pem:ro")
        fi
        if [ -f "$FULL_DIR/gateway-key" ]; then
            [ "$(stat -c %a "$FULL_DIR/gateway-key")" = 600 ] || { echo "gateway-key must have mode 600" >&2; exit 2; }
            CONFIG_SYNC+=(-v "$FULL_DIR/gateway-key:/run/mqtt/gateway-key:ro")
        fi
    fi
    # Optional Mapping Studio mode directory (README "Mapping Studio"): the Gateway writes only its requests/ and
    # pending-maps/ subdirectories (host permissions), telemetry only reads status.json. Same path inside.
    MODE=()
    TELEMETRY_MODE=()
    # Opt-in Teleop/motor ceiling. One source (bringup.env) reaches BOTH the Gateway that enforces it and
    # the telemetry unit that reports it, so FE never offers a speed the Gateway would reject. Unset keeps
    # each process on its own 0.20 default, exactly as before.
    SPEED=()
    if [ -n "${HSMIBOT_MAX_LINEAR_SPEED:-}" ]; then
        SPEED=(-e "HSMIBOT_MAX_LINEAR_SPEED=$HSMIBOT_MAX_LINEAR_SPEED")
    fi
    FIRE_ALARM=()
    if [ -n "${HSMIBOT_FIRE_ALARM_ROBOT_ID:-}" ]; then
        require /dev/snd/controlC2 /dev/snd/pcmC2D0p
        FIRE_ALARM=(--group-add 29
                    --device /dev/snd/controlC2:/dev/snd/controlC2
                    --device /dev/snd/pcmC2D0p:/dev/snd/pcmC2D0p
                    -e "HSMIBOT_FIRE_ALARM_ROBOT_ID=$HSMIBOT_FIRE_ALARM_ROBOT_ID"
                    -e "HSMIBOT_FIRE_ALARM_DEVICE=plughw:CARD=MAX98357A")
    fi
    if [ -d "$MODE_DIR" ]; then
        MODE=(-e "HSMIBOT_MODE_DIR=$MODE_DIR" -v "$MODE_DIR:$MODE_DIR")
        TELEMETRY_MODE=(-v "$MODE_DIR:$MODE_DIR:ro")
    fi
    docker rm "$GATEWAY" "$TELEMETRY" >/dev/null 2>&1 || true

    docker create --name "$GATEWAY" "${HARDENED[@]}" --user 10001:10001 --workdir /home/ubuntu "${DDS[@]}" "${CONFIG_SYNC[@]}" "${SPEED[@]}" "${FIRE_ALARM[@]}" \
        -e PYTHONPATH=/opt/full-src/robot_mqtt_gateway:/opt/full-src/robot_agent \
        -v "$FULL_DIR/gateway.full.json:/run/mqtt/gateway.full.json:ro" \
        -v "$FULL_DIR/robot-password:/run/mqtt/robot-password:ro" \
        -v "$REPO/ros2_ws/src/robot_agent:/opt/full-src/robot_agent:ro" \
        -v "$REPO/ros2_ws/src/robot_mqtt_gateway:/opt/full-src/robot_mqtt_gateway:ro" \
        -v "$REPO/ros2_ws/src/navigation/config:/home/ubuntu/ros2_ws/src/navigation/config:ro" \
        -v "$REPO/ros2_ws/src/slam/maps:/home/ubuntu/ros2_ws/src/slam/maps:ro" \
        -v "$JOURNAL_DIR:/var/lib/hsmibot-mqtt" "${MODE[@]}" \
        "$GATEWAY_IMAGE" -lc "source /opt/ros/humble/setup.bash && exec python3 -B -m robot_mqtt_gateway.full_runtime --config /run/mqtt/gateway.full.json --run-full-navigation" >/dev/null

    docker create --name "$TELEMETRY" --workdir /home/ubuntu "${HARDENED[@]}" --user 1000:1000 "${DDS[@]}" "${SPEED[@]}" \
        -e PYTHONPATH=/opt/full-src/robot_mqtt_gateway \
        -v "$REPO/ros2_ws/src/robot_mqtt_gateway:/opt/full-src/robot_mqtt_gateway:ro" \
        -v "$TELEMETRY_DIR/telemetry.json:/run/mqtt/telemetry.json:ro" \
        -v "$TELEMETRY_DIR/password:/run/mqtt/telemetry-password:ro" \
        -v /etc/hostname:/run/host/hostname:ro "${TELEMETRY_MODE[@]}" \
        "$GATEWAY_IMAGE" -lc "source /opt/ros/humble/setup.bash && python3 -B -m robot_mqtt_gateway.telemetry --config /run/mqtt/telemetry.json --check-config && exec python3 -B -m robot_mqtt_gateway.telemetry --config /run/mqtt/telemetry.json --run" >/dev/null
    echo "created $GATEWAY $TELEMETRY (restart no; robot-up/robot-down own their lifecycle)"
}

case "${1:-}" in
    create) create ;;
    start) docker start "$GATEWAY" "$TELEMETRY" >/dev/null && echo "started $GATEWAY $TELEMETRY" ;;
    stop) docker stop -t 15 "$GATEWAY" "$TELEMETRY" >/dev/null 2>&1 || true; echo "stopped $GATEWAY $TELEMETRY" ;;
    restart-gateway) docker restart -t 15 "$GATEWAY" >/dev/null && echo "restarted $GATEWAY" ;;
    *) echo "usage: $0 create|start|stop|restart-gateway" >&2; exit 64 ;;
esac
