#!/usr/bin/env bash

set -e

CONTAINER="gfa26se22-hsmibot-ros"

echo "=== GFA26SE22-HSMIBot ==="
echo "Checking robot devices..."

for DEVICE in lidar rrc arduino; do
    if [ ! -e "/dev/$DEVICE" ]; then
        echo "ERROR: /dev/$DEVICE does not exist on host."
        exit 1
    fi
done

LIDAR_DEV="$(readlink -f /dev/lidar)"
RRC_DEV="$(readlink -f /dev/rrc)"
ARDUINO_DEV="$(readlink -f /dev/arduino)"

echo "Host devices:"
echo "  LiDAR   : $LIDAR_DEV"
echo "  RRC     : $RRC_DEV"
echo "  Arduino : $ARDUINO_DEV"

echo
echo "Starting Docker container..."

docker start "$CONTAINER" >/dev/null

echo "Container started."

for DEV in "$LIDAR_DEV" "$RRC_DEV" "$ARDUINO_DEV"; do
    if ! docker exec "$CONTAINER" test -e "$DEV"; then
        echo "ERROR: Container cannot see $DEV"
        echo "Docker USB/device configuration must be fixed."
        exit 1
    fi
done

echo "Creating stable device aliases inside container..."

docker exec -u root "$CONTAINER" \
    ln -sfn "$LIDAR_DEV" /dev/lidar

docker exec -u root "$CONTAINER" \
    ln -sfn "$RRC_DEV" /dev/rrc

docker exec -u root "$CONTAINER" \
    ln -sfn "$ARDUINO_DEV" /dev/arduino

echo
echo "Container devices:"

docker exec "$CONTAINER" \
    ls -l /dev/lidar /dev/rrc /dev/arduino

echo
echo "HSMIBot container is ready."
