#!/usr/bin/env bash
# One-time host install (run with sudo on the Pi). Enables boot-time bring-up; starts nothing.
#   sudo ops/bringup/install.sh [--user hsmibot]
set -euo pipefail
DIR="$(dirname "$(readlink -f "$0")")"
REPO="$(readlink -f "$DIR/../..")"
USER_NAME=hsmibot
[ "${1:-}" = --user ] && USER_NAME="$2"
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }
id "$USER_NAME" >/dev/null
id -nG "$USER_NAME" | grep -qw docker || { echo "$USER_NAME must be in the docker group" >&2; exit 1; }

install -d -m 0755 /etc/hsmibot-full
if [ ! -e /etc/hsmibot-full/bringup.env ]; then
    sed "s#^HSMIBOT_REPO=.*#HSMIBOT_REPO=$REPO#" "$DIR/bringup.env.example" > /etc/hsmibot-full/bringup.env
    chmod 0644 /etc/hsmibot-full/bringup.env
fi
. /etc/hsmibot-full/bringup.env
install -d -m 0700 -o 10001 -g 10001 "${HSMIBOT_JOURNAL_DIR:-/var/lib/hsmibot-v2/journal}"

sed -e "s#@REPO@#$REPO#g" -e "s#@USER@#$USER_NAME#g" "$DIR/systemd/hsmibot-robot.service" \
    > /etc/systemd/system/hsmibot-robot.service
chmod +x "$DIR"/*.sh "$DIR"/robot-up "$DIR"/robot-down "$DIR"/robot-status
for command in robot-up robot-down robot-status; do
    ln -sfn "$DIR/$command" "/usr/local/bin/$command"
done
systemctl daemon-reload
systemctl enable hsmibot-robot.service
echo "installed: hsmibot-robot.service enabled (boot); robot-up / robot-down / robot-status in /usr/local/bin"
echo "next: ops/bringup/hsmibot-containers.sh create   # Gateway + telemetry, restart unless-stopped"
