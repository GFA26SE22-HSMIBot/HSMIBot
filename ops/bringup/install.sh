#!/usr/bin/env bash
# One-time host install (run with sudo on the Pi). Installs the units DISABLED and starts nothing:
# the robot comes up only from ./scripts/robot-up, never at boot. Re-runnable; it never touches
# credentials, the journal, saved maps or an existing bringup.env.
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
# Mapping Studio: mode/status.json written by the host user; requests/ and pending-maps/ writable by the
# Gateway (uid 10001) and, through the group, by the Mode Manager that consumes and deletes them.
MODE_DIR="${HSMIBOT_MODE_DIR:-/var/lib/hsmibot-mode}"
GROUP_NAME="$(id -gn "$USER_NAME")"
install -d -m 0755 -o "$USER_NAME" -g "$GROUP_NAME" "$MODE_DIR"
install -d -m 0770 -o 10001 -g "$GROUP_NAME" "$MODE_DIR/requests" "$MODE_DIR/pending-maps"

for unit in hsmibot-robot.service hsmibot-mode-manager.service; do
    sed -e "s#@REPO@#$REPO#g" -e "s#@USER@#$USER_NAME#g" "$DIR/systemd/$unit" > "/etc/systemd/system/$unit"
done
chmod +x "$DIR"/*.sh "$DIR"/robot-up "$DIR"/robot-down "$DIR"/robot-status
for command in robot-up robot-down robot-status; do
    ln -sfn "$DIR/$command" "/usr/local/bin/$command"
done
# robot-up / robot-down drive these two units, so the operator must be able to start and stop exactly
# them without sudo. Scoped to these unit names and these verbs; nothing else is granted.
install -d -m 0755 /etc/polkit-1/rules.d
cat > /etc/polkit-1/rules.d/50-hsmibot-bringup.rules <<POLKIT
// Installed by ops/bringup/install.sh. Lets the robot operator run the manual bringup
// (robot-up / robot-down / robot-status) without sudo, for these two units only.
polkit.addRule(function(action, subject) {
    if (action.id != "org.freedesktop.systemd1.manage-units") { return undefined; }
    if (subject.user != "$USER_NAME") { return undefined; }
    var unit = action.lookup("unit");
    if (unit != "hsmibot-robot.service" && unit != "hsmibot-mode-manager.service") { return undefined; }
    var verb = action.lookup("verb");
    if (verb != "start" && verb != "stop" && verb != "restart") { return undefined; }
    return polkit.Result.YES;
});
POLKIT
chmod 0644 /etc/polkit-1/rules.d/50-hsmibot-bringup.rules

systemctl daemon-reload
# Deliberately NOT enabled: manual bringup only. An earlier install may have enabled them.
systemctl disable hsmibot-robot.service hsmibot-mode-manager.service >/dev/null 2>&1 || true
echo "installed: hsmibot-robot.service and hsmibot-mode-manager.service (DISABLED; no boot start)"
echo "           robot-up / robot-down / robot-status in /usr/local/bin own both units"
echo "mode dir: $MODE_DIR (no mode file = NAVIGATION, exactly as before)"
echo "next: ops/bringup/hsmibot-containers.sh create   # Gateway + telemetry, restart no (manual bringup)"
