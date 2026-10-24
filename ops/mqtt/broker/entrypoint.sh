#!/bin/sh
# Deployment gate only. Never changes ownership, provisions credentials or recovers services.
set -eu
umask 077
[ "${C6_BROKER_ENABLED:-false}" = true ] || { echo 'C6_BROKER_DISABLED' >&2; exit 2; }
[ "$(id -u):$(id -g)" = '1883:1883' ] || { echo 'C6_BROKER_UID_REFUSED' >&2; exit 2; }
[ "${C6_BROKER_TLS_NAME:-}" = hsmibot.tailefcec3.ts.net ] || {
  echo 'C6_BROKER_TLS_NAME_REQUIRED' >&2; exit 2;
}
# This Broker-only deployment is approved for this Pi Tailscale address only.
[ "${C6_BROKER_BIND_IP:-}" = 100.101.138.78 ] &&
[ "${C6_BROKER_LAN_APPROVED:-false}" = false ] || {
  echo 'C6_BROKER_BIND_IP_REFUSED' >&2; exit 2;
}
# Config and ACL cannot silently gain includes, listeners, wildcard grants or users.
sha256sum -c /etc/mosquitto/deployment.sha256 >/dev/null 2>&1 || {
  echo 'C6_BROKER_CONFIGURATION_CHANGED' >&2; exit 2;
}
# Only the two contract principals, Argon2id encoded hashes, no duplicate entries/hashes.
awk -F: '
  NF!=2 {bad=1}
  $1!="hsmibot-backend-active" && $1!="hsmibot-robot" {bad=1}
  $2!~/^\$argon2id\$v=19\$m=[0-9]+,t=[0-9]+,p=[0-9]+\$[A-Za-z0-9+\/]+\$[A-Za-z0-9+\/]+$/ {bad=1}
  seen[$1]++ || hashes[$2]++ {bad=1}
  END {if(bad || NR!=2 || seen["hsmibot-backend-active"]!=1 || seen["hsmibot-robot"]!=1) exit 1}
' /run/broker/passwords || { echo 'C6_BROKER_CREDENTIALS_REFUSED' >&2; exit 2; }
[ -r /run/broker/tls/server-chain.pem ] && [ -r /run/broker/tls/server.key ] &&
[ -r /run/broker/tls/ca.pem ] && [ -w /mosquitto/data ] || {
  echo 'C6_BROKER_ARTIFACTS_UNREADABLE' >&2; exit 2;
}
exec /usr/sbin/mosquitto -c /etc/mosquitto/mosquitto.conf
