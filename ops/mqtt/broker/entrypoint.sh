#!/bin/sh
# Deployment gate only. Never changes ownership, provisions credentials or recovers services.
set -eu
umask 077
[ "${C6_BROKER_ENABLED:-false}" = true ] || { echo 'C6_BROKER_DISABLED' >&2; exit 2; }
[ "$(id -u):$(id -g)" = '1883:1883' ] || { echo 'C6_BROKER_UID_REFUSED' >&2; exit 2; }
[ "${C6_BROKER_TLS_NAME:-}" = hsmibot-vps.tailefcec3.ts.net ] || {
  echo 'C6_BROKER_TLS_NAME_REQUIRED' >&2; exit 2;
}
# This Broker-only deployment is approved for the VPS Tailscale address only.
[ "${C6_BROKER_BIND_IP:-}" = 100.118.254.28 ] &&
[ "${C6_BROKER_LAN_APPROVED:-false}" = false ] || {
  echo 'C6_BROKER_BIND_IP_REFUSED' >&2; exit 2;
}
# Config and ACL cannot silently gain includes, listeners, wildcard grants or users.
sha256sum -c /etc/mosquitto/deployment.sha256 >/dev/null 2>&1 || {
  echo 'C6_BROKER_CONFIGURATION_CHANGED' >&2; exit 2;
}
# Native 2.1.2 PBKDF2-SHA512: exactly 210000 rounds, 64-byte salt/digest.
# Each Base64 field has 86 data characters plus ==; reject nonzero padding bits.
LC_ALL=C awk -F: '
  function b64_64(value, body) {
    body=substr(value,1,86);
    return length(value)==88 && substr(value,87)=="==" &&
      body !~ /[^A-Za-z0-9+\/]/ && substr(body,86,1) ~ /^[AQgw]$/;
  }
  NF!=2 {bad=1}
  index($0,sprintf("%c",0))>0 {bad=1}
  $1!="hsmibot-backend-active" && $1!="hsmibot-robot" && $1!="hsmibot-robot-telemetry" && $1!="hsmibot-ai-fire" {bad=1}
  {
    count=split($2,fields,/\$/);
    if(count!=5 || fields[1]!="" || fields[2]!~/^7$/ || fields[3]!~/^210000$/ ||
      !b64_64(fields[4]) || !b64_64(fields[5])) bad=1;
  }
  seen[$1]++ || hashes[$2]++ {bad=1}
  END {if(bad || NR!=4 || seen["hsmibot-backend-active"]!=1 || seen["hsmibot-robot"]!=1 ||
    seen["hsmibot-robot-telemetry"]!=1 || seen["hsmibot-ai-fire"]!=1) exit 1}
' /run/broker/passwords || { echo 'C6_BROKER_CREDENTIALS_REFUSED' >&2; exit 2; }
[ -r /run/broker/tls/server-chain.pem ] && [ -r /run/broker/tls/server.key ] &&
[ -r /run/broker/tls/ca.pem ] && [ -w /mosquitto/data ] || {
  echo 'C6_BROKER_ARTIFACTS_UNREADABLE' >&2; exit 2;
}
exec /usr/sbin/mosquitto -c /etc/mosquitto/mosquitto.conf
