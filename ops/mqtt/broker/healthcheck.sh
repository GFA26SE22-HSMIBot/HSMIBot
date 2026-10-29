#!/bin/sh
# Local liveness/listener check ONLY: no sockets, credentials, MQTT topics or application readiness claim.
set -eu
[ "$(cat /proc/1/comm)" = mosquitto ]
[ -w /mosquitto/data ]
# 8883 decimal = 22B3 hex; /proc/net/tcp state 0A is LISTEN.
awk '$2 ~ /:22B3$/ && $4 == "0A" {found=1} END {exit !found}' /proc/net/tcp
