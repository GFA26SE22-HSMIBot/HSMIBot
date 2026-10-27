# C8 attempt 2 observation repair — 2026-10-27

This handoff supersedes the previous startup-repair deployment commands for this
repair. No live attempt, image build, container replacement, ROS startup or MQTT
publication was performed during this repair. IDs 3/3/3 and 4/4/4 are consumed.

## Evidence and conclusion

Actual Robot evidence: `/home/hsmibot/c8-live-attempt2-20261027-16c65af1e2c0`.
The directory contains run/owners/before/exit records, Gateway stdout, Agent
launch/observer/down logs and the stop request; no `ready.json`. All original
files remain byte-for-byte unchanged. Backend evidence
`/private/tmp/hsmibot-c8-auth-LHOcWc/attempt2-final-summary.json` is on the Mac,
not available here. Cancellation and zero COMMAND publications are coordinator
evidence, not independently established by these Robot logs.

Additional passive evidence is retained in
`share/staging/c8-attempt2-observation-repair/`: original SHA256 checksums,
allowlisted Docker state, timestamped stdout **and stderr**, Docker events and
daemon logs. The original launcher collected only stdout from `docker logs`.

UTC timeline (local time is UTC+7):

| Event | UTC |
| --- | --- |
| Container started | 11:03:12.683985548 |
| Docker start event | 11:03:12.771014915 |
| Cleanup sent TERM | 11:03:12.871089339 |
| CycloneDDS initialization warning, stderr | 11:03:13.960279291 |
| MQTT connected, ROS graph ready, authority/clock valid | 11:03:19.030051082 |
| Same readiness fields again | 11:03:24.029492612 |
| Docker sent KILL | 11:03:27.888155328 |
| Container finished, exit 137 | 11:03:27.891057565 |

The daemon explicitly reports "Container failed to exit within 15s of signal 15
- using the force". `OOMKilled=false`, no Docker error or restart. **137 is
proven forced cleanup, not a spontaneous Gateway crash or readiness timeout.**
TERM preceded application/ROS initialization; the application continued running
after it. These records do not prove exactly when Python installed its handler.
The Agent supervisor reaped its actual child with exit 0, `bounded_out=false`,
and the observer/down logs confirm exit. Only Gateway clean-exit validation failed.

The launcher wrote `owners.json`, then failed within approximately 0.19 seconds
of container startup. In the reviewed launcher, the next operations were the
running check, `docker cp ops/mqtt/c8_observe.py CONTAINER:/tmp/c8-observe.py`,
then readiness polling. The Gateway stayed running and Docker retained no
observer exec events in this interval. This localizes the failure to observation
setup; **the archive-copy failure is the source/timing inference**. The container
has a read-only rootfs and a separate writable `/tmp` tmpfs. The original
exception type, command, return code and stderr were discarded; the exact copy
error cannot be recovered or claimed as proven. No runtime was launched to
reproduce it. `LAUNCH_OR_OBSERVATION_FAILED` is not the missing exception.

## Focused repair

- Bake the observer at `/usr/local/bin/c8-observe.py`, include it in the restricted
  build context, and invoke it directly. Remove the runtime archive-copy step.
- Before cleanup, retain `failure.json` with stage, exception type/message,
  traceback and subprocess command/status/stdout/stderr. Retain the last failed
  readiness probe separately as `gateway-observation-error.json`.
- Capture both Gateway log streams before stop in `gateway-before-stop.log`,
  retain `gateway-before-stop.json`, and collect both streams again afterward
  in `gateway.log`. Ambiguous early start failures also get pre-stop logs; without
  a verified start timestamp those logs can include earlier container launches.
- Retain detailed cleanup errors separately in `cleanup-errors.json`; preserve
  the original failure classification and strict nonzero-exit rejection.
- Print Gateway Python exceptions before teardown, including runtime failures
  that might otherwise be hidden by blocked cleanup. Early import failures also
  retain their traceback. Observer rejection stderr now includes its traceback.
- Bound Gateway idle ROS waits with `spin_once(timeout_sec=0.1)`, matching the
  existing WAIT Agent shutdown pattern. This removes the confirmed unbounded
  DDS wait in source; it is not claimed as the historical early TERM cause.

Tracebacks contain no captured locals. Keep these artifacts private; exceptions
can still contain operational details. A shutdown before a Python handler exists
can still require Docker's bounded KILL fallback and cannot pass clean-exit
acceptance. Host loss/daemon failure cannot guarantee evidence or remote exit.

Focused offline verification: 44 tests passed using the command below. Fixtures
simulate Docker/ROS; no configured runtime, broker, hardware or staging DB is used.
The regressions cover read-only-container observation without copy, early Docker
failure evidence before cleanup, last readiness-probe stderr, both log streams,
Python import/runtime exceptions, bounded idle TERM handling and existing
ownership/cleanup/collector behavior. Syntax and whitespace checks also passed.

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/robot_mqtt_gateway:ros2_ws/src/robot_mqtt_gateway/test python3 -B -m unittest test_c8_run test_c8_observation test_c8.C8Tests.test_gateway_sigterm_cleans_every_resource_even_if_transport_close_fails test_entrypoint test_deployment
```

## Minimal ARM64 deployment — prepared, not executed

Run on the Pi from the repair checkout. Set `C8_FIX_COMMIT` to the full SHA from
the repair response. Use the existing Docker-authorized operator account.
The external config is currently disabled and still records the canceled 4/4/4
tuple; these commands leave it untouched. No WAIT Agent files changed: **no
Agent restaging or ROS container replacement is needed**. The launcher is the
updated `ops/mqtt/c8_run.py` in this checkout; do not run an older copied launcher.
The observer is restaged by the image build. The separate existing read-only
journal inspector remains usable; its success behavior did not change.

```sh
set -eu
umask 077
cd /home/hsmibot/GFA26SE22-HSMIBot
: "${C8_FIX_COMMIT:?Set to the full repair commit SHA}"
test "$(git rev-parse HEAD)" = "$C8_FIX_COMMIT"
test "$(uname -m)" = aarch64
export HSMIBOT_ROS_BASE_IMAGE=ros:humble-ros-base-jammy@sha256:49472ce5ac155365329a6366ea332610efcdb613de73c802299ac7bc6cd4454d
export HSMIBOT_C8_STATE_DIR=/var/lib/hsmibot-c8/journal
export HSMIBOT_C8_CONFIG_FILE=/etc/hsmibot-c8/gateway.json
export HSMIBOT_C8_AUTHORITY_FILE=/etc/hsmibot-c8/authority-review.json
export HSMIBOT_C8_CA_FILE=/srv/hsmibot/c6-broker/tls/ca.pem
export HSMIBOT_C8_PASSWORD_FILE=/etc/hsmibot-c8/robot-password
export HSMIBOT_C8_DDS_FILE="$PWD/ops/mqtt/cyclonedds.c8.xml"
C8_OLD_GATEWAY_ID=9fc8dfd5b631bd3f478cdaa33c3a8a9d0439ccf2fe13139d1e9805418435e4a4
C8_ROS_CONTAINER_ID=f2c56cfbc371135d2699580244b4e389a8a99a62cf0b6cd983c07ccbc42e3747
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{.HostConfig.RestartPolicy.Name}}' hsmibot-c8-mqtt-gateway)" = "$C8_OLD_GATEWAY_ID false no"
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{json .Config.Cmd}}' gfa26se22-hsmibot-ros)" = "$C8_ROS_CONTAINER_ID true [\"sleep\",\"infinity\"]"
python3 -B - <<'PY'
import json, os
with open(os.environ['HSMIBOT_C8_CONFIG_FILE']) as source:
    assert json.load(source)['enabled'] is False, 'External config must remain disabled'
PY
docker top "$C8_ROS_CONTAINER_ID" -eo pid,ppid,user,args
# Review: only sleep infinity may be present. Stop here if ownership/work differs.
C8_DEPLOY_EVIDENCE=$(mktemp -d "$PWD/share/staging/c8-attempt2-deploy-XXXXXXXX")
docker logs --timestamps "$C8_OLD_GATEWAY_ID" > "$C8_DEPLOY_EVIDENCE/old-gateway.log" 2>&1
docker inspect --format '{{.Id}} {{json .State}} {{.Image}}' "$C8_OLD_GATEWAY_ID" > "$C8_DEPLOY_EVIDENCE/old-gateway-state.txt"
docker image tag "$(docker inspect --format '{{.Image}}' "$C8_OLD_GATEWAY_ID")" hsmibot-robot-mqtt-gateway:c8-before-attempt2-observation-repair
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait build robot-mqtt-gateway > "$C8_DEPLOY_EVIDENCE/build.log" 2>&1
test "$(docker image inspect --format '{{.Os}} {{.Architecture}}' hsmibot-robot-mqtt-gateway:c8-wait-only)" = 'linux arm64'
C8_NEW_IMAGE_ID=$(docker image inspect --format '{{.Id}}' hsmibot-robot-mqtt-gateway:c8-wait-only)
# Recheck immediately before replacing only the stopped Gateway.
test "$(docker inspect --format '{{.Id}} {{.State.Running}} {{.HostConfig.RestartPolicy.Name}}' hsmibot-c8-mqtt-gateway)" = "$C8_OLD_GATEWAY_ID false no"
docker compose -p hsmibot-c8 -f ops/mqtt/compose.c8.yaml --profile c8-wait create --force-recreate --no-build --pull never robot-mqtt-gateway
C8_NEW_GATEWAY_ID=$(docker inspect --format '{{.Id}}' hsmibot-c8-mqtt-gateway)
test "$(docker inspect --format '{{.Image}} {{.State.Status}} {{.State.Pid}} {{.HostConfig.RestartPolicy.Name}} {{.RestartCount}}' "$C8_NEW_GATEWAY_ID")" = "$C8_NEW_IMAGE_ID created 0 no 0"
# Read files OUT of the stopped container; nothing is executed inside it.
docker cp "$C8_NEW_GATEWAY_ID:/usr/local/bin/c8-observe.py" "$C8_DEPLOY_EVIDENCE/c8-observe.py"
cmp ops/mqtt/c8_observe.py "$C8_DEPLOY_EVIDENCE/c8-observe.py"
docker cp "$C8_NEW_GATEWAY_ID:/usr/local/lib/python3.10/dist-packages/robot_mqtt_gateway/__main__.py" "$C8_DEPLOY_EVIDENCE/gateway-main.py"
cmp ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway/__main__.py "$C8_DEPLOY_EVIDENCE/gateway-main.py"
docker inspect --format '{{.Id}} {{.Image}} {{json .State}} {{.HostConfig.RestartPolicy.Name}} {{.RestartCount}}' "$C8_NEW_GATEWAY_ID" > "$C8_DEPLOY_EVIDENCE/new-gateway-state.txt"
docker top "$C8_ROS_CONTAINER_ID" -eo pid,ppid,user,args
```

Stop with Gateway CREATED/PID0/restart=no; retain the rollback image and new full
image/container IDs. These commands do not touch credentials, external admission,
authority, journal/DB/WAL/SHM, original attempt evidence, Broker or retained ROS
source. Do not run Compose up/start/down or an image runtime probe in this repair.

## Remaining blocker

Deployment above is pending. Offline checks cannot establish real image startup
or readiness. After deployment, a separately authorized controlled WAIT-only
attempt must use fresh Backend IDs, fresh authority/exclusive custody/DDS gates,
the new container ID and updated launcher. Dispatch only after actual owned
`ready.json`/`C8_OWNED_READY`. Neither canceled tuple is admissible. A different
startup/observation failure must be resolved from the newly retained exception;
the historical exact copy error remains missing evidence, not a reason to retry
4/4/4 or declare success.
