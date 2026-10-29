# Live rollout: CANCEL, TELEMETRY and attended MOVE_TO_POINT

Contract: [MQTT v2 contract](../../docs/contracts/mqtt-v2/robot-gateway-mqtt-v2.md).
Everything below is **not executed** by the offline change. Each stage needs the Pi powered and an
operator present; Stage B additionally needs measured footprint and a physical motor-power cutoff.

## 0. Inputs only the operator can supply

- Pi SSH alias/host and user; the existing host Robot checkout path (`ROBOT_REPO`) mounted at
  `/home/ubuntu/ros2_ws` in the retained container `gfa26se22-hsmibot-ros`.
- Broker external artifact directory and env file (C6 layout, e.g. `/srv/hsmibot/c6-broker`).
- A new high-entropy password for `hsmibot-robot-telemetry` from the secret manager.
- Backend laptop: canonical MQTT database URL, existing robot DB ID for `hsmibot`, the
  `hsmibot-backend-active` password and a JSSE truststore containing the broker CA.
- Before Stage B: the measured robot outline (including protrusions) for the Costmap footprint.

## 1. Broker: three principals and the extended ACL (Pi)

Stop Backend MQTT and every Robot Gateway first. Update the Pi checkout to the reviewed commit, then
add only the telemetry record (never `-c`, which overwrites the file):

```sh
umask 077
docker run --rm -it --network none --user 1883:1883 \
  -v /srv/hsmibot/c6-broker/private:/p --entrypoint mosquitto_passwd \
  eclipse-mosquitto:2.1.2-alpine@sha256:fd55f410557f2d2f6f0a543b8d4a8df097e04d717b279fb8c10ed81bb23c2cd2 \
  -H sha512-pbkdf2 -I 210000 /p/passwords hsmibot-robot-telemetry
python3 -B ops/mqtt/broker/preflight.py --env-file /srv/hsmibot/c6-broker/c6-broker.env
docker compose --env-file /srv/hsmibot/c6-broker/c6-broker.env -f ops/mqtt/broker/compose.yaml \
  --profile broker-staging up -d --no-deps --force-recreate --pull never broker
docker compose --env-file /srv/hsmibot/c6-broker/c6-broker.env -f ops/mqtt/broker/compose.yaml \
  --profile broker-staging logs --tail 50 broker
```

The entrypoint refuses to start unless exactly the three users exist and the ACL hash matches
`deployment.sha256`. Recreate is required so the new ACL/password inodes are mounted.

## 2. Telemetry process (Pi, retained ROS container)

Create, owned by the container user and mode 0600, `/run/mqtt/telemetry-password` and
`/run/mqtt/telemetry.json` from `ops/mqtt/telemetry.json.example` with `"enabled": true`. Then:

```sh
docker exec -it -w /home/ubuntu/ros2_ws gfa26se22-hsmibot-ros bash -lc '
  set +u; source /opt/ros/humble/setup.bash; source install/setup.bash
  export PYTHONPATH=src/robot_mqtt_gateway:$PYTHONPATH
  python3 -B -m robot_mqtt_gateway.telemetry --config /run/mqtt/telemetry.json --check-config
  python3 -B -m robot_mqtt_gateway.telemetry --config /run/mqtt/telemetry.json --run'
```

Expect `TELEMETRY connected=True published=N dropped=0` every 10 s. It needs paho-mqtt 2.1.0 (same as the
FULL Gateway) and `geometry_msgs`/`std_msgs`. It is independent of execution authority and may run
whenever the robot is on; Ctrl-C stops it.

## 3. Backend (laptop)

Add to `.env` (values from step 0; never commit them):

```properties
MQTT_ENABLED=true
MQTT_ROBOT_DATABASE_ID=<existing robot id>
MQTT_URI=ssl://hsmibot.tailefcec3.ts.net:8883
MQTT_USERNAME=hsmibot-backend-active
MQTT_PASSWORD=<secret>
```

Start with `-Duser.timezone=UTC -Djavax.net.ssl.trustStore=<truststore.p12>` (truststore password via
your protected JVM configuration). With a normal-login JWT of a House member:

```sh
curl --fail-with-body -H "Authorization: Bearer $ACCESS_TOKEN" "$BACKEND_URL/api/robots/<id>/status"
```

Pass: `online:true`, `source:"MQTT"`, battery millivolts present, pose present once AMCL is localized.
Stopping the telemetry process must turn `online` false within 5 seconds.

## 4. Stage A — motor power physically disconnected

Follow Backend `docs/full01e-integration.md` Stage A and `FULL-01D-NAVIGATION.md` (Nav2 launch with the
uncommitted-then-committed component-loading fix from `NAV2-COMPONENT-LOADING.md`, RRC, bridge, FULL
Gateway). The FULL Gateway now also subscribes to `cancels`; against the old broker ACL it never becomes
ready, which is the expected fail-closed result.

Backend, with `MQTT_NAVIGATION_ENABLED=true` and `MQTT_NAVIGATION_AUTHORITY_UNTIL` at most 24 h ahead:

1. `POST /api/workflow-runs/navigation` with a target near the verified AMCL pose, then `/start`.
2. Observe exactly one goal, COMMAND_ACK and `navigation.armed:true` in `/status`.
3. `POST /api/workflow-runs/<runId>/cancel`. Pass: run CANCELED within ~1 s (not after the 2 s lease),
   bridge publishes zeros, Gateway journal row ACKED with `CANCELED_BY_BACKEND`, and the Gateway reports
   `faulted=False` once Nav2 confirmed the cancel. If it reports `faulted=True`, Nav2 did not confirm:
   inspect residual goals and restart the owned FULL components before another run.
4. Repeat with a run left to finish (SUCCEEDED) and with Backend killed mid-run (Robot fails it with
   `BACKEND_EXECUTION_LEASE_LOST` within ~2 s; Backend run stays RECONCILING).

## 5. Stage B — powered, attended

Only after Stage A passes, the footprint is measured and configured, and an operator holds the
physical cutoff. Use one short (0.4–0.8 m) clear-path target and the same cancel check. Software
watchdogs and CANCEL are not an emergency stop.
